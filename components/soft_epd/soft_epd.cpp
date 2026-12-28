#include "soft_epd.hpp"
#include "softcon_bsp.hpp"
#include "softcon_pins.hpp"

#include <cstdio>
#include <cstring>
#include <esp_attr.h>
#include <esp_lcd_panel_ops.h>
#include <esp_log.h>
#include <esp_timer.h>

uint16_t soft_epd::choose_bb_lines(uint16_t height) const
{
    for (uint16_t lines = MAX_BB_LINES; lines >= 1; lines--) {
        if ((height % lines) == 0) {
            return lines;
        }
    }
    return 1;
}

esp_err_t soft_epd::init(const panel_spec_t &panel_spec, bool use_jp1_loopback)
{
    if (initialized) {
        return ESP_OK;
    }

    if (panel_spec.bus_width != 8 && panel_spec.bus_width != 16) {
        ESP_LOGE(TAG, "Unsupported bus width: %u", panel_spec.bus_width);
        return ESP_ERR_INVALID_ARG;
    }
    if ((panel_spec.width % 4) != 0 || panel_spec.height == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (panel_spec.v_total_lines() > MAX_NATIVE_VSYNC_LINES) {
        ESP_LOGE(TAG, "v_total=%lu exceeds native LCD_CAM VSYNC limit (%lu); PARLIO SPV required",
                 (unsigned long)panel_spec.v_total_lines(), (unsigned long)MAX_NATIVE_VSYNC_LINES);
        return ESP_ERR_NOT_SUPPORTED;
    }

    spec = panel_spec;
    bb_lines = choose_bb_lines(spec.height);
    stats = {};

    frame_sem = xSemaphoreCreateBinary();
    if (frame_sem == nullptr) {
        return ESP_ERR_NO_MEM;
    }

    esp_lcd_rgb_panel_config_t cfg = {};
    cfg.clk_src = LCD_CLK_SRC_PLL160M;
    cfg.data_width = spec.bus_width;
    cfg.in_color_format = (spec.bus_width == 8) ? LCD_COLOR_FMT_GRAY8 : LCD_COLOR_FMT_RGB565;
    cfg.out_color_format = cfg.in_color_format;
    cfg.dma_burst_size = DMA_BURST_BYTES;
    cfg.bounce_buffer_size_px = static_cast<size_t>(bb_lines) * spec.clocks_per_line();
    cfg.hsync_gpio_num = softcon_pins::EPD_LEH;
    cfg.vsync_gpio_num = softcon_pins::EPD_SPV;
    cfg.de_gpio_num = softcon_pins::EPD_SPH;
    cfg.pclk_gpio_num = softcon_pins::EPD_CKH;
    cfg.disp_gpio_num = GPIO_NUM_NC;

    for (uint8_t i = 0; i < spec.bus_width; i++) {
        cfg.data_gpio_nums[i] = softcon_pins::EPD_DATA[i];
    }

    cfg.timings.pclk_hz = spec.pclk_hz;
    cfg.timings.h_res = spec.clocks_per_line();
    cfg.timings.v_res = spec.height;
    cfg.timings.hsync_pulse_width = spec.hsync_pulse_width;
    cfg.timings.hsync_back_porch = spec.hsync_back_porch;
    cfg.timings.hsync_front_porch = spec.hsync_front_porch;
    cfg.timings.vsync_pulse_width = spec.vsync_pulse_width;
    cfg.timings.vsync_back_porch = spec.vsync_back_porch;
    cfg.timings.vsync_front_porch = spec.vsync_front_porch;
    cfg.timings.flags.hsync_idle_low = spec.leh_idle_low ? 1U : 0U;
    cfg.timings.flags.vsync_idle_low = spec.spv_idle_low ? 1U : 0U;
    cfg.timings.flags.de_idle_high = spec.sph_idle_high ? 1U : 0U;
    cfg.timings.flags.pclk_active_neg = spec.ckh_active_neg ? 1U : 0U;

    cfg.flags.no_fb = 1;
    cfg.flags.refresh_on_demand = 1;

    esp_err_t ret = esp_lcd_new_rgb_panel(&cfg, &panel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_new_rgb_panel failed: 0x%x %s", ret, esp_err_to_name(ret));
        deinit();
        return ret;
    }

    esp_lcd_rgb_panel_event_callbacks_t cbs = {};
    cbs.on_bounce_empty = &soft_epd::on_bounce_empty_isr;
    cbs.on_vsync = &soft_epd::on_vsync_isr;
    ret = esp_lcd_rgb_panel_register_event_callbacks(panel, &cbs, this);
    ret = ret ?: esp_lcd_panel_reset(panel);
    ret = ret ?: esp_lcd_panel_init(panel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LCD panel init failed: 0x%x %s", ret, esp_err_to_name(ret));
        deinit();
        return ret;
    }

    // Initialize gate sync after LCD_CAM so IO39 keeps LCD_HSYNC output while enabling MCPWM sync input.
    ret = gate_sync.init(spec, use_jp1_loopback);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Gate sync init failed: 0x%x %s", ret, esp_err_to_name(ret));
        deinit();
        return ret;
    }

    initialized = true;
    ESP_LOGI(TAG, "Initialized %s (%ux%u, %u-bit, pclk=%lu Hz, bb=%u lines)",
             spec.name, spec.width, spec.height, spec.bus_width,
             (unsigned long)spec.pclk_hz, bb_lines);
    return ESP_OK;
}

esp_err_t soft_epd::deinit()
{
    frame_active = false;
    active_fill_cb = nullptr;
    active_fill_ctx = nullptr;

    gate_sync.deinit();

    if (panel != nullptr) {
        esp_lcd_panel_del(panel);
        panel = nullptr;
    }
    if (frame_sem != nullptr) {
        vSemaphoreDelete(frame_sem);
        frame_sem = nullptr;
    }

    initialized = false;
    softcon_bsp::instance()->reclaim_epd_gpios_safe_low();
    return ESP_OK;
}

esp_err_t soft_epd::send_frame(line_fill_cb_t fill_cb, void *cb_ctx, bool drive_oe, uint32_t timeout_ms)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (fill_cb == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(frame_sem, 0);
    active_fill_cb = fill_cb;
    active_fill_ctx = cb_ctx;
    frame_lines_filled = 0;
    frame_active = true;

    int64_t t0 = esp_timer_get_time();
    gate_sync.arm_frame(drive_oe);

    esp_err_t ret = esp_lcd_rgb_panel_refresh(panel);
    if (ret != ESP_OK) {
        gate_sync.disarm_frame_from_isr();
        frame_active = false;
        return ret;
    }

    if (xSemaphoreTake(frame_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        gate_sync.disarm_frame_from_isr();
        frame_active = false;
        ESP_LOGE(TAG, "Frame VSYNC timeout (%lu ms)", (unsigned long)timeout_ms);
        return ESP_ERR_TIMEOUT;
    }

    stats.last_frame_us = static_cast<uint32_t>(esp_timer_get_time() - t0);
    stats.frames_sent++;
    return ESP_OK;
}

esp_err_t soft_epd::run_bus_test(test_pattern pattern, uint32_t frames, bool drive_oe)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (softcon_bsp::instance()->is_epd_powered()) {
        ESP_LOGE(TAG, "Refusing bus_test while PMIC HV rails are ON; run 'pmic off' first");
        return ESP_ERR_INVALID_STATE;
    }
    if (frames == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    active_pattern = pattern;
    uint32_t start_bounce = stats.bounce_callbacks;
    uint32_t start_vsync = stats.vsync_callbacks;
    int64_t t0 = esp_timer_get_time();

    for (uint32_t f = 0; f < frames; f++) {
        esp_err_t ret = send_frame(&soft_epd::pattern_fill_cb, this, drive_oe);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    int64_t elapsed_us = esp_timer_get_time() - t0;
    double avg_ms = static_cast<double>(elapsed_us) / (static_cast<double>(frames) * 1000.0);
    double fps = (elapsed_us > 0) ? (static_cast<double>(frames) * 1000000.0 / static_cast<double>(elapsed_us)) : 0.0;
    printf("bus_test done: %lu frames in %.2f ms (%.2f ms/frame, %.1f FPS, bb_isr=%lu, vsync=%lu)\n",
           (unsigned long)frames, static_cast<double>(elapsed_us) / 1000.0, avg_ms, fps,
           (unsigned long)(stats.bounce_callbacks - start_bounce),
           (unsigned long)(stats.vsync_callbacks - start_vsync));
    return ESP_OK;
}

void soft_epd::print_info() const
{
    if (!initialized) {
        printf("soft_epd: not initialized\n");
        return;
    }

    double line_us = static_cast<double>(spec.line_period_ns()) / 1000.0;
    double frame_ms = (line_us * static_cast<double>(spec.v_total_lines())) / 1000.0;
    printf("Panel:       %s (%ux%u, %u-bit bus)\n", spec.name, spec.width, spec.height, spec.bus_width);
    printf("PCLK (CKH):  %lu Hz (%u active clocks, %lu total clocks/line = %.2f us)\n",
           (unsigned long)spec.pclk_hz, spec.clocks_per_line(), (unsigned long)spec.h_total_clocks(), line_us);
    printf("Vertical:    %u active + %u SPV + %u VBP + %u VFP = %lu lines (%.2f ms/frame)\n",
           spec.height, spec.vsync_pulse_width, spec.vsync_back_porch, spec.vsync_front_porch,
           (unsigned long)spec.v_total_lines(), frame_ms);
    printf("Bounce buf:  %u lines (%u bytes x2 in internal SRAM)\n", bb_lines, (unsigned)(bb_lines * spec.bytes_per_line()));
    printf("CKV sync:    %s (delay=%lu ns, on=%lu ns)\n",
           gate_sync.is_loopback_mode() ? "JP1 loopback (IO49->IO50)" : "direct IO39 (LEH)",
           (unsigned long)gate_sync.get_ckv_delay_ns(), (unsigned long)gate_sync.get_ckv_on_ns());
    printf("Stats:       frames=%lu, last=%lu us, bb_isr=%lu, vsync=%lu\n",
           (unsigned long)stats.frames_sent, (unsigned long)stats.last_frame_us,
           (unsigned long)stats.bounce_callbacks, (unsigned long)stats.vsync_callbacks);
}

void IRAM_ATTR soft_epd::fill_bytes_iram(uint8_t *dst, uint8_t val, size_t len)
{
    uint32_t word = static_cast<uint32_t>(val);
    word |= (word << 8U);
    word |= (word << 16U);

    size_t i = 0;
    if ((reinterpret_cast<uintptr_t>(dst) & 3U) == 0) {
        auto *dst32 = reinterpret_cast<uint32_t *>(dst);
        const size_t words = len >> 2U;
        for (size_t w = 0; w < words; w++) {
            dst32[w] = word;
        }
        i = words << 2U;
    }
    for (; i < len; i++) {
        dst[i] = val;
    }
}

bool IRAM_ATTR soft_epd::on_bounce_empty_isr(esp_lcd_panel_handle_t panel_handle, void *bounce_buf, int pos_px, int len_bytes, void *user_ctx)
{
    (void)panel_handle;
    auto *self = static_cast<soft_epd *>(user_ctx);
    auto *dst = static_cast<uint8_t *>(bounce_buf);
    self->stats.bounce_callbacks++;

    if (!self->frame_active || self->active_fill_cb == nullptr || self->frame_lines_filled >= self->spec.height) {
        fill_bytes_iram(dst, 0, static_cast<size_t>(len_bytes));
        return false;
    }

    const uint16_t bpl = self->spec.bytes_per_line();
    const uint16_t start_line = static_cast<uint16_t>(pos_px / self->spec.clocks_per_line());
    const uint16_t line_count = static_cast<uint16_t>(len_bytes / bpl);

    self->active_fill_cb(dst, start_line, line_count, bpl, self->active_fill_ctx);
    self->frame_lines_filled += line_count;
    return false;
}

bool IRAM_ATTR soft_epd::on_vsync_isr(esp_lcd_panel_handle_t panel_handle, const esp_lcd_rgb_panel_event_data_t *edata, void *user_ctx)
{
    (void)panel_handle;
    (void)edata;
    auto *self = static_cast<soft_epd *>(user_ctx);
    self->stats.vsync_callbacks++;

    if (!self->frame_active) {
        return false;
    }

    self->gate_sync.disarm_frame_from_isr();
    self->frame_active = false;

    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(self->frame_sem, &woken);
    return woken == pdTRUE;
}

void IRAM_ATTR soft_epd::pattern_fill_cb(uint8_t *dst, uint16_t start_line, uint16_t line_count, uint16_t bytes_per_line, void *ctx)
{
    auto *self = static_cast<soft_epd *>(ctx);
    switch (self->active_pattern) {
        case test_pattern::WALK1:
            for (uint16_t l = 0; l < line_count; l++) {
                uint8_t *row = dst + (l * bytes_per_line);
                for (uint16_t x = 0; x < bytes_per_line; x++) {
                    row[x] = static_cast<uint8_t>(1U << (x & 7U));
                }
            }
            break;
        case test_pattern::CHECKER:
            for (uint16_t l = 0; l < line_count; l++) {
                uint8_t val = ((start_line + l) & 1U) ? 0xAAU : 0x55U;
                fill_bytes_iram(dst + (l * bytes_per_line), val, bytes_per_line);
            }
            break;
        case test_pattern::LINE_IDX:
            for (uint16_t l = 0; l < line_count; l++) {
                uint8_t val = static_cast<uint8_t>((start_line + l) & 0xFFU);
                fill_bytes_iram(dst + (l * bytes_per_line), val, bytes_per_line);
            }
            break;
        case test_pattern::SOLID_55:
        default:
            fill_bytes_iram(dst, 0x55, static_cast<size_t>(line_count) * bytes_per_line);
            break;
    }
}
