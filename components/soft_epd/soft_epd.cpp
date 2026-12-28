#include "soft_epd.hpp"
#include "softcon_bsp.hpp"
#include "softcon_pins.hpp"

#include <cstdio>
#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_clk_tree.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_private/esp_clk_tree_common.h>
#include <esp_private/esp_dma_utils.h>
#include <esp_private/periph_ctrl.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <hal/axi_dma_ll.h>
#include <hal/gpio_ll.h>
#include <hal/lcd_ll.h>
#include <hal/lcd_periph.h>
#include <soc/axi_dma_struct.h>
#include <soc/gpio_sig_map.h>
#include <soc/lcd_cam_struct.h>

uint16_t soft_epd::choose_bb_lines(uint16_t height, uint16_t bytes_per_line) const
{
    for (uint16_t lines = MAX_BB_LINES; lines >= 1; lines--) {
        if ((height % lines) == 0 && (static_cast<size_t>(lines) * bytes_per_line) <= DMA_DESC_MAX_BYTES) {
            return lines;
        }
    }
    return 1;
}

esp_err_t soft_epd::init_dma()
{
    gdma_channel_alloc_config_t chan_cfg = {};
    chan_cfg.flags.isr_cache_safe = true;

    esp_err_t ret = gdma_new_axi_channel(&chan_cfg, &dma_chan, nullptr);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = gdma_get_channel_id(dma_chan, &dma_chan_id);
    ret = ret ?: gdma_connect(dma_chan, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_LCD, 0));
    if (ret != ESP_OK) {
        return ret;
    }

    gdma_strategy_config_t strategy = {};
    strategy.eof_till_data_popped = false;
    ret = gdma_apply_strategy(dma_chan, &strategy);

    gdma_transfer_config_t trans_cfg = {};
    trans_cfg.max_data_burst_size = DMA_BURST_BYTES;
    trans_cfg.access_ext_mem = false;
    ret = ret ?: gdma_config_transfer(dma_chan, &trans_cfg);
    if (ret != ESP_OK) {
        return ret;
    }

    size_t int_align = 0;
    size_t ext_align = 0;
    gdma_get_alignment_constraints(dma_chan, &int_align, &ext_align);
    if (int_align == 0) {
        int_align = DMA_DESC_ALIGN;
    }

    bb_size_bytes = static_cast<size_t>(bb_lines) * spec.bytes_per_line();
    for (size_t i = 0; i < bb_buf.size(); i++) {
        bb_buf[i] = static_cast<uint8_t *>(
            heap_caps_aligned_calloc(int_align, 1, bb_size_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT));
        if (bb_buf[i] == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }

    size_t nodes_per_bb = esp_dma_calculate_node_count(bb_size_bytes, int_align, DMA_DESC_MAX_BYTES);
    gdma_link_list_config_t link_cfg = {};
    link_cfg.item_alignment = DMA_DESC_ALIGN;
    link_cfg.num_items = nodes_per_bb * bb_buf.size();
    link_cfg.flags.check_owner = true;
    ret = gdma_new_link_list(&link_cfg, &dma_bb_link);
    if (ret != ESP_OK) {
        return ret;
    }

    std::array<gdma_buffer_mount_config_t, 2> mounts = {};
    for (size_t i = 0; i < bb_buf.size(); i++) {
        mounts[i].buffer = bb_buf[i];
        mounts[i].buffer_alignment = int_align;
        mounts[i].length = bb_size_bytes;
        mounts[i].flags.mark_eof = true;
    }
    ret = gdma_link_mount_buffers(dma_bb_link, 0, mounts.data(), mounts.size(), nullptr);
    if (ret != ESP_OK) {
        return ret;
    }

    gdma_tx_event_callbacks_t cbs = {};
    cbs.on_trans_eof = &soft_epd::on_dma_eof_isr;
    return gdma_register_tx_event_callbacks(dma_chan, &cbs, this);
}

esp_err_t soft_epd::init_lcd()
{
    PERIPH_RCC_ACQUIRE_ATOMIC(soc_lcd_rgb_signals[0].module, ref_count) {
        if (ref_count == 0) {
            lcd_ll_enable_bus_clock(0, true);
            lcd_ll_reset_register(0);
        }
    }
    lcd_clk_enabled = true;

    lcd_hal_init(&lcd_hal, 0);
    PERIPH_RCC_ATOMIC() {
        lcd_ll_enable_clock(lcd_hal.dev, true);
    }

    // Bypass the internal SRAM transfer buffer so the final lines are not pre-popped or dropped.
    lcd_ll_mem_set_low_power_mode(lcd_hal.dev, LCD_LL_MEM_LP_MODE_SHUT_DOWN);
    lcd_ll_mem_power_by_pmu(lcd_hal.dev);
    lcd_ll_enable_trans_buffer(lcd_hal.dev, false);

    esp_err_t ret = esp_clk_tree_enable_src(static_cast<soc_module_clk_t>(LCD_CLK_SRC_PLL160M), true);
    if (ret != ESP_OK) {
        return ret;
    }
    clk_src_enabled = true;

    uint32_t src_clk_hz = 0;
    ret = esp_clk_tree_src_get_freq_hz(static_cast<soc_module_clk_t>(LCD_CLK_SRC_PLL160M),
                                       ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &src_clk_hz);
    if (ret != ESP_OK) {
        return ret;
    }

    PERIPH_RCC_ATOMIC() {
        lcd_ll_select_clk_src(lcd_hal.dev, LCD_CLK_SRC_PLL160M);
    }

    hal_utils_clk_div_t clk_div = {};
    actual_pclk_hz = lcd_hal_cal_pclk_freq(&lcd_hal, src_clk_hz, spec.pclk_hz, &clk_div);
    PERIPH_RCC_ATOMIC() {
        lcd_ll_set_group_clock_coeff(lcd_hal.dev, clk_div.integer, clk_div.denominator, clk_div.numerator);
    }

    lcd_ll_reset(lcd_hal.dev);
    lcd_ll_fifo_reset(lcd_hal.dev);

    lcd_ll_set_clock_idle_level(lcd_hal.dev, false);
    lcd_ll_set_pixel_clock_edge(lcd_hal.dev, spec.ckh_active_neg);
    lcd_ll_enable_rgb_mode(lcd_hal.dev, true);
    lcd_ll_set_data_wire_width(lcd_hal.dev, spec.bus_width);
    lcd_ll_set_dma_read_stride(lcd_hal.dev, spec.bus_width);
    lcd_ll_enable_color_convert(lcd_hal.dev, false);
    lcd_ll_set_phase_cycles(lcd_hal.dev, 0, 0, 1);
    lcd_ll_enable_output_always_on(lcd_hal.dev, true);
    lcd_ll_set_idle_level(lcd_hal.dev, !spec.leh_idle_low, !spec.spv_idle_low, spec.sph_idle_high);
    lcd_ll_set_blank_cycles(lcd_hal.dev, 1, 1);
    lcd_ll_set_horizontal_timing(lcd_hal.dev, spec.hsync_pulse_width, spec.hsync_back_porch,
                                 spec.clocks_per_line(), spec.hsync_front_porch);
    lcd_ll_set_vertical_timing(lcd_hal.dev, spec.vsync_pulse_width, spec.vsync_back_porch,
                               spec.height, spec.vsync_front_porch);
    lcd_ll_enable_output_hsync_in_porch_region(lcd_hal.dev, true);
    lcd_ll_set_hsync_position(lcd_hal.dev, 0);
    lcd_ll_enable_auto_next_frame(lcd_hal.dev, false);

    int intr_flags = ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_SHARED | ESP_INTR_FLAG_LOWMED | ESP_INTR_FLAG_INTRDISABLED;
    ret = esp_intr_alloc_intrstatus(soc_lcd_rgb_signals[0].irq_id, intr_flags,
                                    reinterpret_cast<uint32_t>(lcd_ll_get_interrupt_status_reg(lcd_hal.dev)),
                                    LCD_LL_EVENT_RGB, &soft_epd::on_lcd_isr, this, &lcd_intr);
    if (ret != ESP_OK) {
        return ret;
    }

    lcd_ll_clear_interrupt_status(lcd_hal.dev, UINT32_MAX);
    PERIPH_RCC_ATOMIC() {
        lcd_ll_enable_interrupt(lcd_hal.dev, LCD_LL_EVENT_RGB, true);
    }
    esp_intr_enable(lcd_intr);
    return ESP_OK;
}

void soft_epd::configure_gpios() const
{
    const soc_lcd_rgb_signal_desc_t &sigs = soc_lcd_rgb_signals[0];
    for (uint8_t i = 0; i < spec.bus_width; i++) {
        gpio_num_t pin = softcon_pins::EPD_DATA[i];
        esp_rom_gpio_connect_out_signal(pin, sigs.data_sigs[i], false, false);
        gpio_ll_output_enable(&GPIO, pin);
    }

    esp_rom_gpio_connect_out_signal(softcon_pins::EPD_LEH, sigs.hsync_sig, false, false);
    gpio_ll_output_enable(&GPIO, softcon_pins::EPD_LEH);

    if (spec.v_total_lines() <= 1024U) {
        esp_rom_gpio_connect_out_signal(softcon_pins::EPD_SPV, sigs.vsync_sig, false, false);
        gpio_ll_output_enable(&GPIO, softcon_pins::EPD_SPV);
    }

    esp_rom_gpio_connect_out_signal(softcon_pins::EPD_SPH, sigs.de_sig, false, false);
    gpio_ll_output_enable(&GPIO, softcon_pins::EPD_SPH);

    esp_rom_gpio_connect_out_signal(softcon_pins::EPD_CKH, sigs.pclk_sig, false, false);
    gpio_ll_output_enable(&GPIO, softcon_pins::EPD_CKH);
}

void soft_epd::reset_dma_and_lcd()
{
    // Stop and reset AXI_DMA before LCD_CAM so no trailing bytes refill the freshly reset AFIFO.
    if (dma_chan_id >= 0) {
        axi_dma_ll_tx_stop(&AXI_DMA, static_cast<uint32_t>(dma_chan_id));
        axi_dma_ll_tx_abort(&AXI_DMA, static_cast<uint32_t>(dma_chan_id), true);
        for (int t = 0; t < 1000 && !axi_dma_ll_tx_is_reset_avail(&AXI_DMA, static_cast<uint32_t>(dma_chan_id)); t++) {
            esp_rom_delay_us(1);
        }
        axi_dma_ll_tx_reset_channel(&AXI_DMA, static_cast<uint32_t>(dma_chan_id));
        axi_dma_ll_tx_abort(&AXI_DMA, static_cast<uint32_t>(dma_chan_id), false);
    }
    gdma_reset(dma_chan);

    lcd_ll_stop(lcd_hal.dev);
    lcd_ll_reset(lcd_hal.dev);
    lcd_ll_fifo_reset(lcd_hal.dev);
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
    const uint16_t px_per_clk = static_cast<uint16_t>(panel_spec.bus_width / 2U);
    if ((panel_spec.width % px_per_clk) != 0 || panel_spec.height == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (panel_spec.v_total_lines() > MAX_NATIVE_VSYNC_LINES) {
        ESP_LOGE(TAG, "v_total=%lu exceeds native LCD_CAM VSYNC limit (%lu)",
                 (unsigned long)panel_spec.v_total_lines(), (unsigned long)MAX_NATIVE_VSYNC_LINES);
        return ESP_ERR_NOT_SUPPORTED;
    }

    spec = panel_spec;
    bb_lines = choose_bb_lines(spec.height, spec.bytes_per_line());
    stats = {};

    frame_sem = xSemaphoreCreateBinary();
    if (frame_sem == nullptr) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t ret = init_lcd();
    ret = ret ?: init_dma();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LCD/DMA init failed: 0x%x %s", ret, esp_err_to_name(ret));
        deinit();
        return ret;
    }

    configure_gpios();

    // Initialize gate sync after LCD_CAM routes IO39 so MCPWM sync input shares LEH cleanly.
    ret = gate_sync.init(spec, use_jp1_loopback);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Gate sync init failed: 0x%x %s", ret, esp_err_to_name(ret));
        deinit();
        return ret;
    }

    initialized = true;
    ESP_LOGI(TAG, "Initialized %s (%ux%u, %u-bit, pclk=%lu Hz, bb=%u lines)",
             spec.name, spec.width, spec.height, spec.bus_width,
             (unsigned long)actual_pclk_hz, bb_lines);
    return ESP_OK;
}

esp_err_t soft_epd::deinit()
{
    frame_active = false;
    active_fill_cb = nullptr;
    active_fill_ctx = nullptr;

    gate_sync.deinit();

    if (lcd_clk_enabled) {
        lcd_ll_stop(lcd_hal.dev);
        PERIPH_RCC_ATOMIC() {
            lcd_ll_enable_interrupt(lcd_hal.dev, LCD_LL_EVENT_RGB, false);
        }
        lcd_ll_clear_interrupt_status(lcd_hal.dev, UINT32_MAX);
    }

    if (lcd_intr != nullptr) {
        esp_intr_free(lcd_intr);
        lcd_intr = nullptr;
    }

    if (dma_chan != nullptr) {
        gdma_stop(dma_chan);
        gdma_disconnect(dma_chan);
        gdma_del_channel(dma_chan);
        dma_chan = nullptr;
        dma_chan_id = -1;
    }

    if (dma_bb_link != nullptr) {
        gdma_del_link_list(dma_bb_link);
        dma_bb_link = nullptr;
    }

    for (uint8_t *&buf : bb_buf) {
        if (buf != nullptr) {
            heap_caps_free(buf);
            buf = nullptr;
        }
    }

    if (lcd_clk_enabled) {
        PERIPH_RCC_ATOMIC() {
            lcd_ll_enable_clock(lcd_hal.dev, false);
        }
        lcd_ll_mem_force_low_power(lcd_hal.dev);
        lcd_ll_enable_trans_buffer(lcd_hal.dev, false);
        if (clk_src_enabled) {
            esp_clk_tree_enable_src(static_cast<soc_module_clk_t>(LCD_CLK_SRC_PLL160M), false);
            clk_src_enabled = false;
        }
        PERIPH_RCC_RELEASE_ATOMIC(soc_lcd_rgb_signals[0].module, ref_count) {
            if (ref_count == 0) {
                lcd_ll_enable_bus_clock(0, false);
            }
        }
        lcd_clk_enabled = false;
    }

    if (frame_sem != nullptr) {
        vSemaphoreDelete(frame_sem);
        frame_sem = nullptr;
    }

    initialized = false;
    softcon_bsp::instance()->reclaim_epd_gpios_safe_low();
    return ESP_OK;
}

esp_err_t soft_epd::start_frame(line_fill_cb_t fill_cb, void *cb_ctx, bool drive_oe)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (fill_cb == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(frame_sem, 0);
    reset_dma_and_lcd();

    active_fill_cb = fill_cb;
    active_fill_ctx = cb_ctx;
    frame_lines_filled = 0;
    bb_next_fill = 0;
    frame_active = true;

    fill_bounce_buf_iram(bb_buf[0]);
    fill_bounce_buf_iram(bb_buf[1]);

    frame_start_us = esp_timer_get_time();
    esp_err_t ret = gate_sync.arm_frame(drive_oe);
    if (ret != ESP_OK) {
        frame_active = false;
        return ret;
    }

    ret = gdma_start(dma_chan, gdma_link_get_head_addr(dma_bb_link));
    if (ret != ESP_OK) {
        gate_sync.disarm_frame_from_isr();
        frame_active = false;
        return ret;
    }
    esp_rom_delay_us(1);
    lcd_ll_start(lcd_hal.dev);
    return ESP_OK;
}

esp_err_t soft_epd::wait_frame(uint32_t timeout_ms)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(frame_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        gate_sync.disarm_frame_from_isr();
        reset_dma_and_lcd();
        frame_active = false;
        ESP_LOGE(TAG, "Frame VSYNC timeout (%lu ms)", (unsigned long)timeout_ms);
        return ESP_ERR_TIMEOUT;
    }

    stats.last_frame_us = static_cast<uint32_t>(esp_timer_get_time() - frame_start_us);
    stats.frames_sent++;
    return ESP_OK;
}

esp_err_t soft_epd::send_frame(line_fill_cb_t fill_cb, void *cb_ctx, bool drive_oe, uint32_t timeout_ms)
{
    esp_err_t ret = start_frame(fill_cb, cb_ctx, drive_oe);
    if (ret != ESP_OK) {
        return ret;
    }
    return wait_frame(timeout_ms);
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
    uint32_t start_underrun = stats.underruns;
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
    printf("bus_test done: %lu frames in %.2f ms (%.2f ms/frame, %.1f FPS, bb_isr=%lu, vsync=%lu, underrun=%lu)\n",
           (unsigned long)frames, static_cast<double>(elapsed_us) / 1000.0, avg_ms, fps,
           (unsigned long)(stats.bounce_callbacks - start_bounce),
           (unsigned long)(stats.vsync_callbacks - start_vsync),
           (unsigned long)(stats.underruns - start_underrun));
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
           (unsigned long)actual_pclk_hz, spec.clocks_per_line(), (unsigned long)spec.h_total_clocks(), line_us);
    printf("Vertical:    %u active + %u SPV + %u VBP + %u VFP = %lu lines (%.2f ms/frame)\n",
           spec.height, spec.vsync_pulse_width, spec.vsync_back_porch, spec.vsync_front_porch,
           (unsigned long)spec.v_total_lines(), frame_ms);
    printf("Bounce buf:  %u lines (%u bytes x2 in internal SRAM)\n", bb_lines, (unsigned)bb_size_bytes);
    printf("CKV/SPV:     %s, SPV=%s (CKV delay=%lu ns, on=%lu ns)\n",
           gate_sync.is_loopback_mode() ? "JP1 loopback (IO49->IO50)" : "direct IO39 (LEH)",
           gate_sync.is_parlio_spv() ? "PARLIO TX" : "LCD_VSYNC",
           (unsigned long)gate_sync.get_ckv_delay_ns(), (unsigned long)gate_sync.get_ckv_on_ns());
    printf("Stats:       frames=%lu, last=%lu us, bb_isr=%lu, vsync=%lu, underrun=%lu\n",
           (unsigned long)stats.frames_sent, (unsigned long)stats.last_frame_us,
           (unsigned long)stats.bounce_callbacks, (unsigned long)stats.vsync_callbacks,
           (unsigned long)stats.underruns);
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

void IRAM_ATTR soft_epd::fill_bounce_buf_iram(uint8_t *dst)
{
    if (!frame_active || active_fill_cb == nullptr || frame_lines_filled >= spec.height) {
        fill_bytes_iram(dst, 0, bb_size_bytes);
        return;
    }

    const uint16_t start_line = static_cast<uint16_t>(frame_lines_filled);
    active_fill_cb(dst, start_line, bb_lines, spec.bytes_per_line(), active_fill_ctx);
    frame_lines_filled += bb_lines;
}

bool IRAM_ATTR soft_epd::on_dma_eof_isr(gdma_channel_handle_t chan, gdma_event_data_t *event_data, void *user_data)
{
    (void)chan;
    (void)event_data;
    auto *self = static_cast<soft_epd *>(user_data);
    self->stats.bounce_callbacks++;

    uint8_t idx = self->bb_next_fill;
    self->bb_next_fill = static_cast<uint8_t>(idx ^ 1U);
    self->fill_bounce_buf_iram(self->bb_buf[idx]);
    return false;
}

void IRAM_ATTR soft_epd::on_lcd_isr(void *args)
{
    auto *self = static_cast<soft_epd *>(args);
    uint32_t status = lcd_ll_get_interrupt_status(self->lcd_hal.dev);
    lcd_ll_clear_interrupt_status(self->lcd_hal.dev, status);

    if (status & LCD_LL_EVENT_UNDERRUN) {
        self->stats.underruns++;
    }

    if ((status & LCD_LL_EVENT_VSYNC_END) == 0) {
        return;
    }

    self->stats.vsync_callbacks++;
    if (!self->frame_active) {
        return;
    }

    self->gate_sync.disarm_frame_from_isr();
    if (self->dma_chan_id >= 0) {
        axi_dma_ll_tx_stop(&AXI_DMA, static_cast<uint32_t>(self->dma_chan_id));
    }
    lcd_ll_stop(self->lcd_hal.dev);
    self->frame_active = false;

    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(self->frame_sem, &woken);
    if (woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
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
