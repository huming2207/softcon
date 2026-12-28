#include "epd_fb.hpp"
#include "softcon_bsp.hpp"

#include <cstdio>
#include <cstring>
#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>

extern "C" {
void epd_pie_build_diff_16(const uint8_t *cur16, const uint8_t *prv16, uint8_t *dst16, uint32_t blocks16);
}

esp_err_t epd_fb::init(const panel_spec_t &panel_spec, bool use_jp1_loopback)
{
    if (initialized) {
        return ESP_OK;
    }
    if ((panel_spec.width % 4) != 0 || panel_spec.height == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    spec = panel_spec;
    fb_bytes = (static_cast<size_t>(spec.width) * spec.height) / 2U;
    diff_bytes = static_cast<size_t>(spec.width) * spec.height;
    ring_bpl = spec.bytes_per_line();
    ring_stride = static_cast<uint16_t>((ring_bpl + 3U) & ~3U);
    ring_lines = RING_LINES;
    last_stats = {};

    esp_err_t ret = wf.init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "epd_waveform init failed: 0x%x %s", ret, esp_err_to_name(ret));
        deinit();
        return ret;
    }

    curr_fb = static_cast<uint8_t *>(heap_caps_aligned_alloc(64, (fb_bytes + 63U) & ~63U, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    prev_fb = static_cast<uint8_t *>(heap_caps_aligned_alloc(64, (fb_bytes + 63U) & ~63U, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    diff_fb = static_cast<uint8_t *>(heap_caps_aligned_alloc(64, (diff_bytes + 63U) & ~63U, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    dirty_rows = static_cast<uint8_t *>(heap_caps_calloc(spec.height, 1, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    ring_buf = static_cast<uint8_t *>(
        heap_caps_aligned_calloc(64, 1, static_cast<size_t>(ring_lines) * ring_stride, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (curr_fb == nullptr || prev_fb == nullptr || diff_fb == nullptr || dirty_rows == nullptr || ring_buf == nullptr) {
        ESP_LOGE(TAG, "Buffer allocation failed");
        deinit();
        return ESP_ERR_NO_MEM;
    }

    // Start both framebuffers white (0xFF = two white 4-bit pixels).
    std::memset(curr_fb, 0xFF, fb_bytes);
    std::memset(prev_fb, 0xFF, fb_bytes);
    std::memset(diff_fb, 0xFF, diff_bytes);
    dirty_any = false;
    dirty_y_min = spec.height;
    dirty_y_max = 0;

    phase_start_sem = xSemaphoreCreateBinary();
    phase_done_sem = xSemaphoreCreateBinary();
    if (phase_start_sem == nullptr || phase_done_sem == nullptr) {
        deinit();
        return ESP_ERR_NO_MEM;
    }

    producer_stop = false;
    BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(
        &epd_fb::producer_task_entry, "epd_enc", PRODUCER_STACK_BYTES, this, PRODUCER_PRIO, &producer_task,
        PRODUCER_CORE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (ok != pdPASS || producer_task == nullptr) {
        ESP_LOGE(TAG, "Failed to create Core 1 encoder task");
        deinit();
        return ESP_ERR_NO_MEM;
    }

    auto *bus = soft_epd::instance();
    if (bus->is_initialized()) {
        bus->deinit();
    }
    ret = bus->init(spec, use_jp1_loopback);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "soft_epd init failed: 0x%x %s", ret, esp_err_to_name(ret));
        deinit();
        return ret;
    }

    initialized = true;
    ESP_LOGI(TAG, "Initialized %ux%u (fb=%u KB x2 + diff=%u KB PSRAM, ring=%u KB SRAM)",
             spec.width, spec.height, (unsigned)(fb_bytes / 1024U), (unsigned)(diff_bytes / 1024U),
             (unsigned)((static_cast<size_t>(ring_lines) * ring_stride) / 1024U));
    return ESP_OK;
}

esp_err_t epd_fb::deinit()
{
    if (producer_task != nullptr) {
        producer_stop = true;
        if (phase_start_sem != nullptr) {
            xSemaphoreGive(phase_start_sem);
        }
        for (int i = 0; i < 100 && producer_task != nullptr; i++) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        if (producer_task != nullptr) {
            vTaskDeleteWithCaps(producer_task);
            producer_task = nullptr;
        }
    }

    if (soft_epd::instance()->is_initialized()) {
        soft_epd::instance()->deinit();
    }

    if (phase_start_sem != nullptr) {
        vSemaphoreDelete(phase_start_sem);
        phase_start_sem = nullptr;
    }
    if (phase_done_sem != nullptr) {
        vSemaphoreDelete(phase_done_sem);
        phase_done_sem = nullptr;
    }

    heap_caps_free(ring_buf);
    heap_caps_free(dirty_rows);
    heap_caps_free(diff_fb);
    heap_caps_free(prev_fb);
    heap_caps_free(curr_fb);
    ring_buf = nullptr;
    dirty_rows = nullptr;
    diff_fb = nullptr;
    prev_fb = nullptr;
    curr_fb = nullptr;

    wf.deinit();
    initialized = false;
    return ESP_OK;
}

void epd_fb::mark_dirty(uint16_t y_start, uint16_t y_end)
{
    if (!initialized || y_start >= spec.height) {
        return;
    }
    if (y_end > spec.height) {
        y_end = spec.height;
    }
    if (y_start >= y_end) {
        return;
    }

    std::memset(dirty_rows + y_start, 1, y_end - y_start);
    if (!dirty_any) {
        dirty_any = true;
        dirty_y_min = y_start;
        dirty_y_max = y_end;
    } else {
        if (y_start < dirty_y_min) {
            dirty_y_min = y_start;
        }
        if (y_end > dirty_y_max) {
            dirty_y_max = y_end;
        }
    }
}

void epd_fb::mark_all_dirty()
{
    mark_dirty(0, spec.height);
}

epd_fb::rect_t epd_fb::get_dirty_rows_rect() const
{
    if (!dirty_any || dirty_y_min >= dirty_y_max) {
        return {0, 0, 0, 0};
    }
    return {0, dirty_y_min, spec.width, static_cast<uint16_t>(dirty_y_max - dirty_y_min)};
}

void epd_fb::clear(uint8_t gray4)
{
    if (!initialized) {
        return;
    }
    const uint8_t g = gray4 & 0x0FU;
    const uint8_t packed = static_cast<uint8_t>((g << 4U) | g);
    std::memset(curr_fb, packed, fb_bytes);
    mark_all_dirty();
}

void epd_fb::draw_pixel(uint16_t x, uint16_t y, uint8_t gray4)
{
    if (!initialized || x >= spec.width || y >= spec.height) {
        return;
    }
    const size_t idx = (static_cast<size_t>(y) * (spec.width / 2U)) + (x >> 1U);
    const uint8_t g = gray4 & 0x0FU;
    if ((x & 1U) == 0) {
        curr_fb[idx] = static_cast<uint8_t>((curr_fb[idx] & 0x0FU) | (g << 4U));
    } else {
        curr_fb[idx] = static_cast<uint8_t>((curr_fb[idx] & 0xF0U) | g);
    }
    mark_dirty(y, static_cast<uint16_t>(y + 1U));
}

void epd_fb::fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t gray4)
{
    if (!initialized || w == 0 || h == 0 || x >= spec.width || y >= spec.height) {
        return;
    }

    const uint16_t x_end = (static_cast<uint32_t>(x) + w > spec.width) ? spec.width : static_cast<uint16_t>(x + w);
    const uint16_t y_end = (static_cast<uint32_t>(y) + h > spec.height) ? spec.height : static_cast<uint16_t>(y + h);
    const uint8_t g = gray4 & 0x0FU;
    const uint8_t pair = static_cast<uint8_t>((g << 4U) | g);
    const size_t row_stride = spec.width / 2U;

    for (uint16_t row = y; row < y_end; row++) {
        uint8_t *line = curr_fb + (static_cast<size_t>(row) * row_stride);
        uint16_t cx = x;
        if ((cx & 1U) != 0 && cx < x_end) {
            line[cx >> 1U] = static_cast<uint8_t>((line[cx >> 1U] & 0xF0U) | g);
            cx++;
        }
        const uint16_t even_end = static_cast<uint16_t>(x_end & ~1U);
        if (even_end > cx) {
            std::memset(line + (cx >> 1U), pair, (even_end - cx) >> 1U);
            cx = even_end;
        }
        if (cx < x_end) {
            line[cx >> 1U] = static_cast<uint8_t>((line[cx >> 1U] & 0x0FU) | (g << 4U));
        }
    }
    mark_dirty(y, y_end);
}

void epd_fb::draw_checkerboard(uint16_t tile_px)
{
    if (!initialized || tile_px == 0) {
        return;
    }
    for (uint16_t y = 0; y < spec.height; y += tile_px) {
        uint16_t h = (y + tile_px > spec.height) ? static_cast<uint16_t>(spec.height - y) : tile_px;
        for (uint16_t x = 0; x < spec.width; x += tile_px) {
            uint16_t w = (x + tile_px > spec.width) ? static_cast<uint16_t>(spec.width - x) : tile_px;
            bool white = (((x / tile_px) + (y / tile_px)) & 1U) != 0;
            fill_rect(x, y, w, h, white ? 15U : 0U);
        }
    }
}

void epd_fb::draw_gray_ramp()
{
    if (!initialized) {
        return;
    }
    const uint16_t band_w = static_cast<uint16_t>(spec.width / 16U);
    for (uint8_t g = 0; g < 16U; g++) {
        uint16_t x = static_cast<uint16_t>(g * band_w);
        uint16_t w = (g == 15U) ? static_cast<uint16_t>(spec.width - x) : band_w;
        fill_rect(x, 0, w, spec.height, g);
    }
}

void epd_fb::draw_bars()
{
    if (!initialized) {
        return;
    }
    const uint16_t bar_h = static_cast<uint16_t>(spec.height / 8U);
    for (uint8_t b = 0; b < 8U; b++) {
        uint16_t y = static_cast<uint16_t>(b * bar_h);
        uint16_t h = (b == 7U) ? static_cast<uint16_t>(spec.height - y) : bar_h;
        fill_rect(0, y, spec.width, h, (b & 1U) ? 15U : 0U);
    }
}

void epd_fb::draw_test_card()
{
    if (!initialized) {
        return;
    }
    clear(15);
    // Outer border (4 px black frame)
    fill_rect(0, 0, spec.width, 4, 0);
    fill_rect(0, static_cast<uint16_t>(spec.height - 4U), spec.width, 4, 0);
    fill_rect(0, 0, 4, spec.height, 0);
    fill_rect(static_cast<uint16_t>(spec.width - 4U), 0, 4, spec.height, 0);

    // Top half: 16-level horizontal gray ramp
    const uint16_t top_h = static_cast<uint16_t>((spec.height - 32U) / 2U);
    const uint16_t inner_w = static_cast<uint16_t>(spec.width - 32U);
    const uint16_t step_w = static_cast<uint16_t>(inner_w / 16U);
    for (uint8_t g = 0; g < 16U; g++) {
        uint16_t x = static_cast<uint16_t>(16U + (g * step_w));
        uint16_t w = (g == 15U) ? static_cast<uint16_t>(16U + inner_w - x) : step_w;
        fill_rect(x, 16, w, top_h, g);
    }

    // Bottom-left: 32 px checkerboard; bottom-right: 1 px vertical stripes (checks CKH bit order)
    const uint16_t bot_y = static_cast<uint16_t>(24U + top_h);
    const uint16_t bot_h = static_cast<uint16_t>(spec.height - bot_y - 16U);
    const uint16_t half_w = static_cast<uint16_t>(inner_w / 2U);
    for (uint16_t y = bot_y; y < bot_y + bot_h; y += 32U) {
        uint16_t h = (y + 32U > bot_y + bot_h) ? static_cast<uint16_t>(bot_y + bot_h - y) : 32U;
        for (uint16_t x = 16; x < 16U + half_w; x += 32U) {
            uint16_t w = (x + 32U > 16U + half_w) ? static_cast<uint16_t>(16U + half_w - x) : 32U;
            bool white = ((((x - 16U) / 32U) + ((y - bot_y) / 32U)) & 1U) != 0;
            fill_rect(x, y, w, h, white ? 15U : 0U);
        }
    }

    const uint16_t stripe_x = static_cast<uint16_t>(24U + half_w);
    const uint16_t stripe_w = static_cast<uint16_t>(spec.width - stripe_x - 16U);
    for (uint16_t y = bot_y; y < bot_y + bot_h; y++) {
        for (uint16_t x = stripe_x; x < stripe_x + stripe_w; x += 2U) {
            draw_pixel(x, y, 0);
        }
    }
}

void epd_fb::blit_4bpp(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *src_4bpp)
{
    if (!initialized || src_4bpp == nullptr || w == 0 || h == 0 || x >= spec.width || y >= spec.height) {
        return;
    }

    const uint16_t copy_w = (static_cast<uint32_t>(x) + w > spec.width) ? static_cast<uint16_t>(spec.width - x) : w;
    const uint16_t copy_h = (static_cast<uint32_t>(y) + h > spec.height) ? static_cast<uint16_t>(spec.height - y) : h;
    const size_t src_stride = (w + 1U) >> 1U;
    const size_t dst_stride = spec.width / 2U;

    if ((x & 1U) == 0 && (copy_w & 1U) == 0) {
        const size_t copy_bytes = copy_w >> 1U;
        for (uint16_t row = 0; row < copy_h; row++) {
            std::memcpy(curr_fb + (static_cast<size_t>(y + row) * dst_stride) + (x >> 1U),
                        src_4bpp + (static_cast<size_t>(row) * src_stride), copy_bytes);
        }
    } else {
        for (uint16_t row = 0; row < copy_h; row++) {
            const uint8_t *srow = src_4bpp + (static_cast<size_t>(row) * src_stride);
            for (uint16_t col = 0; col < copy_w; col++) {
                uint8_t byte = srow[col >> 1U];
                uint8_t gray4 = ((col & 1U) == 0) ? static_cast<uint8_t>(byte >> 4U) : static_cast<uint8_t>(byte & 0x0FU);
                draw_pixel(static_cast<uint16_t>(x + col), static_cast<uint16_t>(y + row), gray4);
            }
        }
    }
    mark_dirty(y, static_cast<uint16_t>(y + copy_h));
}

int8_t epd_fb::read_panel_temp_c() const
{
    auto *bsp = softcon_bsp::instance();
    int32_t temp_mc = 0;
    if (bsp->read_temperature_mc(&temp_mc) == ESP_OK) {
        int32_t c = (temp_mc + ((temp_mc >= 0) ? 500 : -500)) / 1000;
        if (c < -20) {
            c = -20;
        } else if (c > 80) {
            c = 80;
        }
        return static_cast<int8_t>(c);
    }
    return 25;
}

void IRAM_ATTR epd_fb::build_diff_rows(uint16_t start_y, uint16_t step_y, bool force_all_rows)
{
    const size_t row_fb_bytes = spec.width / 2U;
    const size_t row_px = spec.width;

    for (uint16_t y = start_y; y < spec.height; y += step_y) {
        if (!force_all_rows && dirty_rows[y] == 0) {
            continue;
        }
        const uint8_t *cur = curr_fb + (static_cast<size_t>(y) * row_fb_bytes);
        const uint8_t *prv = prev_fb + (static_cast<size_t>(y) * row_fb_bytes);
        auto *dst32 = reinterpret_cast<uint32_t *>(diff_fb + (static_cast<size_t>(y) * row_px));

        const size_t pairs = row_fb_bytes >> 1U;
        for (size_t i = 0; i < pairs; i++) {
            const uint8_t c0 = cur[i * 2U];
            const uint8_t p0 = prv[i * 2U];
            const uint8_t c1 = cur[i * 2U + 1U];
            const uint8_t p1 = prv[i * 2U + 1U];
            const uint32_t k0 = static_cast<uint32_t>((c0 & 0xF0U) | (p0 >> 4U));
            const uint32_t k1 = static_cast<uint32_t>(((c0 & 0x0FU) << 4U) | (p0 & 0x0FU));
            const uint32_t k2 = static_cast<uint32_t>((c1 & 0xF0U) | (p1 >> 4U));
            const uint32_t k3 = static_cast<uint32_t>(((c1 & 0x0FU) << 4U) | (p1 & 0x0FU));
            dst32[i] = k0 | (k1 << 8U) | (k2 << 16U) | (k3 << 24U);
        }
    }
}

void epd_fb::build_diff_buffer(bool force_all_rows)
{
    const bool all_dirty = force_all_rows || (dirty_any && dirty_y_min == 0 && dirty_y_max == spec.height);
    phase_force_all = force_all_rows;
    diff_use_pie = all_dirty;
    worker_job = worker_job_t::DIFF;
    xSemaphoreTake(phase_done_sem, 0);
    xSemaphoreGive(phase_start_sem);

    // Core 1 runs PIE SIMD across the full buffer on full-frame refreshes; otherwise both cores split dirty rows.
    if (!all_dirty) {
        build_diff_rows(0, 2, false);
    }
    xSemaphoreTake(phase_done_sem, portMAX_DELAY);
}

void epd_fb::prepare_phase_luts(const uint8_t *phase_lut_256, bool *out_uniform, bool *out_curr_only, uint8_t *out_uniform_byte)
{
    const uint8_t sh0 = spec.pixel_msb_first ? 6U : 0U;
    const uint8_t sh1 = spec.pixel_msb_first ? 4U : 2U;
    const uint8_t sh2 = spec.pixel_msb_first ? 2U : 4U;
    const uint8_t sh3 = spec.pixel_msb_first ? 0U : 6U;

    const uint8_t first = phase_lut_256[0] & 0x03U;
    bool all_same = true;
    bool curr_only = true;

    for (size_t n = 0; n < 16U; n++) {
        const uint8_t base = phase_lut_256[n << 4U] & 0x03U;
        for (size_t o = 0; o < 16U; o++) {
            const uint8_t code = phase_lut_256[(n << 4U) | o] & 0x03U;
            if (code != first) {
                all_same = false;
            }
            if (code != base) {
                curr_only = false;
            }
        }
    }

    *out_uniform = all_same;
    *out_curr_only = (!all_same) && curr_only;
    *out_uniform_byte = static_cast<uint8_t>((first << 6U) | (first << 4U) | (first << 2U) | first);

    if (all_same) {
        return;
    }

    if (curr_only) {
        // Reuse lut0/lut1 to map a packed 2-pixel 4bpp byte directly into the two output pixel slots.
        for (size_t b = 0; b < 256U; b++) {
            const uint8_t c0 = phase_lut_256[(b & 0xF0U)] & 0x03U;
            const uint8_t c1 = phase_lut_256[(b & 0x0FU) << 4U] & 0x03U;
            lut0[b] = static_cast<uint8_t>((c0 << sh0) | (c1 << sh1));
            lut1[b] = static_cast<uint8_t>((c0 << sh2) | (c1 << sh3));
        }
        return;
    }

    for (size_t i = 0; i < 256U; i++) {
        const uint8_t code = phase_lut_256[i] & 0x03U;
        lut0[i] = static_cast<uint8_t>(code << sh0);
        lut1[i] = static_cast<uint8_t>(code << sh1);
        lut2[i] = static_cast<uint8_t>(code << sh2);
        lut3[i] = static_cast<uint8_t>(code << sh3);
    }
}

void IRAM_ATTR epd_fb::encode_row(uint16_t y, uint8_t *dst) const
{
    if (phase_uniform) {
        std::memset(dst, phase_uniform_byte, ring_bpl);
        return;
    }
    if (!phase_force_all && dirty_rows[y] == 0) {
        zero_bytes_iram(dst, ring_bpl);
        return;
    }

    const uint8_t *l0 = lut0.data();
    const uint8_t *l1 = lut1.data();
    const uint16_t bpl = ring_bpl;

    if (phase_curr_only) {
        // Fast 4bpp path: 0.5 bytes/px from curr_fb instead of 1 byte/px from diff_fb.
        const uint8_t *cur = curr_fb + (static_cast<size_t>(y) * (spec.width / 2U));
        uint16_t x = 0;
        if ((reinterpret_cast<uintptr_t>(dst) & 3U) == 0) {
            auto *dst32 = reinterpret_cast<uint32_t *>(dst);
            const uint16_t words = bpl >> 2U;
            for (uint16_t i = 0; i < words; i++) {
                const uint8_t *c = cur + (i << 3U);
                const uint32_t b0 = static_cast<uint32_t>(l0[c[0]] | l1[c[1]]);
                const uint32_t b1 = static_cast<uint32_t>(l0[c[2]] | l1[c[3]]);
                const uint32_t b2 = static_cast<uint32_t>(l0[c[4]] | l1[c[5]]);
                const uint32_t b3 = static_cast<uint32_t>(l0[c[6]] | l1[c[7]]);
                dst32[i] = b0 | (b1 << 8U) | (b2 << 16U) | (b3 << 24U);
            }
            x = static_cast<uint16_t>(words << 2U);
        }
        for (; x < bpl; x++) {
            dst[x] = static_cast<uint8_t>(l0[cur[x * 2U]] | l1[cur[x * 2U + 1U]]);
        }
        return;
    }

    const uint8_t *src = diff_fb + (static_cast<size_t>(y) * spec.width);
    const uint8_t *l2 = lut2.data();
    const uint8_t *l3 = lut3.data();

    uint16_t x = 0;
    if ((reinterpret_cast<uintptr_t>(dst) & 3U) == 0) {
        auto *dst32 = reinterpret_cast<uint32_t *>(dst);
        const uint16_t words = bpl >> 2U;
        for (uint16_t i = 0; i < words; i++) {
            const uint8_t *s = src + (i << 4U);
            const uint32_t b0 = static_cast<uint32_t>(l0[s[0]] | l1[s[1]] | l2[s[2]] | l3[s[3]]);
            const uint32_t b1 = static_cast<uint32_t>(l0[s[4]] | l1[s[5]] | l2[s[6]] | l3[s[7]]);
            const uint32_t b2 = static_cast<uint32_t>(l0[s[8]] | l1[s[9]] | l2[s[10]] | l3[s[11]]);
            const uint32_t b3 = static_cast<uint32_t>(l0[s[12]] | l1[s[13]] | l2[s[14]] | l3[s[15]]);
            dst32[i] = b0 | (b1 << 8U) | (b2 << 16U) | (b3 << 24U);
        }
        x = static_cast<uint16_t>(words << 2U);
    }
    for (; x < bpl; x++) {
        const uint8_t *s = src + (x << 2U);
        dst[x] = static_cast<uint8_t>(l0[s[0]] | l1[s[1]] | l2[s[2]] | l3[s[3]]);
    }
}

void IRAM_ATTR epd_fb::copy_bytes_iram(uint8_t *dst, const uint8_t *src, size_t len)
{
    size_t i = 0;
    if (((reinterpret_cast<uintptr_t>(dst) | reinterpret_cast<uintptr_t>(src)) & 3U) == 0) {
        auto *d32 = reinterpret_cast<uint32_t *>(dst);
        const auto *s32 = reinterpret_cast<const uint32_t *>(src);
        const size_t words = len >> 2U;
        for (size_t w = 0; w < words; w++) {
            d32[w] = s32[w];
        }
        i = words << 2U;
    }
    for (; i < len; i++) {
        dst[i] = src[i];
    }
}

void IRAM_ATTR epd_fb::zero_bytes_iram(uint8_t *dst, size_t len)
{
    size_t i = 0;
    if ((reinterpret_cast<uintptr_t>(dst) & 3U) == 0) {
        auto *d32 = reinterpret_cast<uint32_t *>(dst);
        const size_t words = len >> 2U;
        for (size_t w = 0; w < words; w++) {
            d32[w] = 0;
        }
        i = words << 2U;
    }
    for (; i < len; i++) {
        dst[i] = 0;
    }
}

void epd_fb::producer_task_entry(void *arg)
{
    static_cast<epd_fb *>(arg)->producer_loop();
}

void IRAM_ATTR epd_fb::producer_loop()
{
    while (true) {
        xSemaphoreTake(phase_start_sem, portMAX_DELAY);
        if (producer_stop) {
            break;
        }

        if (worker_job == worker_job_t::DIFF) {
            if (diff_use_pie) {
                const uint32_t blocks16 = static_cast<uint32_t>(fb_bytes / 16U);
                epd_pie_build_diff_16(curr_fb, prev_fb, diff_fb, blocks16);
                for (size_t i = static_cast<size_t>(blocks16) * 16U; i < fb_bytes; i++) {
                    const uint8_t c = curr_fb[i];
                    const uint8_t p = prev_fb[i];
                    diff_fb[i * 2U] = static_cast<uint8_t>((c & 0xF0U) | (p >> 4U));
                    diff_fb[i * 2U + 1U] = static_cast<uint8_t>(((c & 0x0FU) << 4U) | (p & 0x0FU));
                }
            } else {
                build_diff_rows(1, 2, false);
            }
            xSemaphoreGive(phase_done_sem);
            continue;
        }

        const uint32_t height = spec.height;
        // Core 1 encodes odd rows in parallel with Core 0 encoding even rows.
        for (uint32_t y = 1; y < height; y += 2U) {
            while (y >= (ring_cons_line.load(std::memory_order_acquire) + ring_lines)) {
                if (producer_stop || phase_abort) {
                    break;
                }
                esp_rom_delay_us(2);
            }
            if (producer_stop || phase_abort) {
                break;
            }
            uint8_t *slot = ring_buf + ((y % ring_lines) * ring_stride);
            encode_row(static_cast<uint16_t>(y), slot);
            ring_prod_odd.store(y + 2U, std::memory_order_release);
        }

        xSemaphoreGive(phase_done_sem);
    }

    producer_task = nullptr;
    vTaskDeleteWithCaps(nullptr);
}

void IRAM_ATTR epd_fb::bounce_fill_cb(uint8_t *dst, uint16_t start_line, uint16_t line_count, uint16_t bytes_per_line, void *ctx)
{
    auto *self = static_cast<epd_fb *>(ctx);
    const uint32_t end_line = static_cast<uint32_t>(start_line) + line_count;
    const uint32_t p_even = self->ring_prod_even.load(std::memory_order_acquire);
    const uint32_t p_odd = self->ring_prod_odd.load(std::memory_order_acquire);
    const uint32_t produced = (p_even < p_odd) ? p_even : p_odd;

    if (produced < end_line) {
        self->active_ring_stalls.fetch_add(1U, std::memory_order_relaxed);
        for (uint16_t l = 0; l < line_count; l++) {
            const uint32_t y = static_cast<uint32_t>(start_line) + l;
            uint8_t *out = dst + (static_cast<size_t>(l) * bytes_per_line);
            const uint32_t ready = ((y & 1U) == 0) ? self->ring_prod_even.load(std::memory_order_acquire)
                                                   : self->ring_prod_odd.load(std::memory_order_acquire);
            if (y < ready) {
                const uint8_t *src = self->ring_buf + ((y % self->ring_lines) * self->ring_stride);
                copy_bytes_iram(out, src, bytes_per_line);
            } else {
                zero_bytes_iram(out, bytes_per_line);
            }
        }
        self->ring_cons_line.store(end_line, std::memory_order_release);
        return;
    }

    const uint32_t ring_idx = static_cast<uint32_t>(start_line) % self->ring_lines;
    if (self->ring_stride == bytes_per_line && (ring_idx + line_count) <= self->ring_lines) {
        copy_bytes_iram(dst, self->ring_buf + (ring_idx * bytes_per_line), static_cast<size_t>(line_count) * bytes_per_line);
    } else {
        for (uint16_t l = 0; l < line_count; l++) {
            const uint32_t y = static_cast<uint32_t>(start_line) + l;
            copy_bytes_iram(dst + (static_cast<size_t>(l) * bytes_per_line),
                            self->ring_buf + ((y % self->ring_lines) * self->ring_stride), bytes_per_line);
        }
    }
    self->ring_cons_line.store(end_line, std::memory_order_release);
}

esp_err_t epd_fb::run_refresh_lut(const epd_waveform::phase_lut_t &lut, int8_t temp_c, uint32_t decode_us,
                                  bool force_all_rows, bool dry_run, refresh_stats_t *out_stats)
{
    auto *bsp = softcon_bsp::instance();
    auto *bus = soft_epd::instance();

    if (dry_run && bsp->is_epd_powered()) {
        ESP_LOGE(TAG, "Refusing dry_run while PMIC HV rails are ON; run 'pmic off' first");
        return ESP_ERR_INVALID_STATE;
    }

    int64_t t_total0 = esp_timer_get_time();
    bool need_diff = false;
    for (uint16_t ph = 0; ph < lut.phase_count && !need_diff; ph++) {
        const uint8_t *p = lut.lut + (static_cast<size_t>(ph) * 256U);
        for (size_t n = 0; n < 16U && !need_diff; n++) {
            const uint8_t base = p[n << 4U] & 0x03U;
            for (size_t o = 1; o < 16U; o++) {
                if ((p[(n << 4U) | o] & 0x03U) != base) {
                    need_diff = true;
                    break;
                }
            }
        }
    }

    uint32_t diff_us = 0;
    if (need_diff) {
        int64_t t_diff0 = esp_timer_get_time();
        build_diff_buffer(force_all_rows);
        diff_us = static_cast<uint32_t>(esp_timer_get_time() - t_diff0);
    }

    esp_err_t ret = ESP_OK;
    if (!dry_run) {
        ret = bsp->epd_power_on(HV_WATCHDOG_MS);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    const uint32_t start_underruns = bus->get_stats().underruns;
    active_ring_stalls.store(0, std::memory_order_relaxed);
    phase_force_all = force_all_rows;

    int64_t t_scan0 = esp_timer_get_time();
    const uint32_t height = spec.height;
    const uint32_t prefill_target = (ring_lines < height) ? ring_lines : height;

    for (uint16_t ph = 0; ph < lut.phase_count; ph++) {
        bool uniform = false;
        bool curr_only = false;
        uint8_t uniform_byte = 0;
        prepare_phase_luts(lut.lut + (static_cast<size_t>(ph) * 256U), &uniform, &curr_only, &uniform_byte);
        phase_uniform = uniform;
        phase_curr_only = curr_only;
        phase_uniform_byte = uniform_byte;

        phase_abort = false;
        worker_job = worker_job_t::PHASE;
        ring_prod_even.store(0, std::memory_order_relaxed);
        ring_prod_odd.store(1, std::memory_order_relaxed);
        ring_cons_line.store(0, std::memory_order_relaxed);
        xSemaphoreTake(phase_done_sem, 0);
        xSemaphoreGive(phase_start_sem);

        // Pre-fill ring buffer in parallel (Core 0 even rows, Core 1 odd rows) before DMA starts.
        uint32_t y_even = 0;
        for (; y_even < prefill_target; y_even += 2U) {
            uint8_t *slot = ring_buf + ((y_even % ring_lines) * ring_stride);
            encode_row(static_cast<uint16_t>(y_even), slot);
            ring_prod_even.store(y_even + 2U, std::memory_order_release);
        }
        while (ring_prod_odd.load(std::memory_order_acquire) < prefill_target) {
            esp_rom_delay_us(2);
        }

        ret = bus->start_frame(&epd_fb::bounce_fill_cb, this, true);
        if (ret == ESP_OK) {
            for (; y_even < height; y_even += 2U) {
                int64_t spin_t0 = esp_timer_get_time();
                while (y_even >= (ring_cons_line.load(std::memory_order_acquire) + ring_lines)) {
                    if ((esp_timer_get_time() - spin_t0) > 200000) {
                        phase_abort = true;
                        break;
                    }
                    esp_rom_delay_us(2);
                }
                if (phase_abort) {
                    break;
                }
                uint8_t *slot = ring_buf + ((y_even % ring_lines) * ring_stride);
                encode_row(static_cast<uint16_t>(y_even), slot);
                ring_prod_even.store(y_even + 2U, std::memory_order_release);
            }
            ret = bus->wait_frame();
        }

        if (ret != ESP_OK) {
            phase_abort = true;
        }
        if (xSemaphoreTake(phase_done_sem, pdMS_TO_TICKS(200)) != pdTRUE) {
            phase_abort = true;
            xSemaphoreTake(phase_done_sem, pdMS_TO_TICKS(200));
            if (ret == ESP_OK) {
                ret = ESP_ERR_TIMEOUT;
            }
        }
        if (ret != ESP_OK) {
            break;
        }
    }
    uint32_t scan_us = static_cast<uint32_t>(esp_timer_get_time() - t_scan0);

    if (!dry_run) {
        bsp->set_border(softcon_bsp::border_mode::FLOAT);
        esp_err_t off_ret = bsp->epd_power_off();
        if (ret == ESP_OK) {
            ret = off_ret;
        }
    }

    if (ret == ESP_OK) {
        std::memcpy(prev_fb, curr_fb, fb_bytes);
        std::memset(dirty_rows, 0, spec.height);
        dirty_any = false;
        dirty_y_min = spec.height;
        dirty_y_max = 0;
    }

    refresh_stats_t st = {};
    st.phases = lut.phase_count;
    st.temp_c = temp_c;
    st.diff_us = diff_us;
    st.decode_us = decode_us;
    st.scan_us = scan_us;
    st.total_us = static_cast<uint32_t>(esp_timer_get_time() - t_total0);
    st.ring_stalls = active_ring_stalls.load(std::memory_order_relaxed);
    st.dma_underruns = bus->get_stats().underruns - start_underruns;
    last_stats = st;

    if (out_stats != nullptr) {
        *out_stats = st;
    }
    return ret;
}

esp_err_t epd_fb::refresh(epd_waveform::mode_t mode, bool dry_run, refresh_stats_t *out_stats)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    const int8_t temp_c = read_panel_temp_c();
    int64_t t0 = esp_timer_get_time();
    epd_waveform::phase_lut_t lut = {};
    esp_err_t ret = wf.decode(mode, temp_c, &lut);
    uint32_t decode_us = static_cast<uint32_t>(esp_timer_get_time() - t0);
    if (ret != ESP_OK) {
        return ret;
    }

    const bool force_all = (mode == epd_waveform::mode_t::INIT) || (mode == epd_waveform::mode_t::GC16);
    return run_refresh_lut(lut, temp_c, decode_us, force_all, dry_run, out_stats);
}

esp_err_t epd_fb::refresh_raw_mode(uint8_t mode_index, bool dry_run, refresh_stats_t *out_stats)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!wf.has_wbf()) {
        return ESP_ERR_INVALID_STATE;
    }

    const int8_t temp_c = read_panel_temp_c();
    const uint8_t temp_idx = wf.select_temp_index(temp_c);
    int64_t t0 = esp_timer_get_time();
    epd_waveform::phase_lut_t lut = {};
    esp_err_t ret = wf.decode_raw(mode_index, temp_idx, &lut);
    uint32_t decode_us = static_cast<uint32_t>(esp_timer_get_time() - t0);
    if (ret != ESP_OK) {
        return ret;
    }

    const bool force_all = (mode_index == 0 || mode_index == 2);
    return run_refresh_lut(lut, temp_c, decode_us, force_all, dry_run, out_stats);
}

esp_err_t epd_fb::clear_panel(bool dry_run, refresh_stats_t *out_stats)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    clear(15);
    return refresh(epd_waveform::mode_t::INIT, dry_run, out_stats);
}

void epd_fb::print_info() const
{
    if (!initialized) {
        printf("epd_fb: not initialized\n");
        return;
    }
    printf("FB Panel:    %s (%ux%u, pixel_order=%s)\n",
           spec.name, spec.width, spec.height, spec.pixel_msb_first ? "MSB-first" : "LSB-first");
    printf("Buffers:     curr/prev=%u KB x2 + diff=%u KB (PSRAM), ring=%u lines (%u KB SRAM)\n",
           (unsigned)(fb_bytes / 1024U), (unsigned)(diff_bytes / 1024U),
           ring_lines, (unsigned)((static_cast<size_t>(ring_lines) * ring_stride) / 1024U));
    rect_t dr = get_dirty_rows_rect();
    printf("Dirty rows:  %s (%u..%u)\n", dirty_any ? "YES" : "NO", dr.y, static_cast<uint16_t>(dr.y + dr.h));
    printf("Last scan:   %u phases @ %d C, diff=%lu us, dec=%lu us, scan=%.2f ms (stalls=%lu, underrun=%lu)\n",
           last_stats.phases, static_cast<int>(last_stats.temp_c),
           (unsigned long)last_stats.diff_us, (unsigned long)last_stats.decode_us,
           static_cast<double>(last_stats.scan_us) / 1000.0,
           (unsigned long)last_stats.ring_stalls, (unsigned long)last_stats.dma_underruns);
    wf.print_info();
}
