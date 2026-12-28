#pragma once

#include "epd_waveform.hpp"
#include "panel_spec.hpp"
#include "soft_epd.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

class epd_fb
{
public:
    struct rect_t {
        uint16_t x;
        uint16_t y;
        uint16_t w;
        uint16_t h;
    };

    struct refresh_stats_t {
        uint16_t phases;
        int8_t temp_c;
        uint32_t diff_us;
        uint32_t decode_us;
        uint32_t scan_us;
        uint32_t total_us;
        uint32_t ring_stalls;
        uint32_t dma_underruns;
    };

public:
    static epd_fb *instance()
    {
        static epd_fb _instance;
        return &_instance;
    }

    epd_fb(const epd_fb &) = delete;
    void operator=(const epd_fb &) = delete;

private:
    epd_fb() = default;

public:
    esp_err_t init(const panel_spec_t &panel_spec = PANEL_1024X758_8BIT, bool use_jp1_loopback = false);
    esp_err_t deinit();

    // Drawing primitives (4-bit grayscale: 0 = black, 15 = white)
    void clear(uint8_t gray4 = 15);
    void draw_pixel(uint16_t x, uint16_t y, uint8_t gray4);
    void fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint8_t gray4);
    void draw_checkerboard(uint16_t tile_px = 32);
    void draw_gray_ramp();
    void draw_bars();
    void draw_test_card();
    void blit_4bpp(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *src_4bpp);

    void mark_all_dirty();
    void mark_dirty(uint16_t y_start, uint16_t y_end);
    void set_pixel_msb_first(bool msb_first) { spec.pixel_msb_first = msb_first; }

    // Full or partial display refresh. When dry_run=true, PMIC HV stays OFF for logic-analyzer verification.
    esp_err_t refresh(epd_waveform::mode_t mode, bool dry_run = false, refresh_stats_t *out_stats = nullptr);
    esp_err_t refresh_raw_mode(uint8_t mode_index, bool dry_run = false, refresh_stats_t *out_stats = nullptr);
    esp_err_t clear_panel(bool dry_run = false, refresh_stats_t *out_stats = nullptr);

    epd_waveform &waveform() { return wf; }
    const epd_waveform &waveform() const { return wf; }
    const panel_spec_t &get_spec() const { return spec; }
    bool is_initialized() const { return initialized; }
    bool has_dirty_region() const { return dirty_any; }
    rect_t get_dirty_rows_rect() const;

    void print_info() const;

private:
    enum class worker_job_t : uint8_t {
        PHASE = 0,
        DIFF = 1,
    };

    esp_err_t run_refresh_lut(const epd_waveform::phase_lut_t &lut, int8_t temp_c, uint32_t decode_us,
                              bool force_all_rows, bool dry_run, refresh_stats_t *out_stats);
    int8_t read_panel_temp_c() const;
    void build_diff_rows(uint16_t start_y, uint16_t step_y, bool force_all_rows);
    void build_diff_buffer(bool force_all_rows);
    void prepare_phase_luts(const uint8_t *phase_lut_256, bool *out_uniform, bool *out_curr_only, uint8_t *out_uniform_byte);
    void encode_row(uint16_t y, uint8_t *dst) const;
    void producer_loop();

    static void copy_bytes_iram(uint8_t *dst, const uint8_t *src, size_t len);
    static void zero_bytes_iram(uint8_t *dst, size_t len);
    static void producer_task_entry(void *arg);
    static void bounce_fill_cb(uint8_t *dst, uint16_t start_line, uint16_t line_count, uint16_t bytes_per_line, void *ctx);

private:
    bool initialized = false;
    panel_spec_t spec = PANEL_1024X758_8BIT;
    epd_waveform wf;

    // PSRAM buffers (allocated once in init)
    uint8_t *curr_fb = nullptr;   // width * height / 2 bytes (4bpp packed: hi nibble = even x, lo nibble = odd x)
    uint8_t *prev_fb = nullptr;   // width * height / 2 bytes
    uint8_t *diff_fb = nullptr;   // width * height bytes: (new4 << 4) | old4
    uint8_t *dirty_rows = nullptr;
    size_t fb_bytes = 0;
    size_t diff_bytes = 0;

    bool dirty_any = false;
    uint16_t dirty_y_min = 0;
    uint16_t dirty_y_max = 0;

    // Internal SRAM ring buffer & pre-shifted 2bpp phase LUTs (zero PSRAM access in ISR)
    uint8_t *ring_buf = nullptr;
    uint16_t ring_lines = RING_LINES;
    uint16_t ring_bpl = 0;
    uint16_t ring_stride = 0;
    std::array<uint8_t, 256> lut0 = {};
    std::array<uint8_t, 256> lut1 = {};
    std::array<uint8_t, 256> lut2 = {};
    std::array<uint8_t, 256> lut3 = {};

    // Producer / consumer synchronization for active phase
    TaskHandle_t producer_task = nullptr;
    SemaphoreHandle_t phase_start_sem = nullptr;
    SemaphoreHandle_t phase_done_sem = nullptr;
    volatile bool producer_stop = false;
    volatile worker_job_t worker_job = worker_job_t::PHASE;
    volatile bool phase_abort = false;
    volatile bool phase_force_all = false;
    volatile bool diff_use_pie = false;
    volatile bool phase_uniform = false;
    volatile bool phase_curr_only = false;
    volatile uint8_t phase_uniform_byte = 0;
    std::atomic<uint32_t> ring_prod_even{0};
    std::atomic<uint32_t> ring_prod_odd{1};
    std::atomic<uint32_t> ring_cons_line{0};
    std::atomic<uint32_t> active_ring_stalls{0};

    refresh_stats_t last_stats = {};

private:
    static const constexpr char TAG[] = "epd_fb";
    static const constexpr uint16_t RING_LINES = 64;
    static const constexpr uint32_t PRODUCER_STACK_BYTES = 4096;
    static const constexpr UBaseType_t PRODUCER_PRIO = 12;
    static const constexpr BaseType_t PRODUCER_CORE = 1;
    static const constexpr uint32_t HV_WATCHDOG_MS = 15000;
};
