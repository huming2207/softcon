#pragma once

#include "epd_gate_sync.hpp"
#include "panel_spec.hpp"

#include <cstdint>
#include <esp_err.h>
#include <esp_lcd_panel_rgb.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

class soft_epd
{
public:
    enum class test_pattern : uint8_t {
        WALK1 = 0,
        CHECKER = 1,
        LINE_IDX = 2,
        SOLID_55 = 3,
    };

    typedef void (*line_fill_cb_t)(uint8_t *dst, uint16_t start_line, uint16_t line_count, uint16_t bytes_per_line, void *ctx);

    struct bus_stats_t {
        uint32_t frames_sent;
        uint32_t bounce_callbacks;
        uint32_t vsync_callbacks;
        uint32_t last_frame_us;
    };

public:
    static soft_epd *instance()
    {
        static soft_epd _instance;
        return &_instance;
    }

    soft_epd(soft_epd const &) = delete;
    void operator=(soft_epd const &) = delete;

private:
    soft_epd() = default;

public:
    esp_err_t init(const panel_spec_t &panel_spec, bool use_jp1_loopback = false);
    esp_err_t deinit();

    esp_err_t send_frame(line_fill_cb_t fill_cb, void *cb_ctx, bool drive_oe = true, uint32_t timeout_ms = 200);
    esp_err_t run_bus_test(test_pattern pattern, uint32_t frames, bool drive_oe = true);
    void print_info() const;

    bool is_initialized() const { return initialized; }
    bool is_loopback_mode() const { return gate_sync.is_loopback_mode(); }
    const panel_spec_t &get_spec() const { return spec; }
    bus_stats_t get_stats() const { return stats; }

private:
    uint16_t choose_bb_lines(uint16_t height) const;
    static void fill_bytes_iram(uint8_t *dst, uint8_t val, size_t len);
    static bool on_bounce_empty_isr(esp_lcd_panel_handle_t panel, void *bounce_buf, int pos_px, int len_bytes, void *user_ctx);
    static bool on_vsync_isr(esp_lcd_panel_handle_t panel, const esp_lcd_rgb_panel_event_data_t *edata, void *user_ctx);
    static void pattern_fill_cb(uint8_t *dst, uint16_t start_line, uint16_t line_count, uint16_t bytes_per_line, void *ctx);

private:
    bool initialized = false;
    panel_spec_t spec = PANEL_1024X758_8BIT;
    uint16_t bb_lines = 0;
    esp_lcd_panel_handle_t panel = nullptr;
    SemaphoreHandle_t frame_sem = nullptr;
    epd_gate_sync gate_sync;

    line_fill_cb_t active_fill_cb = nullptr;
    void *active_fill_ctx = nullptr;
    volatile bool frame_active = false;
    volatile uint32_t frame_lines_filled = 0;
    bus_stats_t stats = {};
    test_pattern active_pattern = test_pattern::WALK1;

private:
    static const constexpr char TAG[] = "soft_epd";
    static const constexpr uint16_t MAX_BB_LINES = 8;
    static const constexpr uint32_t MAX_NATIVE_VSYNC_LINES = 1024;
    static const constexpr size_t DMA_BURST_BYTES = 64;
};
