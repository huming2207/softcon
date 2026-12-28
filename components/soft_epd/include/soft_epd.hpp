#pragma once

#include "epd_gate_sync.hpp"
#include "panel_spec.hpp"

#include <array>
#include <cstdint>
#include <esp_err.h>
#include <esp_intr_alloc.h>
#include <esp_private/gdma.h>
#include <esp_private/gdma_link.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <hal/lcd_hal.h>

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
        uint32_t underruns;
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

    esp_err_t start_frame(line_fill_cb_t fill_cb, void *cb_ctx, bool drive_oe = true);
    esp_err_t wait_frame(uint32_t timeout_ms = 200);
    esp_err_t send_frame(line_fill_cb_t fill_cb, void *cb_ctx, bool drive_oe = true, uint32_t timeout_ms = 200);
    esp_err_t run_bus_test(test_pattern pattern, uint32_t frames, bool drive_oe = true);
    void print_info() const;

    bool is_initialized() const { return initialized; }
    bool is_loopback_mode() const { return gate_sync.is_loopback_mode(); }
    const panel_spec_t &get_spec() const { return spec; }
    bus_stats_t get_stats() const { return stats; }

private:
    uint16_t choose_bb_lines(uint16_t height, uint16_t bytes_per_line) const;
    esp_err_t init_dma();
    esp_err_t init_lcd();
    void configure_gpios() const;
    void reset_dma_and_lcd();
    void fill_bounce_buf_iram(uint8_t *dst);

    static void fill_bytes_iram(uint8_t *dst, uint8_t val, size_t len);
    static bool on_dma_eof_isr(gdma_channel_handle_t dma_chan, gdma_event_data_t *event_data, void *user_data);
    static void on_lcd_isr(void *args);
    static void pattern_fill_cb(uint8_t *dst, uint16_t start_line, uint16_t line_count, uint16_t bytes_per_line, void *ctx);

private:
    bool initialized = false;
    bool lcd_clk_enabled = false;
    bool clk_src_enabled = false;
    panel_spec_t spec = PANEL_1024X758_8BIT;
    uint16_t bb_lines = 0;
    size_t bb_size_bytes = 0;
    uint32_t actual_pclk_hz = 0;

    lcd_hal_context_t lcd_hal = {};
    intr_handle_t lcd_intr = nullptr;
    gdma_channel_handle_t dma_chan = nullptr;
    int dma_chan_id = -1;
    gdma_link_list_handle_t dma_bb_link = nullptr;
    std::array<uint8_t *, 2> bb_buf = {nullptr, nullptr};

    SemaphoreHandle_t frame_sem = nullptr;
    epd_gate_sync gate_sync;

    line_fill_cb_t active_fill_cb = nullptr;
    void *active_fill_ctx = nullptr;
    volatile bool frame_active = false;
    volatile uint32_t frame_lines_filled = 0;
    volatile uint8_t bb_next_fill = 0;
    int64_t frame_start_us = 0;
    bus_stats_t stats = {};
    test_pattern active_pattern = test_pattern::WALK1;

private:
    static const constexpr char TAG[] = "soft_epd";
    static const constexpr uint16_t MAX_BB_LINES = 8;
    static const constexpr uint32_t MAX_NATIVE_VSYNC_LINES = 65535;
    static const constexpr size_t DMA_BURST_BYTES = 64;
    static const constexpr size_t DMA_DESC_ALIGN = 8;
    static const constexpr size_t DMA_DESC_MAX_BYTES = 4092;
};
