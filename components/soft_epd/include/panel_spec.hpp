#pragma once

#include <cstdint>

struct panel_spec_t {
    const char *name;
    uint16_t width;
    uint16_t height;
    uint8_t bus_width;
    uint32_t pclk_hz;

    uint16_t hsync_pulse_width;
    uint16_t hsync_back_porch;
    uint16_t hsync_front_porch;

    uint16_t vsync_pulse_width;
    uint16_t vsync_back_porch;
    uint16_t vsync_front_porch;

    bool leh_idle_low;
    bool spv_idle_low;
    bool sph_idle_high;
    bool ckh_active_neg;
    bool pixel_msb_first;

    uint32_t ckv_delay_ns;
    uint32_t ckv_on_ns;

    constexpr uint16_t bytes_per_line() const
    {
        return width / 4;
    }

    constexpr uint16_t clocks_per_line() const
    {
        return static_cast<uint16_t>(bytes_per_line() / (bus_width / 8));
    }

    constexpr uint32_t h_total_clocks() const
    {
        return static_cast<uint32_t>(clocks_per_line()) + hsync_pulse_width + hsync_back_porch + hsync_front_porch;
    }

    constexpr uint32_t v_total_lines() const
    {
        return static_cast<uint32_t>(height) + vsync_pulse_width + vsync_back_porch + vsync_front_porch;
    }

    constexpr uint32_t line_period_ns() const
    {
        return static_cast<uint32_t>((static_cast<uint64_t>(h_total_clocks()) * 1000000000ULL) / pclk_hz);
    }
};

// Conservative bring-up timing for 6" 1024x758 8-bit panel.
inline constexpr panel_spec_t PANEL_1024X758_8BIT = {
    .name = "1024x758_8bit",
    .width = 1024,
    .height = 758,
    .bus_width = 8,
    .pclk_hz = 16000000,
    .hsync_pulse_width = 4,
    .hsync_back_porch = 8,
    .hsync_front_porch = 12,
    .vsync_pulse_width = 1,
    .vsync_back_porch = 4,
    .vsync_front_porch = 4,
    .leh_idle_low = true,
    .spv_idle_low = false,
    .sph_idle_high = true,
    .ckh_active_neg = false,
    .pixel_msb_first = true,
    .ckv_delay_ns = 500,
    .ckv_on_ns = 12000,
};

// Timing profile for 9.7" 1200x825 8-bit panel.
inline constexpr panel_spec_t PANEL_1200X825_8BIT = {
    .name = "1200x825_8bit",
    .width = 1200,
    .height = 825,
    .bus_width = 8,
    .pclk_hz = 20000000,
    .hsync_pulse_width = 4,
    .hsync_back_porch = 8,
    .hsync_front_porch = 10,
    .vsync_pulse_width = 1,
    .vsync_back_porch = 4,
    .vsync_front_porch = 4,
    .leh_idle_low = true,
    .spv_idle_low = false,
    .sph_idle_high = true,
    .ckh_active_neg = false,
    .pixel_msb_first = true,
    .ckv_delay_ns = 500,
    .ckv_on_ns = 12000,
};

// Generic timing profile for 16-bit >1024-line panel (1600x1200, PARLIO TX SPV).
inline constexpr panel_spec_t PANEL_1600X1200_16BIT = {
    .name = "1600x1200_16bit",
    .width = 1600,
    .height = 1200,
    .bus_width = 16,
    .pclk_hz = 20000000,
    .hsync_pulse_width = 8,
    .hsync_back_porch = 12,
    .hsync_front_porch = 12,
    .vsync_pulse_width = 1,
    .vsync_back_porch = 4,
    .vsync_front_porch = 4,
    .leh_idle_low = true,
    .spv_idle_low = false,
    .sph_idle_high = true,
    .ckh_active_neg = false,
    .pixel_msb_first = true,
    .ckv_delay_ns = 500,
    .ckv_on_ns = 8000,
};
