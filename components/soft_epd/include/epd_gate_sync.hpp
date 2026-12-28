#pragma once

#include "panel_spec.hpp"

#include <cstdint>
#include <driver/mcpwm_prelude.h>
#include <driver/parlio_tx.h>
#include <esp_err.h>

class epd_gate_sync
{
public:
    esp_err_t init(const panel_spec_t &spec, bool use_jp1_loopback = false);
    esp_err_t deinit();

    esp_err_t arm_frame(bool drive_oe);
    void disarm_frame_from_isr();
    void set_oe(bool oeh, bool oev);

    bool is_initialized() const { return initialized; }
    bool is_loopback_mode() const { return loopback_mode; }
    bool is_parlio_spv() const { return parlio_spv_mode; }
    uint32_t get_ckv_delay_ns() const { return actual_delay_ns; }
    uint32_t get_ckv_on_ns() const { return actual_on_ns; }

private:
    bool initialized = false;
    bool loopback_mode = false;
    bool parlio_spv_mode = false;
    uint32_t park_ticks = 0;
    uint32_t actual_delay_ns = 0;
    uint32_t actual_on_ns = 0;

    mcpwm_timer_handle_t timer = nullptr;
    mcpwm_oper_handle_t oper = nullptr;
    mcpwm_cmpr_handle_t cmpr_rise = nullptr;
    mcpwm_cmpr_handle_t cmpr_fall = nullptr;
    mcpwm_gen_handle_t gen_ckv = nullptr;
    mcpwm_sync_handle_t sync_src = nullptr;

    parlio_tx_unit_handle_t spv_tx = nullptr;
    bool spv_tx_enabled = false;
    uint32_t *spv_buf = nullptr;
    parlio_transmit_config_t spv_tx_cfg = {};

private:
    static const constexpr char TAG[] = "epd_gate_sync";
    static const constexpr int MCPWM_GROUP_ID = 0;
    static const constexpr uint32_t TIMER_RES_HZ = 40000000;
    static const constexpr uint32_t TIMER_PERIOD_TICKS = 60000;
    static const constexpr uint32_t MIN_DELAY_TICKS = 2;
    static const constexpr uint32_t PARK_MARGIN_TICKS = 8;
    static const constexpr uint32_t NATIVE_VSYNC_MAX_LINES = 1024;
    static const constexpr size_t SPV_TRANSFER_BITS = 32;
};
