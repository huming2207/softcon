#include "epd_gate_sync.hpp"
#include "softcon_pins.hpp"

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_log.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <hal/gpio_ll.h>
#include <hal/mcpwm_ll.h>
#include <soc/gpio_sig_map.h>
#include <soc/mcpwm_struct.h>

esp_err_t epd_gate_sync::init(const panel_spec_t &spec, bool use_jp1_loopback)
{
    if (initialized) {
        return ESP_OK;
    }

    const uint32_t line_ns = spec.line_period_ns();
    if (spec.ckv_on_ns == 0 || (spec.ckv_delay_ns + spec.ckv_on_ns) >= line_ns) {
        ESP_LOGE(TAG, "CKV window (%lu + %lu ns) exceeds line period (%lu ns)",
                 (unsigned long)spec.ckv_delay_ns, (unsigned long)spec.ckv_on_ns, (unsigned long)line_ns);
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t delay_ticks = static_cast<uint32_t>((static_cast<uint64_t>(spec.ckv_delay_ns) * TIMER_RES_HZ) / 1000000000ULL);
    uint32_t on_ticks = static_cast<uint32_t>((static_cast<uint64_t>(spec.ckv_on_ns) * TIMER_RES_HZ) / 1000000000ULL);
    if (delay_ticks < MIN_DELAY_TICKS) {
        delay_ticks = MIN_DELAY_TICKS;
    }
    if (on_ticks == 0) {
        on_ticks = 1;
    }

    uint32_t fall_ticks = delay_ticks + on_ticks;
    park_ticks = fall_ticks + PARK_MARGIN_TICKS;
    if (park_ticks >= (TIMER_PERIOD_TICKS - 400)) {
        ESP_LOGE(TAG, "CKV pulse too long for 1.5 ms coast window");
        return ESP_ERR_INVALID_ARG;
    }

    actual_delay_ns = static_cast<uint32_t>((static_cast<uint64_t>(delay_ticks) * 1000000000ULL) / TIMER_RES_HZ);
    actual_on_ns = static_cast<uint32_t>((static_cast<uint64_t>(on_ticks) * 1000000000ULL) / TIMER_RES_HZ);
    loopback_mode = use_jp1_loopback;

    gpio_config_t oe_cfg = {};
    oe_cfg.pin_bit_mask = (1ULL << softcon_pins::EPD_OEH) | (1ULL << softcon_pins::EPD_OEV);
    oe_cfg.mode = GPIO_MODE_OUTPUT;
    esp_err_t ret = gpio_config(&oe_cfg);
    if (ret != ESP_OK) {
        return ret;
    }
    set_oe(false, false);

    mcpwm_timer_config_t timer_cfg = {};
    timer_cfg.group_id = MCPWM_GROUP_ID;
    timer_cfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
    timer_cfg.resolution_hz = TIMER_RES_HZ;
    timer_cfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
    timer_cfg.period_ticks = TIMER_PERIOD_TICKS;
    ret = mcpwm_new_timer(&timer_cfg, &timer);
    if (ret != ESP_OK) {
        deinit();
        return ret;
    }

    mcpwm_operator_config_t oper_cfg = {};
    oper_cfg.group_id = MCPWM_GROUP_ID;
    ret = mcpwm_new_operator(&oper_cfg, &oper);
    ret = ret ?: mcpwm_operator_connect_timer(oper, timer);
    if (ret != ESP_OK) {
        deinit();
        return ret;
    }

    mcpwm_comparator_config_t cmpr_cfg = {};
    ret = mcpwm_new_comparator(oper, &cmpr_cfg, &cmpr_rise);
    ret = ret ?: mcpwm_new_comparator(oper, &cmpr_cfg, &cmpr_fall);
    ret = ret ?: mcpwm_comparator_set_compare_value(cmpr_rise, delay_ticks);
    ret = ret ?: mcpwm_comparator_set_compare_value(cmpr_fall, fall_ticks);
    if (ret != ESP_OK) {
        deinit();
        return ret;
    }

    mcpwm_generator_config_t gen_cfg = {};
    gen_cfg.gen_gpio_num = softcon_pins::EPD_CKV;
    ret = mcpwm_new_generator(oper, &gen_cfg, &gen_ckv);
    ret = ret ?: mcpwm_generator_set_action_on_timer_event(
        gen_ckv, MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_LOW));
    ret = ret ?: mcpwm_generator_set_action_on_timer_event(
        gen_ckv, MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_FULL, MCPWM_GEN_ACTION_LOW));
    ret = ret ?: mcpwm_generator_set_action_on_compare_event(
        gen_ckv, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmpr_rise, MCPWM_GEN_ACTION_HIGH));
    ret = ret ?: mcpwm_generator_set_action_on_compare_event(
        gen_ckv, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmpr_fall, MCPWM_GEN_ACTION_LOW));
    ret = ret ?: mcpwm_generator_set_force_level(gen_ckv, 0, true);
    if (ret != ESP_OK) {
        deinit();
        return ret;
    }

    gpio_num_t sync_gpio = softcon_pins::EPD_LEH;
    if (loopback_mode) {
        gpio_config_t lb_cfg = {};
        lb_cfg.pin_bit_mask = (1ULL << softcon_pins::CKV_LB);
        lb_cfg.mode = GPIO_MODE_OUTPUT;
        ret = gpio_config(&lb_cfg);
        if (ret != ESP_OK) {
            deinit();
            return ret;
        }
        esp_rom_gpio_connect_out_signal(softcon_pins::CKV_LB, LCD_H_SYNC_PAD_OUT_IDX, false, false);
        sync_gpio = softcon_pins::SYNC_LB;
    }

    mcpwm_gpio_sync_src_config_t sync_cfg = {};
    sync_cfg.group_id = MCPWM_GROUP_ID;
    sync_cfg.gpio_num = sync_gpio;
    sync_cfg.flags.active_neg = !spec.leh_idle_low;
    ret = mcpwm_new_gpio_sync_src(&sync_cfg, &sync_src);
    if (ret != ESP_OK) {
        deinit();
        return ret;
    }

    mcpwm_timer_sync_phase_config_t phase_cfg = {};
    phase_cfg.sync_src = sync_src;
    phase_cfg.count_value = 0;
    phase_cfg.direction = MCPWM_TIMER_DIRECTION_UP;
    ret = mcpwm_timer_set_phase_on_sync(timer, &phase_cfg);
    ret = ret ?: mcpwm_timer_enable(timer);
    if (ret != ESP_OK) {
        deinit();
        return ret;
    }

    initialized = true;
    ESP_LOGI(TAG, "Gate sync ready (sync=IO%d%s, CKV delay=%lu ns, on=%lu ns)",
             (int)sync_gpio, loopback_mode ? " JP1" : " direct",
             (unsigned long)actual_delay_ns, (unsigned long)actual_on_ns);
    return ESP_OK;
}

esp_err_t epd_gate_sync::deinit()
{
    set_oe(false, false);

    if (gen_ckv != nullptr) {
        mcpwm_generator_set_force_level(gen_ckv, 0, true);
    }
    if (timer != nullptr) {
        mcpwm_timer_start_stop(timer, MCPWM_TIMER_STOP_EMPTY);
        if (initialized) {
            mcpwm_timer_disable(timer);
        }
    }
    if (sync_src != nullptr) {
        mcpwm_del_sync_src(sync_src);
        sync_src = nullptr;
    }
    if (gen_ckv != nullptr) {
        mcpwm_del_generator(gen_ckv);
        gen_ckv = nullptr;
    }
    if (cmpr_fall != nullptr) {
        mcpwm_del_comparator(cmpr_fall);
        cmpr_fall = nullptr;
    }
    if (cmpr_rise != nullptr) {
        mcpwm_del_comparator(cmpr_rise);
        cmpr_rise = nullptr;
    }
    if (oper != nullptr) {
        mcpwm_del_operator(oper);
        oper = nullptr;
    }
    if (timer != nullptr) {
        mcpwm_del_timer(timer);
        timer = nullptr;
    }

    if (loopback_mode) {
        gpio_config_t lb_cfg = {};
        lb_cfg.pin_bit_mask = (1ULL << softcon_pins::CKV_LB);
        lb_cfg.mode = GPIO_MODE_OUTPUT;
        gpio_config(&lb_cfg);
        gpio_ll_set_level(&GPIO, softcon_pins::CKV_LB, 0);
        loopback_mode = false;
    }

    initialized = false;
    return ESP_OK;
}

void IRAM_ATTR epd_gate_sync::set_oe(bool oeh, bool oev)
{
    gpio_ll_set_level(&GPIO, softcon_pins::EPD_OEH, oeh ? 1 : 0);
    gpio_ll_set_level(&GPIO, softcon_pins::EPD_OEV, oev ? 1 : 0);
}

void epd_gate_sync::arm_frame(bool drive_oe)
{
    mcpwm_dev_t *hw = MCPWM_LL_GET_HW(MCPWM_GROUP_ID);

    // Park counter past cmpr_fall so CKV stays LOW until the first LEH edge syncs it to 0.
    mcpwm_ll_gen_set_continue_force_level(hw, 0, 0, 0);
    mcpwm_ll_timer_set_start_stop_command(hw, 0, MCPWM_TIMER_START_NO_STOP);
    mcpwm_ll_timer_set_sync_phase_value(hw, 0, park_ticks);
    mcpwm_ll_timer_trigger_soft_sync(hw, 0);
    esp_rom_delay_us(1);
    mcpwm_ll_timer_set_sync_phase_value(hw, 0, 0);
    mcpwm_ll_gen_set_continue_force_level(hw, 0, 0, -1);

    if (drive_oe) {
        set_oe(true, true);
    }
}

void IRAM_ATTR epd_gate_sync::disarm_frame_from_isr()
{
    mcpwm_dev_t *hw = MCPWM_LL_GET_HW(MCPWM_GROUP_ID);
    mcpwm_ll_gen_set_continue_force_level(hw, 0, 0, 0);
    mcpwm_ll_timer_set_start_stop_command(hw, 0, MCPWM_TIMER_STOP_EMPTY);
    set_oe(false, false);
}
