#pragma once

#include "fp9931_drv.hpp"
#include "tmp75_drv.hpp"

#include <cstdint>
#include <driver/i2c_master.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <sdmmc_cmd.h>

class softcon_bsp
{
public:
    enum class border_mode : uint8_t {
        FLOAT = 0,
        VPOS = 1,
        VNEG = 2,
    };

public:
    static softcon_bsp *instance()
    {
        static softcon_bsp _instance;
        return &_instance;
    }

    softcon_bsp(softcon_bsp const &) = delete;
    void operator=(softcon_bsp const &) = delete;

private:
    softcon_bsp() = default;

public:
    esp_err_t init();
    esp_err_t deinit();

    void set_epd_pins_safe_low();
    esp_err_t reclaim_epd_gpios_safe_low();
    void set_border(border_mode mode);
    border_mode get_border() const { return curr_border; }

    esp_err_t epd_power_on(uint32_t hv_timeout_ms = DEFAULT_HV_WATCHDOG_MS);
    esp_err_t epd_power_off();
    bool is_epd_powered() const { return pmic_drv.is_enabled(); }
    bool get_pmic_pg_level() const { return pmic_drv.is_power_good(); }

    esp_err_t read_temperature_mc(int32_t *out_mc, bool *from_tmp75 = nullptr);

    fp9931_drv &pmic() { return pmic_drv; }
    tmp75_drv &tmp75() { return temp_drv; }

    esp_err_t i2c_scan();
    i2c_master_bus_handle_t get_i2c_bus() const { return i2c_bus; }

    esp_err_t sd_mount();
    esp_err_t sd_unmount();
    bool sd_is_mounted() const { return sd_card != nullptr; }
    sdmmc_card_t *sd_get_card() const { return sd_card; }

private:
    esp_err_t init_safe_gpios();
    esp_err_t init_i2c();
    esp_err_t init_hv_watchdog();
    static void hv_watchdog_cb(void *_ctx);

private:
    bool initialized = false;
    border_mode curr_border = border_mode::FLOAT;
    i2c_master_bus_handle_t i2c_bus = nullptr;
    sdmmc_card_t *sd_card = nullptr;
    esp_timer_handle_t hv_watchdog = nullptr;
    fp9931_drv pmic_drv;
    tmp75_drv temp_drv;

private:
    static const constexpr char TAG[] = "softcon_bsp";
    static const constexpr char SD_MOUNT_POINT[] = "/sdcard";
    static const constexpr int I2C_PROBE_TIMEOUT_MS = 50;
    static const constexpr uint32_t DEFAULT_HV_WATCHDOG_MS = 30000;
};
