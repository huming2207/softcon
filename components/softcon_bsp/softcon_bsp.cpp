#include "softcon_bsp.hpp"
#include "softcon_pins.hpp"

#include <cstdio>
#include <driver/gpio.h>
#include <driver/sdmmc_host.h>
#include <esp_log.h>
#include <esp_rom_gpio.h>
#include <esp_vfs_fat.h>
#include <hal/gpio_ll.h>
#include <soc/gpio_sig_map.h>

esp_err_t softcon_bsp::init()
{
    if (initialized) {
        return ESP_OK;
    }

    esp_err_t ret = init_safe_gpios();
    ret = ret ?: init_i2c();
    ret = ret ?: init_hv_watchdog();
    ret = ret ?: pmic_drv.init(i2c_bus, softcon_pins::PMIC_EN, softcon_pins::PMIC_PG, softcon_pins::I2C_ADDR_FP9931);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BSP init failed: 0x%x %s", ret, esp_err_to_name(ret));
        deinit();
        return ret;
    }

    // TMP75A lives on the adaptor boards, so absence on a bare main board is normal.
    esp_err_t tmp_ret = temp_drv.init(i2c_bus, softcon_pins::I2C_ADDR_TMP75);
    if (tmp_ret == ESP_OK) {
        ESP_LOGI(TAG, "Adaptor TMP75A detected at 0x%02X", softcon_pins::I2C_ADDR_TMP75);
    }

    initialized = true;
    ESP_LOGI(TAG, "BSP initialized");
    return ESP_OK;
}

esp_err_t softcon_bsp::deinit()
{
    if (hv_watchdog != nullptr) {
        esp_timer_stop(hv_watchdog);
        esp_timer_delete(hv_watchdog);
        hv_watchdog = nullptr;
    }

    sd_unmount();
    set_border(border_mode::FLOAT);
    pmic_drv.deinit();
    temp_drv.deinit();
    set_epd_pins_safe_low();

    if (i2c_bus != nullptr) {
        i2c_del_master_bus(i2c_bus);
        i2c_bus = nullptr;
    }

    initialized = false;
    return ESP_OK;
}

esp_err_t softcon_bsp::init_safe_gpios()
{
    uint64_t out_mask = (1ULL << softcon_pins::BORDER_1) | (1ULL << softcon_pins::BORDER_2);
    for (gpio_num_t pin : softcon_pins::EPD_DATA) {
        out_mask |= (1ULL << pin);
    }
    for (gpio_num_t pin : softcon_pins::EPD_CTRL) {
        if (pin == softcon_pins::EPD_CKV) {
            continue;
        }
        out_mask |= (1ULL << pin);
    }

    gpio_config_t out_cfg = {};
    out_cfg.pin_bit_mask = out_mask;
    out_cfg.mode = GPIO_MODE_OUTPUT;
    out_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    out_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    out_cfg.intr_type = GPIO_INTR_DISABLE;
    esp_err_t ret = gpio_config(&out_cfg);
    if (ret != ESP_OK) {
        return ret;
    }

    // Drive CKV safe LOW without reserving it so MCPWM generator claims it cleanly.
    esp_rom_gpio_pad_select_gpio(softcon_pins::EPD_CKV);
    gpio_ll_set_level(&GPIO, softcon_pins::EPD_CKV, 0);
    esp_rom_gpio_connect_out_signal(softcon_pins::EPD_CKV, SIG_GPIO_OUT_IDX, false, false);
    gpio_ll_output_enable(&GPIO, softcon_pins::EPD_CKV);

    set_epd_pins_safe_low();
    return ESP_OK;
}

esp_err_t softcon_bsp::reclaim_epd_gpios_safe_low()
{
    for (gpio_num_t pin : softcon_pins::EPD_DATA) {
        gpio_ll_set_level(&GPIO, pin, 0);
        esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
        gpio_ll_input_disable(&GPIO, pin);
        gpio_ll_output_enable(&GPIO, pin);
    }
    for (gpio_num_t pin : softcon_pins::EPD_CTRL) {
        gpio_ll_set_level(&GPIO, pin, 0);
        esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
        gpio_ll_input_disable(&GPIO, pin);
        gpio_ll_output_enable(&GPIO, pin);
    }
    return ESP_OK;
}

void softcon_bsp::set_epd_pins_safe_low()
{
    gpio_ll_set_level(&GPIO, softcon_pins::PMIC_EN, 0);
    set_border(border_mode::FLOAT);

    for (gpio_num_t pin : softcon_pins::EPD_DATA) {
        gpio_ll_set_level(&GPIO, pin, 0);
    }
    for (gpio_num_t pin : softcon_pins::EPD_CTRL) {
        gpio_ll_set_level(&GPIO, pin, 0);
    }
}

void softcon_bsp::set_border(border_mode mode)
{
    switch (mode) {
        case border_mode::VPOS:
            gpio_ll_set_level(&GPIO, softcon_pins::BORDER_2, 0);
            gpio_ll_set_level(&GPIO, softcon_pins::BORDER_1, 1);
            break;
        case border_mode::VNEG:
            gpio_ll_set_level(&GPIO, softcon_pins::BORDER_1, 0);
            gpio_ll_set_level(&GPIO, softcon_pins::BORDER_2, 1);
            break;
        case border_mode::FLOAT:
        default:
            gpio_ll_set_level(&GPIO, softcon_pins::BORDER_1, 0);
            gpio_ll_set_level(&GPIO, softcon_pins::BORDER_2, 0);
            break;
    }
    curr_border = mode;
}

esp_err_t softcon_bsp::init_hv_watchdog()
{
    esp_timer_create_args_t args = {};
    args.callback = &softcon_bsp::hv_watchdog_cb;
    args.arg = this;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "hv_wdog";
    return esp_timer_create(&args, &hv_watchdog);
}

void softcon_bsp::hv_watchdog_cb(void *_ctx)
{
    auto *self = static_cast<softcon_bsp *>(_ctx);
    if (self != nullptr && self->pmic_drv.is_enabled()) {
        ESP_LOGW(TAG, "HV safety watchdog expired, shutting down PMIC");
        self->epd_power_off();
    }
}

esp_err_t softcon_bsp::epd_power_on(uint32_t hv_timeout_ms)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t ret = pmic_drv.power_on();
    if (ret != ESP_OK) {
        return ret;
    }

    esp_timer_stop(hv_watchdog);
    if (hv_timeout_ms > 0) {
        esp_timer_start_once(hv_watchdog, static_cast<uint64_t>(hv_timeout_ms) * 1000ULL);
    }
    return ESP_OK;
}

esp_err_t softcon_bsp::epd_power_off()
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (hv_watchdog != nullptr) {
        esp_timer_stop(hv_watchdog);
    }

    set_border(border_mode::FLOAT);
    for (gpio_num_t pin : softcon_pins::EPD_DATA) {
        gpio_ll_set_level(&GPIO, pin, 0);
    }
    for (gpio_num_t pin : softcon_pins::EPD_CTRL) {
        gpio_ll_set_level(&GPIO, pin, 0);
    }
    return pmic_drv.power_off();
}

esp_err_t softcon_bsp::read_temperature_mc(int32_t *out_mc, bool *from_tmp75)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (out_mc == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!temp_drv.is_present()) {
        temp_drv.init(i2c_bus, softcon_pins::I2C_ADDR_TMP75);
    }
    if (temp_drv.is_present() && temp_drv.read_temp_mc(out_mc) == ESP_OK) {
        if (from_tmp75 != nullptr) {
            *from_tmp75 = true;
        }
        return ESP_OK;
    }

    int8_t pmic_c = 0;
    esp_err_t ret = pmic_drv.read_temperature_c(&pmic_c);
    if (ret != ESP_OK) {
        return ret;
    }

    *out_mc = static_cast<int32_t>(pmic_c) * 1000;
    if (from_tmp75 != nullptr) {
        *from_tmp75 = false;
    }
    return ESP_OK;
}

esp_err_t softcon_bsp::init_i2c()
{
    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = I2C_NUM_0;
    bus_cfg.sda_io_num = softcon_pins::PMIC_SDA;
    bus_cfg.scl_io_num = softcon_pins::PMIC_SCL;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = false;
    bus_cfg.flags.allow_pd = false;
    return i2c_new_master_bus(&bus_cfg, &i2c_bus);
}

esp_err_t softcon_bsp::i2c_scan()
{
    if (i2c_bus == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    int found = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        if (i2c_master_probe(i2c_bus, addr, I2C_PROBE_TIMEOUT_MS) == ESP_OK) {
            const char *hint = "";
            if (addr == softcon_pins::I2C_ADDR_FP9931) {
                hint = " (FP9931 PMIC)";
            } else if (addr == softcon_pins::I2C_ADDR_TMP75) {
                hint = " (TMP75A)";
            }
            printf("  0x%02X%s\n", addr, hint);
            found++;
        }
    }

    if (found == 0) {
        printf("  no devices found\n");
    }
    return ESP_OK;
}

esp_err_t softcon_bsp::sd_mount()
{
    if (sd_card != nullptr) {
        return ESP_OK;
    }

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    // Softcon routes U4 (IO20..IO25) to native IOMUX SDMMC slot 0.
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;

    sdmmc_slot_config_t slot_cfg = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_cfg.width = 4;
    slot_cfg.clk = softcon_pins::SD_CLK;
    slot_cfg.cmd = softcon_pins::SD_CMD;
    slot_cfg.d0 = softcon_pins::SD_D0;
    slot_cfg.d1 = softcon_pins::SD_D1;
    slot_cfg.d2 = softcon_pins::SD_D2;
    slot_cfg.d3 = softcon_pins::SD_D3;

    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {};
    mount_cfg.format_if_mount_failed = false;
    mount_cfg.max_files = 4;
    mount_cfg.allocation_unit_size = 16 * 1024;

    esp_err_t ret = esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot_cfg, &mount_cfg, &sd_card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SD mount failed: 0x%x %s", ret, esp_err_to_name(ret));
        sd_card = nullptr;
        return ret;
    }

    sdmmc_card_print_info(stdout, sd_card);
    return ESP_OK;
}

esp_err_t softcon_bsp::sd_unmount()
{
    if (sd_card == nullptr) {
        return ESP_OK;
    }

    esp_err_t ret = esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, sd_card);
    sd_card = nullptr;
    return ret;
}
