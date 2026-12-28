#pragma once

#include <cstdint>
#include <driver/i2c_master.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <soc/gpio_num.h>

class fp9931_drv
{
public:
    enum reg_addr : uint8_t {
        REG_TMST_VALUE = 0x00,
        REG_VCOM_SETTING = 0x01,
        REG_VPOS_VNEG_SETTING = 0x02,
        REG_PWRON_DELAY = 0x03,
        REG_CTRL_REG1 = 0x0B,
        REG_CTRL_REG2 = 0x0C,
    };

    enum pg_event : uint32_t {
        EVT_PG_HIGH = BIT(0),
        EVT_PG_LOW = BIT(1),
    };

public:
    esp_err_t init(i2c_master_bus_handle_t bus, gpio_num_t en_gpio, gpio_num_t pg_gpio, uint8_t i2c_addr = 0x18);
    esp_err_t deinit();

    esp_err_t power_on(uint32_t timeout_ms = 2000);
    esp_err_t power_off(uint32_t timeout_ms = 1000);

    esp_err_t set_vcom_mv(uint16_t vcom_mv_abs);
    esp_err_t set_vpos_vneg(uint8_t cfg);
    esp_err_t read_temperature_c(int8_t *out_c);
    esp_err_t read_regs(uint8_t *tmst, uint8_t *vcom, uint8_t *vpos_vneg, uint8_t *ctrl1, uint8_t *ctrl2);

    bool is_enabled() const { return enabled; }
    bool is_power_good() const;
    uint16_t get_vcom_mv() const { return curr_vcom_mv; }
    uint8_t get_vpos_vneg() const { return curr_vpos_vneg; }

private:
    esp_err_t write_reg(reg_addr reg, uint8_t val);
    esp_err_t read_reg(reg_addr reg, uint8_t *out);
    uint8_t vcom_mv_to_reg(uint16_t vcom_mv_abs) const;
    esp_err_t program_rails();
    static void pwr_good_isr(void *_ctx);

private:
    bool initialized = false;
    bool enabled = false;
    gpio_num_t pin_en = GPIO_NUM_NC;
    gpio_num_t pin_pg = GPIO_NUM_NC;
    uint16_t curr_vcom_mv = DEFAULT_VCOM_MV;
    uint8_t curr_vpos_vneg = DEFAULT_VPOS_VNEG;
    i2c_master_dev_handle_t i2c_dev = nullptr;
    EventGroupHandle_t pg_events = nullptr;

private:
    static const constexpr char TAG[] = "fp9931_drv";
    static const constexpr uint32_t I2C_FREQ_HZ = 100000;
    static const constexpr int I2C_TIMEOUT_MS = 200;
    static const constexpr uint16_t DEFAULT_VCOM_MV = 1500;
    static const constexpr uint16_t MAX_VCOM_MV = 5000;
    static const constexpr uint8_t DEFAULT_VPOS_VNEG = 0x3F;
};
