#pragma once

#include <cstdint>
#include <driver/i2c_master.h>
#include <esp_err.h>

class tmp75_drv
{
public:
    esp_err_t init(i2c_master_bus_handle_t bus, uint8_t i2c_addr = 0x48);
    esp_err_t deinit();

    bool is_present() const { return i2c_dev != nullptr; }
    esp_err_t read_temp_mc(int32_t *out_mc);

private:
    i2c_master_dev_handle_t i2c_dev = nullptr;

private:
    static const constexpr uint8_t REG_TEMP = 0x00;
    static const constexpr uint8_t REG_CONFIG = 0x01;
    static const constexpr uint8_t CFG_12BIT_CONT = 0x60;
    static const constexpr uint32_t I2C_FREQ_HZ = 100000;
    static const constexpr int I2C_TIMEOUT_MS = 100;
};
