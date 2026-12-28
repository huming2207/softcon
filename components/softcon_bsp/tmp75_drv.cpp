#include "tmp75_drv.hpp"

esp_err_t tmp75_drv::init(i2c_master_bus_handle_t bus, uint8_t i2c_addr)
{
    if (i2c_dev != nullptr) {
        return ESP_OK;
    }
    if (bus == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    if (i2c_master_probe(bus, i2c_addr, I2C_TIMEOUT_MS) != ESP_OK) {
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = i2c_addr;
    dev_cfg.scl_speed_hz = I2C_FREQ_HZ;
    esp_err_t ret = i2c_master_bus_add_device(bus, &dev_cfg, &i2c_dev);
    if (ret != ESP_OK) {
        return ret;
    }

    uint8_t tx[2] = {REG_CONFIG, CFG_12BIT_CONT};
    ret = i2c_master_transmit(i2c_dev, tx, sizeof(tx), I2C_TIMEOUT_MS);
    if (ret != ESP_OK) {
        deinit();
        return ret;
    }

    return ESP_OK;
}

esp_err_t tmp75_drv::deinit()
{
    if (i2c_dev != nullptr) {
        i2c_master_bus_rm_device(i2c_dev);
        i2c_dev = nullptr;
    }
    return ESP_OK;
}

esp_err_t tmp75_drv::read_temp_mc(int32_t *out_mc)
{
    if (i2c_dev == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (out_mc == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t reg = REG_TEMP;
    uint8_t rx[2] = {0, 0};
    esp_err_t ret = i2c_master_transmit_receive(i2c_dev, &reg, 1, rx, sizeof(rx), I2C_TIMEOUT_MS);
    if (ret != ESP_OK) {
        return ret;
    }

    int16_t raw = static_cast<int16_t>((static_cast<uint16_t>(rx[0]) << 8U) | rx[1]);
    int32_t raw_12 = static_cast<int32_t>(raw >> 4);
    *out_mc = (raw_12 * 1000) / 16;
    return ESP_OK;
}
