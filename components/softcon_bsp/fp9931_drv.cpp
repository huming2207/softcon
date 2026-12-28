#include "fp9931_drv.hpp"

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_log.h>
#include <freertos/task.h>
#include <hal/gpio_ll.h>

esp_err_t fp9931_drv::init(i2c_master_bus_handle_t bus, gpio_num_t en_gpio, gpio_num_t pg_gpio, uint8_t i2c_addr)
{
    if (initialized) {
        return ESP_OK;
    }
    if (bus == nullptr || en_gpio == GPIO_NUM_NC || pg_gpio == GPIO_NUM_NC) {
        return ESP_ERR_INVALID_ARG;
    }

    pin_en = en_gpio;
    pin_pg = pg_gpio;

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = i2c_addr;
    dev_cfg.scl_speed_hz = I2C_FREQ_HZ;
    esp_err_t ret = i2c_master_bus_add_device(bus, &dev_cfg, &i2c_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Add I2C device failed: 0x%x %s", ret, esp_err_to_name(ret));
        return ret;
    }

    pg_events = xEventGroupCreate();
    if (pg_events == nullptr) {
        deinit();
        return ESP_ERR_NO_MEM;
    }

    gpio_config_t en_cfg = {};
    en_cfg.pin_bit_mask = (1ULL << pin_en);
    en_cfg.mode = GPIO_MODE_OUTPUT;
    ret = gpio_config(&en_cfg);
    if (ret != ESP_OK) {
        deinit();
        return ret;
    }
    gpio_ll_set_level(&GPIO, pin_en, 0);
    enabled = false;

    gpio_config_t pg_cfg = {};
    pg_cfg.pin_bit_mask = (1ULL << pin_pg);
    pg_cfg.mode = GPIO_MODE_INPUT;
    pg_cfg.intr_type = GPIO_INTR_ANYEDGE;
    ret = gpio_config(&pg_cfg);
    if (ret != ESP_OK) {
        deinit();
        return ret;
    }

    esp_err_t isr_ret = gpio_install_isr_service(0);
    if (isr_ret != ESP_OK && isr_ret != ESP_ERR_INVALID_STATE) {
        deinit();
        return isr_ret;
    }

    ret = gpio_isr_handler_add(pin_pg, &fp9931_drv::pwr_good_isr, this);
    if (ret != ESP_OK) {
        deinit();
        return ret;
    }

    initialized = true;
    return ESP_OK;
}

esp_err_t fp9931_drv::deinit()
{
    if (pin_en != GPIO_NUM_NC) {
        gpio_ll_set_level(&GPIO, pin_en, 0);
    }
    enabled = false;

    if (initialized && pin_pg != GPIO_NUM_NC) {
        gpio_isr_handler_remove(pin_pg);
    }
    if (pg_events != nullptr) {
        vEventGroupDelete(pg_events);
        pg_events = nullptr;
    }
    if (i2c_dev != nullptr) {
        i2c_master_bus_rm_device(i2c_dev);
        i2c_dev = nullptr;
    }

    initialized = false;
    return ESP_OK;
}

bool fp9931_drv::is_power_good() const
{
    if (pin_pg == GPIO_NUM_NC) {
        return false;
    }
    return gpio_ll_get_level(&GPIO, pin_pg) != 0;
}

esp_err_t fp9931_drv::write_reg(reg_addr reg, uint8_t val)
{
    if (i2c_dev == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t tx[2] = {static_cast<uint8_t>(reg), val};
    return i2c_master_transmit(i2c_dev, tx, sizeof(tx), I2C_TIMEOUT_MS);
}

esp_err_t fp9931_drv::read_reg(reg_addr reg, uint8_t *out)
{
    if (i2c_dev == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (out == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t reg_byte = static_cast<uint8_t>(reg);
    return i2c_master_transmit_receive(i2c_dev, &reg_byte, 1, out, 1, I2C_TIMEOUT_MS);
}

uint8_t fp9931_drv::vcom_mv_to_reg(uint16_t vcom_mv_abs) const
{
    uint32_t reg_val = ((static_cast<uint32_t>(vcom_mv_abs) * 51U) + 500U) / 1000U;
    return (reg_val > 0xFFU) ? 0xFFU : static_cast<uint8_t>(reg_val);
}

esp_err_t fp9931_drv::set_vcom_mv(uint16_t vcom_mv_abs)
{
    if (vcom_mv_abs > MAX_VCOM_MV) {
        return ESP_ERR_INVALID_ARG;
    }
    curr_vcom_mv = vcom_mv_abs;
    if (!initialized || !enabled) {
        return ESP_OK;
    }

    return write_reg(REG_VCOM_SETTING, vcom_mv_to_reg(curr_vcom_mv));
}

esp_err_t fp9931_drv::set_vpos_vneg(uint8_t cfg)
{
    curr_vpos_vneg = cfg;
    if (!initialized || !enabled) {
        return ESP_OK;
    }
    return write_reg(REG_VPOS_VNEG_SETTING, curr_vpos_vneg);
}

esp_err_t fp9931_drv::program_rails()
{
    esp_err_t ret = write_reg(REG_VCOM_SETTING, vcom_mv_to_reg(curr_vcom_mv));
    vTaskDelay(pdMS_TO_TICKS(5));
    ret = ret ?: write_reg(REG_VPOS_VNEG_SETTING, curr_vpos_vneg);
    vTaskDelay(pdMS_TO_TICKS(5));
    ret = ret ?: write_reg(REG_CTRL_REG1, 0x02);
    vTaskDelay(pdMS_TO_TICKS(5));
    ret = ret ?: write_reg(REG_CTRL_REG2, 0x0F);
    return ret;
}

esp_err_t fp9931_drv::power_on(uint32_t timeout_ms)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (enabled && is_power_good()) {
        return ESP_OK;
    }

    xEventGroupClearBits(pg_events, EVT_PG_HIGH | EVT_PG_LOW);
    gpio_ll_set_level(&GPIO, pin_en, 1);

    // FP9931 requires internal logic startup time after EN rises before I2C responds.
    vTaskDelay(pdMS_TO_TICKS(50));

    esp_err_t ret = program_rails();
    if (ret != ESP_OK) {
        gpio_ll_set_level(&GPIO, pin_en, 0);
        enabled = false;
        ESP_LOGE(TAG, "PMIC rail setup failed: 0x%x %s", ret, esp_err_to_name(ret));
        return ret;
    }

    if (!is_power_good()) {
        EventBits_t bits = xEventGroupWaitBits(pg_events, EVT_PG_HIGH, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms));
        if (((bits & EVT_PG_HIGH) == 0) && !is_power_good()) {
            gpio_ll_set_level(&GPIO, pin_en, 0);
            enabled = false;
            ESP_LOGE(TAG, "PMIC_PG high timeout");
            return ESP_ERR_TIMEOUT;
        }
    }

    enabled = true;
    return ESP_OK;
}

esp_err_t fp9931_drv::power_off(uint32_t timeout_ms)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    xEventGroupClearBits(pg_events, EVT_PG_HIGH | EVT_PG_LOW);
    gpio_ll_set_level(&GPIO, pin_en, 0);
    enabled = false;

    if (is_power_good()) {
        EventBits_t bits = xEventGroupWaitBits(pg_events, EVT_PG_LOW, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeout_ms));
        if (((bits & EVT_PG_LOW) == 0) && is_power_good()) {
            ESP_LOGE(TAG, "PMIC_PG low timeout");
            return ESP_ERR_TIMEOUT;
        }
    }

    vTaskDelay(pdMS_TO_TICKS(50));
    return ESP_OK;
}

esp_err_t fp9931_drv::read_temperature_c(int8_t *out_c)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (out_c == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t raw = 0;
    esp_err_t ret = read_reg(REG_TMST_VALUE, &raw);
    if (ret != ESP_OK) {
        return ret;
    }
    *out_c = static_cast<int8_t>(raw);
    return ESP_OK;
}

esp_err_t fp9931_drv::read_regs(uint8_t *tmst, uint8_t *vcom, uint8_t *vpos_vneg, uint8_t *ctrl1, uint8_t *ctrl2)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = ESP_OK;
    if (tmst != nullptr) {
        ret = ret ?: read_reg(REG_TMST_VALUE, tmst);
    }
    if (vcom != nullptr) {
        ret = ret ?: read_reg(REG_VCOM_SETTING, vcom);
    }
    if (vpos_vneg != nullptr) {
        ret = ret ?: read_reg(REG_VPOS_VNEG_SETTING, vpos_vneg);
    }
    if (ctrl1 != nullptr) {
        ret = ret ?: read_reg(REG_CTRL_REG1, ctrl1);
    }
    if (ctrl2 != nullptr) {
        ret = ret ?: read_reg(REG_CTRL_REG2, ctrl2);
    }
    return ret;
}

void IRAM_ATTR fp9931_drv::pwr_good_isr(void *_ctx)
{
    auto *self = static_cast<fp9931_drv *>(_ctx);
    if (self == nullptr || self->pg_events == nullptr) {
        return;
    }

    BaseType_t woken = pdFALSE;
    if (gpio_ll_get_level(&GPIO, self->pin_pg) != 0) {
        xEventGroupClearBitsFromISR(self->pg_events, EVT_PG_LOW);
        xEventGroupSetBitsFromISR(self->pg_events, EVT_PG_HIGH, &woken);
    } else {
        xEventGroupClearBitsFromISR(self->pg_events, EVT_PG_HIGH);
        xEventGroupSetBitsFromISR(self->pg_events, EVT_PG_LOW, &woken);
    }

    if (woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}
