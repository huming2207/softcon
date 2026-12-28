#pragma once

#include <array>
#include <cstdint>
#include <soc/gpio_num.h>

namespace softcon_pins
{
    inline constexpr std::array<gpio_num_t, 16> EPD_DATA = {
        GPIO_NUM_8,  GPIO_NUM_9,  GPIO_NUM_10, GPIO_NUM_11,
        GPIO_NUM_12, GPIO_NUM_13, GPIO_NUM_14, GPIO_NUM_15,
        GPIO_NUM_16, GPIO_NUM_17, GPIO_NUM_18, GPIO_NUM_19,
        GPIO_NUM_35, GPIO_NUM_46, GPIO_NUM_47, GPIO_NUM_48,
    };

    inline constexpr gpio_num_t EPD_CKH = GPIO_NUM_37;
    inline constexpr gpio_num_t EPD_SPH = GPIO_NUM_38;
    inline constexpr gpio_num_t EPD_LEH = GPIO_NUM_39;
    inline constexpr gpio_num_t EPD_OEH = GPIO_NUM_40;
    inline constexpr gpio_num_t EPD_OEV = GPIO_NUM_42;
    inline constexpr gpio_num_t EPD_CKV = GPIO_NUM_43;
    inline constexpr gpio_num_t EPD_SPV = GPIO_NUM_44;

    inline constexpr std::array<gpio_num_t, 7> EPD_CTRL = {
        EPD_CKH, EPD_SPH, EPD_LEH, EPD_OEH, EPD_OEV, EPD_CKV, EPD_SPV,
    };

    inline constexpr gpio_num_t BORDER_1 = GPIO_NUM_45;
    inline constexpr gpio_num_t BORDER_2 = GPIO_NUM_51;

    inline constexpr gpio_num_t CKV_LB = GPIO_NUM_49;
    inline constexpr gpio_num_t SYNC_LB = GPIO_NUM_50;

    inline constexpr gpio_num_t PMIC_PG = GPIO_NUM_52;
    inline constexpr gpio_num_t PMIC_EN = GPIO_NUM_53;
    inline constexpr gpio_num_t PMIC_SCL = GPIO_NUM_56;
    inline constexpr gpio_num_t PMIC_SDA = GPIO_NUM_57;

    inline constexpr gpio_num_t SD_D0 = GPIO_NUM_20;
    inline constexpr gpio_num_t SD_D1 = GPIO_NUM_21;
    inline constexpr gpio_num_t SD_D2 = GPIO_NUM_22;
    inline constexpr gpio_num_t SD_D3 = GPIO_NUM_23;
    inline constexpr gpio_num_t SD_CLK = GPIO_NUM_24;
    inline constexpr gpio_num_t SD_CMD = GPIO_NUM_25;

    inline constexpr gpio_num_t EXP_IO2 = GPIO_NUM_2;
    inline constexpr gpio_num_t EXP_IO3 = GPIO_NUM_3;
    inline constexpr gpio_num_t EXP_IO4 = GPIO_NUM_4;
    inline constexpr gpio_num_t EXP_IO5 = GPIO_NUM_5;
    inline constexpr gpio_num_t EXP_LP_TX = GPIO_NUM_6;
    inline constexpr gpio_num_t EXP_LP_RX = GPIO_NUM_7;
    inline constexpr gpio_num_t EXP_IO54 = GPIO_NUM_54;
    inline constexpr gpio_num_t EXP_IO55 = GPIO_NUM_55;

    inline constexpr uint8_t I2C_ADDR_FP9931 = 0x18;
    inline constexpr uint8_t I2C_ADDR_TMP75 = 0x48;
}
