#include "bringup_cli.hpp"
#include "softcon_bsp.hpp"

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

extern "C" void app_main(void)
{
    static const char *TAG = "main";
    ESP_LOGI(TAG, "Softcon bring-up starting");

    esp_err_t ret = softcon_bsp::instance()->init();
    ret = ret ?: bringup_cli::instance()->init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Startup failed: 0x%x %s", ret, esp_err_to_name(ret));
    }

    vTaskDelay(portMAX_DELAY);
}
