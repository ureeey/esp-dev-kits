/*
 * ESP-Mosaico V1.2 + HX711 称重设备工程骨架
 *
 * 当前阶段仅做板级初始化验证：
 * 1. 识别板卡版本（eFuse USER_DATA）
 * 2. 初始化电源控制
 * 3. 打开扩展槽 VCC_3V3（GPIO60 低电平），为后续 HX711 供电
 */

#include "bsp/esp_mosaico.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "mosaico_scale";

void app_main(void)
{
    bsp_board_variant_t variant = BSP_BOARD_VARIANT_V1_0;

    ESP_ERROR_CHECK(bsp_board_variant_get(&variant));
    ESP_ERROR_CHECK(bsp_power_init());

    ESP_LOGI(TAG, "board variant: %s",
             variant == BSP_BOARD_VARIANT_V1_0 ? "v1.0" : "v1.2");

    ESP_ERROR_CHECK(bsp_power_set_vcc_3v3(true));
    ESP_LOGI(TAG, "expansion slot VCC_3V3 enabled (GPIO%d = %d)",
             (int)BSP_POWER_VCC_3V3_CTRL, BSP_POWER_VCC_3V3_ON_LEVEL);

    while (true) {
        ESP_LOGI(TAG, "mosaico_scale skeleton running");
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
