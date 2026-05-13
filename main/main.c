#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "bt_app_av.h"
#include "bt_app_core.h"
#include "fm_tx.h"

enum {
    BT_APP_EVT_STACK_UP = 0,
};

void app_main(void)
{
    esp_log_level_set("*", ESP_LOG_INFO);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));
    // ESP_LOGI(TAG, "BLE memory released");

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    // ESP_LOGI(TAG, "BT controller initialized");
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));
    // ESP_LOGI(TAG, "BT controller enabled");

    esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bluedroid_init_with_cfg(&bluedroid_cfg));
    // ESP_LOGI(TAG, "Bluedroid initialized");
    ESP_ERROR_CHECK(esp_bluedroid_enable());
    // ESP_LOGI(TAG, "Bluedroid enabled");

    bt_app_task_start_up();
    // ESP_LOGI(TAG, "BT app task started");
    bt_app_work_dispatch(bt_av_hdl_stack_evt, BT_APP_EVT_STACK_UP, NULL, 0, NULL);

    fm_radio_init();
    fm_audio_stream_set_active(false);
    fm_audio_stream_clear();
    bt_app_fm_preinitialized();

    // ESP_LOGI(TAG, "Bluetooth ready, pair with ESP32-FM-BT and start playback to enable FM");

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
