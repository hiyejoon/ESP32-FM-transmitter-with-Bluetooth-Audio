#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "bt_app_core.h"

static void bt_app_task_handler(void *arg);
static bool bt_app_send_msg(bt_app_msg_t *msg);
static void bt_app_work_dispatched(bt_app_msg_t *msg);

static QueueHandle_t s_bt_app_task_queue;
static TaskHandle_t s_bt_app_task_handle;

bool bt_app_work_dispatch(bt_app_cb_t callback, uint16_t event, void *params, int param_len, bt_app_copy_cb_t copy_cb)
{
    bt_app_msg_t msg;
    memset(&msg, 0, sizeof(msg));

    msg.sig = BT_APP_SIG_WORK_DISPATCH;
    msg.event = event;
    msg.cb = callback;

    if (param_len == 0) {
        return bt_app_send_msg(&msg);
    }

    if (params != NULL && param_len > 0) {
        msg.param = malloc((size_t)param_len);
        if (msg.param == NULL) {
            ESP_LOGE(BT_APP_CORE_TAG, "No memory for BT app message");
            return false;
        }

        memcpy(msg.param, params, (size_t)param_len);
        if (copy_cb != NULL) {
            copy_cb(&msg, msg.param, params);
        }
        return bt_app_send_msg(&msg);
    }

    return false;
}

static bool bt_app_send_msg(bt_app_msg_t *msg)
{
    if (msg == NULL || s_bt_app_task_queue == NULL) {
        return false;
    }

    if (xQueueSend(s_bt_app_task_queue, msg, pdMS_TO_TICKS(10)) != pdTRUE) {
        ESP_LOGE(BT_APP_CORE_TAG, "xQueueSend failed");
        free(msg->param);
        msg->param = NULL;
        return false;
    }

    return true;
}

static void bt_app_work_dispatched(bt_app_msg_t *msg)
{
    if (msg->cb != NULL) {
        msg->cb(msg->event, msg->param);
    }
}

static void bt_app_task_handler(void *arg)
{
    bt_app_msg_t msg;
    (void)arg;

    for (;;) {
        if (xQueueReceive(s_bt_app_task_queue, &msg, portMAX_DELAY) == pdTRUE) {
            switch (msg.sig) {
            case BT_APP_SIG_WORK_DISPATCH:
                bt_app_work_dispatched(&msg);
                break;
            default:
                ESP_LOGW(BT_APP_CORE_TAG, "Unhandled BT app signal: %u", msg.sig);
                break;
            }

            free(msg.param);
        }
    }
}

void bt_app_task_start_up(void)
{
    if (s_bt_app_task_queue != NULL) {
        return;
    }

    s_bt_app_task_queue = xQueueCreate(10, sizeof(bt_app_msg_t));
    xTaskCreate(bt_app_task_handler, "BtAppT", 4096, NULL, configMAX_PRIORITIES - 3, &s_bt_app_task_handle);
}

void bt_app_task_shut_down(void)
{
    if (s_bt_app_task_handle != NULL) {
        vTaskDelete(s_bt_app_task_handle);
        s_bt_app_task_handle = NULL;
    }
    if (s_bt_app_task_queue != NULL) {
        vQueueDelete(s_bt_app_task_queue);
        s_bt_app_task_queue = NULL;
    }
}
