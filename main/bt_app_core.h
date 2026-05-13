#ifndef BT_APP_CORE_H
#define BT_APP_CORE_H

#include <stdbool.h>
#include <stdint.h>

#define BT_APP_CORE_TAG "BT_APP_CORE"
#define BT_APP_SIG_WORK_DISPATCH 0x01

typedef void (*bt_app_cb_t)(uint16_t event, void *param);

typedef struct {
    uint16_t sig;
    uint16_t event;
    bt_app_cb_t cb;
    void *param;
} bt_app_msg_t;

typedef void (*bt_app_copy_cb_t)(bt_app_msg_t *msg, void *dest, void *src);

bool bt_app_work_dispatch(bt_app_cb_t callback, uint16_t event, void *params, int param_len, bt_app_copy_cb_t copy_cb);
void bt_app_task_start_up(void);
void bt_app_task_shut_down(void);

#endif
