#ifndef BT_APP_AV_H
#define BT_APP_AV_H

#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"

#define BT_AV_TAG "BT_AV"

void bt_app_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param);
void bt_app_a2d_data_cb(const uint8_t *data, uint32_t len);
void bt_app_rc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param);
void bt_av_hdl_stack_evt(uint16_t event, void *param);
void bt_app_fm_preinitialized(void);

#endif
