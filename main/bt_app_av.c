#include <inttypes.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_err.h"
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "bt_app_av.h"
#include "bt_app_core.h"
#include "fm_tx.h"

static const char *DEVICE_NAME = "ESP32-FM-BT";
static uint32_t s_pkt_cnt;
static uint32_t s_nonzero_pkt_cnt;
static volatile bool s_audio_started;
static volatile bool s_fm_ready;
static volatile bool s_fm_init_requested;
static volatile bool s_fm_start_pending;
static TaskHandle_t s_fm_task_handle;
static TaskHandle_t s_watchdog_task_handle;

enum {
    BT_APP_EVT_STACK_UP = 0,
};

void bt_app_a2d_data_cb(const uint8_t *data, uint32_t len);

void bt_app_fm_preinitialized(void)
{
    s_fm_ready = true;
    s_fm_init_requested = false;
}

static uint32_t bt_sample_rate_from_sbc(const esp_a2d_mcc_t *mcc)
{
    if (mcc->cie.sbc_info.samp_freq & ESP_A2D_SBC_CIE_SF_48K) {
        return 48000;
    }
    if (mcc->cie.sbc_info.samp_freq & ESP_A2D_SBC_CIE_SF_44K) {
        return 44100;
    }
    if (mcc->cie.sbc_info.samp_freq & ESP_A2D_SBC_CIE_SF_32K) {
        return 32000;
    }
    return 16000;
}

static uint8_t bt_channels_from_sbc(const esp_a2d_mcc_t *mcc)
{
    if (mcc->cie.sbc_info.ch_mode & ESP_A2D_SBC_CIE_CH_MODE_MONO) {
        return 1;
    }
    return 2;
}

static void bt_set_audio_device_cod(void)
{
    esp_bt_cod_t cod = {
        .minor = 0x05, // Loudspeaker
        .major = ESP_BT_COD_MAJOR_DEV_AV,
        .service = ESP_BT_COD_SRVC_RENDERING | ESP_BT_COD_SRVC_AUDIO,
    };

    ESP_ERROR_CHECK(esp_bt_gap_set_cod(cod, ESP_BT_INIT_COD));
    ESP_LOGI(BT_AV_TAG, "Bluetooth class set to Audio/Video loudspeaker");
}

static void a2dp_watchdog_task(void *arg)
{
    (void)arg;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (s_audio_started && s_pkt_cnt == 0) {
            ESP_LOGW(BT_AV_TAG, "A2DP started but no PCM callback; re-registering data callback");
            esp_err_t err = esp_a2d_sink_register_data_callback(bt_app_a2d_data_cb);
            ESP_LOGW(BT_AV_TAG, "data callback register retry result=%s", esp_err_to_name(err));
        }
    }
}

static void fm_init_task(void *arg)
{
    (void)arg;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!s_fm_ready) {
            fm_radio_init();
            s_fm_ready = true;
            s_fm_init_requested = false;
            ESP_LOGI(BT_AV_TAG, "FM radio initialized in FM task");
        }
        if (s_fm_start_pending) {
            fm_audio_stream_set_active(true);
            fm_set_output_enabled(true);
            s_fm_start_pending = false;
            ESP_LOGI(BT_AV_TAG, "FM output started from FM task");
        }
    }
}

static void request_fm_init_from_pcm(void)
{
    if (!s_fm_ready && !s_fm_init_requested && s_fm_task_handle != NULL) {
        s_fm_init_requested = true;
        xTaskNotifyGive(s_fm_task_handle);
    }
}

static void bt_app_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(BT_AV_TAG, "Paired with %s", param->auth_cmpl.device_name);
        } else {
            ESP_LOGW(BT_AV_TAG, "Pairing failed, status=%d", param->auth_cmpl.stat);
        }
        break;
    case ESP_BT_GAP_PIN_REQ_EVT: {
        // ESP_LOGI(BT_AV_TAG, "Legacy PIN requested, replying 1234");
        esp_bt_pin_code_t pin_code = {'1', '2', '3', '4'};
        ESP_ERROR_CHECK(esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin_code));
        break;
    }
    case ESP_BT_GAP_CFM_REQ_EVT:
        // ESP_LOGI(BT_AV_TAG, "SSP confirmation requested, accepting");
        ESP_ERROR_CHECK(esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true));
        break;
    case ESP_BT_GAP_MODE_CHG_EVT:
        ESP_LOGI(BT_AV_TAG, "GAP mode changed: %d", param->mode_chg.mode);
        break;
    case ESP_BT_GAP_REMOVE_BOND_DEV_COMPLETE_EVT:
        // ESP_LOGI(BT_AV_TAG, "Bond remove complete, status=%d", param->remove_bond_dev_cmpl.status);
        break;
    case ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT:
        ESP_LOGI(BT_AV_TAG, "ACL connect complete, status=%d", param->acl_conn_cmpl_stat.stat);
        break;
    case ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT:
        ESP_LOGI(BT_AV_TAG, "ACL disconnect complete, reason=0x%02x", param->acl_disconn_cmpl_stat.reason);
        break;
    default:
        ESP_LOGI(BT_AV_TAG, "GAP event=%d", event);
        break;
    }
}

static void bt_av_hdl_a2d_evt(uint16_t event, void *param)
{
    esp_a2d_cb_param_t *a2d = (esp_a2d_cb_param_t *)param;

    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        ESP_LOGI(BT_AV_TAG, "A2DP connection state=%d", a2d->conn_stat.state);
        if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            ESP_ERROR_CHECK(esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE));
            fm_audio_stream_set_active(false);
            fm_audio_stream_clear();
            fm_radio_standby();
            s_fm_ready = false;
            s_fm_init_requested = false;
            s_fm_start_pending = false;
            s_audio_started = false;
            ESP_LOGI(BT_AV_TAG, "A2DP disconnected, discoverable again");
        } else if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTING) {
            // ESP_LOGI(BT_AV_TAG, "A2DP connecting");
        } else if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
            ESP_ERROR_CHECK(esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE));
            fm_audio_stream_set_active(false);
            fm_audio_stream_clear();
            ESP_LOGI(BT_AV_TAG, "A2DP connected, waiting for stream start");
        }
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
        ESP_LOGI(BT_AV_TAG, "A2DP audio state=%d", a2d->audio_stat.state);
        if (a2d->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED) {
            fm_cancel_boot_audio();
            fm_audio_stream_clear();
            s_pkt_cnt = 0;
            s_nonzero_pkt_cnt = 0;
            s_fm_start_pending = false;
            s_audio_started = true;
            ESP_LOGI(BT_AV_TAG, "A2DP stream started, FM will start after first PCM packet");
        } else {
            s_audio_started = false;
            s_fm_start_pending = false;
            fm_audio_stream_set_active(false);
            fm_audio_stream_clear();
        }
        break;
    case ESP_A2D_AUDIO_CFG_EVT:
        if (a2d->audio_cfg.mcc.type == ESP_A2D_MCT_SBC) {
            uint32_t sample_rate_hz = bt_sample_rate_from_sbc(&a2d->audio_cfg.mcc);
            uint8_t channels = bt_channels_from_sbc(&a2d->audio_cfg.mcc);
            fm_audio_stream_set_format(sample_rate_hz, channels);
            ESP_LOGI(BT_AV_TAG, "A2DP audio configured: %lu Hz, %u channel(s)",
                     (unsigned long)sample_rate_hz, channels);
        }
        break;
    case ESP_A2D_PROF_STATE_EVT:
        ESP_LOGI(BT_AV_TAG, "A2DP profile state=%d", a2d->a2d_prof_stat.init_state);
        if (a2d->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) {
            ESP_ERROR_CHECK(esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE));
            ESP_LOGI(BT_AV_TAG, "Bluetooth discoverable after A2DP init");
        }
        break;
    default:
        // ESP_LOGI(BT_AV_TAG, "Unhandled A2DP event: %u", event);
        break;
    }
}

void bt_app_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
    case ESP_A2D_AUDIO_STATE_EVT:
    case ESP_A2D_AUDIO_CFG_EVT:
    case ESP_A2D_PROF_STATE_EVT:
        bt_app_work_dispatch(bt_av_hdl_a2d_evt, event, param, sizeof(esp_a2d_cb_param_t), NULL);
        break;
    default:
        ESP_LOGI(BT_AV_TAG, "Ignored A2DP callback event: %d", event);
        break;
    }
}

void bt_app_a2d_data_cb(const uint8_t *data, uint32_t len)
{
    ++s_pkt_cnt;

    if (s_pkt_cnt <= 3 || s_pkt_cnt % 1000 == 0) {
        ESP_LOGI(BT_AV_TAG, "PCM callback entered pkt=%lu len=%lu",
                 (unsigned long)s_pkt_cnt,
                 (unsigned long)len);
    }

    size_t emitted = fm_audio_stream_push_pcm(data, len);
    if (!s_fm_ready) {
        request_fm_init_from_pcm();
        if (emitted > 0) {
            s_fm_start_pending = true;
        }
    }
    bool has_nonzero = false;
    const int16_t *pcm = (const int16_t *)data;
    uint32_t sample_count = len / sizeof(int16_t);
    for (uint32_t i = 0; i < sample_count; ++i) {
        if (pcm[i] > 256 || pcm[i] < -256) {
            has_nonzero = true;
            break;
        }
    }
    if (has_nonzero) {
        ++s_nonzero_pkt_cnt;
    }

    if (emitted > 0 && s_fm_ready && fm_audio_stream_has_prefill()) {
        fm_audio_stream_set_active(true);
        fm_set_output_enabled(true);
    }

    if (s_pkt_cnt <= 3 || s_pkt_cnt % 1000 == 0) {
        ESP_LOGI(BT_AV_TAG, "PCM pkt=%lu len=%lu emitted=%u nonzero_pkts=%lu fm_ready=%d",
                 (unsigned long)s_pkt_cnt,
                 (unsigned long)len,
                 (unsigned)emitted,
                 (unsigned long)s_nonzero_pkt_cnt,
                 s_fm_ready);
    }
}

void bt_app_rc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
    (void)param;
    if (event == ESP_AVRC_CT_CONNECTION_STATE_EVT) {
        ESP_LOGI(BT_AV_TAG, "AVRCP controller connected state changed");
    }
}

void bt_av_hdl_stack_evt(uint16_t event, void *param)
{
    (void)param;

    if (event != BT_APP_EVT_STACK_UP) {
        ESP_LOGW(BT_AV_TAG, "Unhandled stack event: %u", event);
        return;
    }

    ESP_LOGI(BT_AV_TAG, "Handling BT stack up");
    if (s_fm_task_handle == NULL) {
        xTaskCreate(fm_init_task, "FmInit", 4096, NULL, 4, &s_fm_task_handle);
    }
    if (s_watchdog_task_handle == NULL) {
        xTaskCreate(a2dp_watchdog_task, "A2dpWatch", 3072, NULL, 3, &s_watchdog_task_handle);
    }

    ESP_ERROR_CHECK(esp_bt_gap_register_callback(bt_app_gap_cb));
    ESP_ERROR_CHECK(esp_bt_gap_set_device_name(DEVICE_NAME));
    bt_set_audio_device_cod();
    // Do not clear bonded devices on every boot; it makes phones reconnect with stale pairing state.
    // bt_remove_bonded_devices();

    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    ESP_ERROR_CHECK(esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(iocap)));

    esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_FIXED;
    esp_bt_pin_code_t pin_code = {'1', '2', '3', '4'};
    ESP_ERROR_CHECK(esp_bt_gap_set_pin(pin_type, 4, pin_code));

    ESP_ERROR_CHECK(esp_a2d_register_callback(bt_app_a2d_cb));
    ESP_ERROR_CHECK(esp_a2d_sink_register_data_callback(bt_app_a2d_data_cb));
    ESP_ERROR_CHECK(esp_a2d_sink_init());
    ESP_ERROR_CHECK(esp_a2d_sink_get_delay_value());

    ESP_ERROR_CHECK(esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE));
    ESP_LOGI(BT_AV_TAG, "Bluetooth sink started as '%s' (PIN 1234)", DEVICE_NAME);
}
