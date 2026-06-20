#include "esp_log.h"

#include "pgp_gap.h"

#include "log_tags.h"
#include "pgp_handshake_multi.h"
#include "settings.h"

uint8_t adv_config_done = 0;

// aggressive: 20-40ms interval for fast initial discovery (0 connections)
static esp_ble_adv_params_t adv_params_fast = {
    .adv_int_min = 0x20,
    .adv_int_max = 0x40,
    .adv_type = ADV_TYPE_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .peer_addr = {0},
    .peer_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .channel_map = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

// relaxed: 100-200ms interval when already connected (saves power)
static esp_ble_adv_params_t adv_params_slow = {
    .adv_int_min = 0xA0,
    .adv_int_max = 0x140,
    .adv_type = ADV_TYPE_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .peer_addr = {0},
    .peer_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .channel_map = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static esp_ble_adv_params_t *get_adv_params()
{
    return get_active_connections() > 0 ? &adv_params_slow : &adv_params_fast;
}

void advertise_if_needed()
{
    int target_active_connections = get_setting_uint8(&settings.target_active_connections);
    if (get_active_connections() < target_active_connections)
    {
        pgp_advertise();
    }
    else
    {
        ESP_LOGI(BT_GAP_TAG, "not advertising again, %d connections reached", target_active_connections);
    }
}

void pgp_advertise()
{
    esp_ble_gap_start_advertising(get_adv_params());
}

void pgp_advertise_stop()
{
    esp_ble_gap_stop_advertising();
}

void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event)
    {
    case ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT:
        adv_config_done &= (~ADV_CONFIG_FLAG);
        if (adv_config_done == 0)
        {
            pgp_advertise();
        }
        break;
    case ESP_GAP_BLE_SCAN_RSP_DATA_RAW_SET_COMPLETE_EVT:
        adv_config_done &= (~SCAN_RSP_CONFIG_FLAG);
        if (adv_config_done == 0)
        {
            pgp_advertise();
        }
        break;
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        /* advertising start complete event to indicate advertising start successfully or failed */
        if (param->adv_start_cmpl.status != ESP_BT_STATUS_SUCCESS)
        {
            ESP_LOGE(BT_GAP_TAG, "advertising start failed");
        }
        else
        {
            ESP_LOGI(BT_GAP_TAG, "advertising start successful");
        }
        break;
    case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
        if (param->adv_stop_cmpl.status != ESP_BT_STATUS_SUCCESS)
        {
            ESP_LOGE(BT_GAP_TAG, "advertising stop failed");
        }
        else
        {
            ESP_LOGI(BT_GAP_TAG, "advertising stop successful");
        }
        break;
    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
        ESP_LOGI(BT_GAP_TAG, "update connection params status=%d, min_int=%d, max_int=%d, conn_int=%d, latency=%d, timeout=%d",
                 param->update_conn_params.status,
                 param->update_conn_params.min_int,
                 param->update_conn_params.max_int,
                 param->update_conn_params.conn_int,
                 param->update_conn_params.latency,
                 param->update_conn_params.timeout);
        break;
    case ESP_GAP_BLE_SEC_REQ_EVT:
        // Samsung/Android sends this security request -- accept it so bonding completes
        ESP_LOGI(BT_GAP_TAG, "security request from peer");
        esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
        break;
    case ESP_GAP_BLE_AUTH_CMPL_EVT:
        ESP_LOGI(BT_GAP_TAG, "auth complete: addr=%02x:%02x:%02x:%02x:%02x:%02x, success=%d",
                 param->ble_security.auth_cmpl.bd_addr[0],
                 param->ble_security.auth_cmpl.bd_addr[1],
                 param->ble_security.auth_cmpl.bd_addr[2],
                 param->ble_security.auth_cmpl.bd_addr[3],
                 param->ble_security.auth_cmpl.bd_addr[4],
                 param->ble_security.auth_cmpl.bd_addr[5],
                 param->ble_security.auth_cmpl.success);
        if (!param->ble_security.auth_cmpl.success)
        {
            ESP_LOGE(BT_GAP_TAG, "auth failed, reason=0x%x", param->ble_security.auth_cmpl.fail_reason);
        }
        break;
    case ESP_GAP_BLE_PASSKEY_NOTIF_EVT:
    case ESP_GAP_BLE_KEY_EVT:
    case ESP_GAP_BLE_PASSKEY_REQ_EVT:
    case ESP_GAP_BLE_NC_REQ_EVT:
        // handled by the stack with IO_CAP_NONE (Just Works pairing)
        break;
    default:
        break;
    }
}