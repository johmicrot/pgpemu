#include <string.h>

#include "esp_log.h"
#include "esp_gap_ble_api.h"

#include "pgp_handshake_multi.h"

#include "led_output.h"
#include "log_tags.h"

static int active_connections = 0;

#define MAX_CONNECTIONS CONFIG_BT_ACL_CONNECTIONS

// map which cert_states index corresponds to which conn_id
static uint16_t conn_id_map[MAX_CONNECTIONS] = {0};

// keep track of handshake state per connection
static client_state_t client_states[MAX_CONNECTIONS] = {0};

// instrumentation: lifetime connect/disconnect tally + HCI disconnect-reason
// histogram, for diagnosing the controller connection-slot leak.
static uint32_t total_connects = 0;
static uint32_t total_disconnects = 0;
static uint32_t disconnect_reason_counts[256] = {0};

void init_handshake_multi()
{
    memset(conn_id_map, 0xff, sizeof(conn_id_map));
}

int get_active_connections()
{
    return active_connections;
}

client_state_t *get_client_state_entry(uint16_t conn_id)
{
    for (int i = 0; i < MAX_CONNECTIONS; i++)
    {
        if (conn_id_map[i] == conn_id)
        {
            return &client_states[i];
        }
    }

    return NULL;
}

client_state_t *get_or_create_client_state_entry(uint16_t conn_id)
{
    // check if it exists
    for (int i = 0; i < MAX_CONNECTIONS; i++)
    {
        if (conn_id_map[i] == conn_id)
        {
            return &client_states[i];
        }
    }

    // look for an empty slot
    for (int i = 0; i < MAX_CONNECTIONS; i++)
    {
        if (conn_id_map[i] == 0xffff)
        {
            conn_id_map[i] = conn_id;

            // set default values
            memset(&client_states[i], 0, sizeof(client_state_t));
            client_states[i].conn_id = conn_id;
            // handshake_start is set when the real handshake begins (in pgp_handshake.c),
            // not when the slot is created. this lets the phone spend time on the
            // pairing dialog without triggering the stale-handshake watchdog.

            return &client_states[i];
        }
    }

    return NULL;
}

static void delete_client_state_entry(client_state_t *entry)
{
    // delete mapping
    for (int i = 0; i < MAX_CONNECTIONS; i++)
    {
        if (conn_id_map[i] == entry->conn_id)
        {
            conn_id_map[i] = 0xffff;
        }
    }

    // zero out entry
    memset(entry, 0, sizeof(client_state_t));
}

int get_cert_state(uint16_t conn_id)
{
    client_state_t *entry = get_client_state_entry(conn_id);
    if (!entry) {
        ESP_LOGE(HANDSHAKE_TAG, "get_cert_state: conn_id %d unknown", conn_id);
        return 0;
    }
    return entry->cert_state;
}

void connection_start(uint16_t conn_id)
{
    active_connections++;

    client_state_t *entry = get_client_state_entry(conn_id);
    if (!entry)
    {
        ESP_LOGE(HANDSHAKE_TAG, "connection_start: conn_id %d unknown", conn_id);
        return;
    }
    if (active_connections == 1)
    {
        // turn leds off
        show_rgb_event(false, false, false, 0);
    }

    entry->conn_id = conn_id;
    entry->connection_start = xTaskGetTickCount();

    ESP_LOGI(HANDSHAKE_TAG, "conn_id=%d connected, active_connections=%d, handshake_duration=%d ms",
             conn_id, active_connections,
             pdTICKS_TO_MS(entry->connection_start - entry->handshake_start));
}

void connection_update(uint16_t conn_id)
{
    client_state_t *entry = get_client_state_entry(conn_id);
    if (!entry)
    {
        ESP_LOGE(HANDSHAKE_TAG, "connection_update: conn_id %d unknown", conn_id);
        return;
    }
    entry->reconnection_at = xTaskGetTickCount();
}

void connection_stop(uint16_t conn_id)
{
    client_state_t *entry = get_client_state_entry(conn_id);
    if (!entry)
    {
        ESP_LOGE(HANDSHAKE_TAG, "connection_stop: conn_id %d unknown", conn_id);
        return;
    }

    // only decrement if connection_start() was called (handshake completed)
    if (entry->connection_start != 0)
    {
        active_connections--;
        if (active_connections < 0)
        {
            ESP_LOGE(HANDSHAKE_TAG, "we counted connections wrong!");
            active_connections = 0;
        }

        entry->connection_end = xTaskGetTickCount();
        ESP_LOGI(HANDSHAKE_TAG, "conn_id=%d was connected for %d ms", conn_id,
                 pdTICKS_TO_MS(entry->connection_end - entry->connection_start));
    }
    else
    {
        ESP_LOGW(HANDSHAKE_TAG, "conn_id=%d disconnected before handshake completed", conn_id);
    }

    if (active_connections == 0)
    {
        // show blue as long as nobody is connected
        show_rgb_event(false, false, true, 0);
    }

    entry->cert_state = 0;
    delete_client_state_entry(entry);
}

void set_client_remote_bda(uint16_t conn_id, const uint8_t *bda)
{
    client_state_t *entry = get_client_state_entry(conn_id);
    if (entry)
    {
        memcpy(entry->remote_bda, bda, 6);
    }
}

#define HANDSHAKE_TIMEOUT_MS 30000

void record_connect_event(void)
{
    total_connects++;
}

void record_disconnect_event(uint8_t reason)
{
    total_disconnects++;
    disconnect_reason_counts[reason]++;
}

void check_stale_handshakes()
{
    TickType_t now = xTaskGetTickCount();

    for (int i = 0; i < MAX_CONNECTIONS; i++)
    {
        if (conn_id_map[i] == 0xffff)
            continue;

        client_state_t *entry = &client_states[i];

        // cert_state 6 means handshake is complete
        if (entry->cert_state >= 6)
            continue;

        if (entry->handshake_start == 0)
            continue;

        TickType_t elapsed = pdTICKS_TO_MS(now - entry->handshake_start);
        if (elapsed > HANDSHAKE_TIMEOUT_MS)
        {
            ESP_LOGW(HANDSHAKE_TAG, "dropping stale handshake conn_id=%d (stuck %d ms in state %d)",
                     entry->conn_id, (int)elapsed, entry->cert_state);
            esp_ble_gap_disconnect(entry->remote_bda);
        }
    }
}

static void dump_client_state(int idx, client_state_t *entry)
{
    ESP_LOGI(HANDSHAKE_TAG, "%d: conn_id=%d, cert_state=%d, recon_key=%d, notify=%d",
             idx, entry->conn_id, entry->cert_state, entry->has_reconnect_key, entry->notify);
    ESP_LOGI(HANDSHAKE_TAG, "timestamps: hs=%d, rc=%d, cs=%d, ce=%d",
             entry->handshake_start, entry->reconnection_at,
             entry->connection_start, entry->connection_end);

    ESP_LOGI(HANDSHAKE_TAG, "keys:");
    ESP_LOG_BUFFER_HEX(HANDSHAKE_TAG, entry->state_0_nonce, sizeof(entry->state_0_nonce));
    ESP_LOG_BUFFER_HEX(HANDSHAKE_TAG, entry->the_challenge, sizeof(entry->the_challenge));
    ESP_LOG_BUFFER_HEX(HANDSHAKE_TAG, entry->main_nonce, sizeof(entry->main_nonce));
    ESP_LOG_BUFFER_HEX(HANDSHAKE_TAG, entry->outer_nonce, sizeof(entry->outer_nonce));
    ESP_LOG_BUFFER_HEX(HANDSHAKE_TAG, entry->session_key, sizeof(entry->session_key));
    ESP_LOG_BUFFER_HEX(HANDSHAKE_TAG, entry->reconnect_challenge, sizeof(entry->reconnect_challenge));
}

void dump_client_states()
{
    ESP_LOGI(HANDSHAKE_TAG, "active_connections: %d", active_connections);
    ESP_LOGI(HANDSHAKE_TAG, "conn_id_map:");
    for (int i = 0; i < MAX_CONNECTIONS; i++)
    {
        ESP_LOGI(HANDSHAKE_TAG, "%d: %04x", i, conn_id_map[i]);
    }

    ESP_LOGI(HANDSHAKE_TAG, "client_states:");
    for (int i = 0; i < MAX_CONNECTIONS; i++)
    {
        dump_client_state(i, &client_states[i]);
    }

    // leak diagnostics: if total_connects - total_disconnects ever climbs above
    // the host's active_connections, the controller is holding phantom links.
    ESP_LOGI(HANDSHAKE_TAG, "lifetime: connects=%d disconnects=%d (net=%d)",
             total_connects, total_disconnects,
             (int)total_connects - (int)total_disconnects);
    ESP_LOGI(HANDSHAKE_TAG, "disconnect reasons (HCI code: count):");
    for (int r = 0; r < 256; r++)
    {
        if (disconnect_reason_counts[r])
        {
            ESP_LOGI(HANDSHAKE_TAG, "  0x%02x: %d", r, disconnect_reason_counts[r]);
        }
    }
}

void dump_client_connection_times()
{
    ESP_LOGI(HANDSHAKE_TAG, "active_connections: %d", active_connections);

    TickType_t now = xTaskGetTickCount();

    for (int i = 0; i < MAX_CONNECTIONS; i++)
    {
        client_state_t *entry = &client_states[i];
        if (entry->connection_start)
        {
            ESP_LOGI(HANDSHAKE_TAG, "- conn_id=%d connected for %d ms",
                     entry->conn_id,
                     pdTICKS_TO_MS(now - entry->connection_start));
        }
    }
}