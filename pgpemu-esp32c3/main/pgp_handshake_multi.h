#ifndef PGP_HANDSHAKE_MULTI_H
#define PGP_HANDSHAKE_MULTI_H

#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_gatt_defs.h"

static const size_t CERT_BUFFER_LEN = 378;

// max size of a reassembled (long/prepared) write, per connection
#define PREPARE_BUF_MAX_SIZE 1024

typedef struct
{
    // esp bt connection id
    uint16_t conn_id;
    int cert_state;
    // TODO: we probably need to save the remote mac address so that we associate a reconnecting client with its previous client state
    bool has_reconnect_key;
    bool notify;

    // negotiated ATT MTU for this connection (23 until ESP_GATTS_MTU_EVT)
    uint16_t mtu;

    // monotonically increasing id for this physical connection instance.
    // used to tell two connections apart even when conn_id is reused.
    uint32_t generation;

    // per-connection response payload served to SFIDA_TO_CENTRAL reads.
    // cert_buffer_len marks how many bytes are currently valid.
    uint8_t cert_buffer[378];
    uint16_t cert_buffer_len;

    // per-connection reassembly buffer for prepared (long) writes. inline so a
    // mid-prepare disconnect cannot leak (the entry memset clears it).
    uint8_t prepare_buf[PREPARE_BUF_MAX_SIZE];
    int prepare_len;
    uint16_t prepare_handle;

    uint8_t state_0_nonce[16];

    uint8_t the_challenge[16];
    uint8_t main_nonce[16];
    uint8_t outer_nonce[16];

    uint8_t session_key[16];
    uint8_t reconnect_challenge[32];

    TickType_t handshake_start, reconnection_at, connection_start, connection_end;
} client_state_t;

void init_handshake_multi();

int get_active_connections();

// returns NULL when conn_id unknown
client_state_t *get_client_state_entry(uint16_t conn_id);
// returns NULL only if conn_id unknown and max connections reached
client_state_t *get_or_create_client_state_entry(uint16_t conn_id);

int get_cert_state(uint16_t conn_id);

// per-connection cert response buffer (served from ESP_GATTS_READ_EVT).
// returns NULL when conn_id unknown.
const uint8_t *pgp_get_cert_buffer(uint16_t conn_id);
uint16_t pgp_get_cert_buffer_len(uint16_t conn_id);

// store the negotiated ATT MTU for a connection
void set_conn_mtu(uint16_t conn_id, uint16_t mtu);

// generation id of the current connection instance for conn_id, or 0 if unknown.
// lets a deferred action (e.g. an auto-button press) verify the connection it
// was queued for is still the same one, defending against conn_id reuse.
uint32_t get_conn_generation(uint16_t conn_id);

void dump_client_states();
void dump_client_connection_times();

void connection_start(uint16_t conn_id);
void connection_update(uint16_t conn_id);
void connection_stop(uint16_t conn_id);

#endif /* PGP_HANDSHAKE_MULTI_H */
