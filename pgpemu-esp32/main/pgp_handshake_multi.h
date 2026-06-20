#ifndef PGP_HANDSHAKE_MULTI_H
#define PGP_HANDSHAKE_MULTI_H

#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const size_t CERT_BUFFER_LEN = 378;

typedef struct
{
    // esp bt connection id
    uint16_t conn_id;
    int cert_state;
    bool has_reconnect_key;
    bool notify;

    // remote device address (for disconnecting stale handshakes)
    uint8_t remote_bda[6];

    uint8_t cert_buffer[378];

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

void dump_client_states();
void dump_client_connection_times();

void connection_start(uint16_t conn_id);
void connection_update(uint16_t conn_id);
void connection_stop(uint16_t conn_id);

void set_client_remote_bda(uint16_t conn_id, const uint8_t *bda);

// disconnect clients that have been stuck in handshake for too long
void check_stale_handshakes();

// instrumentation for diagnosing the controller connection-slot leak:
// tally lifetime connects and disconnects (by HCI reason code) so we can
// correlate the trigger when the 4th-connection slot stops being accepted.
void record_connect_event(void);
void record_disconnect_event(uint8_t reason);

#endif /* PGP_HANDSHAKE_MULTI_H */
