#ifndef PGP_LED_HANDLER_H
#define PGP_LED_HANDLER_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_gatt_defs.h"

#define MAX_TRACKED_CONNECTIONS 4

// what kind of event was last seen on a connection
typedef enum {
    LAST_EVENT_NONE = 0,
    LAST_EVENT_POKEMON,    // green or yellow blink
    LAST_EVENT_POKESTOP,   // blue blink
} last_event_t;

// per-connection state tracked by MAC address
typedef struct {
    uint8_t mac[6];
    bool active;

    // inventory state
    bool need_balls;
    bool box_full;
    bool bag_full;
    int spins_since_empty;

    // for context-aware red blink detection
    last_event_t last_event;

    // per-connection stats
    uint32_t caught;
    uint32_t fled;
    uint32_t spun;
    uint32_t pokemon_skipped;
    uint32_t errors;
} conn_state_t;

// global session totals
typedef struct {
    uint32_t caught;
    uint32_t fled;
    uint32_t spun;
    uint32_t errors;
    uint32_t pokemon_skipped;
} session_stats_t;

void handle_led_notify_from_app(esp_gatt_if_t gatts_if, uint16_t conn_id, const uint8_t *buffer);

void get_session_stats(session_stats_t *out);
void reset_session_stats();

// get per-connection state for display (returns NULL if not found)
conn_state_t *get_conn_states(int *count);

#endif /* PGP_LED_HANDLER_H */
