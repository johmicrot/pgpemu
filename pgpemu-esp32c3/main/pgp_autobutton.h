#ifndef PGP_AUTOBUTTON_H
#define PGP_AUTOBUTTON_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_gatt_defs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

typedef struct
{
    // which session does this belong to
    esp_gatt_if_t gatts_if;
    uint16_t conn_id;

    // connection-instance generation, to detect conn_id reuse before firing
    uint32_t generation;

    // delay (ms) after which the button press should fire
    int delay;
} button_queue_item_t;

bool init_autobutton();

// queue a button press for a connection, to fire after `delay` ms. non-blocking
// and safe to call from the BT host callback; drops (with a log) if the queue is
// full so the BT stack never blocks.
void autobutton_enqueue(esp_gatt_if_t gatts_if, uint16_t conn_id, int delay);

// drop any pending button press for a connection (called on disconnect)
void autobutton_clear_conn(uint16_t conn_id);

#endif /* PGP_AUTOBUTTON_H */
