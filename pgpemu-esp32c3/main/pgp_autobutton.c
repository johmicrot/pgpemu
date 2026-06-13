#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esp_system.h"
#include "esp_log.h"
#include "esp_bt.h"
#include "esp_gatts_api.h"

#include "pgp_autobutton.h"

#include "log_tags.h"
#include "pgp_gatts.h"
#include "pgp_handshake_multi.h"

// one pending press slot per possible connection
#define MAX_PENDING CONFIG_BT_ACL_CONNECTIONS
// cap the scheduler's idle wait so it re-checks deadlines responsively
#define SCHED_MAX_WAIT_MS 1000

typedef struct
{
    bool in_use;
    esp_gatt_if_t gatts_if;
    uint16_t conn_id;
    uint32_t generation; // connection instance this press belongs to
    TickType_t deadline; // absolute tick at which to fire the press
} pending_press_t;

static QueueHandle_t button_queue;

// Owned by autobutton_task. autobutton_clear_conn() may also clear in_use from
// the BT host task; that race is harmless because fire_press() re-checks that
// the connection still exists before sending.
static pending_press_t pending[MAX_PENDING];

static void autobutton_task(void *pvParameters);

bool init_autobutton()
{
    button_queue = xQueueCreate(10, sizeof(button_queue_item_t));
    if (button_queue == 0)
    {
        ESP_LOGE(BUTTON_TASK_TAG, "%s creating button queue failed", __func__);
        return false;
    }

    xTaskCreate(autobutton_task, "autobutton_task", 3072, NULL, 11, NULL);

    return true;
}

void autobutton_enqueue(esp_gatt_if_t gatts_if, uint16_t conn_id, int delay)
{
    if (!button_queue)
    {
        return;
    }

    button_queue_item_t item = {
        .gatts_if = gatts_if,
        .conn_id = conn_id,
        .generation = get_conn_generation(conn_id),
        .delay = delay,
    };

    // non-blocking: never stall the BT host task if the queue ever backs up
    if (xQueueSend(button_queue, &item, 0) != pdTRUE)
    {
        ESP_LOGW(BUTTON_TASK_TAG, "button queue full, dropping press for conn_id=%d", conn_id);
    }
}

void autobutton_clear_conn(uint16_t conn_id)
{
    for (int i = 0; i < MAX_PENDING; i++)
    {
        if (pending[i].in_use && pending[i].conn_id == conn_id)
        {
            pending[i].in_use = false;
        }
    }
}

// find this connection's pending slot, or a free one, or NULL if all are taken
static pending_press_t *slot_for_conn(uint16_t conn_id)
{
    for (int i = 0; i < MAX_PENDING; i++)
    {
        if (pending[i].in_use && pending[i].conn_id == conn_id)
        {
            return &pending[i];
        }
    }
    for (int i = 0; i < MAX_PENDING; i++)
    {
        if (!pending[i].in_use)
        {
            return &pending[i];
        }
    }
    return NULL;
}

static void ingest(const button_queue_item_t *item)
{
    pending_press_t *slot = slot_for_conn(item->conn_id);
    if (!slot)
    {
        ESP_LOGW(BUTTON_TASK_TAG, "no free pending slot, dropping press for conn_id=%d", item->conn_id);
        return;
    }
    // a newer trigger for the same connection replaces the older pending one.
    // fill all fields first, then publish `in_use` last with a compiler barrier:
    // autobutton_clear_conn() may run in the BT task and must never observe a
    // slot marked in_use before conn_id/generation are valid.
    slot->gatts_if = item->gatts_if;
    slot->conn_id = item->conn_id;
    slot->generation = item->generation;
    slot->deadline = xTaskGetTickCount() + pdMS_TO_TICKS(item->delay);
    __asm__ volatile("" ::: "memory");
    slot->in_use = true;
}

static void fire_press(pending_press_t *p)
{
    // defend against conn_id reuse: only press if the SAME connection instance
    // is still up. a disconnect+reconnect that recycles conn_id gets a new
    // generation, so a stale press is dropped instead of hitting a new phone.
    if (get_conn_generation(p->conn_id) != p->generation)
    {
        ESP_LOGW(BUTTON_TASK_TAG, "skip press: conn_id=%d gen mismatch (stale)", p->conn_id);
        return;
    }

    // according to u/EeveesGalore's docs (https://i.imgur.com/7oWjMNu.png) button is sampled every 50 ms
    // byte 0 = samples0,1 (2=LSBit)
    // byte 1 = samples2-9 (10=LSBit)
    // randomize at which sample the button press starts and ends (min. diff 200 ms)
    int press_start = esp_random() % 6; // start at sample 0-5
    int press_last = press_start + 4 + esp_random() % (10 - press_start - 4);
    //               ^--min value--^                  ^-min distance to 10-^
    int press_duration = press_last - press_start + 1;

    // set bits where the button is pressed
    uint16_t button_pattern = 0;
    for (int i = 0; i < 10; i++)
    {
        button_pattern <<= 1; // this gets shifted 10 times total
        if (i >= press_start && i <= press_last)
        {
            button_pattern |= 1; // button is pressed
        }
    }
    button_pattern &= 0x03ff; // just to be safe

    // make little endian byte array for sending
    uint8_t notify_data[2] = {
        (button_pattern >> 8) & 0x03,
        button_pattern & 0xff};

    ESP_LOGI(BUTTON_TASK_TAG, "pressing button duration=%d ms, conn_id=%d", press_duration * 50, p->conn_id);

    esp_err_t err = esp_ble_gatts_send_indicate(p->gatts_if,
                                                p->conn_id,
                                                led_button_handle_table[IDX_CHAR_BUTTON_VAL],
                                                sizeof(notify_data), notify_data, false);
    if (err != ESP_OK)
    {
        ESP_LOGW(BUTTON_TASK_TAG, "send_indicate failed: %d conn_id=%d", err, p->conn_id);
    }
}

static void autobutton_task(void *pvParameters)
{
    button_queue_item_t item;

    ESP_LOGI(BUTTON_TASK_TAG, "task start");

    while (1)
    {
        // find the earliest pending deadline (signed diff handles tick wrap)
        TickType_t now = xTaskGetTickCount();
        bool have_pending = false;
        TickType_t earliest = 0;
        for (int i = 0; i < MAX_PENDING; i++)
        {
            if (pending[i].in_use && (!have_pending || (int32_t)(pending[i].deadline - earliest) < 0))
            {
                earliest = pending[i].deadline;
                have_pending = true;
            }
        }

        // block until the earliest deadline, or until a new item arrives
        TickType_t wait;
        if (!have_pending)
        {
            wait = portMAX_DELAY;
        }
        else
        {
            int32_t diff = (int32_t)(earliest - now);
            if (diff <= 0)
            {
                wait = 0;
            }
            else
            {
                wait = (TickType_t)diff;
                TickType_t cap = pdMS_TO_TICKS(SCHED_MAX_WAIT_MS);
                if (wait > cap)
                {
                    wait = cap;
                }
            }
        }

        if (xQueueReceive(button_queue, &item, wait) == pdTRUE)
        {
            ingest(&item);
            // drain the rest of a burst without blocking, so e.g. 4 phones'
            // presses are all scheduled in this one wake-up
            while (xQueueReceive(button_queue, &item, 0) == pdTRUE)
            {
                ingest(&item);
            }
        }

        // fire every press whose deadline has passed. because deadlines are
        // absolute, multiple connections' delays overlap instead of serializing.
        now = xTaskGetTickCount();
        for (int i = 0; i < MAX_PENDING; i++)
        {
            if (pending[i].in_use && (int32_t)(pending[i].deadline - now) <= 0)
            {
                fire_press(&pending[i]);
                pending[i].in_use = false;
            }
        }
    }

    vTaskDelete(NULL);
}
