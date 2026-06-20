#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esp_gatt_defs.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_random.h" // esp_random(): split out of esp_system.h in ESP-IDF v5.x

#include "led_output.h"
#include "log_tags.h"
#include "pgp_autobutton.h"
#include "pgp_handshake_multi.h"
#include "pgp_led_handler.h"
#include "settings.h"

static const int led_duration_ms = 200;
static const int SPINS_TO_RECOVER = 3;

// per-connection state array
static conn_state_t conn_states[MAX_TRACKED_CONNECTIONS] = {0};

// global session stats (sum of all connections)
static session_stats_t session_stats = {0};

// --- connection state management ---

static conn_state_t *find_or_create_conn_state(uint16_t conn_id)
{
    client_state_t *client = get_client_state_entry(conn_id);
    if (!client)
        return NULL;

    uint8_t *mac = client->remote_bda;

    // find existing by MAC
    for (int i = 0; i < MAX_TRACKED_CONNECTIONS; i++)
    {
        if (conn_states[i].active && memcmp(conn_states[i].mac, mac, 6) == 0)
        {
            return &conn_states[i];
        }
    }

    // find empty slot
    for (int i = 0; i < MAX_TRACKED_CONNECTIONS; i++)
    {
        if (!conn_states[i].active)
        {
            memset(&conn_states[i], 0, sizeof(conn_state_t));
            memcpy(conn_states[i].mac, mac, 6);
            conn_states[i].active = true;
            return &conn_states[i];
        }
    }

    return NULL;
}

// --- public API ---

void get_session_stats(session_stats_t *out)
{
    // sum all connection stats
    memset(out, 0, sizeof(session_stats_t));
    for (int i = 0; i < MAX_TRACKED_CONNECTIONS; i++)
    {
        if (conn_states[i].active)
        {
            out->caught += conn_states[i].caught;
            out->fled += conn_states[i].fled;
            out->spun += conn_states[i].spun;
            out->errors += conn_states[i].errors;
            out->pokemon_skipped += conn_states[i].pokemon_skipped;
        }
    }
}

void reset_session_stats()
{
    for (int i = 0; i < MAX_TRACKED_CONNECTIONS; i++)
    {
        conn_states[i].caught = 0;
        conn_states[i].fled = 0;
        conn_states[i].spun = 0;
        conn_states[i].errors = 0;
        conn_states[i].pokemon_skipped = 0;
    }
}

conn_state_t *get_conn_states(int *count)
{
    *count = MAX_TRACKED_CONNECTIONS;
    return conn_states;
}

// --- main handler ---

void handle_led_notify_from_app(esp_gatt_if_t gatts_if, uint16_t conn_id, const uint8_t *buffer)
{
    int number_of_patterns = buffer[3] & 0x1f;
    int priority = (buffer[3] >> 5) & 0x7;

    ESP_LOGD(LEDHANDLER_TAG, "LED: Pattern count=%d, priority=%d", number_of_patterns, priority);

    // get per-connection state
    conn_state_t *cs = find_or_create_conn_state(conn_id);
    // cs can be NULL if MAC not available yet; proceed without per-conn tracking

    // total duration / 50 ms
    int pattern_duration = 0;
    int count_ballshake = 0;
    int count_red = 0;
    int count_green = 0;
    int count_blue = 0;
    int count_yellow = 0;
    int count_white = 0;
    int count_other = 0;
    int count_off = 0, count_notoff = 0;

    // 1 pattern = 3 bytes
    for (int i = 0; i < number_of_patterns; i++)
    {
        int p = 4 + 3 * i;
        const uint8_t *pat = &buffer[p];

        uint8_t duration = pat[0];
        uint8_t red = pat[1] & 0xf;
        uint8_t green = (pat[1] >> 4) & 0xf;
        uint8_t blue = pat[2] & 0xf;
        bool interpolate = (pat[2] & 0x80) != 0;
        char inter_ch = interpolate ? 'i' : ' ';
        bool vibration = (pat[2] & 0x70) != 0;
        char vib_ch = vibration ? 'v' : ' ';
        ESP_LOGD(LEDHANDLER_TAG, "*(%3d) #%x%x%x %c%c", duration, red, green, blue, vib_ch, inter_ch);

        pattern_duration += duration;

        if (!red && !green && !blue)
        {
            count_off++;
        }
        else
        {
            count_notoff++;

            if (i <= 3 * 3)
            {
                if (red && green && blue)
                {
                    count_ballshake++;
                }
            }

            if (red && !green && !blue)
                count_red++;
            else if (!red && green && !blue)
                count_green++;
            else if (!red && !green && blue)
                count_blue++;
            else if (red && green && !blue)
                count_yellow++;
            else if (red && green && blue)
                count_white++;
            else
                count_other++;
        }
    }

    ESP_LOGI(LEDHANDLER_TAG, "LED pattern total duration: %d ms, conn_id=%d, Event:", pattern_duration * 50, conn_id);

    const bool show_interactions = get_setting(&settings.led_interactions);
    bool press_button = false;
    bool is_pokestop_press = false; // for faster pokestop delay

    if (count_off && !count_notoff)
    {
        ESP_LOGD(LEDHANDLER_TAG, "Turn LEDs off.");
    }
    else if (count_white && count_white == count_notoff)
    {
        // only white -- bag is full
        ESP_LOGW(LEDHANDLER_TAG, "Can't spin Pokestop. Bag is full. (conn_id=%d)", conn_id);
        if (cs)
        {
            if (!cs->bag_full)
            {
                cs->bag_full = true;
                ESP_LOGW(LEDHANDLER_TAG, "conn_id=%d: Bag full, skipping Pokestops.", conn_id);
            }
        }
        show_rgb_event(true, false, false, 3 * led_duration_ms);
    }
    else if (count_red && count_off && count_red == count_notoff)
    {
        // blinking red -- pokeballs empty OR pokestop out of range
        // use context: if last event was a Pokemon encounter, probably no balls
        if (cs && cs->last_event == LAST_EVENT_POKEMON)
        {
            if (!cs->need_balls)
            {
                cs->need_balls = true;
                cs->spins_since_empty = 0;
                ESP_LOGW(LEDHANDLER_TAG, "conn_id=%d: No Pokeballs! Skipping Pokemon, prioritizing Pokestops.", conn_id);
            }
            else
            {
                ESP_LOGW(LEDHANDLER_TAG, "conn_id=%d: Still no Pokeballs.", conn_id);
            }
        }
        else
        {
            ESP_LOGW(LEDHANDLER_TAG, "Pokestop went out of range. (conn_id=%d)", conn_id);
        }
        show_rgb_event(true, false, false, 1 * led_duration_ms);
    }
    else if (count_red && !count_off && count_red == count_notoff)
    {
        // solid red -- box is full
        ESP_LOGW(LEDHANDLER_TAG, "Can't catch Pokemon. Box is full. (conn_id=%d)", conn_id);
        if (cs)
        {
            if (!cs->box_full)
            {
                cs->box_full = true;
                ESP_LOGW(LEDHANDLER_TAG, "conn_id=%d: Box full, skipping Pokemon.", conn_id);
            }
        }
        show_rgb_event(true, false, false, 3 * led_duration_ms);
    }
    else if (count_green && count_green == count_notoff)
    {
        // blinking green -- Pokemon in range
        if (cs) cs->last_event = LAST_EVENT_POKEMON;

        if (cs && cs->need_balls)
        {
            ESP_LOGI(LEDHANDLER_TAG, "Pokemon in range! (skipped, need balls) conn_id=%d", conn_id);
            if (cs) cs->pokemon_skipped++;
        }
        else if (cs && cs->box_full)
        {
            ESP_LOGI(LEDHANDLER_TAG, "Pokemon in range! (skipped, box full) conn_id=%d", conn_id);
            if (cs) cs->pokemon_skipped++;
        }
        else
        {
            ESP_LOGI(LEDHANDLER_TAG, "Pokemon in range!");
            if (get_setting(&settings.autocatch))
            {
                press_button = true;
            }
        }
    }
    else if (count_yellow && count_yellow == count_notoff)
    {
        // blinking yellow -- new Pokemon
        if (cs) cs->last_event = LAST_EVENT_POKEMON;

        if (cs && cs->need_balls)
        {
            ESP_LOGI(LEDHANDLER_TAG, "New Pokemon in range! (skipped, need balls) conn_id=%d", conn_id);
            if (cs) cs->pokemon_skipped++;
        }
        else if (cs && cs->box_full)
        {
            ESP_LOGI(LEDHANDLER_TAG, "New Pokemon in range! (skipped, box full) conn_id=%d", conn_id);
            if (cs) cs->pokemon_skipped++;
        }
        else
        {
            ESP_LOGI(LEDHANDLER_TAG, "New Pokemon in range!");
            press_button = true;
        }
    }
    else if (count_blue && count_blue == count_notoff)
    {
        // blinking blue -- Pokestop in range
        if (cs) cs->last_event = LAST_EVENT_POKESTOP;

        if (cs && cs->bag_full)
        {
            ESP_LOGI(LEDHANDLER_TAG, "Pokestop in range! (skipped, bag full) conn_id=%d", conn_id);
        }
        else
        {
            ESP_LOGI(LEDHANDLER_TAG, "Pokestop in range!");
            if (get_setting(&settings.autospin))
            {
                press_button = true;
                is_pokestop_press = true;
            }
        }
    }
    else if (count_ballshake)
    {
        if (count_blue && count_green)
        {
            if (show_interactions) {
                show_rgb_event(false, true, false, led_duration_ms); // green
            }
            ESP_LOGI(LEDHANDLER_TAG, "Caught Pokemon after %d ball shakes.", count_ballshake);
            if (cs)
            {
                cs->caught++;
                if (cs->need_balls)
                {
                    cs->need_balls = false;
                    ESP_LOGI(LEDHANDLER_TAG, "conn_id=%d: Caught one! Leaving need-balls mode.", conn_id);
                }
                // if we caught something, box isn't full anymore (we just used a slot, but
                // a catch means box wasn't full when we threw). Clear it to retry.
                cs->box_full = false;
            }
        }
        else if (count_red)
        {
            if (show_interactions) {
                show_rgb_event(true, false, true, led_duration_ms); // pink
            }
            ESP_LOGI(LEDHANDLER_TAG, "Pokemon fled after %d ball shakes.", count_ballshake);
            if (cs) cs->fled++;
        }
        else
        {
            ESP_LOGE(LEDHANDLER_TAG, "I don't know what the Pokemon did after %d ball shakes.", count_ballshake);
        }
    }
    else if (count_red && count_green && count_blue && !count_off)
    {
        if (show_interactions) {
            show_rgb_event(false, false, true, led_duration_ms); // blue
        }
        // blinking grb-grb...
        ESP_LOGI(LEDHANDLER_TAG, "Got items from Pokestop.");
        if (cs)
        {
            cs->spun++;
            // got items means bag wasn't full
            cs->bag_full = false;

            if (cs->need_balls)
            {
                cs->spins_since_empty++;
                if (cs->spins_since_empty >= SPINS_TO_RECOVER)
                {
                    cs->need_balls = false;
                    ESP_LOGI(LEDHANDLER_TAG, "conn_id=%d: Got %d spins, leaving need-balls mode.", conn_id, SPINS_TO_RECOVER);
                }
                else
                {
                    ESP_LOGI(LEDHANDLER_TAG, "conn_id=%d: Need-balls %d/%d spins to resume.", conn_id, cs->spins_since_empty, SPINS_TO_RECOVER);
                }
            }
        }
    }
    else
    {
        if (get_setting(&settings.autospin) || get_setting(&settings.autocatch))
        {
            ESP_LOGE(LEDHANDLER_TAG, "Unhandled Color pattern, pushing button in any case");
            if (cs) cs->errors++;
            press_button = true;
        }
        else
        {
            ESP_LOGE(LEDHANDLER_TAG, "Unhandled Color pattern");
        }
    }

    if (press_button)
    {
        int pattern_ms = pattern_duration * 50;

        int delay;
        if (is_pokestop_press)
        {
            // Pokestops always succeed, press quickly (200-600ms)
            delay = 200 + esp_random() % 401;
        }
        else
        {
            int delay_min = get_setting_uint16(&settings.button_delay_min);
            int delay_max = get_setting_uint16(&settings.button_delay_max);
            int delay_range = delay_max - delay_min;
            if (delay_range < 1) delay_range = 1;
            delay = delay_min + esp_random() % (delay_range + 1);
        }

        if (delay < pattern_ms)
        {
            ESP_LOGD(LEDHANDLER_TAG, "queueing push button after %d ms, conn_id=%d", delay, conn_id);

            button_queue_item_t item;
            item.gatts_if = gatts_if;
            item.conn_id = conn_id;
            item.delay = delay;
            xQueueSend(button_queue, &item, portMAX_DELAY);
        }
    }
}
