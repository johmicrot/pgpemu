#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

#include "stats.h"

#include "log_tags.h"
#include "pgp_handshake_multi.h"
#include "pgp_led_handler.h"

static void stats_task(void *pvParameters);

static const char *KEY_RUNTIME_10MIN = "runtime10min";

static uint32_t runtime = 0;
static const uint32_t runtime_max = 500; // only count until about 3 days to avoid flash wear

void init_stats()
{
    xTaskCreate(stats_task, "stats_task", 2048, NULL, 4, NULL);
}

uint32_t stats_get_runtime()
{
    return 10 * runtime;
}

static uint32_t read_runtime()
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("stats", NVS_READONLY, &handle);
    if (err != ESP_OK)
    {
        if (err == ESP_ERR_NVS_NOT_FOUND)
        {
            ESP_LOGW(STATS_TAG, "runtime count initialized with 0");
            return 0;
        }
        ESP_LOGW(STATS_TAG, "%s nvs open failed: %s", __func__, esp_err_to_name(err));
        return UINT32_MAX; // error
    }

    uint32_t runtime = 0;
    err = nvs_get_u32(handle, KEY_RUNTIME_10MIN, &runtime);
    if (err != ESP_OK)
    {
        ESP_LOGW(STATS_TAG, "%s nvs read %s failed: %s", __func__, KEY_RUNTIME_10MIN, esp_err_to_name(err));

        nvs_close(handle);
        return 0;
    }

    nvs_close(handle);
    return runtime;
}

static void write_runtime(uint32_t runtime)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("stats", NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(STATS_TAG, "%s nvs open failed: %s", __func__, esp_err_to_name(err));
        return;
    }

    err = nvs_set_u32(handle, KEY_RUNTIME_10MIN, runtime);
    if (err != ESP_OK)
    {
        ESP_LOGE(STATS_TAG, "%s nvs write %s failed: %s", __func__, KEY_RUNTIME_10MIN, esp_err_to_name(err));
        nvs_close(handle);
        return;
    }

    nvs_commit(handle);
    nvs_close(handle);
}

static void stats_task(void *pvParameters)
{
    TickType_t previousWakeTime = xTaskGetTickCount();
    runtime = read_runtime();

    if (runtime == UINT32_MAX)
    {
        ESP_LOGE(STATS_TAG, "failed starting task");
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(STATS_TAG, "task start");

    // tick counter: write runtime to NVS every 40 ticks (40 * 15s = 10 min)
    // print session stats every 20 ticks (20 * 15s = 5 min)
    int tick = 0;
    const int runtime_write_interval = 40;
    const int stats_print_interval = 20;
    bool runtime_stopped = false;

    while (true)
    {
        vTaskDelayUntil(&previousWakeTime, 15000 / portTICK_PERIOD_MS);

        // check for stuck handshakes every 15 seconds
        check_stale_handshakes();

        tick++;

        // print session stats every 5 minutes if there's any activity
        if (tick % stats_print_interval == 0)
        {
            session_stats_t ss;
            get_session_stats(&ss);
            if (ss.caught || ss.fled || ss.spun || ss.errors)
            {
                ESP_LOGI(STATS_TAG, "Session: caught=%d, fled=%d, spun=%d, skipped=%d, conns=%d",
                         ss.caught, ss.fled, ss.spun, ss.pokemon_skipped,
                         get_active_connections());
            }
        }

        if (runtime_stopped)
            continue;

        if (tick >= runtime_write_interval)
        {
            tick = 0;

            if (runtime > runtime_max) {
                ESP_LOGI(STATS_TAG, "stopping runtime counting to avoid flash wear at count %d", runtime);
                runtime_stopped = true;
                continue;
            }

            runtime++;
            write_runtime(runtime);
            ESP_LOGD(STATS_TAG, "runtime counter now: %d min", 10 * runtime);
        }
    }
}