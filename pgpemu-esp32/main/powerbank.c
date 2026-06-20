#include "powerbank.h"
#include "log_tags.h"
#include "settings.h"
#include "wifi.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"

static void powerbank_task(void *pvParameters);

void init_powerbank()
{
    xTaskCreate(powerbank_task, "powerbank_task", 4096, NULL, 5, NULL);
}

static void powerbank_task(void *pvParameters)
{
    TickType_t previousWakeTime = xTaskGetTickCount();

    ESP_LOGI(POWERBANK_TASK_TAG, "task start");

    // to avoid spamming early boot log
    vTaskDelayUntil(&previousWakeTime, 2000 / portTICK_PERIOD_MS);

    bool wifi_inited = false;
    bool ok;
    while (1)
    {
        if (get_setting(&settings.powerbank_ping))
        {
            if (!wifi_inited)
            {
                wifi_inited = true;
                init_wifi();
            }

            ok = wifi_start();
            if (ok)
            {
                // actively scan for APs to draw real current (~100-150mA)
                // this keeps most powerbanks from turning off
                wifi_scan_start();
                wifi_stop();
                ESP_LOGI(POWERBANK_TASK_TAG, "scan done");
            }
            else
            {
                ESP_LOGE(POWERBANK_TASK_TAG, "wifi start failed");
            }
        }

        vTaskDelayUntil(&previousWakeTime, 15000 / portTICK_PERIOD_MS);
    }

    vTaskDelete(NULL);
}