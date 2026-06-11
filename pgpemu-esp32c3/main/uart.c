#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "mbedtls/base64.h"

#include "uart.h"

#include "config_secrets.h"
#include "config_storage.h"
#include "log_tags.h"
#include "pgp_gap.h"
#include "pgp_gatts.h"
#include "pgp_handshake_multi.h"
#include "secrets.h"
#include "settings.h"
#include "stats.h"

#if CONFIG_IDF_TARGET_ESP32C3
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#else
#include "driver/uart.h"
static const uart_port_t EX_UART_NUM = UART_NUM_0;
static QueueHandle_t uart0_queue;
#endif

static const int BUF_SIZE = 1024;
static const int RD_BUF_SIZE = BUF_SIZE;

// scratchpad for reading/writing to nvs
static char tmp_clone_name[sizeof(PGP_CLONE_NAME)];
static uint8_t tmp_mac[sizeof(PGP_MAC)];
static uint8_t tmp_device_key[sizeof(PGP_DEVICE_KEY)];
static uint8_t tmp_blob[sizeof(PGP_BLOB)];

static void uart_event_task(void *pvParameters);
static void uart_secrets_handler();
static void uart_target_connections_handler();
static bool decode_to_buf(char targetType, uint8_t *inBuf, int inBytes);
static void uart_restart_command();
static void dispatch_command(uint8_t cmd);

// --- serial abstraction ---

static int serial_read(uint8_t *buf, int len, int timeout_ms)
{
#if CONFIG_IDF_TARGET_ESP32C3
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    while (xTaskGetTickCount() < deadline) {
        int n = read(STDIN_FILENO, buf, len);
        if (n > 0) return n;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return 0;
#else
    return uart_read_bytes(EX_UART_NUM, buf, len, timeout_ms / portTICK_PERIOD_MS);
#endif
}

static void serial_write(const void *buf, int len)
{
#if CONFIG_IDF_TARGET_ESP32C3
    write(STDOUT_FILENO, buf, len);
#else
    uart_write_bytes(EX_UART_NUM, buf, len);
#endif
}

void init_uart()
{
#if CONFIG_IDF_TARGET_ESP32C3
    // CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG sets up VFS stdin/stdout via polling.
    // serial_read/write use read()/write() on STDIN/STDOUT_FILENO — no driver needed.
    xTaskCreate(uart_event_task, "uart_event_task", 4096, NULL, 12, NULL);
#else
    /* Configure parameters of an UART driver,
     * communication pins and install the driver */
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .use_ref_tick = 0};

    uart_param_config(EX_UART_NUM, &uart_config);

    uart_set_pin(EX_UART_NUM, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(EX_UART_NUM, BUF_SIZE * 2, BUF_SIZE * 2, 20, &uart0_queue, 0);

    xTaskCreate(uart_event_task, "uart_event_task", 4096, NULL, 12, NULL);
#endif
}

static void dispatch_command(uint8_t cmd)
{
    if (cmd == 't')
    {
        dump_client_connection_times();
    }
    else if (cmd == 'C')
    {
        dump_client_states();
    }
    else if (cmd == 's')
    {
        if (!toggle_setting(&settings.autospin))
        {
            ESP_LOGE(UART_TAG, "failed!");
        }
        ESP_LOGI(UART_TAG, "autospin %s", get_setting(&settings.autospin) ? "on" : "off");
    }
    else if (cmd == 'c')
    {
        if (!toggle_setting(&settings.autocatch))
        {
            ESP_LOGE(UART_TAG, "failed!");
        }
        ESP_LOGI(UART_TAG, "autocatch %s", get_setting(&settings.autocatch) ? "on" : "off");
    }
    else if (cmd == 'p')
    {
        if (!toggle_setting(&settings.powerbank_ping))
        {
            ESP_LOGE(UART_TAG, "failed!");
        }
        ESP_LOGI(UART_TAG, "powerbank ping %s", get_setting(&settings.powerbank_ping) ? "on" : "off");
    }
    else if (cmd == 'i')
    {
        if (!toggle_setting(&settings.led_interactions))
        {
            ESP_LOGE(UART_TAG, "failed!");
        }
        ESP_LOGI(UART_TAG, "show led interactions %s", get_setting(&settings.led_interactions) ? "on" : "off");
    }
    else if (cmd == 'B')
    {
        if (!toggle_setting(&settings.use_button))
        {
            ESP_LOGE(UART_TAG, "failed!");
        }
        ESP_LOGI(UART_TAG, "input button %s", get_setting(&settings.use_button) ? "available" : "not available");
    }
    else if (cmd == 'O')
    {
        if (!toggle_setting(&settings.use_led))
        {
            ESP_LOGE(UART_TAG, "failed!");
        }
        ESP_LOGI(UART_TAG, "output led %s", get_setting(&settings.use_led) ? "available" : "not available");
    }
    else if (cmd == 'l')
    {
        if (!toggle_setting(&settings.verbose))
        {
            ESP_LOGE(UART_TAG, "failed!");
        }
        bool new_state = get_setting(&settings.verbose);
        if (new_state)
        {
            log_levels_max();
        }
        else
        {
            log_levels_min();
        }
        ESP_LOGI(UART_TAG, "verbose %s", new_state ? "on" : "off");
    }
    else if (cmd == 'A')
    {
        ESP_LOGI(UART_TAG, "starting advertising");
        pgp_advertise();
    }
    else if (cmd == 'a')
    {
        ESP_LOGI(UART_TAG, "stopping advertising");
        pgp_advertise_stop();
    }
    else if (cmd == 'S')
    {
        ESP_LOGI(UART_TAG, "saving configuration to nvs");
        bool ok = write_config_storage();
        if (ok)
        {
            ESP_LOGI(UART_TAG, "success!");
        }
    }
    else if (cmd == 'r')
    {
        ESP_LOGI(UART_TAG, "runtime: %d min", stats_get_runtime());
    }
    else if (cmd == 'R')
    {
        uart_restart_command();
    }
    else if (cmd == 'T')
    {
        char buf[1024];
        vTaskList(buf);
        ESP_LOGI(UART_TAG, "Task List:\nTask Name\tStatus\tPrio\tHWM\tTask\tAffinity\n%s", buf);
        ESP_LOGI(UART_TAG, "Heap free: %d bytes", esp_get_free_heap_size());
    }
    else if (cmd == 'X')
    {
        uart_secrets_handler();
    }
    else if (cmd == 'm')
    {
        uart_target_connections_handler();
    }
    else if (cmd == 'h' || cmd == '?')
    {
        ESP_LOGI(UART_TAG, "Device: %s", PGP_CLONE_NAME);
        ESP_LOGI(UART_TAG, "User Settings (lost on restart unless saved):");
        ESP_LOGI(UART_TAG, "- s - toggle PGP autospin");
        ESP_LOGI(UART_TAG, "- c - toggle PGP autocatch");
        ESP_LOGI(UART_TAG, "- p - toggle powerbank ping");
        ESP_LOGI(UART_TAG, "- i - toggle showing autospin/catch actions on LED");
        ESP_LOGI(UART_TAG, "- l - toggle verbose logging");
        ESP_LOGI(UART_TAG, "- m... - set maximum client connections (eg. 3 clients max. with 'm3', up to %d)", CONFIG_BT_ACL_CONNECTIONS);
        ESP_LOGI(UART_TAG, "- S - save user settings permanently");
        ESP_LOGI(UART_TAG, "Hardware Settings (only read at boot time, use 'S' to save):");
        ESP_LOGI(UART_TAG, "- B - toggle input button available");
        ESP_LOGI(UART_TAG, "- O - toggle output RGB LED available");
        ESP_LOGI(UART_TAG, "Commands:");
        ESP_LOGI(UART_TAG, "- h,? - help");
        ESP_LOGI(UART_TAG, "- X... - edit secrets mode (select eg. slot 2 with 'X2!')");
        ESP_LOGI(UART_TAG, "- A - start BT advertising");
        ESP_LOGI(UART_TAG, "- a - stop BT advertising");
        ESP_LOGI(UART_TAG, "- t - show BT connection times");
        ESP_LOGI(UART_TAG, "- C - show BT client states");
        ESP_LOGI(UART_TAG, "- r - show runtime counter");
        ESP_LOGI(UART_TAG, "- T - show FreeRTOS task list");
        ESP_LOGI(UART_TAG, "- R - restart");
    }
}

static void uart_event_task(void *pvParameters)
{
    uint8_t *dtmp = (uint8_t *)malloc(RD_BUF_SIZE);

#if CONFIG_IDF_TARGET_ESP32C3
    for (;;)
    {
        int len = serial_read(dtmp, 1, 60000);
        if (len > 0)
        {
            dispatch_command(dtmp[0]);
        }
    }
#else
    uart_event_t event;
    for (;;)
    {
        if (xQueueReceive(uart0_queue, (void *)&event, portMAX_DELAY))
        {
            bzero(dtmp, RD_BUF_SIZE);
            ESP_LOGD(UART_TAG, "uart[%d] event:", EX_UART_NUM);

            switch (event.type)
            {
            case UART_DATA:
                ESP_LOGD(UART_TAG, "[UART DATA]: %d bytes", event.size);
                uart_read_bytes(EX_UART_NUM, dtmp, event.size, portMAX_DELAY);
                dispatch_command(dtmp[0]);
                break;
            case UART_FIFO_OVF:
                ESP_LOGW(UART_TAG, "hw fifo overflow");
                uart_flush_input(EX_UART_NUM);
                xQueueReset(uart0_queue);
                break;
            case UART_BUFFER_FULL:
                ESP_LOGW(UART_TAG, "ring buffer full");
                uart_flush_input(EX_UART_NUM);
                xQueueReset(uart0_queue);
                break;
            case UART_BREAK:
                ESP_LOGI(UART_TAG, "uart rx break");
                break;
            case UART_PARITY_ERR:
                ESP_LOGI(UART_TAG, "uart parity error");
                break;
            case UART_FRAME_ERR:
                ESP_LOGI(UART_TAG, "uart frame error");
                break;
            default:
                ESP_LOGI(UART_TAG, "uart event type: %d", event.type);
                break;
            }
        }
    }
#endif

    free(dtmp);
    dtmp = NULL;
    vTaskDelete(NULL);
}

static void uart_secrets_handler()
{
    uint8_t buf[512];
    int pos = 0;

    serial_write("\n!\n", 3);
    fflush(stdout);

    uint8_t chosen_slot = 9;
    bool slot_chosen = false;

    char state = 0;
    bool isLineBreak = false;
    bool running = true;
    while (running)
    {
        int size = serial_read(buf + pos, 1, 10000);
        if (size != 1)
        {
            break;
        }
        isLineBreak = (*(buf + pos) == '\n' || *(buf + pos) == '\r');

        switch (state)
        {
        case 0:
            pos = 0;
            switch (buf[0])
            {
            case '\n':
            case '\r':
            case 'X':
                break;

            case '?':
            case 'h':
                ESP_LOGW(UART_TAG, "Secrets Mode");
                ESP_LOGI(UART_TAG, "User Commands:");
                ESP_LOGI(UART_TAG, "- h,? - help");
                ESP_LOGI(UART_TAG, "- q - leave secrets mode");
                ESP_LOGI(UART_TAG, "- 0-9 - select secrets slot");
                ESP_LOGI(UART_TAG, "- ! - activate selected slot and restart");
                ESP_LOGI(UART_TAG, "- l - list slots");
                ESP_LOGI(UART_TAG, "- C - clear slot");
                ESP_LOGI(UART_TAG, "- there are additional commands but they are for use in secrets_upload.py only!");
                break;

            case 'l':
                show_secrets_slots();
                break;

            case '!':
                if (!slot_chosen)
                {
                    ESP_LOGE(UART_TAG, "no slot chosen!");
                }
                else
                {
                    ESP_LOGW(UART_TAG, "SETTING SLOT=%d AND RESTARTING", chosen_slot);
                    if (set_chosen_device(chosen_slot))
                    {
                        if (write_config_storage())
                        {
                            uart_restart_command();
                        }
                        else
                        {
                            ESP_LOGE(UART_TAG, "failed writing to nvs");
                        }
                    }
                    else
                    {
                        ESP_LOGE(UART_TAG, "failed editing settings");
                    }
                }
                break;

            case 's':
            {
                uint32_t crc = get_secrets_crc32(tmp_mac, tmp_device_key, tmp_blob);
                ESP_LOGI(UART_TAG, "slot=tmp crc=%08x", crc);
                break;
            }

            case 'S':
                if (slot_chosen)
                {
                    if (read_secrets_id(chosen_slot, tmp_clone_name, tmp_mac, tmp_device_key, tmp_blob))
                    {
                        uint32_t crc = get_secrets_crc32(tmp_mac, tmp_device_key, tmp_blob);
                        ESP_LOGI(UART_TAG, "slot=%d crc=%08x", chosen_slot, crc);
                    }
                    else
                    {
                        ESP_LOGE(UART_TAG, "failed reading slot=%d", chosen_slot);
                    }
                }
                break;

            case '0':
            case '1':
            case '2':
            case '3':
            case '4':
            case '5':
            case '6':
            case '7':
            case '8':
            case '9':
                chosen_slot = buf[0] - '0';
                slot_chosen = true;
                ESP_LOGW(UART_TAG, "slot=%d", chosen_slot);
                break;

            case 'N':
            case 'M':
            case 'K':
            case 'B':
                state = buf[0];
                ESP_LOGW(UART_TAG, "set=%c", state);
                break;

            case 'C':
                if (slot_chosen)
                {
                    ESP_LOGW(UART_TAG, "clear=%d", delete_secrets_id(chosen_slot));
                }
                break;

            case 'W':
                if (slot_chosen)
                {
                    ESP_LOGW(UART_TAG, "write=%d", write_secrets_id(chosen_slot, tmp_clone_name, tmp_mac, tmp_device_key, tmp_blob));
                }
                break;

            case 'q':
            default:
                if (buf[0] != 'q')
                {
                    ESP_LOGE(UART_TAG, "invalid command '%c'", buf[0]);
                }
                running = false;
            }
            fflush(stdout);
            break;

        case 'N':
            if (pos >= (sizeof(PGP_CLONE_NAME) - 1))
            {
                ESP_LOGE(UART_TAG, "name too long");
                running = false;
            }
            else if (isLineBreak)
            {
                ESP_LOGW(UART_TAG, "N=[OK]");
                buf[pos] = 0;
                memcpy(tmp_clone_name, buf, pos + 1);
                state = 0;
                pos = 0;
            }
            else
            {
                pos++;
            }
            break;

        case 'M':
        case 'K':
        case 'B':
            if (pos >= (sizeof(buf) - 1))
            {
                ESP_LOGE(UART_TAG, "data too long");
                running = false;
            }
            else if (isLineBreak)
            {
                if (decode_to_buf(state, buf, pos))
                {
                    ESP_LOGW(UART_TAG, "%c=[OK]", state);
                }
                else
                {
                    ESP_LOGW(UART_TAG, "%c=[FAIL]", state);
                }
                state = 0;
                pos = 0;
            }
            else
            {
                pos++;
            }
            break;

        default:
            ESP_LOGE(UART_TAG, "invalid state");
            running = false;
        }
    }

    serial_write("\nX\n", 3);
    fflush(stdout);
}

static bool decode_to_buf(char targetType, uint8_t *inBuf, int inBytes)
{
    int len;
    uint8_t *outBuf;

    switch (targetType)
    {
    case 'M':
        outBuf = tmp_mac;
        len = sizeof(tmp_mac);
        break;

    case 'K':
        outBuf = tmp_device_key;
        len = sizeof(tmp_device_key);
        break;

    case 'B':
        outBuf = tmp_blob;
        len = sizeof(tmp_blob);
        break;

    default:
        ESP_LOGE(UART_TAG, "invalid targetType=%c", targetType);
        return false;
    }

    size_t writtenLen = 0;
    int res = mbedtls_base64_decode(outBuf, len, &writtenLen, inBuf, inBytes);

    if (res != 0)
    {
        ESP_LOGE(UART_TAG, "mbedtls_base64_decode returned %d", res);
        return false;
    }

    if (writtenLen != len)
    {
        ESP_LOGE(UART_TAG, "wrong writtenLen! inBytes=%d -base64-> wanted=%d, got=%d", inBytes, len, writtenLen);
        return false;
    }

    return true;
}

static void uart_restart_command()
{
    ESP_LOGI(UART_TAG, "restarting");
    fflush(stdout);
    esp_restart();
}

static void uart_target_connections_handler()
{
    uint8_t buf;
    int size = serial_read(&buf, 1, 10000);
    if (size != 1)
    {
        ESP_LOGE(UART_TAG, "[m]aximum active connections setting timeout");
        return;
    }
    else if (buf < '1' || buf > '9')
    {
        ESP_LOGE(UART_TAG, "only ascii numbers 1-%d are allowed", CONFIG_BT_ACL_CONNECTIONS);
        return;
    }

    int new_value = buf - '0';
    if (new_value < 1 || new_value > CONFIG_BT_ACL_CONNECTIONS)
    {
        ESP_LOGE(UART_TAG, "out of range: 1-%d", CONFIG_BT_ACL_CONNECTIONS);
        return;
    }

    if (set_setting_uint8(&settings.target_active_connections, new_value))
    {
        ESP_LOGI(UART_TAG, "target_active_connections now %d (press 'S' to save permanently)", new_value);
    }
    else
    {
        ESP_LOGE(UART_TAG, "failed editing setting");
    }
}
