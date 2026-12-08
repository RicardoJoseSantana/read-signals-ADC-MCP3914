#include "UART.h"
#include "SENSOR_VEL.h"

#include <stdio.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define UART_PORT UART_NUM_0
#define UART_BAUD_RATE 921600
#define UART_RX_BUFFER_SIZE 256
#define UART_TX_BUFFER_SIZE 1024
#define UART_COMMAND_MAX_LENGTH 128
#define UART_SAMPLE_QUEUE_LENGTH 64
#define UART_VEL_TX_INTERVAL_MS 50U
#define UART_VEL_TX_INTERVAL_US ((uint64_t)UART_VEL_TX_INTERVAL_MS * 1000ULL)

static const char *TAG = "UART_COMM";
static QueueHandle_t sample_queue;
static SemaphoreHandle_t stream_mutex;
static uart_command_handler_t command_handler;
static bool stream_enabled;

static bool send_velocity_frame(char *vel_line, size_t vel_line_size,
                                uint64_t timestamp_us, float speed_rpm,
                                float speed_rad_s, uint32_t speed_rejected)
{
    int vel_length = snprintf(vel_line, vel_line_size,
                              "V,%llu,%.2f,%.3f,%lu\n",
                              (unsigned long long)timestamp_us,
                              speed_rpm,
                              speed_rad_s,
                              (unsigned long)speed_rejected);
    if (vel_length <= 0 || vel_length >= (int)vel_line_size) {
        ESP_LOGE(TAG, "No se pudo formatear una muestra de velocidad");
        return false;
    }

    int vel_written = uart_write_bytes(UART_PORT, vel_line, vel_length);
    if (vel_written != vel_length) {
        ESP_LOGE(TAG, "Transmisión UART de velocidad incompleta (%d/%d)",
                 vel_written, vel_length);
        return false;
    }
    return true;
}

static void uart_tx_task(void *arg)
{
    (void)arg;
    uart_sample_t sample;
    char line[96];
    char vel_line[64];
    uint64_t last_vel_tx_us = 0;

    while (true) {
        if (xQueueReceive(sample_queue, &sample,
                          pdMS_TO_TICKS(UART_VEL_TX_INTERVAL_MS)) != pdTRUE) {
            const uint64_t now_us = (uint64_t)esp_timer_get_time();
            const uint64_t last_sync_us = VELOCIDAD_GET_LAST_UPDATE_US();

            // Si el ADC no ha actualizado la velocidad (STOP o sin respuesta de DRDY),
            // se mide de forma independiente en el núcleo 1 cada 50 ms.
            if (last_sync_us == 0 ||
                now_us < last_sync_us ||
                (now_us - last_sync_us) >= UART_VEL_TX_INTERVAL_US) {
                vel_muestra_t vel = {0};
                VELOCIDAD_ACTUALIZAR(now_us, &vel);

                if (uart_comm_stream_enabled()) {
                    if (send_velocity_frame(vel_line, sizeof(vel_line), now_us,
                                            vel.rpm, vel.rad_s,
                                            VELOCIDAD_GET_RECHAZADOS())) {
                        last_vel_tx_us = now_us;
                    }
                } else {
                    last_vel_tx_us = 0;
                }
            } else if (!uart_comm_stream_enabled()) {
                last_vel_tx_us = 0;
            }
            continue;
        }
        if (!uart_comm_stream_enabled()) {
            last_vel_tx_us = 0;
            continue;
        }

        int length = snprintf(line, sizeof(line), "S,%llu,%ld,%ld,%ld,%ld,%ld,%ld\n",
                              (unsigned long long)sample.timestamp_us,
                              (long)sample.raw[0],
                              (long)sample.raw[1],
                              (long)sample.raw[2],
                              (long)sample.raw[3],
                              (long)sample.raw[4],
                              (long)sample.raw[5]);
        if (length <= 0 || length >= (int)sizeof(line)) {
            ESP_LOGE(TAG, "No se pudo formatear una muestra del ADC");
            continue;
        }

        int written = uart_write_bytes(UART_PORT, line, length);
        if (written != length) {
            ESP_LOGE(TAG, "Transmisión UART incompleta (%d/%d)", written, length);
        }

        if (last_vel_tx_us == 0 ||
            sample.timestamp_us < last_vel_tx_us ||
            (sample.timestamp_us - last_vel_tx_us) >= UART_VEL_TX_INTERVAL_US) {
            if (send_velocity_frame(vel_line, sizeof(vel_line),
                                    sample.timestamp_us,
                                    sample.speed_rpm,
                                    sample.speed_rad_s,
                                    sample.speed_rejected)) {
                last_vel_tx_us = sample.timestamp_us;
            }
        }
    }
}

static void uart_rx_task(void *arg)
{
    (void)arg;
    uint8_t input[64];
    char command[UART_COMMAND_MAX_LENGTH];
    size_t command_length = 0;
    bool command_overflow = false;

    while (true) {
        int bytes_read = uart_read_bytes(UART_PORT, input, sizeof(input),
                                         pdMS_TO_TICKS(20));
        if (bytes_read <= 0) {
            continue;
        }

        for (int i = 0; i < bytes_read; i++) {
            char character = (char)input[i];
            if (character == '\r') {
                continue;
            }

            if (character == '\n') {
                if (command_overflow) {
                    ESP_LOGW(TAG, "Comando UART excedió el límite de longitud");
                } else if (command_length > 0) {
                    command[command_length] = '\0';
                    command_handler(command);
                }
                command_length = 0;
                command_overflow = false;
                continue;
            }

            if (command_length < sizeof(command) - 1) {
                command[command_length++] = character;
            } else {
                command_overflow = true;
            }
        }
    }
}

esp_err_t uart_comm_init(uart_command_handler_t handler)
{
    if (handler == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    const uart_config_t config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t result = uart_driver_install(UART_PORT, UART_RX_BUFFER_SIZE,
                                           UART_TX_BUFFER_SIZE, 0, NULL, 0);
    if (result != ESP_OK) {
        return result;
    }

    result = uart_param_config(UART_PORT, &config);
    if (result != ESP_OK) {
        uart_driver_delete(UART_PORT);
        return result;
    }

    result = uart_set_pin(UART_PORT, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                          UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (result != ESP_OK) {
        uart_driver_delete(UART_PORT);
        return result;
    }

    sample_queue = xQueueCreate(UART_SAMPLE_QUEUE_LENGTH, sizeof(uart_sample_t));
    if (sample_queue == NULL) {
        uart_driver_delete(UART_PORT);
        return ESP_ERR_NO_MEM;
    }

    stream_mutex = xSemaphoreCreateMutex();
    if (stream_mutex == NULL) {
        vQueueDelete(sample_queue);
        sample_queue = NULL;
        uart_driver_delete(UART_PORT);
        return ESP_ERR_NO_MEM;
    }
    __atomic_store_n(&stream_enabled, false, __ATOMIC_RELEASE);
    command_handler = handler;

    TaskHandle_t tx_task_handle = NULL;
    BaseType_t task_result = xTaskCreatePinnedToCore(
        uart_tx_task, "uart_tx_task", 4096, NULL, 4, &tx_task_handle, 1);
    if (task_result != pdPASS) {
        vSemaphoreDelete(stream_mutex);
        stream_mutex = NULL;
        vQueueDelete(sample_queue);
        sample_queue = NULL;
        uart_driver_delete(UART_PORT);
        return ESP_ERR_NO_MEM;
    }

    task_result = xTaskCreatePinnedToCore(
        uart_rx_task, "uart_rx_task", 3072, NULL, 5, NULL, 1);
    if (task_result != pdPASS) {
        vTaskDelete(tx_task_handle);
        vSemaphoreDelete(stream_mutex);
        stream_mutex = NULL;
        vQueueDelete(sample_queue);
        sample_queue = NULL;
        uart_driver_delete(UART_PORT);
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "UART de monitoreo listo a %d baudios", UART_BAUD_RATE);
    return ESP_OK;
}

esp_err_t uart_comm_set_stream_enabled(bool enabled)
{
    if (sample_queue == NULL || stream_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(stream_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_FAIL;
    }
    xQueueReset(sample_queue);
    __atomic_store_n(&stream_enabled, enabled, __ATOMIC_RELEASE);
    xSemaphoreGive(stream_mutex);
    return ESP_OK;
}

bool uart_comm_stream_enabled(void)
{
    return __atomic_load_n(&stream_enabled, __ATOMIC_ACQUIRE);
}

bool uart_comm_try_send_sample(const uart_sample_t *sample)
{
    if (sample == NULL || sample_queue == NULL || stream_mutex == NULL) {
        return false;
    }

    if (xSemaphoreTake(stream_mutex, 0) != pdTRUE) {
        return false;
    }
    bool queued = uart_comm_stream_enabled() &&
                  xQueueSend(sample_queue, sample, 0) == pdTRUE;
    xSemaphoreGive(stream_mutex);
    return queued;
}
