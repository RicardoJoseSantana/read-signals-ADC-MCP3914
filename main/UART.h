#ifndef UART_COMM_H
#define UART_COMM_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#define UART_SAMPLE_CHANNEL_COUNT 6U

typedef struct {
    uint64_t timestamp_us;
    int32_t raw[UART_SAMPLE_CHANNEL_COUNT]; // CH7, CH6, CH5, CH3, CH2, CH1
    float speed_rpm;
    float speed_rad_s;
    uint32_t speed_rejected;
} uart_sample_t;

typedef void (*uart_command_handler_t)(const char *command);

esp_err_t uart_comm_init(uart_command_handler_t command_handler);
esp_err_t uart_comm_set_stream_enabled(bool enabled);
bool uart_comm_stream_enabled(void);
bool uart_comm_try_send_sample(const uart_sample_t *sample);

#endif
