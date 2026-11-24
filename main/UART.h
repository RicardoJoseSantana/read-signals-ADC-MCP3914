#ifndef UART_COMM_H
#define UART_COMM_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef struct {
    uint8_t channel;
    uint64_t timestamp_us;
    int32_t raw;
} uart_sample_t;

typedef void (*uart_command_handler_t)(const char *command);

esp_err_t uart_comm_init(uart_command_handler_t command_handler);
bool uart_comm_try_send_sample(const uart_sample_t *sample);

#endif
