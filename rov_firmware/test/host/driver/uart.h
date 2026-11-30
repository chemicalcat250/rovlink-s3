#pragma once

#include <stdint.h>

enum uart_port_t { UART_NUM_0, UART_NUM_1 };
int uart_tx_chars(uart_port_t uart, const char *data, uint32_t length);
