#pragma once

#include <stdint.h>

enum uart_port_t { UART_NUM_0, UART_NUM_1 };
enum uart_mode_t { UART_MODE_UART, UART_MODE_RS485_HALF_DUPLEX };
constexpr int UART_PIN_NO_CHANGE = -1;
constexpr int ESP_OK = 0;

struct MockUart {
    uart_mode_t mode = UART_MODE_UART;
    int rtsPin = UART_PIN_NO_CHANGE;
    bool boundInRx = false;
    bool failMode = false;
    bool failPin = false;
};

inline MockUart &mockUart(uart_port_t port) {
    static MockUart ports[2];
    return ports[port];
}

inline int uart_set_mode(uart_port_t port, uart_mode_t mode) {
    auto &uart = mockUart(port);
    if (uart.failMode) return -1;
    uart.mode = mode;
    return ESP_OK;
}

inline int uart_set_pin(uart_port_t port, int tx, int rx, int rts, int cts) {
    auto &uart = mockUart(port);
    if (uart.failPin || tx != UART_PIN_NO_CHANGE || rx != UART_PIN_NO_CHANGE ||
        cts != UART_PIN_NO_CHANGE) return -1;
    uart.rtsPin = rts;
    uart.boundInRx = uart.mode == UART_MODE_RS485_HALF_DUPLEX;
    return ESP_OK;
}

int uart_tx_chars(uart_port_t uart, const char *data, uint32_t length);
