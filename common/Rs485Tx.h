#pragma once

#include <stdint.h>
#ifdef ARDUINO_ARCH_ESP32
#include <driver/gpio.h>
#include <hal/uart_ll.h>
#include <soc/gpio_periph.h>
#include <soc/gpio_reg.h>
#include <soc/io_mux_reg.h>
#endif

// UART0 RTS owns EN throughout. GPIO44 shares DI with the on-board USB UART.
// Keep its UART matrix route intact and only enable the pad while sending.
class Rs485Tx {
public:
    bool begin(uint8_t tx, uint8_t en) {
        shared_ = tx == 44;
        en_ = en;
        active_ = false;
#ifdef ARDUINO_ARCH_ESP32
        PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[en]);
        if (shared_) {
            REG_WRITE(GPIO_ENABLE1_W1TC_REG, BIT(44 - 32));
            REG_SET_BIT(GPIO_FUNC44_OUT_SEL_CFG_REG, GPIO_FUNC44_OEN_SEL);
            return gpio_set_drive_capability(GPIO_NUM_44, GPIO_DRIVE_CAP_3) == ESP_OK;
        }
#endif
        return true;
    }

    void start() {
        if (!shared_ || active_) return;
#ifdef ARDUINO_ARCH_ESP32
        REG_WRITE(GPIO_ENABLE1_W1TS_REG, BIT(44 - 32));
#endif
        active_ = true;
    }

    void releaseIfIdle() {
        if (!active_) return;
#ifdef ARDUINO_ARCH_ESP32
        // TX_DONE lowers EN in the interrupt handler, after the final stop bit.
        if (!uart_ll_is_tx_idle(UART_LL_GET_HW(0)) || gpio_get_level(gpio_num_t(en_))) return;
        REG_WRITE(GPIO_ENABLE1_W1TC_REG, BIT(44 - 32));
#endif
        active_ = false;
    }

private:
    bool shared_ = false, active_ = false;
    uint8_t en_ = 0;
};
