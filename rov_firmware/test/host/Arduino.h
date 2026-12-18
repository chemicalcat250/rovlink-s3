#pragma once

#include <stdint.h>
#include <deque>
#include <string>

constexpr uint8_t OUTPUT = 1;
constexpr uint8_t INPUT = 2;
constexpr uint8_t LOW = 0;
constexpr uint32_t SERIAL_8N1 = 0x800001c;

struct portMUX_TYPE {};
#define portMUX_INITIALIZER_UNLOCKED {}
inline void portENTER_CRITICAL(portMUX_TYPE *) {}
inline void portEXIT_CRITICAL(portMUX_TYPE *) {}

inline long constrain(long value, long low, long high) {
    return value < low ? low : (value > high ? high : value);
}

uint32_t millis();
uint32_t micros();
void delay(uint32_t duration);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t level);
double ledcSetup(uint8_t channel, uint32_t frequency, uint8_t resolution);
void ledcAttachPin(uint8_t pin, uint8_t channel);
void ledcWrite(uint8_t channel, uint32_t value);

struct HardwareSerial {
    bool driverReady = true;
    explicit operator bool() const { return driverReady && baud != 0; }

    void setRxBufferSize(unsigned) {}
    void end() { baud = 0; }

    void begin(uint32_t speed, uint32_t config, uint8_t receive, uint8_t transmit) {
        baud = speed;
        mode = config;
        rx = receive;
        tx = transmit;
    }

    size_t available() const { return incoming.size(); }

    int read() {
        if (incoming.empty()) {
            return -1;
        }
        const auto byte = incoming.front();
        incoming.pop_front();
        return byte;
    }

    uint32_t baud = 0;
    uint32_t mode = 0;
    uint8_t rx = 0;
    uint8_t tx = 0;
    std::deque<uint8_t> incoming;
    std::string sent;
};

struct UsbConsole {
    void begin(unsigned) {}
    template <typename... Args>
    void printf(const char *, Args...) {}
};

extern HardwareSerial Serial0;
extern HardwareSerial Serial1;
extern UsbConsole Serial;
