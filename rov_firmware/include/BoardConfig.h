#pragma once

#include <stdint.h>

namespace board {

struct MotorPins {
    uint8_t a;
    uint8_t b;
    uint8_t channelA;
    uint8_t channelB;
    bool inverted;
};

constexpr MotorPins kLeft{39, 40, 0, 1, true};      // M1
constexpr MotorPins kVertical{41, 42, 2, 3, true};  // M2
constexpr MotorPins kRight{7, 6, 4, 5, false};      // M4
constexpr uint8_t kSpareMotorA = 16;  // M3
constexpr uint8_t kSpareMotorB = 15;

struct UartPins {
    uint8_t rx;
    uint8_t tx;
    uint32_t baud;
};

constexpr UartPins kRs485{43, 44, 115200};  // Module RO -> RX43, DI <- TX44
constexpr uint8_t kRs485En = 17;  // UART0 RTS drives EN: high TX, low RX.
constexpr UartPins kLoRa{5, 4, 115200};
constexpr UartPins kUltrasonic{1, 2, 115200};
constexpr uint16_t kUltrasonicBlindMm = 50;
constexpr uint16_t kUltrasonicRangeMm = 8000;

constexpr uint8_t kI2cSda = 8;
constexpr uint8_t kI2cScl = 9;

}  // namespace board
