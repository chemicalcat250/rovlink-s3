#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

enum MotorDirection {
    FORWARD,
    REVERSE
};

enum class MotorStopMode {
    COAST,
    BRAKE
};

class Motor {
private:
    uint8_t pinIN1;
    uint8_t pinIN2;

    uint8_t pwmChannelIN1;
    uint8_t pwmChannelIN2;

    uint8_t speed;
    MotorDirection direction;

    // 物理方向修正
    bool invertDirection;

    bool enabled;
    bool pwmReady;

    MotorStopMode stopMode;

    static const uint32_t PWM_FREQUENCY = 20000;
    static const uint8_t PWM_RESOLUTION = 8;

    void applyOutput();
    void coastOutput();
    void brakeOutput();

public:
    Motor(
        uint8_t in1,
        uint8_t in2,
        uint8_t channel1 = 0,
        uint8_t channel2 = 1,
        bool invert = false
    );

    bool begin();

    void start();
    void stop();
    void brake();

    void setSpeed(uint8_t value);
    uint8_t getSpeed() const;

    void setDirection(MotorDirection dir);
    MotorDirection getDirection() const;

    bool isRunning() const;
    bool isEnabled() const;
    MotorStopMode getStopMode() const;
};

#endif
