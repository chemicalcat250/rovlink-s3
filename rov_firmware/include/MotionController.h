#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include <Arduino.h>
#include "Motor.h"

class MotionController {
private:

    // M2 垂直推进器
    Motor& verticalMotor;

    // M1 左侧水平推进器
    Motor& leftMotor;

    // M4 右侧水平推进器
    Motor& rightMotor;

    // 运动层方向修正
    bool invertVertical;
    bool invertLeft;
    bool invertRight;

    // 转向灵敏度
    uint8_t turnGain;

    // 普通单电机控制
    void driveMotor(
        Motor& motor,
        bool logicalForward,
        uint8_t speed,
        bool inverted
    );

    // 带正负速度的单电机控制
    void driveMotorSigned(
        Motor& motor,
        int16_t logicalSpeed,
        bool inverted
    );

public:

    MotionController(
        Motor& vertical,
        Motor& left,
        Motor& right,
        bool invertV = false,
        bool invertL = false,
        bool invertR = false
    );

    // 水平运动
    void forward(uint8_t speed);
    void backward(uint8_t speed);

    // 左右转向
    void turnLeft(
        uint8_t leftSpeed,
        uint8_t rightSpeed
    );

    void turnRight(
        uint8_t leftSpeed,
        uint8_t rightSpeed
    );

    // 混合运动控制
    void mix(
        int16_t forwardSpeed,
        int16_t yawSpeed
    );

    // 转向灵敏度
    void setTurnGain(uint8_t gain);
    uint8_t getTurnGain() const;

    // 垂直运动
    void ascend(uint8_t speed);
    void descend(uint8_t speed);

    // 停止
    void stop();

    // 统一运动控制接口
    bool execute(
        const char* action,
        uint8_t speed1,
        uint8_t speed2 = 0
    );
};

#endif
