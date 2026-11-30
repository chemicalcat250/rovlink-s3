#include "MotionController.h"
#include <cstring>


// =====================================================
// 一、构造函数
// =====================================================

MotionController::MotionController(
    Motor& vertical,
    Motor& left,
    Motor& right,
    bool invertV,
    bool invertL,
    bool invertR
)
    : verticalMotor(vertical),
      leftMotor(left),
      rightMotor(right),
      invertVertical(invertV),
      invertLeft(invertL),
      invertRight(invertR),
      turnGain(100)
{
}


// =====================================================
// 二、普通单电机控制
// =====================================================

void MotionController::driveMotor(
    Motor& motor,
    bool logicalForward,
    uint8_t speed,
    bool inverted
)
{
    int16_t signedSpeed = logicalForward
        ? (int16_t)speed
        : -(int16_t)speed;

    driveMotorSigned(
        motor,
        signedSpeed,
        inverted
    );
}


// =====================================================
// 三、带正负速度的单电机控制
// =====================================================

void MotionController::driveMotorSigned(
    Motor& motor,
    int16_t logicalSpeed,
    bool inverted
)
{
    if (logicalSpeed == 0) {
        motor.stop();
        return;
    }

    bool logicalForward = logicalSpeed > 0;

    bool actualForward = logicalForward ^ inverted;

    if (actualForward) {
        motor.setDirection(FORWARD);
    }
    else {
        motor.setDirection(REVERSE);
    }

    uint8_t speed = (uint8_t)(
        logicalSpeed > 0
        ? logicalSpeed
        : -logicalSpeed
    );

    motor.setSpeed(speed);
    motor.start();
}


// =====================================================
// 四、前进
// =====================================================

void MotionController::forward(uint8_t speed)
{
    driveMotor(
        leftMotor,
        true,
        speed,
        invertLeft
    );

    driveMotor(
        rightMotor,
        true,
        speed,
        invertRight
    );

    verticalMotor.stop();
}


// =====================================================
// 五、后退
// =====================================================

void MotionController::backward(uint8_t speed)
{
    driveMotor(
        leftMotor,
        false,
        speed,
        invertLeft
    );

    driveMotor(
        rightMotor,
        false,
        speed,
        invertRight
    );

    verticalMotor.stop();
}


// =====================================================
// 六、左转
// =====================================================

void MotionController::turnLeft(
    uint8_t leftSpeed,
    uint8_t rightSpeed
)
{
    driveMotor(
        leftMotor,
        false,
        leftSpeed,
        invertLeft
    );

    driveMotor(
        rightMotor,
        true,
        rightSpeed,
        invertRight
    );

    verticalMotor.stop();
}


// =====================================================
// 七、右转
// =====================================================

void MotionController::turnRight(
    uint8_t leftSpeed,
    uint8_t rightSpeed
)
{
    driveMotor(
        leftMotor,
        true,
        leftSpeed,
        invertLeft
    );

    driveMotor(
        rightMotor,
        false,
        rightSpeed,
        invertRight
    );

    verticalMotor.stop();
}


// =====================================================
// 八、混合运动控制
// =====================================================

void MotionController::mix(
    int16_t forwardSpeed,
    int16_t yawSpeed
)
{
    forwardSpeed = constrain(
        forwardSpeed,
        -255,
        255
    );

    yawSpeed = constrain(
        yawSpeed,
        -255,
        255
    );

    verticalMotor.stop();

    int32_t adjustedYaw =
        (int32_t)yawSpeed * turnGain / 100;

    int32_t leftSpeed =
        (int32_t)forwardSpeed - adjustedYaw;

    int32_t rightSpeed =
        (int32_t)forwardSpeed + adjustedYaw;

    int32_t absLeft =
        leftSpeed >= 0
        ? leftSpeed
        : -leftSpeed;

    int32_t absRight =
        rightSpeed >= 0
        ? rightSpeed
        : -rightSpeed;

    int32_t maxSpeed =
        absLeft > absRight
        ? absLeft
        : absRight;

    if (maxSpeed > 255) {

        leftSpeed =
            leftSpeed * 255 / maxSpeed;

        rightSpeed =
            rightSpeed * 255 / maxSpeed;
    }

    driveMotorSigned(
        leftMotor,
        (int16_t)leftSpeed,
        invertLeft
    );

    driveMotorSigned(
        rightMotor,
        (int16_t)rightSpeed,
        invertRight
    );
}


// =====================================================
// 九、设置转向灵敏度
// =====================================================

void MotionController::setTurnGain(uint8_t gain)
{
    turnGain = constrain(gain, 0, 200);
}


// =====================================================
// 十、获取转向灵敏度
// =====================================================

uint8_t MotionController::getTurnGain() const
{
    return turnGain;
}


// =====================================================
// 十一、上升
// =====================================================

void MotionController::ascend(uint8_t speed)
{
    leftMotor.stop();
    rightMotor.stop();

    driveMotor(
        verticalMotor,
        true,
        speed,
        invertVertical
    );
}


// =====================================================
// 十二、下降
// =====================================================

void MotionController::descend(uint8_t speed)
{
    leftMotor.stop();
    rightMotor.stop();

    driveMotor(
        verticalMotor,
        false,
        speed,
        invertVertical
    );
}


// =====================================================
// 十三、停止全部推进器
// =====================================================

void MotionController::stop()
{
    verticalMotor.stop();
    leftMotor.stop();
    rightMotor.stop();
}


// =====================================================
// 十四、统一运动控制接口
// =====================================================

bool MotionController::execute(
    const char* action,
    uint8_t speed1,
    uint8_t speed2
)
{
    if (action == nullptr) {
        return false;
    }

    if (strcmp(action, "FWD") == 0) {
        forward(speed1);
    }
    else if (strcmp(action, "BACK") == 0) {
        backward(speed1);
    }
    else if (strcmp(action, "LEFT") == 0) {
        turnLeft(speed1, speed2);
    }
    else if (strcmp(action, "RIGHT") == 0) {
        turnRight(speed1, speed2);
    }
    else if (strcmp(action, "UP") == 0) {
        ascend(speed1);
    }
    else if (strcmp(action, "DOWN") == 0) {
        descend(speed1);
    }
    else if (strcmp(action, "STOP") == 0) {
        stop();
    }
    else {
        return false;
    }

    return true;
}