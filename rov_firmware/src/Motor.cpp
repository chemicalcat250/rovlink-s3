#include "Motor.h"

Motor::Motor(
    uint8_t in1,
    uint8_t in2,
    uint8_t channel1,
    uint8_t channel2,
    bool invert
) {
    pinIN1 = in1;
    pinIN2 = in2;

    pwmChannelIN1 = channel1;
    pwmChannelIN2 = channel2;

    speed = 0;
    direction = FORWARD;

    // 保存当前电机的物理方向修正设置
    invertDirection = invert;

    enabled = false;
    pwmReady = false;

    stopMode = MotorStopMode::COAST;
}


// =====================================================
// 滑行停止
// =====================================================

void Motor::coastOutput()
{
    if (!pwmReady) return;

    ledcWrite(pwmChannelIN1, 0);
    ledcWrite(pwmChannelIN2, 0);
}


// =====================================================
// 电气制动
// =====================================================

void Motor::brakeOutput()
{
    if (!pwmReady) return;

    ledcWrite(pwmChannelIN1, 255);
    ledcWrite(pwmChannelIN2, 255);
}


// =====================================================
// 根据方向和速度输出 PWM
// =====================================================

void Motor::applyOutput()
{
    if (!pwmReady) return;

    if (!enabled || speed == 0) {

        if (stopMode == MotorStopMode::BRAKE) {
            brakeOutput();
        }
        else {
            coastOutput();
        }

        return;
    }

    // 逻辑方向转换为实际输出方向
    bool actualForward =
        (direction == FORWARD) ^ invertDirection;

    if (actualForward) {

        ledcWrite(pwmChannelIN2, 0);
        ledcWrite(pwmChannelIN1, speed);

    }
    else {

        ledcWrite(pwmChannelIN1, 0);
        ledcWrite(pwmChannelIN2, speed);

    }
}


// =====================================================
// 初始化
// =====================================================

bool Motor::begin()
{
    pinMode(pinIN1, OUTPUT);
    pinMode(pinIN2, OUTPUT);

    digitalWrite(pinIN1, LOW);
    digitalWrite(pinIN2, LOW);

    speed = 0;
    direction = FORWARD;

    enabled = false;
    stopMode = MotorStopMode::COAST;

    double freq1 = ledcSetup(
        pwmChannelIN1,
        PWM_FREQUENCY,
        PWM_RESOLUTION
    );

    if (freq1 <= 0) return false;

    double freq2 = ledcSetup(
        pwmChannelIN2,
        PWM_FREQUENCY,
        PWM_RESOLUTION
    );

    if (freq2 <= 0) return false;

    ledcAttachPin(pinIN1, pwmChannelIN1);
    ledcAttachPin(pinIN2, pwmChannelIN2);

    pwmReady = true;

    coastOutput();

    return true;
}


// =====================================================
// 启动电机
// =====================================================

void Motor::start()
{
    if (!pwmReady) return;

    enabled = true;
    stopMode = MotorStopMode::COAST;

    applyOutput();
}


// =====================================================
// 滑行停止
// =====================================================

void Motor::stop()
{
    enabled = false;
    stopMode = MotorStopMode::COAST;

    coastOutput();
}


// =====================================================
// 制动
// =====================================================

void Motor::brake()
{
    enabled = false;
    stopMode = MotorStopMode::BRAKE;

    brakeOutput();
}


// =====================================================
// 设置速度
// =====================================================

void Motor::setSpeed(uint8_t value)
{
    speed = value;

    applyOutput();
}


// =====================================================
// 获取速度
// =====================================================

uint8_t Motor::getSpeed() const
{
    return speed;
}


// =====================================================
// 设置逻辑方向
// =====================================================

void Motor::setDirection(MotorDirection dir)
{
    if (direction == dir) return;

    // 切换方向前先停止输出
    enabled = false;

    coastOutput();

    direction = dir;

    stopMode = MotorStopMode::COAST;
}


// =====================================================
// 获取逻辑方向
// =====================================================

MotorDirection Motor::getDirection() const
{
    return direction;
}


// =====================================================
// 判断电机是否运行
// =====================================================

bool Motor::isRunning() const
{
    return isEnabled() && speed > 0;
}

bool Motor::isEnabled() const
{
    return pwmReady && enabled;
}

// =====================================================
// 获取停止模式
// =====================================================

MotorStopMode Motor::getStopMode() const
{
    return stopMode;
}
