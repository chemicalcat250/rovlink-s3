#include <Arduino.h>
#include <cstring>
#include <cstdlib>

#include "Motor.h"
#include "MotionController.h"


// =====================================================
// 一、LoRa UART 配置
// =====================================================

#define LORA_RX_PIN 4
#define LORA_TX_PIN 5
#define LORA_BAUDRATE 9600


// =====================================================
// 二、电机对象
// =====================================================

// 第五个参数：是否反转物理方向

// M1：原始 FORWARD 为逆时针，因此反转
Motor motorA(39, 40, 0, 1, true);

// M2：原始 FORWARD 为逆时针，因此反转
Motor motorB(41, 42, 2, 3, true);

// M3：原始 FORWARD 为顺时针，因此不反转
Motor motorC(16, 15, 4, 5, false);


// =====================================================
// 三、运动控制对象
// =====================================================

// 方向修正已经放在 Motor 层。
// 这里全部设置为 false，避免二次反转。

MotionController motion(
    motorA,
    motorB,
    motorC,
    false,
    false,
    false
);


// =====================================================
// 四、系统状态
// =====================================================

bool emergencyStopActive = false;


// =====================================================
// 五、串口接收缓冲区
// =====================================================

char loraBuffer[128];

uint8_t loraIndex = 0;

unsigned long lastLoraReceiveTime = 0;


// =====================================================
// 六、函数声明
// =====================================================

void processMessage(char* message);

void finishMessage();

void stopAllMotors();

void sendLoRaResponse(const char* response);

void sendStatus();


// =====================================================
// 七、带符号速度参数解析
// =====================================================

int parseSignedSpeed(
    const char* value,
    int16_t& result
)
{
    if (value == nullptr || *value == '\0') {
        return -1;
    }

    bool negative = false;

    if (*value == '-') {
        negative = true;
        value++;

        if (*value == '\0') {
            return -1;
        }
    }

    int32_t number = 0;

    for (const char* p = value; *p != '\0'; p++) {

        if (*p < '0' || *p > '9') {
            return -1;
        }

        number = number * 10 + (*p - '0');

        if (number > 255) {
            return 0;
        }
    }

    result = negative
        ? (int16_t)(-number)
        : (int16_t)number;

    return 1;
}


// =====================================================
// 八、转向灵敏度参数解析
// =====================================================

int parseTurnGain(
    const char* value,
    uint8_t& result
)
{
    if (value == nullptr || *value == '\0') {
        return -1;
    }

    int32_t number = 0;

    for (const char* p = value; *p != '\0'; p++) {

        if (*p < '0' || *p > '9') {
            return -1;
        }

        number = number * 10 + (*p - '0');

        if (number > 200) {
            return 0;
        }
    }

    result = (uint8_t)number;

    return 1;
}


// =====================================================
// 九、停止所有电机
// =====================================================

void stopAllMotors()
{
    motorA.stop();
    motorB.stop();
    motorC.stop();
}


// =====================================================
// 十、发送 LoRa 回复
// =====================================================

void sendLoRaResponse(const char* response)
{
    delay(100);

    Serial1.print(response);
    Serial1.print('\n');
    Serial1.flush();

    Serial.print("[TX] ");
    Serial.println(response);
}


// =====================================================
// 十一、发送状态
// =====================================================

void sendStatus()
{
    char response[160];

    snprintf(
        response,
        sizeof(response),

        "STATUS,"
        "M1,%s,%d,%s;"
        "M2,%s,%d,%s;"
        "M3,%s,%d,%s;"
        "ESTOP,%d",

        motorA.isRunning() ? "ON" : "OFF",
        motorA.getSpeed(),
        motorA.getDirection() == FORWARD ? "F" : "R",

        motorB.isRunning() ? "ON" : "OFF",
        motorB.getSpeed(),
        motorB.getDirection() == FORWARD ? "F" : "R",

        motorC.isRunning() ? "ON" : "OFF",
        motorC.getSpeed(),
        motorC.getDirection() == FORWARD ? "F" : "R",

        emergencyStopActive ? 1 : 0
    );

    sendLoRaResponse(response);
}


// =====================================================
// 十二、处理 LoRa 消息
// =====================================================

void processMessage(char* message)
{
    if (message == nullptr || message[0] == '\0') {
        return;
    }

    Serial.print("[RX] ");
    Serial.println(message);


    // =================================================
    // 1. HELLO
    // =================================================

    if (strcmp(message, "HELLO") == 0) {

        sendLoRaResponse("ACK,HELLO");

        return;
    }


    // =================================================
    // 2. PING
    // =================================================

    if (strcmp(message, "PING") == 0) {

        sendLoRaResponse("PONG");

        return;
    }


    // =================================================
    // 3. STATUS
    // =================================================

    if (strcmp(message, "STATUS") == 0) {

        sendStatus();

        return;
    }


    // =================================================
    // 4. ESTOP
    // =================================================

    if (strcmp(message, "ESTOP") == 0) {

        stopAllMotors();

        emergencyStopActive = true;

        sendLoRaResponse("OK,ESTOP");

        return;
    }


    // =================================================
    // 5. RESET
    // =================================================

    if (strcmp(message, "RESET") == 0) {

        emergencyStopActive = false;

        stopAllMotors();

        sendLoRaResponse("OK,RESET");

        return;
    }


    // =================================================
    // 6. MIXCFG
    // =================================================

    if (strncmp(message, "MIXCFG,", 7) == 0) {

        uint8_t gain = 0;

        int result = parseTurnGain(
            message + 7,
            gain
        );

        if (result == -1) {

            sendLoRaResponse("ERR,BAD_MIX_GAIN");

            return;
        }

        if (result == 0) {

            sendLoRaResponse("ERR,GAIN_RANGE");

            return;
        }

        motion.setTurnGain(gain);

        char response[64];

        snprintf(
            response,
            sizeof(response),
            "OK,MIXCFG,%d",
            gain
        );

        sendLoRaResponse(response);

        return;
    }


    // =================================================
    // 7. MOVE：运动控制命令
    // =================================================

    if (strncmp(message, "MOVE,", 5) == 0) {

        if (emergencyStopActive) {

            sendLoRaResponse("ERR,ESTOP_ACTIVE");

            return;
        }

        char commandBuffer[128];

        strncpy(
            commandBuffer,
            message,
            sizeof(commandBuffer) - 1
        );

        commandBuffer[sizeof(commandBuffer) - 1] = '\0';

        char* savePtr = nullptr;

        strtok_r(
            commandBuffer,
            ",",
            &savePtr
        );

        char* action = strtok_r(
            nullptr,
            ",",
            &savePtr
        );

        char* speed1String = strtok_r(
            nullptr,
            ",",
            &savePtr
        );

        char* speed2String = strtok_r(
            nullptr,
            ",",
            &savePtr
        );


        if (action == nullptr) {

            sendLoRaResponse("ERR,BAD_MOTION_COMMAND");

            return;
        }


        // STOP

        if (strcmp(action, "STOP") == 0) {

            if (speed1String != nullptr ||
                speed2String != nullptr) {

                sendLoRaResponse("ERR,BAD_MOTION_COMMAND");

                return;
            }

            motion.stop();

            sendLoRaResponse("OK,MOTION,STOP");

            return;
        }


        // MIX

        if (strcmp(action, "MIX") == 0) {

            if (speed1String == nullptr ||
                speed2String == nullptr) {

                sendLoRaResponse("ERR,BAD_MIX_COMMAND");

                return;
            }

            char* extra = strtok_r(
                nullptr,
                ",",
                &savePtr
            );

            if (extra != nullptr) {

                sendLoRaResponse("ERR,BAD_MIX_COMMAND");

                return;
            }

            int16_t forwardSpeed = 0;

            int16_t yawSpeed = 0;

            int result1 = parseSignedSpeed(
                speed1String,
                forwardSpeed
            );

            int result2 = parseSignedSpeed(
                speed2String,
                yawSpeed
            );

            if (result1 == -1 || result2 == -1) {

                sendLoRaResponse("ERR,BAD_SPEED");

                return;
            }

            if (result1 == 0 || result2 == 0) {

                sendLoRaResponse("ERR,SPEED_RANGE");

                return;
            }

            motion.mix(
                forwardSpeed,
                yawSpeed
            );

            char response[80];

            snprintf(
                response,
                sizeof(response),
                "OK,MOTION,MIX,%d,%d",
                forwardSpeed,
                yawSpeed
            );

            sendLoRaResponse(response);

            return;
        }


        // 普通运动指令速度检查

        if (speed1String == nullptr) {

            sendLoRaResponse("ERR,BAD_SPEED");

            return;
        }

        auto isValidSpeed = [](const char* value) -> bool {

            if (value == nullptr || *value == '\0') {
                return false;
            }

            for (const char* p = value; *p != '\0'; ++p) {

                if (*p < '0' || *p > '9') {
                    return false;
                }
            }

            return true;
        };


        if (!isValidSpeed(speed1String)) {

            sendLoRaResponse("ERR,BAD_SPEED");

            return;
        }


        int speed1 = atoi(speed1String);

        int speed2 = 0;


        if (speed1 < 0 || speed1 > 255) {

            sendLoRaResponse("ERR,SPEED_RANGE");

            return;
        }


        // 判断左右转向

        bool isTurning =
            strcmp(action, "LEFT") == 0 ||
            strcmp(action, "RIGHT") == 0;


        if (isTurning) {

            if (speed2String == nullptr ||
                !isValidSpeed(speed2String)) {

                sendLoRaResponse("ERR,BAD_SPEED");

                return;
            }

            speed2 = atoi(speed2String);

            if (speed2 < 0 || speed2 > 255) {

                sendLoRaResponse("ERR,SPEED_RANGE");

                return;
            }
        }
        else {

            if (speed2String != nullptr) {

                sendLoRaResponse("ERR,BAD_MOTION_COMMAND");

                return;
            }
        }


        // 执行运动控制

        if (!motion.execute(
            action,
            (uint8_t)speed1,
            (uint8_t)speed2
        )) {

            sendLoRaResponse("ERR,UNKNOWN_MOTION");

            return;
        }


        // 返回执行结果

        char response[64];

        if (isTurning) {

            snprintf(
                response,
                sizeof(response),
                "OK,MOTION,%s,%d,%d",
                action,
                speed1,
                speed2
            );
        }
        else {

            snprintf(
                response,
                sizeof(response),
                "OK,MOTION,%s,%d",
                action,
                speed1
            );
        }

        sendLoRaResponse(response);

        return;
    }


    // =================================================
    // 8. 单电机命令解析
    // =================================================

    char commandBuffer[128];

    strncpy(
        commandBuffer,
        message,
        sizeof(commandBuffer) - 1
    );

    commandBuffer[sizeof(commandBuffer) - 1] = '\0';


    char* savePtr = nullptr;

    char* token1 = strtok_r(
        commandBuffer,
        ",",
        &savePtr
    );

    if (token1 == nullptr) {

        sendLoRaResponse("ERR,BAD_COMMAND");

        return;
    }


    // =================================================
    // 9. 判断电机编号
    // =================================================

    if (
        strcmp(token1, "M1") != 0 &&
        strcmp(token1, "M2") != 0 &&
        strcmp(token1, "M3") != 0
    ) {

        sendLoRaResponse("ERR,UNKNOWN_COMMAND");

        return;
    }


    char* command = strtok_r(
        nullptr,
        ",",
        &savePtr
    );

    if (command == nullptr) {

        sendLoRaResponse("ERR,BAD_COMMAND");

        return;
    }


    // =================================================
    // 10. 获取电机对象
    // =================================================

    Motor* motor = nullptr;

    if (strcmp(token1, "M1") == 0) {
        motor = &motorA;
    }
    else if (strcmp(token1, "M2") == 0) {
        motor = &motorB;
    }
    else if (strcmp(token1, "M3") == 0) {
        motor = &motorC;
    }


    // =================================================
    // 11. SPD
    // =================================================

    if (strcmp(command, "SPD") == 0) {

        char* valueString = strtok_r(
            nullptr,
            ",",
            &savePtr
        );

        if (valueString == nullptr) {

            sendLoRaResponse("ERR,BAD_SPEED");

            return;
        }

        int speedValue = atoi(valueString);

        if (
            speedValue < 0 ||
            speedValue > 255
        ) {

            sendLoRaResponse("ERR,SPEED_RANGE");

            return;
        }

        motor->setSpeed(
            (uint8_t)speedValue
        );

        char response[64];

        snprintf(
            response,
            sizeof(response),
            "OK,%s,SPEED,%d",
            token1,
            speedValue
        );

        sendLoRaResponse(response);

        return;
    }


    // =================================================
    // 12. DIR
    // =================================================

    if (strcmp(command, "DIR") == 0) {

        char* directionString = strtok_r(
            nullptr,
            ",",
            &savePtr
        );

        if (directionString == nullptr) {

            sendLoRaResponse("ERR,BAD_DIRECTION");

            return;
        }

        if (strcmp(directionString, "F") == 0) {

            motor->setDirection(FORWARD);

            char response[64];

            snprintf(
                response,
                sizeof(response),
                "OK,%s,DIRECTION,F",
                token1
            );

            sendLoRaResponse(response);

            return;
        }

        if (strcmp(directionString, "R") == 0) {

            motor->setDirection(REVERSE);

            char response[64];

            snprintf(
                response,
                sizeof(response),
                "OK,%s,DIRECTION,R",
                token1
            );

            sendLoRaResponse(response);

            return;
        }

        sendLoRaResponse("ERR,BAD_DIRECTION");

        return;
    }


    // =================================================
    // 13. ON
    // =================================================

    if (strcmp(command, "ON") == 0) {

        if (emergencyStopActive) {

            sendLoRaResponse("ERR,ESTOP_ACTIVE");

            return;
        }

        motor->start();

        char response[64];

        snprintf(
            response,
            sizeof(response),
            "OK,%s,ON",
            token1
        );

        sendLoRaResponse(response);

        return;
    }


    // =================================================
    // 14. OFF
    // =================================================

    if (strcmp(command, "OFF") == 0) {

        motor->stop();

        char response[64];

        snprintf(
            response,
            sizeof(response),
            "OK,%s,OFF",
            token1
        );

        sendLoRaResponse(response);

        return;
    }


    // =================================================
    // 15. 未知命令
    // =================================================

    sendLoRaResponse("ERR,UNKNOWN_COMMAND");
}


// =====================================================
// 十三、完成一条 LoRa 消息
// =====================================================

void finishMessage()
{
    if (loraIndex == 0) {
        return;
    }

    loraBuffer[loraIndex] = '\0';

    char* start = loraBuffer;

    while (
        *start == ' ' ||
        *start == '\r' ||
        *start == '\n'
    ) {
        start++;
    }

    int len = strlen(start);

    while (
        len > 0 &&
        (
            start[len - 1] == ' ' ||
            start[len - 1] == '\r' ||
            start[len - 1] == '\n'
        )
    ) {

        start[len - 1] = '\0';

        len--;
    }

    if (strlen(start) > 0) {
        processMessage(start);
    }

    loraIndex = 0;
}


// =====================================================
// 十四、setup
// =====================================================

void setup()
{
    Serial.begin(115200);

    delay(1000);

    Serial.println();

    Serial.println("================================");
    Serial.println("ESP32 3-MOTOR LORA CONTROL");
    Serial.println("================================");


    // LoRa UART

    Serial1.begin(
        LORA_BAUDRATE,
        SERIAL_8N1,
        LORA_RX_PIN,
        LORA_TX_PIN
    );

    Serial.println("LoRa UART: 9600");
    Serial.printf("LoRa RX: GPIO%d\n", LORA_RX_PIN);
    Serial.printf("LoRa TX: GPIO%d\n", LORA_TX_PIN);


    // 电机初始化

    bool motorAReady = motorA.begin();
    bool motorBReady = motorB.begin();
    bool motorCReady = motorC.begin();


    Serial.print("M1: ");
    Serial.println(motorAReady ? "READY" : "ERROR");

    Serial.print("M2: ");
    Serial.println(motorBReady ? "READY" : "ERROR");

    Serial.print("M3: ");
    Serial.println(motorCReady ? "READY" : "ERROR");


    // 安全状态初始化

    emergencyStopActive = false;


    // 输出系统信息

    Serial.println();

    Serial.println("Motor control:");

    Serial.println("M1,SPD,0-255");
    Serial.println("M1,DIR,F/R");
    Serial.println("M1,ON");
    Serial.println("M1,OFF");


    Serial.println();

    Serial.println("Motion control:");

    Serial.println("MOVE,FWD,speed");
    Serial.println("MOVE,BACK,speed");
    Serial.println("MOVE,LEFT,leftSpeed,rightSpeed");
    Serial.println("MOVE,RIGHT,leftSpeed,rightSpeed");
    Serial.println("MOVE,UP,speed");
    Serial.println("MOVE,DOWN,speed");
    Serial.println("MOVE,STOP");
    Serial.println("MOVE,MIX,forwardSpeed,yawSpeed");


    Serial.println();

    Serial.println("Mix control:");

    Serial.println("MIXCFG,0-200");

    Serial.print("Default turn gain: ");
    Serial.println(motion.getTurnGain());


    Serial.println();

    Serial.println("System:");

    Serial.println("HELLO");
    Serial.println("PING");
    Serial.println("STATUS");
    Serial.println("ESTOP");
    Serial.println("RESET");


    Serial.println();

    Serial.println("Direction correction:");

    Serial.println("M1: FORWARD = CLOCKWISE");
    Serial.println("M2: FORWARD = CLOCKWISE");
    Serial.println("M3: FORWARD = CLOCKWISE");


    Serial.println();

    Serial.println("SYSTEM READY");

    Serial.println();
}


// =====================================================
// 十五、loop
// =====================================================

void loop()
{
    // 接收 LoRa 数据

    while (Serial1.available()) {

        char c = Serial1.read();

        lastLoraReceiveTime = millis();

        if (c == '\n') {

            finishMessage();

            continue;
        }

        if (
            loraIndex <
            sizeof(loraBuffer) - 1
        ) {

            loraBuffer[loraIndex++] = c;
        }
        else {

            loraIndex = 0;

            Serial.println(
                "[ERROR] LoRa message too long"
            );
        }
    }


    // 100ms 空闲时结束消息

    if (
        loraIndex > 0 &&
        millis() - lastLoraReceiveTime >= 100
    ) {

        finishMessage();
    }
}