#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#include <driver/gpio.h>
#include <driver/uart.h>

#include "SensorReadings.h"

void setup();
void loop();

HardwareSerial Serial0;
HardwareSerial Serial1;
UsbConsole Serial;

namespace {

uint32_t clockMs = 0;
std::array<int, 49> pinModes{};
std::array<int, 49> pinLevels{};
std::array<unsigned, 6> duties{};
std::array<int, 6> pwmPins{};
int brokenChannel = -1;
uint32_t fifoChunkSize = 17;
SensorReadings *sensorStore = nullptr;

void send(HardwareSerial &port, const std::string &bytes) {
    port.incoming.insert(port.incoming.end(), bytes.begin(), bytes.end());
}

void advance(unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) {
        loop();
    }
}

std::string take(HardwareSerial &port) {
    const auto result = port.sent;
    port.sent.clear();
    return result;
}

std::string command(HardwareSerial &port, const std::string &line) {
    send(port, line + "\n");
    advance(&port == &Serial1 ? 140 : 20);
    return take(port);
}

void expect(const std::string &actual, const char *expected) {
    if (actual != expected) {
        std::fprintf(stderr, "Expected <%s>, got <%s>\n", expected, actual.c_str());
        std::exit(1);
    }
}

void expectStopped() {
    assert(std::all_of(duties.begin(), duties.end(), [](unsigned duty) { return duty == 0; }));
}

void testSerialSetup() {
    assert(Serial0.baud == 115200 && Serial0.mode == SERIAL_8N1 && Serial0.rx == 43 && Serial0.tx == 44);
    const auto &wired = mockUart(UART_NUM_0);
    assert(wired.mode == UART_MODE_RS485_HALF_DUPLEX && wired.rtsPin == 17 && wired.boundInRx);
    assert(pinModes[17] == OUTPUT && pinLevels[17] == LOW);
    assert(Serial1.baud == 115200 && Serial1.mode == SERIAL_8N1 && Serial1.rx == 5 && Serial1.tx == 4);
    assert(mockUart(UART_NUM_1).mode == UART_MODE_UART);
    assert(mockUart(UART_NUM_1).rtsPin == UART_PIN_NO_CHANGE);
}

#if ROV_LINK_TEST
void testBenchLink() {
    expect(command(Serial0, "HELLO"), "ACK,HELLO\n");
    expect(command(Serial0, "LINK"), "LINK,NONE,BENCH\n");
    expect(command(Serial0, "STATUS"), "STATUS,M1,OFF,0,F;M2,OFF,0,F;M4,OFF,0,F;ESTOP,0\n");
    sensorStore->publishRange(ROBOT_SENSOR_OK, 500, millis());
    expect(command(Serial0, "SENS,RANGE"), "SENS,RANGE,0,0,500\n");
    for (auto *port : {&Serial0, &Serial1}) {
        for (const char *cmd : {"M1,ON", "M2,SPD,90", "M4,DIR,R", "MOVE,FWD,80",
                                "MOVE,MIX,40,-10", "MIXCFG,100"}) {
            expect(command(*port, cmd), "ERR,PWM_FAULT\n");
        }
        expect(command(*port, "MOVE,STOP"), "OK,MOTION,STOP\n");
        expect(command(*port, "ESTOP"), "OK,ESTOP\n");
        expect(command(*port, "RESET"), "OK,RESET\n");
        expect(command(*port, "M1,ON"), "ERR,PWM_FAULT\n");
        expect(command(*port, "LINK"), "LINK,NONE,BENCH\n");
    }
    assert((pwmPins == std::array<int, 6>{}));
    for (int pin : {39, 40, 41, 42, 16, 15, 7, 6}) {
        assert(pinModes[pin] == OUTPUT && pinLevels[pin] == LOW);
    }
    expectStopped();
}
#else
void testSetupAndMotorCommands() {
    assert((pwmPins == std::array<int, 6>{39, 40, 41, 42, 7, 6}));
    assert(pinModes[16] == OUTPUT && pinModes[15] == OUTPUT && pinLevels[16] == 0 && pinLevels[15] == 0);
    expectStopped();
    expect(command(Serial0, "HELLO"), "ACK,HELLO\n");
    expect(command(Serial1, "PING"), "PONG\n");
    expect(command(Serial0, "STATUS"), "STATUS,M1,OFF,0,F;M2,OFF,0,F;M4,OFF,0,F;ESTOP,0\n");
    expect(command(Serial0, "LINK"), "LINK,NONE,READY\n");
    expect(command(Serial0, "M3,ON"), "ERR,UNKNOWN_COMMAND\n");
    expect(command(Serial1, "M1,SPD,120x"), "ERR,BAD_SPEED\n");
    expect(command(Serial1, "M1,SPD,999999999999999999"), "ERR,SPEED_RANGE\n");
    expect(command(Serial1, "M1,SPD,120"), "OK,M1,SPEED,120\n");
    expect(command(Serial0, "LINK"), "LINK,LORA,READY\n");
    expectStopped();
    expect(command(Serial0, "M1,ON"), "ERR,BUSY\n");
    expect(command(Serial1, "M1,ON"), "OK,M1,ON\n");
    assert(duties[0] == 0 && duties[1] == 120);
    expect(command(Serial1, "M1,SPD,0"), "OK,M1,SPEED,0\n");
    expectStopped();
    expect(command(Serial0, "LINK"), "LINK,LORA,READY\n");
    expect(command(Serial1, "M1,SPD,125"), "OK,M1,SPEED,125\n");
    assert(duties[1] == 125);
    expect(command(Serial1, "M1,DIR,R"), "OK,M1,DIRECTION,R\n");
    expectStopped();
    expect(command(Serial1, "M1,ON"), "OK,M1,ON\n");
    assert(duties[0] == 125 && duties[1] == 0);
    expect(command(Serial1, "M1,OFF"), "OK,M1,OFF\n");
    expect(command(Serial0, "LINK"), "LINK,NONE,READY\n");
    expectStopped();

    expect(command(Serial0, "M4,SPD,45"), "OK,M4,SPEED,45\n");
    expect(command(Serial0, "M4,DIR,R"), "OK,M4,DIRECTION,R\n");
    expect(command(Serial0, "M4,ON"), "OK,M4,ON\n");
    assert((duties == std::array<unsigned, 6>{0, 0, 0, 0, 0, 45}));
    expect(command(Serial1, "STATUS"), "STATUS,M1,OFF,125,R;M2,OFF,0,F;M4,ON,45,R;ESTOP,0\n");
    expect(command(Serial0, "M4,OFF"), "OK,M4,OFF\n");
    expect(command(Serial1, "LINK"), "LINK,NONE,READY\n");
    expectStopped();
}

void testWiredTurnaround() {
    send(Serial0, "PING");
    advance(110);
    expect(take(Serial0), "");  // No idle-time framing on RS485.
    send(Serial0, "\n");
    advance(1);
    send(Serial0, "PING\n");
    advance(2);
    expect(take(Serial0), "");  // Guard restarts at the last received byte.
    advance(2);
    expect(take(Serial0), "PONG\nPONG\n");

    // A full TX FIFO must not block command processing or discard replies.
    fifoChunkSize = 0;
    send(Serial0, "MOVE,FWD,40\n");
    advance(4);
    assert(duties[1] == 40 && duties[4] == 40);
    send(Serial0, "MOVE,STOP\n");
    advance(1);
    expectStopped();
    expect(take(Serial0), "");
    fifoChunkSize = 17;
    advance(5);
    expect(take(Serial0), "OK,MOTION,FWD,40\nOK,MOTION,STOP\n");
}

void testMotionAndArbitration() {
    expect(command(Serial0, "MOVE,FWD,100"), "OK,MOTION,FWD,100\n");
    assert((duties == std::array<unsigned, 6>{0, 100, 0, 0, 100, 0}));
    expect(command(Serial1, "MOVE,STOP,"), "ERR,BAD_COMMAND\n");
    expect(command(Serial1, "MOVE,UP,100"), "ERR,BUSY\n");
    expect(command(Serial0, "MOVE,UP,80"), "OK,MOTION,UP,80\n");
    assert((duties == std::array<unsigned, 6>{0, 0, 0, 80, 0, 0}));
    expect(command(Serial0, "MIXCFG,200"), "OK,MIXCFG,200\n");
    expect(command(Serial0, "MOVE,MIX,255,-255"), "OK,MOTION,MIX,255,-255\n");
    assert((duties == std::array<unsigned, 6>{0, 255, 0, 0, 0, 85}));
    advance(15000);
    assert(duties[1] == 255 && duties[5] == 85);
    expect(command(Serial1, "MOVE,STOP"), "OK,MOTION,STOP\n");
    expectStopped();
    expect(command(Serial1, "MOVE,LEFT,20,30"), "OK,MOTION,LEFT,20,30\n");
    assert((duties == std::array<unsigned, 6>{20, 0, 0, 0, 30, 0}));
    expect(command(Serial0, "ESTOP"), "OK,ESTOP\n");
    expectStopped();
    expect(command(Serial1, "M1,ON"), "ERR,ESTOP_ACTIVE\n");
    expect(command(Serial0, "MOVE,FWD,40"), "ERR,ESTOP_ACTIVE\n");
    expect(command(Serial1, "RESET"), "OK,RESET\n");
    expectStopped();
    expect(command(Serial0, "LINK"), "LINK,NONE,READY\n");
}

void testFramingAndStopWhileBusy() {
    send(Serial1, " PING\r\n");
    advance(100);
    expect(take(Serial1), "");
    advance(1);
    expect(take(Serial1), "PONG\n");
    send(Serial1, "PING");
    advance(200);
    expect(take(Serial1), "");
    advance(1);
    expect(take(Serial1), "PONG\n");
    expect(command(Serial0, std::string(128, 'X') + "M1,ON"), "ERR,FRAME_TOO_LONG\n");
    auto badByte = std::string("M1,ON");
    badByte.push_back('\0');
    expect(command(Serial0, badByte), "ERR,BAD_FRAME\n");
    expect(command(Serial0, "PING"), "PONG\n");
    expectStopped();

    expect(command(Serial1, "MOVE,FWD,80"), "OK,MOTION,FWD,80\n");
    expect(command(Serial0, "ZERO,DEPTH"), "OK,ZERO,DEPTH,STARTED\n");
    sensorStore->publishRange(ROBOT_SENSOR_IO, 0, millis());
    send(Serial1, "SENS,IMU\n");
    send(Serial0, "ESTOP\n");
    advance(1);
    expectStopped();
    expect(take(Serial0), "");
    advance(2);  // Only the ACK waits for turnaround.
    expect(take(Serial0), "OK,ESTOP\n");
    expect(take(Serial1), "");
    fifoChunkSize = 1;
    advance(170);
    const auto reply = take(Serial1);
    assert(reply.find("SENS,IMU,4,-1,") == 0);
    assert(std::count(reply.begin(), reply.end(), ',') == 19);
    fifoChunkSize = 17;
    sensorStore->publishDepth(ROBOT_SENSOR_IO, {}, 0, millis());
    expect(command(Serial0, "RESET"), "OK,RESET\n");
}

void testSensorRepliesAndZero() {
    expect(command(Serial0, "SENS,DEPTH"), "SENS,DEPTH,2,-1,,,,101.325,0,FAILED\n");
    expect(command(Serial0, "SENS,RANGE"), "SENS,RANGE,2,-1,\n");
    robot_yabo_sample_t imu{};
    imu.accel_m_s2[2] = 9.81f;
    imu.mag_lsb[1] = -36;
    imu.quat_wxyz[0] = 1;
    imu.euler_rpy_rad[2] = -0.125f;
    sensorStore->publishImu(ROBOT_SENSOR_OK, imu, millis() - 7);
    expect(command(Serial0, "SENS,IMU"), "SENS,IMU,0,7,0,0,9.81,0,0,0,0,-36,0,1,0,0,0,0,0,-0.125\n");
    sensorStore->publishImu(ROBOT_SENSOR_IO, {}, millis());
    expect(command(Serial0, "SENS,IMU"), "SENS,IMU,2,27,0,0,9.81,0,0,0,0,-36,0,1,0,0,0,0,0,-0.125\n");

    const uint32_t beforeZero = millis();
    expect(command(Serial0, "z"), "OK,ZERO,DEPTH,STARTED\n");
    expect(command(Serial1, "ZERO,DEPTH"), "ERR,ZERO_BUSY\n");
    sensorStore->publishDepth(ROBOT_SENSOR_OK, {20, 190}, beforeZero - 1, millis());
    for (unsigned i = 0; i < 7; ++i) {
        sensorStore->publishDepth(ROBOT_SENSOR_OK, {20, 100.0 + i}, millis(), millis());
        advance(4);
    }
    assert(sensorStore->snapshot().zeroState == DepthZeroState::Busy);
    sensorStore->publishDepth(ROBOT_SENSOR_OK, {20, 107}, millis(), millis());
    assert(sensorStore->snapshot().surfaceKpa == 103.5);
    expect(command(Serial0, "SENS,DEPTH"), "SENS,DEPTH,0,0,107.000,20.00,0.357,103.500,1,OK\n");
    expect(command(Serial1, "ZERO,DEPTH"), "OK,ZERO,DEPTH,STARTED\n");
    sensorStore->publishDepth(ROBOT_SENSOR_CRC, {}, millis(), millis());
    expect(command(Serial0, "SENS,DEPTH"), "SENS,DEPTH,3,160,107.000,20.00,0.357,103.500,1,FAILED\n");
}

void testBinaryTelemetryAndTextReply() {
    robot_yabo_sample_t imu{};
    imu.euler_rpy_rad[0] = -0.25f;
    imu.euler_rpy_rad[1] = 0.125f;
    imu.euler_rpy_rad[2] = 1.5f;
    sensorStore->publishImu(ROBOT_SENSOR_OK, imu, millis());
    sensorStore->publishDepth(ROBOT_SENSOR_OK, {20.25, 108.75}, millis(), millis());
    sensorStore->publishRange(ROBOT_SENSOR_OK, 640, millis());
    advance(1000);
    send(Serial0, "SENS,ALL,0\nPING\n");
    advance(30);
    const std::string wire = take(Serial0);
    assert(wire.size() >= 16);
    assert(wire[0] == '\0' && uint8_t(wire[1]) == 0xA5);
    const auto end = wire.find('\0', 2);
    assert(end != std::string::npos && end + 1 <= 230);
    expect(wire.substr(end + 1), "PONG\n");
    std::string raw;
    for (size_t index = 2; index < end;) {
        const unsigned code = uint8_t(wire[index++]);
        assert(code && index + code - 1 <= end);
        raw.append(wire, index, code - 1);
        index += code - 1;
        if (code < 0xFF && index < end) raw.push_back('\0');
    }
    assert(raw.size() >= 36);
    const auto *bytes = reinterpret_cast<const uint8_t *>(raw.data());
    const auto u16 = [&](size_t offset) { return uint16_t(bytes[offset] | (uint16_t(bytes[offset + 1]) << 8)); };
    assert(bytes[0] == 1 && bytes[1] == kTelemetryHistorySize);
    assert(bytes[11] == 7 && bytes[33] == 0);
    assert(int16_t(u16(14)) == -250 && u16(16) == 125 && u16(18) == 1500);
    assert(u16(24) == 10875 && u16(26) == 2025 && u16(30) == 640);
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i + 2 < raw.size(); ++i) {
        crc ^= uint16_t(bytes[i]) << 8;
        for (unsigned bit = 0; bit < 8; ++bit) crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
    }
    assert(crc == u16(raw.size() - 2));
}

void testWiredSetupFailure() {
    auto &wired = mockUart(UART_NUM_0);
    for (int fault = 0; fault < 3; ++fault) {
        wired = {};
        Serial0.driverReady = fault != 0;
        wired.failMode = fault == 1;
        wired.failPin = fault == 2;
        setup();
        assert(pinModes[17] == OUTPUT && pinLevels[17] == LOW);
        assert(wired.rtsPin == UART_PIN_NO_CHANGE);
        expect(command(Serial0, "MOVE,FWD,100"), "");
        expectStopped();
        expect(command(Serial1, "LINK"), "LINK,NONE,READY\n");
        expect(command(Serial1, "MOVE,FWD,30"), "OK,MOTION,FWD,30\n");
        assert(duties[1] == 30 && duties[4] == 30);
        expect(command(Serial1, "MOVE,STOP"), "OK,MOTION,STOP\n");
        expectStopped();
        Serial0.incoming.clear();  // Reboot the mock port.
    }
    wired = {};
    Serial0.driverReady = true;
    setup();
    expect(command(Serial0, "HELLO"), "ACK,HELLO\n");
}

void testRangeFrameAndPwmFault() {
    uint16_t distance = 0;
    const uint8_t valid[4]{0xFF, 0x01, 0xF4, 0xF4};
    const uint8_t badCrc[4]{0xFF, 0x01, 0xF4, 0xF5};
    const uint8_t outOfRange[4]{0xFF, 0xFF, 0xFD, 0xFB};
    assert(robot_ultrasonic_decode(valid, 50, 8000, &distance) == ROBOT_SENSOR_OK && distance == 500);
    sensorStore->publishRange(ROBOT_SENSOR_OK, distance, millis() - 10);
    expect(command(Serial0, "SENS,RANGE"), "SENS,RANGE,0,10,500\n");
    assert(robot_ultrasonic_decode(badCrc, 50, 8000, &distance) == ROBOT_SENSOR_CRC);
    assert(robot_ultrasonic_decode(outOfRange, 50, 8000, &distance) == ROBOT_SENSOR_DATA);
    sensorStore->publishRange(ROBOT_SENSOR_DATA, 0, millis());
    expect(command(Serial0, "SENS,RANGE"), "SENS,RANGE,5,30,500\n");
    brokenChannel = 4;
    setup();
    expect(command(Serial0, "LINK"), "LINK,NONE,PWM_FAULT\n");
    expect(command(Serial1, "MOVE,FWD,100"), "ERR,PWM_FAULT\n");
    expectStopped();
}
#endif

}  // namespace

uint32_t millis() { return clockMs; }
uint32_t micros() { return clockMs * 1000; }
void delay(uint32_t duration) { clockMs += duration; }
void pinMode(uint8_t pin, uint8_t mode) { pinModes[pin] = mode; }
void digitalWrite(uint8_t pin, uint8_t level) { pinLevels[pin] = level; }
void gpio_set_level(gpio_num_t pin, int level) { pinLevels[pin] = level; }

double ledcSetup(uint8_t channel, uint32_t frequency, uint8_t resolution) {
    assert(frequency == 20000 && resolution == 8);
    return channel == brokenChannel ? 0 : frequency;
}

void ledcAttachPin(uint8_t pin, uint8_t channel) { pwmPins[channel] = pin; }
void ledcWrite(uint8_t channel, uint32_t value) { duties[channel] = value; }

int uart_tx_chars(uart_port_t uart, const char *data, uint32_t length) {
    auto &serial = uart == UART_NUM_0 ? Serial0 : Serial1;
    const auto count = std::min(length, fifoChunkSize);
    serial.sent.append(data, count);
    return count;
}

void startSensors(SensorReadings &readings) {
    sensorStore = &readings;
    readings.setDepthTaskAvailable();
}

int main() {
    setup();
    testSerialSetup();
#if ROV_LINK_TEST
    testBenchLink();
    std::puts("PASS: bench handshake, sensor reply, no PWM and no drive on either link");
#else
    testSetupAndMotorCommands();
    testWiredTurnaround();
    testMotionAndArbitration();
    testFramingAndStopWhileBusy();
    testSensorRepliesAndZero();
    testBinaryTelemetryAndTextReply();
    testWiredSetupFailure();
    testRangeFrameAndPwmFault();
    std::puts("PASS: RS485 EN, turnaround and fault isolation, PWM and control, ESTOP, sensor snapshots and zeroing, binary telemetry, range and PWM fault");
#endif
}
