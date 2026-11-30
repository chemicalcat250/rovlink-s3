#include <Arduino.h>
#include <Wire.h>
#include "robot_sensors.h"

static int writeI2c(void *, uint8_t address, const uint8_t *data, uint8_t size) {
    Wire.beginTransmission(address);
    Wire.write(data, size);
    return Wire.endTransmission();
}

static int readI2c(void *, uint8_t address, uint8_t *data, uint8_t size) {
    if (Wire.requestFrom(address, size) != size) {
        return -1;
    }
    for (uint8_t i = 0; i < size; ++i) {
        data[i] = Wire.read();
    }
    return 0;
}

static void waitMs(void *, uint32_t ms) {
    delay(ms);
}

static int exchangeUltrasonic(void *, uint8_t trigger, uint8_t *reply, uint8_t size) {
    while (Serial1.available()) Serial1.read();
    if (Serial1.write(trigger) != 1) return -1;
    Serial1.flush();
    return Serial1.readBytes(reply, size) == size ? 0 : -1;
}

static const robot_ultrasonic_uart_t ultrasonic = {nullptr, exchangeUltrasonic};
static const robot_sensor_bus_t bus = {nullptr, writeI2c, readI2c, waitMs};
static robot_pressure_t pressure{};
static bool haveSurface = false;
static double surfaceKpa = 0.0;

void setup() {
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, 1, 2);  // ESP32 RX, TX
    Serial1.setTimeout(80);
    Wire.begin(8, 9, 100000);
    Wire.setTimeOut(20);
}

void loop() {
    robot_yabo_sample_t imu;
    const auto imuStatus = robot_yabo_read(&bus, &imu);
    if (imuStatus == ROBOT_SENSOR_OK) {
        Serial.printf("IMU roll/pitch/yaw rad: %.3f %.3f %.3f\n",
                      imu.euler_rpy_rad[0], imu.euler_rpy_rad[1], imu.euler_rpy_rad[2]);
    } else {
        Serial.printf("IMU status: %d\n", imuStatus);
    }

    auto pressureStatus = pressure.ready ? ROBOT_SENSOR_OK : robot_pressure_init(&bus, &pressure);
    robot_pressure_sample_t sample;
    if (pressureStatus == ROBOT_SENSOR_OK) {
        pressureStatus = robot_pressure_read(&bus, &pressure, &sample);
    }
    if (pressureStatus == ROBOT_SENSOR_OK) {
        if (!haveSurface) {
            surfaceKpa = sample.pressure_kpa;
            haveSurface = true;
        }
        Serial.printf("Pressure %.3f kPa, temperature %.2f C, relative depth %.3f m\n",
                      sample.pressure_kpa, sample.temperature_c,
                      robot_depth_m(sample.pressure_kpa, surfaceKpa, 1000.0));
    } else {
        Serial.printf("Pressure status: %d\n", pressureStatus);
        pressure.ready = 0;
    }
    uint16_t distanceMm;
    const auto ultrasonicStatus = robot_ultrasonic_read(&ultrasonic, 50, 8000, &distanceMm);
    if (ultrasonicStatus == ROBOT_SENSOR_OK) {
        Serial.printf("Ultrasonic distance: %u mm\n", static_cast<unsigned>(distanceMm));
    } else {
        Serial.printf("Ultrasonic status: %d\n", ultrasonicStatus);
    }
    delay(500);
}
