#include "robot_sensors.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24,
               "Yabo requires IEEE 754 binary32 floats");

static int valid_bus(const robot_sensor_bus_t *bus)
{
    return bus != NULL && bus->write != NULL && bus->read != NULL;
}

static int read_register(const robot_sensor_bus_t *bus, uint8_t addr,
                         uint8_t reg, uint8_t *data, uint8_t size)
{
    if (bus->write(bus->context, addr, &reg, 1) != 0) {
        return 0;
    }
    return bus->read(bus->context, addr, data, size) == 0;
}

static int16_t read_i16_le(const uint8_t *p)
{
    int32_t value = (uint32_t)p[0] | ((uint32_t)p[1] << 8);
    return (int16_t)(value >= 32768 ? value - 65536 : value);
}

static float read_f32_le(const uint8_t *p)
{
    uint32_t bits = (uint32_t)p[0] | ((uint32_t)p[1] << 8)
                    | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

robot_sensor_status_t robot_yabo_read(const robot_sensor_bus_t *bus,
                                      robot_yabo_sample_t *out)
{
    if (!valid_bus(bus) || out == NULL) {
        return ROBOT_SENSOR_ARGUMENT;
    }
    uint8_t raw[18], attitude[28];
    if (!read_register(bus, ROBOT_YABO_ADDRESS, 0x04, raw, sizeof(raw))
        || !read_register(bus, ROBOT_YABO_ADDRESS, 0x16, attitude, sizeof(attitude))) {
        return ROBOT_SENSOR_IO;
    }
    robot_yabo_sample_t sample;
    for (unsigned i = 0; i < 3; ++i) {
        sample.accel_m_s2[i] = read_i16_le(raw + 2 * i) * (16.0f * 9.80665f / 32767.0f);
        sample.gyro_rad_s[i] = read_i16_le(raw + 6 + 2 * i) * (2000.0f * 0.01745329252f / 32767.0f);
        sample.mag_lsb[i] = read_i16_le(raw + 12 + 2 * i);
        sample.euler_rpy_rad[i] = read_f32_le(attitude + 16 + 4 * i);
        if (!isfinite(sample.euler_rpy_rad[i])) {
            return ROBOT_SENSOR_DATA;
        }
    }
    for (unsigned i = 0; i < 4; ++i) {
        sample.quat_wxyz[i] = read_f32_le(attitude + 4 * i);
        if (!isfinite(sample.quat_wxyz[i])) {
            return ROBOT_SENSOR_DATA;
        }
    }
    *out = sample;
    return ROBOT_SENSOR_OK;
}

static unsigned prom_crc(const uint16_t prom[7])
{
    uint16_t remainder = 0;
    for (unsigned i = 0; i < 16; ++i) {
        unsigned word = i < 14 ? prom[i / 2] : 0;
        if (i == 0) {
            word &= 0x0FFF;
        }
        remainder ^= (i % 2 ? word : word >> 8) & 0xFF;
        for (unsigned bit = 0; bit < 8; ++bit) {
            remainder = (uint16_t)((remainder << 1) ^ (remainder & 0x8000 ? 0x3000 : 0));
        }
    }
    return remainder >> 12;
}

robot_sensor_status_t robot_pressure_init(const robot_sensor_bus_t *bus,
                                           robot_pressure_t *sensor)
{
    if (sensor == NULL) {
        return ROBOT_SENSOR_ARGUMENT;
    }
    sensor->ready = 0;
    if (!valid_bus(bus) || bus->delay_ms == NULL) {
        return ROBOT_SENSOR_ARGUMENT;
    }
    const uint8_t reset = 0x1E;
    if (bus->write(bus->context, ROBOT_PRESSURE_ADDRESS, &reset, 1) != 0) {
        return ROBOT_SENSOR_IO;
    }
    bus->delay_ms(bus->context, 5);
    for (unsigned i = 0; i < 7; ++i) {
        uint8_t data[2];
        if (!read_register(bus, ROBOT_PRESSURE_ADDRESS, (uint8_t)(0xA0 + 2 * i),
                           data, sizeof(data))) {
            return ROBOT_SENSOR_IO;
        }
        sensor->prom[i] = (uint16_t)((data[0] << 8) | data[1]);
    }
    if (prom_crc(sensor->prom) != sensor->prom[0] >> 12) {
        return ROBOT_SENSOR_CRC;
    }
    for (unsigned i = 1; i <= 6; ++i) {
        if (sensor->prom[i] == 0 || sensor->prom[i] == UINT16_MAX) {
            return ROBOT_SENSOR_DATA;
        }
    }
    sensor->ready = 1;
    return ROBOT_SENSOR_OK;
}

static int read_adc(const robot_sensor_bus_t *bus, uint8_t command, uint32_t *value)
{
    uint8_t data[3];
    if (bus->write(bus->context, ROBOT_PRESSURE_ADDRESS, &command, 1) != 0) {
        return 0;
    }
    bus->delay_ms(bus->context, 12);
    if (!read_register(bus, ROBOT_PRESSURE_ADDRESS, 0x00, data, sizeof(data))) {
        return 0;
    }
    *value = ((uint32_t)data[0] << 16) | ((uint32_t)data[1] << 8) | data[2];
    return 1;
}

robot_sensor_status_t robot_pressure_read(const robot_sensor_bus_t *bus,
                                           const robot_pressure_t *sensor,
                                           robot_pressure_sample_t *out)
{
    if (!valid_bus(bus) || bus->delay_ms == NULL || sensor == NULL || out == NULL) {
        return ROBOT_SENSOR_ARGUMENT;
    }
    if (!sensor->ready) {
        return ROBOT_SENSOR_NOT_READY;
    }
    uint32_t d1, d2;
    if (!read_adc(bus, 0x48, &d1) || !read_adc(bus, 0x58, &d2)) {
        return ROBOT_SENSOR_IO;
    }
    if (d1 == 0 || d1 == 0xFFFFFF || d2 == 0 || d2 == 0xFFFFFF) {
        return ROBOT_SENSOR_DATA;
    }

    /* MS5837-02BA compensation. Pressure output is absolute kPa. */
    const uint16_t *c = sensor->prom;
    const double dt = d2 - c[5] * 256.0;
    double temp = 2000 + dt * c[6] / 8388608.0;
    double off = c[2] * 131072.0 + c[4] * dt / 64;
    double sens = c[1] * 65536.0 + c[3] * dt / 128;
    if (temp < 2000) {
        const double cold = (temp - 2000) * (temp - 2000);
        temp -= 11 * dt * dt / 34359738368.0;
        off -= 31 * cold / 8;
        sens -= 63 * cold / 32;
    }
    const robot_pressure_sample_t sample = {
        .temperature_c = temp / 100,
        .pressure_kpa = (d1 * sens / 2097152.0 - off) / 32768000.0
    };
    *out = sample;
    return ROBOT_SENSOR_OK;
}

double robot_depth_m(double pressure_kpa, double surface_kpa, double density_kg_m3)
{
    if (!isfinite(pressure_kpa) || !isfinite(surface_kpa)
        || !isfinite(density_kg_m3) || density_kg_m3 <= 0) {
        return NAN;
    }
    return (pressure_kpa - surface_kpa) * 1000 / (density_kg_m3 * 9.80665);
}

robot_sensor_status_t robot_ultrasonic_decode(const uint8_t frame[4],
                                             uint16_t blind_mm, uint16_t range_mm,
                                             uint16_t *distance_mm) {
    if (!frame || !distance_mm || range_mm == 0 || blind_mm > range_mm) {
        return ROBOT_SENSOR_ARGUMENT;
    }
    if (frame[0] != 0xFFu) {
        return ROBOT_SENSOR_DATA;
    }
    if ((uint8_t)(frame[0] + frame[1] + frame[2]) != frame[3]) {
        return ROBOT_SENSOR_CRC;
    }
    const uint16_t value = ((uint16_t)frame[1] << 8) | frame[2];
    if (value == 0 || value < blind_mm || value > range_mm) {
        return ROBOT_SENSOR_DATA;
    }
    *distance_mm = value;
    return ROBOT_SENSOR_OK;
}

robot_sensor_status_t robot_ultrasonic_read(const robot_ultrasonic_uart_t *uart,
                                           uint16_t blind_mm, uint16_t range_mm,
                                           uint16_t *distance_mm) {
    if (!uart || !uart->exchange || !distance_mm || range_mm == 0 || blind_mm > range_mm) {
        return ROBOT_SENSOR_ARGUMENT;
    }
    uint8_t frame[4];
    if (uart->exchange(uart->context, 0x00u, frame, sizeof(frame)) != 0) {
        return ROBOT_SENSOR_IO;
    }
    return robot_ultrasonic_decode(frame, blind_mm, range_mm, distance_mm);
}
