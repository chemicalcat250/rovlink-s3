#ifndef ROBOT_SENSORS_H
#define ROBOT_SENSORS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ROBOT_YABO_ADDRESS 0x23u
#define ROBOT_PRESSURE_ADDRESS 0x76u

typedef enum {
    ROBOT_SENSOR_OK = 0,
    ROBOT_SENSOR_ARGUMENT,
    ROBOT_SENSOR_IO,
    ROBOT_SENSOR_CRC,
    ROBOT_SENSOR_NOT_READY,
    ROBOT_SENSOR_DATA
} robot_sensor_status_t;

/* Callbacks return 0 only when the complete transfer succeeds.
 * Addresses are unshifted, 7-bit. write and read each end in STOP. */
typedef struct {
    void *context;
    int (*write)(void *context, uint8_t addr, const uint8_t *data, uint8_t size);
    int (*read)(void *context, uint8_t addr, uint8_t *data, uint8_t size);
    void (*delay_ms)(void *context, uint32_t ms);
} robot_sensor_bus_t;

typedef struct {
    float accel_m_s2[3];
    float gyro_rad_s[3];
    int16_t mag_lsb[3];
    float quat_wxyz[4];
    float euler_rpy_rad[3];
} robot_yabo_sample_t;

typedef struct {
    uint16_t prom[7];
    uint8_t ready;
} robot_pressure_t;

typedef struct {
    double temperature_c;
    double pressure_kpa;
} robot_pressure_sample_t;

/* Outputs are updated only on success. Zero-init pressure state before use.
 * Each pressure read blocks for at least 24 ms at OSR 4096. */
robot_sensor_status_t robot_yabo_read(const robot_sensor_bus_t *bus,
                                      robot_yabo_sample_t *out);
robot_sensor_status_t robot_pressure_init(const robot_sensor_bus_t *bus,
                                           robot_pressure_t *sensor);
robot_sensor_status_t robot_pressure_read(const robot_sensor_bus_t *bus,
                                           const robot_pressure_t *sensor,
                                           robot_pressure_sample_t *out);

/* One UART request/reply. The callback sends the trigger, waits for exactly
 * size reply bytes, and returns 0 on success or nonzero on timeout/I/O failure. */
typedef struct {
    void *context;
    int (*exchange)(void *context, uint8_t trigger, uint8_t *reply, uint8_t size);
} robot_ultrasonic_uart_t;

/* DYP-L08 standard four-byte UART frame. Distances outside the caller's
 * inclusive [blind_mm, range_mm] or zero return ROBOT_SENSOR_DATA. */
robot_sensor_status_t robot_ultrasonic_decode(const uint8_t frame[4],
                                             uint16_t blind_mm, uint16_t range_mm,
                                             uint16_t *distance_mm);
robot_sensor_status_t robot_ultrasonic_read(const robot_ultrasonic_uart_t *uart,
                                           uint16_t blind_mm, uint16_t range_mm,
                                           uint16_t *distance_mm);

/* Capture surface_kpa at the water surface. Positive means deeper. */
double robot_depth_m(double pressure_kpa, double surface_kpa, double density_kg_m3);

#ifdef __cplusplus
}
#endif
#endif
