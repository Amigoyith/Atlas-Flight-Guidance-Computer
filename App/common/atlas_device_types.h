/**
 * @file atlas_device_types.h
 * @brief Data types that device drivers produce and the RTOS snapshot and commands carry.
 *
 * Kept apart from the driver headers so that code reading sensor data (the RTOS access
 * API, flight and bench applications) does not have to include any driver.
 *
 * Major functions: none (types only). Producers: atlas_adxl375, atlas_lsm6dsv16b,
 * atlas_mmc5983ma, atlas_ms5611, atlas_gnss, atlas_led, atlas_rfd900x.
 */
#ifndef ATLAS_DEVICE_TYPES_H
#define ATLAS_DEVICE_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ATLAS_RFD900X_RESPONSE_CAPACITY (768U)

/** @brief Raw and engineering-unit acceleration from one coherent sample. */
typedef struct
{
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;
    float x_g;
    float y_g;
    float z_g;
    uint32_t timestamp_ms;
} AtlasAdxl375Sample;

/** @brief One coherent direct-register IMU sample. */
typedef struct
{
    int16_t raw_temperature;
    int16_t raw_gyro_x;
    int16_t raw_gyro_y;
    int16_t raw_gyro_z;
    int16_t raw_accel_x;
    int16_t raw_accel_y;
    int16_t raw_accel_z;
    float temperature_c;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    uint32_t timestamp_ms;
} AtlasLsm6dsv16bSample;

/** @brief One raw 18-bit XYZ conversion. */
typedef struct
{
    uint32_t x;
    uint32_t y;
    uint32_t z;
} AtlasMmc5983maRaw;

/** @brief Magnetic field in gauss and the raw source conversion. */
typedef struct
{
    AtlasMmc5983maRaw raw;
    float x_gauss;
    float y_gauss;
    float z_gauss;
    uint32_t timestamp_ms;
    /** Nominal conversion midpoint on the shared microsecond timebase (0 if absent). */
    uint32_t timestamp_us;
} AtlasMmc5983maField;

/** @brief Compensated pressure and temperature with raw conversion values. */
typedef struct
{
    uint32_t raw_pressure_d1;
    uint32_t raw_temperature_d2;
    int32_t pressure_pa;
    int32_t temperature_centi_c;
    uint32_t timestamp_ms;
    /** Nominal pressure-conversion midpoint on the microsecond timebase (0 if absent). */
    uint32_t timestamp_us;
} AtlasMs5611Sample;

/** @brief Fully decoded UBX-NAV-PVT navigation solution. */
typedef struct
{
    uint32_t time_of_week_ms;
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint8_t valid_flags;
    uint32_t time_accuracy_ns;
    int32_t nanoseconds;
    uint8_t fix_type;
    uint8_t flags;
    uint8_t flags2;
    uint8_t satellites_used;
    int32_t longitude_1e7_deg;
    int32_t latitude_1e7_deg;
    int32_t height_ellipsoid_mm;
    int32_t height_msl_mm;
    uint32_t horizontal_accuracy_mm;
    uint32_t vertical_accuracy_mm;
    int32_t velocity_north_mm_s;
    int32_t velocity_east_mm_s;
    int32_t velocity_down_mm_s;
    int32_t ground_speed_mm_s;
    int32_t heading_motion_1e5_deg;
    uint32_t speed_accuracy_mm_s;
    uint32_t heading_accuracy_1e5_deg;
    uint16_t position_dop_0p01;
    uint8_t flags3;
    int32_t heading_vehicle_1e5_deg;
    int16_t magnetic_declination_1e2_deg;
    uint16_t magnetic_accuracy_1e2_deg;
    uint32_t received_at_ms;
} AtlasGnssNavPvt;

/** @brief Captured GNSS time-pulse state. */
typedef struct
{
    volatile uint32_t latest_capture_us;
    volatile uint32_t period_us;
    volatile uint32_t pulse_count;
    volatile bool valid_period;
} AtlasGnssPps;

/** @brief Legacy binary RGB request encodings; only OFF is supported on rev-0.1. */
typedef enum
{
    ATLAS_LED_OFF = 0x00,
    ATLAS_LED_RED = 0x01,
    ATLAS_LED_GREEN = 0x02,
    ATLAS_LED_BLUE = 0x04,
    ATLAS_LED_YELLOW = 0x03,
    ATLAS_LED_MAGENTA = 0x05,
    ATLAS_LED_CYAN = 0x06,
    ATLAS_LED_WHITE = 0x07
} AtlasLedColor;

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_DEVICE_TYPES_H */
