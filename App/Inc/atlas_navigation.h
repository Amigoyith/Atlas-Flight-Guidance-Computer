/**
 * @file atlas_navigation.h
 * @brief Low-memory position/velocity estimator that rides on any attitude source.
 *
 * Major functions:
 * - AtlasNav_Init()/Reset(): configure and clear. AtlasNav_DefaultConfig(): conservative gains.
 * - AtlasNav_Propagate(): rotate specific force into ENU, remove gravity, integrate (inertial rate).
 * - AtlasNav_UpdateBaro(): pad-pressure capture, then vertical correction (10 Hz).
 * - AtlasNav_UpdateGnss(): pad origin capture, then position/velocity correction (10 Hz).
 * - AtlasNav_GetState(): fill an AtlasState, the endpoint consumers read.
 *
 * Fixed-gain observer: no matrices, no covariance, about 120 bytes of state, no allocation.
 * It is NOT a Kalman filter: gains are constants, so it cannot weigh sensors by their current
 * accuracy. Replace it with a full estimator by filling AtlasState yourself (see atlas_state.h);
 * nothing downstream depends on this module. The attitude comes from the caller (Fusion or
 * your own), so a gyro-only attitude error after launch appears here as a tilted gravity
 * subtraction: 1 degree of tilt at 5 g is about 0.86 m/s^2 of false horizontal acceleration.
 */
#ifndef ATLAS_NAVIGATION_H
#define ATLAS_NAVIGATION_H
#include <stdbool.h>
#include <stdint.h>
#include "atlas_state.h"

/** @brief Observer tuning. Corner frequencies are rad/s; position gain 2w, velocity gain w^2. */
typedef struct
{
    float baro_corner_rad_s;    /**< Vertical baro bandwidth. Lower trusts the accelerometer more. */
    float gnss_pos_corner_rad_s;/**< GNSS position bandwidth, all three axes. */
    float gnss_vel_gain;        /**< GNSS velocity innovation gain per update, 0..1. */
    float baro_max_speed_m_s;   /**< Baro ignored above this speed (shock, dynamic-pressure error). */
    float gnss_max_hacc_m;      /**< Fix rejected if horizontal accuracy is worse than this. */
    float gnss_max_vacc_m;      /**< Fix rejected if vertical accuracy is worse than this. */
    float pad_pressure_blend;   /**< Pad pressure low-pass weight per sample, 0..1. */
} AtlasNavConfig;

/** @brief GNSS fix as the estimator needs it; copy from AtlasGnssNavPvt (no HAL dependency here). */
typedef struct
{
    int32_t latitude_1e7_deg, longitude_1e7_deg, height_msl_mm;
    int32_t velocity_north_mm_s, velocity_east_mm_s, velocity_down_mm_s;
    uint32_t horizontal_accuracy_mm, vertical_accuracy_mm;
    uint8_t fix_type;            /**< 3 = 3-D fix. */
    bool fix_ok;                 /**< NAV-PVT flags bit 0 (gnssFixOK). */
} AtlasNavGnss;

/** @brief One inertial step: the attitude is supplied, not computed here. */
typedef struct
{
    float quaternion[4];  /**< Sensor -> ENU, w,x,y,z. */
    float accel_g[3];     /**< Raw specific force, sensor axes, g (+1 g up at rest). */
    float gyro_dps[3];    /**< Bias-corrected rate, sensor axes. */
    uint32_t timestamp_us;
    bool launched;        /**< Latched launch from the attitude estimator or flight logic. */
} AtlasNavInertial;

/** @brief Private estimator state. */
typedef struct
{
    AtlasNavConfig cfg;
    float pos[3], vel[3], acc[3];
    float q[4], rate_dps[3];
    float pad_pressure_pa;
    int32_t lat0, lon0, msl0_mm;
    float cos_lat0;
    uint32_t last_us, last_baro_us, last_gnss_us, baro_ok_us, gnss_ok_us;
    bool have_time, have_pad_pressure, have_origin, launched, baro_ok, gnss_ok;
} AtlasNav;

/** @brief Conservative defaults. @param c Output. */
void AtlasNav_DefaultConfig(AtlasNavConfig *c);
/** @brief Configure and clear. @param n State. @param c Config or NULL for defaults.
 * @return False if a gain is non-finite or out of range; state is then cleared with defaults. */
bool AtlasNav_Init(AtlasNav *n, const AtlasNavConfig *c);
/** @brief Clear all state, keeping the configuration. @param n State. */
void AtlasNav_Reset(AtlasNav *n);
/** @brief Integrate one inertial sample. Holds zero on the pad; integrates after launch.
 * @param n State. @param in Sample. @return False (state held) on non-finite data, a non-unit
 * quaternion, or a time step outside 0 < dt <= 0.1 s. */
bool AtlasNav_Propagate(AtlasNav *n, const AtlasNavInertial *in);
/** @brief Barometer update. On the pad it only learns the reference pressure.
 * @param n State. @param pressure_pa Compensated pressure. @param timestamp_us Sample time.
 * @return True if the vertical channel was corrected. */
bool AtlasNav_UpdateBaro(AtlasNav *n, float pressure_pa, uint32_t timestamp_us);
/** @brief GNSS update. On the pad it only sets the origin; after launch it corrects.
 * @param n State. @param g Fix. @param timestamp_us Receipt time. @return True if applied. */
bool AtlasNav_UpdateGnss(AtlasNav *n, const AtlasNavGnss *g, uint32_t timestamp_us);
/** @brief Fill the endpoint record. @param n State. @param out Result.
 * @return False if no inertial sample has been accepted yet (out is zeroed). */
bool AtlasNav_GetState(const AtlasNav *n, AtlasState *out);
#endif
