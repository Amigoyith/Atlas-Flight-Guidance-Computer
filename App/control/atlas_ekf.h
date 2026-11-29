/**
 * @file atlas_ekf.h
 * @brief Reference state estimator: 15-state error-state extended Kalman filter (ESKF)
 *        producing AtlasStateEstimate for control.
 *
 * Nominal state: attitude quaternion (IMU -> ENU), velocity and position (ENU, pad origin),
 * gyro bias and accelerometer bias (IMU axes). Error state (15): attitude error (3, IMU frame),
 * velocity (3), position (3), gyro bias (3), accelerometer bias (3).
 *
 * Sensors (all on Atlas; the BNO085 is not used):
 * - LSM6DSV16B gyro + accelerometer, every FIFO sample (480 Hz): strapdown propagation.
 *   While an accelerometer axis is clipped (+-16 g, boost) the ADXL375 (+-200 g) supplies the
 *   acceleration along the nose and the accelerometer noise is inflated.
 * - Still on the pad (detected from the IMU itself): zero-velocity and gravity updates, which
 *   calibrate tilt, gyro bias and accelerometer bias.
 * - MS5611 barometer (10 Hz): altitude; noise inflated above 200 m/s (transonic pressure error).
 * - NEO-M9N GNSS (when fixed): position and velocity with the receiver's accuracies.
 * - MMC5983MA magnetometer (optional, off by default until its axis map is verified): heading.
 * Every update is gated on its innovation (chi-square), so one bad sample is rejected.
 *
 * Alignment: after 1 s still, tilt comes from the mean accelerometer, the gyro bias from the
 * mean gyro, the pad altitude from the barometer, and the body axes from the mounting: body +Y
 * (nose) = measured "up" on the pad, body +X = fin0_axis_imu made perpendicular. Without the
 * magnetometer or GNSS velocity, heading is arbitrary (heading_std large); tilt, rates,
 * velocity, altitude and airspeed do not need it.
 *
 * Covariance is propagated every cov_decimation IMU samples (the nominal state on every
 * sample); measurement updates are sequential scalar updates. Airspeed assumes no wind.
 *
 * Major functions: AtlasEkf_DefaultConfig, Init, AddImu, AddHighG, AddBaro, AddGnss, AddMag,
 * Aligned, GetState. Pure C: no HAL, RTOS or allocation.
 */
#ifndef ATLAS_EKF_H
#define ATLAS_EKF_H

#include <stdbool.h>
#include <stdint.h>

#include "atlas_state_estimate.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ATLAS_EKF_N 15U

/** @brief Noise model, thresholds and mounting. */
typedef struct
{
    float gyro_noise;          /**< Gyro white noise, rad/s/sqrt(Hz) (vibration included). */
    float accel_noise;         /**< Accelerometer white noise, m/s^2/sqrt(Hz). */
    float gyro_bias_walk;      /**< rad/s^2/sqrt(Hz). */
    float accel_bias_walk;     /**< m/s^3/sqrt(Hz). */
    float baro_std_m;          /**< Barometric altitude sigma. */
    float baro_fast_std_m;     /**< ...above baro_fast_speed_m_s (transonic). */
    float baro_fast_speed_m_s;
    float gnss_min_pos_std_m;  /**< Floor on the receiver's position accuracy. */
    float gnss_min_vel_std_m_s;
    float mag_std;             /**< Normalized field direction sigma. */
    bool use_magnetometer;
    float zupt_std_m_s;        /**< Zero-velocity update sigma (still). */
    float gravity_std_m_s2;    /**< Gravity (tilt) update sigma (still). */
    float still_gyro_rad_s;    /**< Still: |gyro - bias| below this... */
    float still_accel_m_s2;    /**< ...and | |a| - g | below this... */
    float still_time_s;        /**< ...for this long. */
    float align_time_s;        /**< Still time averaged before alignment. */
    float accel_clip_m_s2;     /**< An axis above this is clipped (LSM6 +-16 g). */
    float gate_chi2;           /**< Reject a scalar update above this normalized innovation. */
    uint8_t cov_decimation;    /**< IMU samples per covariance propagation. */
    float fin0_axis_imu[3];    /**< Mounting: IMU direction roughly toward fin 0 (body +X). */
} AtlasEkfConfig;

/** @brief Filter state. */
typedef struct
{
    AtlasEkfConfig config;
    bool configured, aligned;
    /* Nominal state. */
    float q[4];                /**< IMU -> ENU. */
    float v[3], p[3], bg[3], ba[3];
    float P[ATLAS_EKF_N][ATLAS_EKF_N];
    /* Mounting: columns are body X, Y, Z in IMU axes (body -> IMU). */
    float body_to_imu[3][3];
    /* Latest IMU (bias not removed) and timing. */
    float gyro[3], accel[3];
    uint32_t last_us;
    bool have_time;
    /* Covariance propagation block. */
    uint8_t block_n;
    float block_dt, block_gyro[3], block_accel[3];
    bool block_clipped;
    /* Still detection and alignment averages. */
    float still_s;
    bool still;
    float align_s, align_accel[3], align_gyro[3], align_adxl[3], align_baro_m;
    uint32_t align_baro_n;
    /* Pad references. */
    float pad_msl_m;
    float adxl_up[3];          /**< ADXL375 mean while still (its own axes): nose direction. */
    float adxl[3];             /**< Latest ADXL375, m/s^2. */
    bool have_adxl, adxl_aligned;
    float mag_ref_enu[3];      /**< Field direction at alignment. */
    bool mag_ref_set;
    double gnss_lat0, gnss_lon0; /**< ENU origin (deg). */
    float gnss_h0;
    bool gnss_origin_set;
    /* Health. */
    bool baro_used, gnss_used, mag_used, clipped;
    uint32_t imu_samples, rejected, updates;
} AtlasEkf;

/** @brief Fill defaults. @param c Result. */
void AtlasEkf_DefaultConfig(AtlasEkfConfig *c);
/** @brief Reset to unaligned. @param e Filter. @param c Configuration (copied).
 * @return False on an invalid configuration. */
bool AtlasEkf_Init(AtlasEkf *e, const AtlasEkfConfig *c);
/**
 * @brief Propagate with one LSM6DSV16B sample (IMU axes). Aligns itself after align_time_s still.
 * @param e Filter. @param timestamp_us Sample time. @param gyro_rad_s Gyro. @param accel_m_s2 Specific force.
 * @return True if the state advanced.
 */
bool AtlasEkf_AddImu(AtlasEkf *e, uint32_t timestamp_us, const float gyro_rad_s[3], const float accel_m_s2[3]);
/** @brief Latest ADXL375 sample (its own axes, m/s^2), used while the LSM6 accelerometer clips.
 * @param e Filter. @param accel_m_s2 Acceleration. */
void AtlasEkf_AddHighG(AtlasEkf *e, const float accel_m_s2[3]);
/** @brief Barometer update. @param e Filter. @param pressure_pa MS5611 pressure.
 * @return True if applied (false before alignment or when gated out). */
bool AtlasEkf_AddBaro(AtlasEkf *e, float pressure_pa);
/**
 * @brief GNSS position and velocity update (call only with a 3D fix).
 * @param e Filter. @param lat_deg Latitude. @param lon_deg Longitude. @param h_msl_m Height MSL.
 * @param vel_ned_m_s Velocity north, east, down. @param h_acc_m Horizontal accuracy.
 * @param v_acc_m Vertical accuracy. @param s_acc_m_s Speed accuracy. @return True if applied.
 */
bool AtlasEkf_AddGnss(AtlasEkf *e, double lat_deg, double lon_deg, float h_msl_m, const float vel_ned_m_s[3],
                      float h_acc_m, float v_acc_m, float s_acc_m_s);
/** @brief Magnetometer update (field already in IMU axes, hard iron removed; any unit).
 * @param e Filter. @param field_imu Field. @return True if applied. */
bool AtlasEkf_AddMag(AtlasEkf *e, const float field_imu[3]);
/** @brief Aligned (initialized on the pad). @param e Filter. @return True once aligned. */
bool AtlasEkf_Aligned(const AtlasEkf *e);
/** @brief The estimate in body axes for control. @param e Filter. @param out Result. */
void AtlasEkf_GetState(const AtlasEkf *e, AtlasStateEstimate *out);

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_EKF_H */
