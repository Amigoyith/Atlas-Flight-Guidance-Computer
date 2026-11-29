/**
 * @file atlas_state_estimate.h
 * @brief The contract between state estimation and control: what the estimator provides,
 *        in which frame and units, how validity and uncertainty are marked.
 *
 * Producer: the EKF (atlas_ekf.h) or any replacement. Consumers: control
 * (AtlasFinControl_InputFromState()), flight-stage logic, telemetry and logging. Control never
 * reads a sensor, so a different estimator changes no control code.
 *
 * Frames (Source of Truth): body origin at the centre of the rocket's base, +Y along the body
 * toward the nose, +X along fin 0's span, +Z = X cross Y; fins 0-3 are numbered
 * counterclockwise seen from above. World frame ENU with its origin at the pad. Rates follow
 * the right-hand rule: a positive roll rate (about +Y) is counterclockwise seen from above.
 * Units SI. Use a field only if its ATLAS_STATE_* bit is set in valid; the *_std fields are
 * one-sigma uncertainties from the estimator's covariance.
 *
 * Polar values (Source of Truth asks for Cartesian and polar position, velocity and
 * acceleration) are derived from the Cartesian ones with AtlasState_Polar().
 *
 * Major functions: AtlasState_Polar().
 */
#ifndef ATLAS_STATE_ESTIMATE_H
#define ATLAS_STATE_ESTIMATE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** valid bits. */
#define ATLAS_STATE_ATTITUDE     (1UL << 0) /**< attitude_body_to_enu, tilt_std_rad (heading: see HEADING). */
#define ATLAS_STATE_BODY_RATES   (1UL << 1) /**< body_rate_rad_s (all three). */
#define ATLAS_STATE_VELOCITY     (1UL << 2) /**< velocity_enu_m_s, velocity_std_m_s. */
#define ATLAS_STATE_POSITION     (1UL << 3) /**< position_enu_m (from the pad). */
#define ATLAS_STATE_ACCELERATION (1UL << 4) /**< acceleration_enu_m_s2 (gravity removed). */
#define ATLAS_STATE_AIRSPEED     (1UL << 5) /**< airspeed_m_s, airspeed_std_m_s. */
#define ATLAS_STATE_ALTITUDE     (1UL << 6) /**< altitude_msl_m, altitude_std_m. */
#define ATLAS_STATE_HEADING      (1UL << 7) /**< East/north are tied to true directions (mag or GNSS). */

/** @brief One state estimate. */
typedef struct
{
    uint32_t timestamp_us;            /**< Time of the newest measurement used (wraps). */
    uint32_t valid;                   /**< ATLAS_STATE_* bits. */
    float attitude_body_to_enu[4];    /**< Unit quaternion w, x, y, z. */
    float body_rate_rad_s[3];         /**< About body X, Y (roll), Z; gyro bias removed. */
    float position_enu_m[3];          /**< From the pad. */
    float velocity_enu_m_s[3];
    float acceleration_enu_m_s2[3];   /**< Gravity removed. */
    float airspeed_m_s;               /**< True airspeed (no-wind assumption: |velocity|). */
    float altitude_msl_m;             /**< Above mean sea level. */
    float tilt_std_rad;               /**< Sigma of the nose direction (roll/pitch about horizontal axes). */
    float heading_std_rad;            /**< Sigma about vertical (large without magnetometer or GNSS). */
    float velocity_std_m_s;           /**< RSS of the velocity sigmas. */
    float airspeed_std_m_s;
    float altitude_std_m;
} AtlasStateEstimate;

/** @brief Polar form of position, velocity and acceleration. */
typedef struct
{
    float range_m, azimuth_rad, elevation_rad;            /**< Of position: azimuth from north toward east. */
    float speed_m_s, heading_rad, flight_path_rad;        /**< Of velocity. */
    float accel_m_s2, accel_heading_rad, accel_elevation_rad; /**< Of acceleration. */
} AtlasStatePolar;

/** @brief Polar form of an estimate's position, velocity and acceleration.
 * @param s Estimate. @param p Result. */
void AtlasState_Polar(const AtlasStateEstimate *s, AtlasStatePolar *p);

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_STATE_ESTIMATE_H */
