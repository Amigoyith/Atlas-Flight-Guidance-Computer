/**
 * @file atlas_state.h
 * @brief AtlasState: the single vehicle-state record every estimator fills and every consumer reads.
 *
 * Major functions:
 * - None; declares AtlasState and its flag bits. This is the integration endpoint: any estimator
 *   (the supplied AtlasNav + Fusion pair, or a full EKF) writes one AtlasState per step, and
 *   consumers such as AtlasCanard_InputFromState() read only this record.
 *
 * Frame: ENU, origin at the pad, +Z up. Quaternion rotates SENSOR axes into ENU (Fusion's
 * convention, w,x,y,z). Units are SI except rate_dps. A quaternion holds attitude only, so
 * position and velocity are separate 3-vectors; a tensor or dual quaternion adds nothing here.
 */
#ifndef ATLAS_STATE_H
#define ATLAS_STATE_H
#include <stdint.h>

/** @brief AtlasState.flags bits. A clear bit means the matching field must not be used. */
#define ATLAS_STATE_ATTITUDE_VALID (1U << 0)  /**< quaternion and rate_dps are usable. */
#define ATLAS_STATE_VELOCITY_VALID (1U << 1)  /**< velocity_m_s is usable (zero on the pad). */
#define ATLAS_STATE_POSITION_VALID (1U << 2)  /**< position_m is usable. */
#define ATLAS_STATE_LAUNCHED       (1U << 3)  /**< Boost detected; position/velocity are integrating. */
#define ATLAS_STATE_BARO_AIDED     (1U << 4)  /**< Vertical channel corrected by the barometer. */
#define ATLAS_STATE_GNSS_AIDED     (1U << 5)  /**< Position/velocity corrected by a GNSS fix. */
#define ATLAS_STATE_GNSS_ORIGIN    (1U << 6)  /**< Horizontal origin is a GNSS fix; else it is the pad (0,0). */

/** @brief One estimator output. 96 bytes; copy it, do not retain pointers across steps. */
typedef struct
{
    float quaternion[4];       /**< Sensor -> ENU attitude, w,x,y,z, unit length. */
    float rate_dps[3];         /**< Bias-corrected body angular rate, sensor axes, deg/s. */
    float position_m[3];       /**< East, North, Up relative to the pad. */
    float velocity_m_s[3];     /**< East, North, Up. */
    float accel_earth_m_s2[3]; /**< Specific force minus gravity, ENU (zero while on the pad). */
    float pos_sigma_m[3];      /**< 1-sigma position, or 0 when the estimator provides none. */
    float vel_sigma_m_s[3];    /**< 1-sigma velocity, or 0 when the estimator provides none. */
    uint32_t timestamp_us;     /**< MCU time of the newest inertial sample (wraps ~71.6 min). */
    uint32_t flags;            /**< ATLAS_STATE_* bits. */
} AtlasState;

#endif
