/**
 * @file atlas_attitude_controller.h
 * @brief Control law: attitude outer loop + ADRC rate loops -> desired body wrench
 *        (forces and moments). Fin angles are produced separately (atlas_fin_control.h).
 *
 * Desired state: the nose held along a target direction (default ENU up) and the roll either
 * stopped (rate 0, test flight) or held at the angle captured when control started.
 *
 * Outer loop (attitude -> rate command, body axes):
 * - Tilt (pitch/yaw, body X and Z): e = R' (nose x target), rate_cmd = k_tilt e, limited.
 * - Roll (body Y): RATE_ZERO -> 0; ANGLE_HOLD -> k_roll * roll angle error.
 *
 * Inner loop per axis: first-order linear ADRC (active disturbance rejection control). The
 * plant is w' = a + f, with a the angular acceleration the fins apply and f everything else
 * (aerodynamic damping, fin misalignment, cross-coupling, model error). An extended state
 * observer (bandwidth wo) estimates z1 ~ w and z2 ~ f from the measured rate and the
 * acceleration actually applied (from the CFD moment of the applied deflections, so fin
 * saturation cannot wind it up). Law: a_cmd = wc (rate_cmd - z1) - z2.
 *
 * Physics: moment = I a_cmd + w x (I w) with the full (diagonal) inertia of the vehicle.
 * Roll first: pitch/yaw authority fades out between tilt_full_roll_rad_s and
 * tilt_zero_roll_rad_s of roll rate, because a spinning rocket's gyroscopic coupling would
 * otherwise use all the tab authority and leave none to stop the spin.
 * Inactive axes request zero moment, which makes the allocation keep them undisturbed.
 * Forces: requested 0 (four tabs cannot command lateral force independently of moment);
 * the achieved forces are reported by the allocation.
 *
 * Major functions: AtlasAttitude_DefaultConfig, Init, Reset, SetTarget, Step.
 * Pure C: no HAL, RTOS or allocation.
 */
#ifndef ATLAS_ATTITUDE_CONTROLLER_H
#define ATLAS_ATTITUDE_CONTROLLER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Desired (or achieved) forces and moments on the rocket, body axes, about the CG. */
typedef struct
{
    float force_n[3];    /**< X, Y, Z. */
    float moment_n_m[3]; /**< About X (pitch/yaw), Y (roll), Z (pitch/yaw). */
} AtlasWrench;

/** @brief Roll objective. */
typedef enum
{
    ATLAS_ROLL_RATE_ZERO = 0,  /**< Stop the roll (test flight). */
    ATLAS_ROLL_ANGLE_HOLD = 1  /**< Stop the roll first (rate 0), then hold the angle where it stopped:
                                *   captured once |roll rate| <= roll_capture_rad_s, so no wind-back. */
} AtlasRollMode;

/** @brief Vehicle constants and gains. */
typedef struct
{
    float inertia_kg_m2[3];      /**< Principal inertia about body X, Y (roll), Z, at the CG. */
    bool roll_active;            /**< Control roll (test flight: true). */
    bool tilt_active;            /**< Control pitch/yaw (test flight: false). */
    AtlasRollMode roll_mode;
    float k_roll_per_s;          /**< ANGLE_HOLD: roll angle error -> roll rate command. */
    float roll_capture_rad_s;    /**< ANGLE_HOLD: the angle is captured once |roll rate| is this low. */
    float k_tilt_per_s;          /**< Tilt error -> pitch/yaw rate command. */
    float max_rate_cmd_rad_s[3]; /**< Rate command limits. */
    float wc_rad_s[3];           /**< ADRC controller bandwidth per axis. */
    float wo_rad_s[3];           /**< ADRC observer bandwidth per axis (3-5 x wc). */
    bool use_disturbance;        /**< Cancel the observer's disturbance (false on the bench: no air). */
    float max_disturbance_rad_s2;/**< |z2| bound. */
    float max_moment_n_m[3];     /**< Requested moment bounds. */
    float tilt_full_roll_rad_s;  /**< Roll first: full pitch/yaw authority below this roll rate... */
    float tilt_zero_roll_rad_s;  /**< ...none above this (gyroscopic coupling of a spinning rocket). */
} AtlasAttitudeConfig;

/** @brief Controller state. */
typedef struct
{
    AtlasAttitudeConfig config;
    bool configured, have_eso, have_roll_ref;
    float target_nose_enu[3];
    float roll_ref_enu[3];       /**< Body X direction captured for ANGLE_HOLD. */
    float z1[3], z2[3];          /**< ESO: rate and disturbance estimates. */
} AtlasAttitudeController;

/** @brief Step result. */
typedef struct
{
    AtlasWrench requested;
    float rate_cmd_rad_s[3];
    float disturbance_rad_s2[3]; /**< ESO z2. */
    float tilt_error_rad;        /**< Angle between nose and target. */
    float roll_error_rad;        /**< ANGLE_HOLD only. */
} AtlasAttitudeOutput;

/** @brief Fill defaults (roll active, rate zero; pitch/yaw built but inactive). @param c Result. */
void AtlasAttitude_DefaultConfig(AtlasAttitudeConfig *c);
/** @brief Validate and reset. @param s State. @param c Configuration (copied).
 * @return False on an invalid configuration. */
bool AtlasAttitude_Init(AtlasAttitudeController *s, const AtlasAttitudeConfig *c);
/** @brief Clear the observer and the captured roll reference. @param s State. */
void AtlasAttitude_Reset(AtlasAttitudeController *s);
/** @brief Set the nose target direction (ENU, need not be unit). @param s State.
 * @param nose_enu Direction. @return False for a zero vector. */
bool AtlasAttitude_SetTarget(AtlasAttitudeController *s, const float nose_enu[3]);
/**
 * @brief One control update.
 * @param s State. @param q_body_to_enu Attitude (w, x, y, z). @param rate_rad_s Body rates.
 * @param dt_s Interval. @param applied_moment_n_m Moment the fins produced last step (CFD at the
 *        applied deflections), body axes. @param out Result.
 * @return False if not configured or an input is invalid (out zeroed).
 */
bool AtlasAttitude_Step(AtlasAttitudeController *s, const float q_body_to_enu[4], const float rate_rad_s[3],
                        float dt_s, const float applied_moment_n_m[3], AtlasAttitudeOutput *out);

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_ATTITUDE_CONTROLLER_H */
