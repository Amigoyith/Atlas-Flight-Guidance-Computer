/**
 * @file atlas_fin_control.h
 * @brief Fin-tab control: state estimate -> control law (desired wrench) -> CFD allocation ->
 *        four fin deflections -> servo pulses.
 *
 * Pipeline per step (10 ms):
 * 1. Gate: the caller's enable (Flight Stage Control: coast; ground test: armed), the
 *    estimate's validity bits, its uncertainty (airspeed sigma, tilt sigma), and airspeed at or
 *    above the CFD minimum. Otherwise the fins slew back to 0 deg and the control law resets.
 * 2. Control law (atlas_attitude_controller.h): attitude + ADRC -> desired body moments.
 * 3. Allocation: the four deflections that produce the desired moments about the real CG,
 *    using the CFD loads of every fin at the current airspeed and altitude (each fin's loads
 *    rotated by its azimuth, moments moved from the CFD CG to the vehicle CG with the CFD
 *    forces). Solved by 3 Gauss-Newton steps of a weighted, regularized least-squares problem
 *    with the deflection limit (warm-started from the applied deflections).
 * 4. Limits: +-max_deflection_deg, slew-rate limit. The wrench the applied deflections produce
 *    (CFD) is reported and fed back to the control law's observer.
 * 5. Servo map: pulse = neutral + us_per_deg * deflection (sign = servo direction).
 *
 * Fins: fin i sits at azimuth 90 deg x i, counterclockwise seen from above starting at body +X.
 * Deflection sign is the CFD's: positive gives lift toward the fin's +z (x span out, y to the
 * nose, z = x cross y).
 *
 * Major functions: AtlasFinControl_DefaultConfig, Init, Reset, Step, Hold.
 * Pure C: no HAL, RTOS or allocation.
 */
#ifndef ATLAS_FIN_CONTROL_H
#define ATLAS_FIN_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "atlas_attitude_controller.h"
#include "atlas_fin_model.h"
#include "atlas_state_estimate.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ATLAS_FIN_COUNT 4U

/** @brief Vehicle, allocation limits and servo map. */
typedef struct
{
    AtlasAttitudeConfig law;                 /**< Control law, inertia and active axes. */
    float cg_y_m;                            /**< Vehicle CG above the base (CFD moments are about 0.66 m). */
    float max_deflection_deg;                /**< Commanded limit (CFD sampled up to 30 deg). */
    float slew_deg_per_s;                    /**< Deflection rate limit. */
    float min_airspeed_m_s;                  /**< No control below this (not below the CFD minimum). */
    float max_airspeed_std_m_s;              /**< Estimate rejected above this airspeed sigma. */
    float max_tilt_std_rad;                  /**< ...or this tilt sigma (when attitude is used). */
    float moment_weight[3];                  /**< Allocation weights on the moment error (default 1/I: roll first). */
    float effort_weight;                     /**< Allocation regularization on deflection (weighted units). */
    float servo_neutral_us[ATLAS_FIN_COUNT];
    float servo_us_per_deg[ATLAS_FIN_COUNT]; /**< Sign = servo direction for +deflection. */
    float min_pulse_us, max_pulse_us;
} AtlasFinControlConfig;

/** @brief What the step did. */
typedef enum
{
    ATLAS_FIN_CONTROL_OFF = 0,              /**< Not enabled by the caller: fins to 0. */
    ATLAS_FIN_CONTROL_ACTIVE = 1,
    ATLAS_FIN_CONTROL_LOW_AIRSPEED = 2,     /**< Below min_airspeed_m_s: fins to 0. */
    ATLAS_FIN_CONTROL_INVALID_INPUT = 3,    /**< A needed estimate is not valid, or dt is bad: fins to 0. */
    ATLAS_FIN_CONTROL_NOT_CONFIGURED = 4,
    ATLAS_FIN_CONTROL_UNCERTAIN = 5         /**< Estimate too uncertain (sigma limits): fins to 0. */
} AtlasFinControlState;

/** @brief Step result. */
typedef struct
{
    AtlasFinControlState state;
    AtlasAttitudeOutput law;                /**< Requested wrench, rate commands, disturbances. */
    AtlasWrench achieved;                   /**< CFD wrench of the applied deflections (about the CG). */
    float deflection_deg[ATLAS_FIN_COUNT];  /**< Applied (after limits). */
    uint16_t pulse_us[ATLAS_FIN_COUNT];
    float airspeed_m_s, altitude_msl_m;     /**< Model inputs used (after clamping). */
    bool saturated, rate_limited, airspeed_clamped, altitude_clamped;
} AtlasFinControlOutput;

/** @brief Controller state. */
typedef struct
{
    AtlasFinControlConfig config;
    bool configured;
    AtlasAttitudeController law;
    AtlasFinModelPoint model;
    float deflection_deg[ATLAS_FIN_COUNT];
    float applied_moment_n_m[3];
} AtlasFinControl;

/** @brief Fill test-flight defaults (roll only, +-10 deg, 400 deg/s, KST 10 us/deg).
 * @param c Result. */
void AtlasFinControl_DefaultConfig(AtlasFinControlConfig *c);
/** @brief Validate and reset. @param s State. @param c Configuration (copied).
 * @return False on an invalid configuration. */
bool AtlasFinControl_Init(AtlasFinControl *s, const AtlasFinControlConfig *c);
/** @brief Fins to 0 deg, control law cleared. @param s State. */
void AtlasFinControl_Reset(AtlasFinControl *s);
/**
 * @brief One control step.
 * @param s State. @param est State estimate (EKF). @param dt_s Time since the previous step.
 * @param enable Caller's permission (coast in flight; armed on the ground). @param out Result.
 */
void AtlasFinControl_Step(AtlasFinControl *s, const AtlasStateEstimate *est, float dt_s, bool enable,
                          AtlasFinControlOutput *out);
/** @brief Command fixed deflections (pad fin check, neutral), no control law or slew.
 * @param s State. @param deflection_deg Per fin (clamped to the limit). @param out Result. */
void AtlasFinControl_Hold(AtlasFinControl *s, const float deflection_deg[ATLAS_FIN_COUNT], AtlasFinControlOutput *out);

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_FIN_CONTROL_H */
