/**
 * @file atlas_vertical_filter.h
 * @brief 3-state vertical Kalman filter: altitude h, vertical speed v, accelerometer bias b_a.
 *
 * NOT FLIGHT-QUALIFIED. Every noise value in AtlasVfConfig is an UNTUNED placeholder:
 * bench-measure before use.
 *
 * Major functions:
 * - AtlasVf_Init()/Reset(): validate configuration, set the starting state and covariance.
 * - AtlasVf_Predict(): propagate with the world-vertical acceleration as the control input.
 * - AtlasVf_UpdateBaro(): innovation-gated baro altitude update with skip and noise-inflation hooks.
 * - AtlasVf_UpdateZeroVelocity(): pad pseudo-measurement v = 0.
 * - AtlasVf_Get(): estimate, covariance terms and the last innovation for a downstream detector.
 *
 * Model (dt = step): h' = h + v dt + 0.5 (a - b) dt^2, v' = v + (a - b) dt, b' = b. The input a is
 * the vertical specific force minus gravity (up positive), already rotated into the world frame
 * by the caller, so the filter never sees attitude. Plain C, no allocation, fixed 3x3 arithmetic,
 * no loops over data: execution time is constant per call.
 *
 * Hooks (the caller owns the policy; the filter hardcodes no Mach threshold):
 * - Baro: AtlasVfBaroInput.r_scale inflates the baro variance; .skip drops the update.
 * - Accel: AtlasVfAccelInput.saturated multiplies the accel noise by sat_accel_noise_scale and
 *   freezes bias learning, for sat_recovery_s after the last saturated step; .noise_scale is an
 *   extra caller multiplier. A clipped reading under-reports acceleration by an unknown, persistent
 *   amount that white process noise cannot represent, so the scale is large (the filter then
 *   follows the baro and v is noisy but honest). Prefer a high-g source once one is fused.
 */
#ifndef ATLAS_VERTICAL_FILTER_H
#define ATLAS_VERTICAL_FILTER_H
#include <stdbool.h>
#include <stdint.h>

/** @brief All tuning in one place. Values from DefaultConfig are UNTUNED placeholders. */
typedef struct
{
    float sigma_accel_m_s2;         /**< Accel noise driving v and h (1-sigma, per sqrt-second equivalent). */
    float sigma_bias_walk;          /**< Bias random walk, m/s^2 per sqrt(s). */
    float sigma_baro_m;             /**< Baro altitude noise, 1-sigma. */
    float sigma_zero_velocity_m_s;  /**< Pad v = 0 pseudo-measurement noise. */
    float init_sigma_h_m, init_sigma_v_m_s, init_sigma_bias_m_s2; /**< Starting 1-sigma. */
    float gate_sigma;               /**< Reject a baro innovation beyond this many sigma. */
    uint32_t max_consecutive_rejects; /**< After this many rejects in a row, re-acquire (below). */
    float reacquire_r_scale;        /**< Variance multiplier applied to the re-acquiring update. */
    float sat_accel_noise_scale;    /**< Accel noise multiplier while the accel is saturated. */
    float sat_recovery_s;           /**< Keep that inflation and the bias freeze this long after the last saturated step. */
    float max_dt_s;                 /**< Predict refuses a step longer than this. */
} AtlasVfConfig;

/** @brief Predict input. */
typedef struct
{
    float a_up_m_s2;     /**< Vertical specific force minus gravity, up positive. */
    bool saturated;      /**< Main accelerometer at/near full scale this step. */
    float noise_scale;   /**< Extra accel-noise multiplier, values below 1 are treated as 1. */
} AtlasVfAccelInput;

/** @brief Baro update input. */
typedef struct
{
    float altitude_m;    /**< Baro altitude relative to the filter's zero (the pad). */
    float r_scale;       /**< Variance multiplier, values below 1 are treated as 1 (e.g. transonic). */
    bool skip;           /**< True drops the update entirely (e.g. transonic or sensor suspect). */
} AtlasVfBaroInput;

/** @brief Outcome of a baro update. */
typedef enum
{
    ATLAS_VF_BARO_APPLIED = 0,
    ATLAS_VF_BARO_REACQUIRED,     /**< Applied after max_consecutive_rejects, with inflated variance. */
    ATLAS_VF_BARO_REJECTED_GATE,
    ATLAS_VF_BARO_SKIPPED,
    ATLAS_VF_BARO_INVALID         /**< Non-finite input or filter not initialized. */
} AtlasVfBaroResult;

/** @brief Estimate and the quantities a detector should gate on. */
typedef struct
{
    float h_m, v_m_s, bias_m_s2;
    float var_h, var_v, var_bias;      /**< Covariance diagonal. */
    float var_hv;                      /**< Cross term, for a v-confidence test. */
    float last_innovation_m;           /**< Last baro innovation (measurement - predicted h). */
    float last_innovation_sigma_m;     /**< sqrt(S) for that innovation. */
    float last_nis;                    /**< Innovation^2 / S for that innovation. */
    uint32_t baro_applied, baro_rejected, baro_skipped, baro_reacquired;
    uint32_t consecutive_rejects;
    bool initialized;
} AtlasVfOutput;

/** @brief Private filter state. */
typedef struct
{
    AtlasVfConfig cfg;
    float x[3];
    float p[3][3];
    float last_innovation, last_s, last_nis;
    uint32_t applied, rejected, skipped, reacquired, consecutive;
    float sat_hold_s;               /**< Remaining saturation recovery time. */
    bool initialized, saturated;
} AtlasVf;

/** @brief UNTUNED placeholders, bench-measure before use. @param c Output. */
void AtlasVf_DefaultConfig(AtlasVfConfig *c);
/** @brief Validate the configuration and clear the filter (uninitialized until Reset).
 * @param f Filter. @param c Config or NULL for defaults. @return False if a value is out of range;
 * the filter is then left with defaults and uninitialized. */
bool AtlasVf_Init(AtlasVf *f, const AtlasVfConfig *c);
/** @brief Start at the given altitude and speed with the configured starting covariance.
 * @param f Filter. @param h_m Altitude. @param v_m_s Vertical speed. */
void AtlasVf_Reset(AtlasVf *f, float h_m, float v_m_s);
/** @brief Propagate one step. @param f Filter. @param dt_s Step, 0 < dt <= max_dt_s.
 * @param in Acceleration input. @return False (state held) on non-finite input, a bad step or an
 * uninitialized filter. */
bool AtlasVf_Predict(AtlasVf *f, float dt_s, const AtlasVfAccelInput *in);
/** @brief Gated baro altitude update. @param f Filter. @param in Measurement and hooks.
 * @return What happened; see AtlasVfBaroResult. */
AtlasVfBaroResult AtlasVf_UpdateBaro(AtlasVf *f, const AtlasVfBaroInput *in);
/** @brief Pad pseudo-measurement v = 0. Call only while the vehicle is known to be stationary.
 * @param f Filter. @return False if not initialized. */
bool AtlasVf_UpdateZeroVelocity(AtlasVf *f);
/** @brief Copy the estimate and diagnostics. @param f Filter. @param out Result (zeroed if f is NULL). */
void AtlasVf_Get(const AtlasVf *f, AtlasVfOutput *out);
#endif
