/**
 * @file atlas_fin_model.h
 * @brief CFD fin-tab load model: forces and moments of one fin from its tab deflection,
 *        airspeed and altitude, and the inverse used by control (moment -> deflection).
 *
 * The CFD polynomials (fin_load_equations.txt from the CFD team, generated into
 * atlas_fin_model_terms.h) give the six loads of one fin in its own axes, following the
 * Source of Truth convention with the origin at the centre of the rocket's base: x along the
 * fin span (radially out), y along the body toward the nose, z = x cross y (normal to the
 * fin). Moments are about the CG on the body axis. For every fin, My is its roll moment about
 * the body axis; a positive deflection gives lift toward +z and therefore a negative My.
 *
 * The CFD sampled deflections of 1 to 30 deg only. Assuming a mirror-symmetric fin and tab:
 * - Fz, Mx and My are odd in d: their fitted value at d = 0 (a fit offset) is removed and the
 *   sign follows d. Between 0 and 1 deg they are interpolated linearly.
 * - Fx, Fy and Mz are even in d (drag-like): evaluated at |d|.
 * Airspeed and altitude are clamped to the sampled range (the caller decides whether control
 * is allowed below the minimum airspeed).
 *
 * Major functions:
 * - AtlasFinModel_At(): fix airspeed and altitude for one control step (collapses every load
 *   into a polynomial in d; about 190 multiply-adds).
 * - AtlasFinModel_Load()/AtlasFinModel_Loads(): loads at a deflection; AtlasFinModel_LoadSlope().
 * - AtlasFinModel_DeflectionForRoll(): deflection giving a wanted roll moment (bisection).
 * Pure C: no HAL, RTOS or allocation.
 */
#ifndef ATLAS_FIN_MODEL_H
#define ATLAS_FIN_MODEL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief The six loads of one fin, in the fin's CFD axes. */
typedef enum
{
    ATLAS_FIN_FX = 0, /**< N, along the span. */
    ATLAS_FIN_FY,     /**< N, along the body (drag is negative). */
    ATLAS_FIN_FZ,     /**< N, normal to the fin (lift). */
    ATLAS_FIN_MX,     /**< N m about the span axis through the CG (pitch/yaw of the rocket). */
    ATLAS_FIN_MY,     /**< N m about the body axis through the CG (roll). */
    ATLAS_FIN_MZ,     /**< N m about the fin normal through the CG. */
    ATLAS_FIN_LOAD_COUNT
} AtlasFinLoad;

/** Coefficients per load: d^0 .. d^4. */
#define ATLAS_FIN_MODEL_D_TERMS 5U

/** @brief The model at one airspeed and altitude. */
typedef struct
{
    float airspeed_m_s;     /**< Airspeed used, after clamping to the CFD range. */
    float altitude_m;       /**< Altitude MSL used, after clamping. */
    bool airspeed_clamped;  /**< The requested airspeed was outside the CFD range. */
    bool altitude_clamped;  /**< The requested altitude was outside the CFD range. */
    float poly[ATLAS_FIN_LOAD_COUNT][ATLAS_FIN_MODEL_D_TERMS]; /**< Load = sum poly[k] d^k. */
} AtlasFinModelPoint;

/** Lowest airspeed and widest deflection sampled by the CFD; CG height the moments are about. */
float AtlasFinModel_MinAirspeed(void);
float AtlasFinModel_MaxDeflection(void);
float AtlasFinModel_CfdCgY(void);

/**
 * @brief Collapse the CFD polynomials at one airspeed and altitude.
 * @param p Result. @param airspeed_m_s True airspeed. @param altitude_msl_m Altitude MSL.
 */
void AtlasFinModel_At(AtlasFinModelPoint *p, float airspeed_m_s, float altitude_msl_m);

/**
 * @brief One load at a deflection (symmetry rules in the file header).
 * @param p Model point. @param load Which load. @param deflection_deg Signed deflection,
 *        clamped to the sampled maximum. @return Load in N or N m.
 */
float AtlasFinModel_Load(const AtlasFinModelPoint *p, AtlasFinLoad load, float deflection_deg);

/**
 * @brief Slope of one load with deflection (same symmetry rules), per degree; 0 beyond the
 * sampled maximum. @param p Model point. @param load Which load. @param deflection_deg Signed
 * deflection. @return dLoad/dd in N/deg or N m/deg.
 */
float AtlasFinModel_LoadSlope(const AtlasFinModelPoint *p, AtlasFinLoad load, float deflection_deg);

/**
 * @brief All six loads at a deflection. @param p Model point. @param deflection_deg Signed
 * deflection. @param loads Result, indexed by AtlasFinLoad.
 */
void AtlasFinModel_Loads(const AtlasFinModelPoint *p, float deflection_deg, float loads[ATLAS_FIN_LOAD_COUNT]);

/**
 * @brief Deflection of one fin that gives a wanted roll moment (My), within +-max_deg.
 * @param p Model point. @param roll_moment_n_m Wanted My of this fin.
 * @param max_deg Deflection limit (also capped at the sampled maximum).
 * @param saturated Optional: set true when the limit was reached.
 * @return Signed deflection in degrees.
 */
float AtlasFinModel_DeflectionForRoll(const AtlasFinModelPoint *p, float roll_moment_n_m, float max_deg,
                                      bool *saturated);

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_FIN_MODEL_H */
