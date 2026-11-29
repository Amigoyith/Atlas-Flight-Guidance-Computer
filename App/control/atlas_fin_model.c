/**
 * @file atlas_fin_model.c
 * @brief CFD fin-tab load model and its roll inverse; see atlas_fin_model.h.
 *
 * Major functions: AtlasFinModel_At, AtlasFinModel_Load, AtlasFinModel_Loads,
 * AtlasFinModel_DeflectionForRoll.
 */
#include "atlas_fin_model.h"

#include <math.h>
#include <string.h>

#include "atlas_fin_model_terms.h"

#if ATLAS_FIN_MODEL_MAX_D_POWER >= ATLAS_FIN_MODEL_D_TERMS
#error "Regenerated CFD terms need more powers of d than ATLAS_FIN_MODEL_D_TERMS"
#endif

/** Bisection steps: 30 deg / 2^20 = 0.00003 deg, a fixed and predictable cost. */
#define FIN_MODEL_BISECTION_STEPS 20U

/** @brief Clamp. @param x Value. @param lo Minimum. @param hi Maximum. @param clamped Set when
 * x was outside. @return Clamped value. */
static float fin_clamp(float x, float lo, float hi, bool *clamped)
{
    if (!(x >= lo)) { *clamped = true; return lo; } /* Also catches NaN. */
    if (x > hi) { *clamped = true; return hi; }
    *clamped = false;
    return x;
}

/** @brief Lowest sampled airspeed. @return m/s. */
float AtlasFinModel_MinAirspeed(void)
{
    return ATLAS_FIN_MODEL_MIN_AIRSPEED_M_S;
}

/** @brief Widest sampled deflection. @return Degrees. */
float AtlasFinModel_MaxDeflection(void)
{
    return ATLAS_FIN_MODEL_MAX_DEFLECTION_DEG;
}

/** @brief CG height above the base that the CFD moments are taken about. @return Metres. */
float AtlasFinModel_CfdCgY(void)
{
    return ATLAS_FIN_MODEL_CG_Y_M;
}

/** @brief Collapse the CFD polynomials at one airspeed and altitude.
 * @param p Result. @param airspeed_m_s True airspeed. @param altitude_msl_m Altitude MSL. */
void AtlasFinModel_At(AtlasFinModelPoint *p, float airspeed_m_s, float altitude_msl_m)
{
    memset(p, 0, sizeof(*p));
    p->airspeed_m_s = fin_clamp(airspeed_m_s, ATLAS_FIN_MODEL_MIN_AIRSPEED_M_S, ATLAS_FIN_MODEL_MAX_AIRSPEED_M_S,
                                &p->airspeed_clamped);
    p->altitude_m = fin_clamp(altitude_msl_m, ATLAS_FIN_MODEL_MIN_ALTITUDE_M, ATLAS_FIN_MODEL_MAX_ALTITUDE_M,
                              &p->altitude_clamped);
    float v_pow[ATLAS_FIN_MODEL_MAX_V_POWER + 1U], h_pow[ATLAS_FIN_MODEL_MAX_H_POWER + 1U];
    v_pow[0] = h_pow[0] = 1.0f;
    for (unsigned i = 1U; i <= ATLAS_FIN_MODEL_MAX_V_POWER; ++i) v_pow[i] = v_pow[i - 1U] * p->airspeed_m_s;
    for (unsigned i = 1U; i <= ATLAS_FIN_MODEL_MAX_H_POWER; ++i) h_pow[i] = h_pow[i - 1U] * p->altitude_m;
    for (unsigned i = 0U; i < ATLAS_FIN_MODEL_TERM_COUNT; ++i)
    {
        const AtlasFinModelTerm *t = &atlas_fin_model_terms[i];
        p->poly[t->load][t->d_power] += t->coefficient * v_pow[t->v_power] * h_pow[t->h_power];
    }
}

/** @brief The fitted polynomial itself (no symmetry rules). @param p Model point.
 * @param load Load. @param d Deflection, deg. @return Load. */
static float fin_poly(const AtlasFinModelPoint *p, AtlasFinLoad load, float d)
{
    const float *c = p->poly[load];
    float y = c[ATLAS_FIN_MODEL_D_TERMS - 1U];
    for (unsigned k = ATLAS_FIN_MODEL_D_TERMS - 1U; k-- > 0U;) y = y * d + c[k];
    return y;
}

/** @brief One load at a deflection (symmetry rules in the header).
 * @param p Model point. @param load Which load. @param deflection_deg Signed deflection.
 * @return Load in N or N m. */
float AtlasFinModel_Load(const AtlasFinModelPoint *p, AtlasFinLoad load, float deflection_deg)
{
    if ((unsigned)load >= (unsigned)ATLAS_FIN_LOAD_COUNT || !isfinite(deflection_deg)) return 0.0f;
    float a = fabsf(deflection_deg);
    if (a > ATLAS_FIN_MODEL_MAX_DEFLECTION_DEG) a = ATLAS_FIN_MODEL_MAX_DEFLECTION_DEG;
    if (load != ATLAS_FIN_FZ && load != ATLAS_FIN_MX && load != ATLAS_FIN_MY) return fin_poly(p, load, a);
    /* Odd loads: remove the fit's offset at 0 deg; linear below the first sampled deflection. */
    const float zero = fin_poly(p, load, 0.0f);
    const float lo = ATLAS_FIN_MODEL_MIN_DEFLECTION_DEG;
    const float y = (a >= lo) ? fin_poly(p, load, a) - zero : (fin_poly(p, load, lo) - zero) * (a / lo);
    return deflection_deg < 0.0f ? -y : y;
}

/** @brief Derivative of the fitted polynomial. @param p Model point. @param load Load.
 * @param d Deflection, deg. @return dLoad/dd. */
static float fin_poly_slope(const AtlasFinModelPoint *p, AtlasFinLoad load, float d)
{
    const float *c = p->poly[load];
    float y = (float)(ATLAS_FIN_MODEL_D_TERMS - 1U) * c[ATLAS_FIN_MODEL_D_TERMS - 1U];
    for (unsigned k = ATLAS_FIN_MODEL_D_TERMS - 1U; k-- > 1U;) y = y * d + (float)k * c[k];
    return y;
}

/** @brief Slope of one load with deflection. @param p Model point. @param load Which load.
 * @param deflection_deg Signed deflection. @return dLoad/dd per degree. */
float AtlasFinModel_LoadSlope(const AtlasFinModelPoint *p, AtlasFinLoad load, float deflection_deg)
{
    if ((unsigned)load >= (unsigned)ATLAS_FIN_LOAD_COUNT || !isfinite(deflection_deg)) return 0.0f;
    const float a = fabsf(deflection_deg);
    if (a > ATLAS_FIN_MODEL_MAX_DEFLECTION_DEG) return 0.0f;
    const bool odd = load == ATLAS_FIN_FZ || load == ATLAS_FIN_MX || load == ATLAS_FIN_MY;
    const float lo = ATLAS_FIN_MODEL_MIN_DEFLECTION_DEG;
    if (odd)
        return a >= lo ? fin_poly_slope(p, load, a) : (fin_poly(p, load, lo) - fin_poly(p, load, 0.0f)) / lo;
    const float s = fin_poly_slope(p, load, a);
    return deflection_deg < 0.0f ? -s : s;
}

/** @brief All six loads at a deflection. @param p Model point.
 * @param deflection_deg Signed deflection. @param loads Result. */
void AtlasFinModel_Loads(const AtlasFinModelPoint *p, float deflection_deg, float loads[ATLAS_FIN_LOAD_COUNT])
{
    for (unsigned i = 0U; i < (unsigned)ATLAS_FIN_LOAD_COUNT; ++i)
        loads[i] = AtlasFinModel_Load(p, (AtlasFinLoad)i, deflection_deg);
}

/** @brief Deflection giving a wanted roll moment. My falls as d rises (lift toward +z), so the
 * magnitude is found by bisection of -My(x) = |moment| on [0, max] and the sign is opposite to
 * the moment. Bisection, not Newton: a fixed cost, and robust to the flat spots of the fit at
 * 50 m/s near 1 deg and near 30 deg.
 * @param p Model point. @param roll_moment_n_m Wanted My of this fin. @param max_deg Limit.
 * @param saturated Optional: set true when the limit was reached. @return Signed degrees. */
float AtlasFinModel_DeflectionForRoll(const AtlasFinModelPoint *p, float roll_moment_n_m, float max_deg,
                                      bool *saturated)
{
    if (saturated != NULL) *saturated = false;
    if (!isfinite(roll_moment_n_m) || !(max_deg > 0.0f) || roll_moment_n_m == 0.0f) return 0.0f;
    if (max_deg > ATLAS_FIN_MODEL_MAX_DEFLECTION_DEG) max_deg = ATLAS_FIN_MODEL_MAX_DEFLECTION_DEG;
    const float want = fabsf(roll_moment_n_m);
    const float sign = roll_moment_n_m < 0.0f ? 1.0f : -1.0f;
    if (-AtlasFinModel_Load(p, ATLAS_FIN_MY, max_deg) <= want)
    {
        if (saturated != NULL) *saturated = true;
        return sign * max_deg;
    }
    float lo = 0.0f, hi = max_deg;
    for (unsigned i = 0U; i < FIN_MODEL_BISECTION_STEPS; ++i)
    {
        const float mid = 0.5f * (lo + hi);
        if (-AtlasFinModel_Load(p, ATLAS_FIN_MY, mid) < want) lo = mid; else hi = mid;
    }
    return sign * 0.5f * (lo + hi);
}
