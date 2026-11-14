/**
 * @file atlas_vertical_filter.c
 * @brief 3-state [h, v, b_a] Kalman filter. NOT FLIGHT-QUALIFIED; noise values are UNTUNED.
 *
 * Major functions:
 * - AtlasVf_Predict(): P = F P F^T + Q with the world-vertical acceleration as control input.
 * - AtlasVf_UpdateBaro(): scalar update with an innovation gate, skip, noise-inflation and
 *   consecutive-reject re-acquisition.
 * - AtlasVf_UpdateZeroVelocity(): scalar v = 0 update for the pad.
 */
#include "atlas_vertical_filter.h"
#include <math.h>
#include <string.h>

#define VF_P_FLOOR 1.0e-9f

static bool pos_finite(float v) { return isfinite(v) && v > 0.0f; }

/** @brief UNTUNED placeholders, bench-measure before use. @param c Output. */
void AtlasVf_DefaultConfig(AtlasVfConfig *c)
{
    if (c == NULL) return;
    c->sigma_accel_m_s2 = 0.5f;          /* UNTUNED, bench-measure before use */
    c->sigma_bias_walk = 0.002f;         /* UNTUNED, bench-measure before use */
    c->sigma_baro_m = 1.5f;              /* UNTUNED, bench-measure before use */
    c->sigma_zero_velocity_m_s = 0.1f;   /* UNTUNED, bench-measure before use */
    c->init_sigma_h_m = 1.0f;            /* UNTUNED, bench-measure before use */
    c->init_sigma_v_m_s = 0.5f;          /* UNTUNED, bench-measure before use */
    c->init_sigma_bias_m_s2 = 0.3f;      /* UNTUNED, bench-measure before use */
    c->gate_sigma = 4.0f;                /* UNTUNED, bench-measure before use */
    c->max_consecutive_rejects = 20U;    /* UNTUNED, bench-measure before use */
    c->reacquire_r_scale = 25.0f;        /* UNTUNED, bench-measure before use */
    c->sat_accel_noise_scale = 1000.0f;   /* UNTUNED, bench-measure before use */
    c->sat_recovery_s = 3.0f;            /* UNTUNED, bench-measure before use */
    c->max_dt_s = 0.1f;
}

/** @brief Validate the configuration and clear the filter (uninitialized until Reset).
 * @param f Filter. @param c Config or NULL for defaults. @return False if a value is out of range;
 * the filter is then left with defaults and uninitialized. */
bool AtlasVf_Init(AtlasVf *f, const AtlasVfConfig *c)
{
    if (f == NULL) return false;
    memset(f, 0, sizeof(*f));
    AtlasVf_DefaultConfig(&f->cfg);
    if (c == NULL) return true;
    const bool ok = pos_finite(c->sigma_accel_m_s2) && pos_finite(c->sigma_bias_walk) &&
                    pos_finite(c->sigma_baro_m) && pos_finite(c->sigma_zero_velocity_m_s) &&
                    pos_finite(c->init_sigma_h_m) && pos_finite(c->init_sigma_v_m_s) &&
                    pos_finite(c->init_sigma_bias_m_s2) && pos_finite(c->gate_sigma) &&
                    c->max_consecutive_rejects > 0U && isfinite(c->reacquire_r_scale) &&
                    c->reacquire_r_scale >= 1.0f && isfinite(c->sat_accel_noise_scale) &&
                    c->sat_accel_noise_scale >= 1.0f && isfinite(c->sat_recovery_s) &&
                    c->sat_recovery_s >= 0.0f && pos_finite(c->max_dt_s);
    if (!ok) return false;
    f->cfg = *c;
    return true;
}

/** @brief Start at the given altitude and speed with the configured starting covariance.
 * @param f Filter. @param h_m Altitude. @param v_m_s Vertical speed. */
void AtlasVf_Reset(AtlasVf *f, float h_m, float v_m_s)
{
    if (f == NULL) return;
    const AtlasVfConfig cfg = f->cfg;
    memset(f, 0, sizeof(*f));
    f->cfg = cfg;
    f->x[0] = h_m;
    f->x[1] = v_m_s;
    f->p[0][0] = cfg.init_sigma_h_m * cfg.init_sigma_h_m;
    f->p[1][1] = cfg.init_sigma_v_m_s * cfg.init_sigma_v_m_s;
    f->p[2][2] = cfg.init_sigma_bias_m_s2 * cfg.init_sigma_bias_m_s2;
    f->initialized = isfinite(h_m) && isfinite(v_m_s);
}

/** @brief Force symmetry and a positive diagonal after an update. @param f Filter. */
static void tidy(AtlasVf *f)
{
    for (unsigned i = 0U; i < 3U; ++i)
    {
        for (unsigned j = i + 1U; j < 3U; ++j)
        {
            const float m = 0.5f * (f->p[i][j] + f->p[j][i]);
            f->p[i][j] = m;
            f->p[j][i] = m;
        }
        if (f->p[i][i] < VF_P_FLOOR) f->p[i][i] = VF_P_FLOOR;
    }
}

/** @brief Propagate one step. @param f Filter. @param dt_s Step, 0 < dt <= max_dt_s.
 * @param in Acceleration input. @return False (state held) on non-finite input, a bad step or an
 * uninitialized filter. */
bool AtlasVf_Predict(AtlasVf *f, float dt_s, const AtlasVfAccelInput *in)
{
    if (f == NULL || in == NULL || !f->initialized || !isfinite(in->a_up_m_s2) ||
        !isfinite(dt_s) || dt_s <= 0.0f || dt_s > f->cfg.max_dt_s) return false;
    const float dt = dt_s, h2 = 0.5f * dt * dt;
    const float u = in->a_up_m_s2 - f->x[2];
    f->x[0] += f->x[1] * dt + h2 * u;
    f->x[1] += u * dt;

    float scale = (isfinite(in->noise_scale) && in->noise_scale > 1.0f) ? in->noise_scale : 1.0f;
    if (in->saturated) f->sat_hold_s = f->cfg.sat_recovery_s;
    const bool effective = in->saturated || f->sat_hold_s > 0.0f;
    if (!in->saturated && f->sat_hold_s > 0.0f) f->sat_hold_s -= dt;
    if (effective) scale *= f->cfg.sat_accel_noise_scale;
    f->saturated = effective;
    const float qa = (f->cfg.sigma_accel_m_s2 * scale) * (f->cfg.sigma_accel_m_s2 * scale);
    const float g[3] = {h2, dt, 0.0f};

    /* F = [[1, dt, -h2], [0, 1, -dt], [0, 0, 1]]; P' = F P F^T + qa g g^T + diag(0,0,qb dt). */
    const float fm[3][3] = {{1.0f, dt, -h2}, {0.0f, 1.0f, -dt}, {0.0f, 0.0f, 1.0f}};
    float fp[3][3], pn[3][3];
    for (unsigned i = 0U; i < 3U; ++i)
        for (unsigned j = 0U; j < 3U; ++j)
            fp[i][j] = fm[i][0] * f->p[0][j] + fm[i][1] * f->p[1][j] + fm[i][2] * f->p[2][j];
    for (unsigned i = 0U; i < 3U; ++i)
        for (unsigned j = 0U; j < 3U; ++j)
            pn[i][j] = fp[i][0] * fm[j][0] + fp[i][1] * fm[j][1] + fp[i][2] * fm[j][2] + qa * g[i] * g[j];
    pn[2][2] += f->cfg.sigma_bias_walk * f->cfg.sigma_bias_walk * dt;
    memcpy(f->p, pn, sizeof(f->p));
    tidy(f);
    return true;
}

/** @brief Scalar Kalman update with H = [e_index]. @param f Filter. @param index State measured.
 * @param z Measurement. @param r Measurement variance. @param keep_bias True restores b_a after.
 * Records the innovation. */
static void scalar_update(AtlasVf *f, unsigned index, float z, float r, bool keep_bias)
{
    const float y = z - f->x[index];
    const float s = f->p[index][index] + r;
    const float bias = f->x[2];
    float k[3], row[3];
    for (unsigned i = 0U; i < 3U; ++i) { k[i] = f->p[i][index] / s; row[i] = f->p[index][i]; }
    for (unsigned i = 0U; i < 3U; ++i) f->x[i] += k[i] * y;
    for (unsigned i = 0U; i < 3U; ++i)
        for (unsigned j = 0U; j < 3U; ++j) f->p[i][j] -= k[i] * row[j];
    if (keep_bias) f->x[2] = bias; /* Saturated accel: the residual is not evidence about b_a. */
    tidy(f);
}

/** @brief Gated baro altitude update. @param f Filter. @param in Measurement and hooks.
 * @return What happened; see AtlasVfBaroResult. */
AtlasVfBaroResult AtlasVf_UpdateBaro(AtlasVf *f, const AtlasVfBaroInput *in)
{
    if (f == NULL || in == NULL || !f->initialized || !isfinite(in->altitude_m)) return ATLAS_VF_BARO_INVALID;
    if (in->skip) { ++f->skipped; return ATLAS_VF_BARO_SKIPPED; }
    const float scale = (isfinite(in->r_scale) && in->r_scale > 1.0f) ? in->r_scale : 1.0f;
    float r = f->cfg.sigma_baro_m * f->cfg.sigma_baro_m * scale;
    const float y = in->altitude_m - f->x[0];
    float s = f->p[0][0] + r;
    float nis = y * y / s;
    AtlasVfBaroResult result = ATLAS_VF_BARO_APPLIED;
    if (nis > f->cfg.gate_sigma * f->cfg.gate_sigma)
    {
        ++f->consecutive;
        if (f->consecutive < f->cfg.max_consecutive_rejects)
        {
            ++f->rejected;
            f->last_innovation = y; f->last_s = s; f->last_nis = nis;
            return ATLAS_VF_BARO_REJECTED_GATE;
        }
        /* Persistent disagreement: the estimate, not the sensor, may be wrong (e.g. after a long
         * dropout). Accept once, with inflated variance, so the filter cannot lock itself out. */
        r *= f->cfg.reacquire_r_scale;
        s = f->p[0][0] + r;
        nis = y * y / s;
        result = ATLAS_VF_BARO_REACQUIRED;
        ++f->reacquired;
    }
    f->consecutive = 0U;
    f->last_innovation = y; f->last_s = s; f->last_nis = nis;
    scalar_update(f, 0U, in->altitude_m, r, f->saturated);
    ++f->applied;
    return result;
}

/** @brief Pad pseudo-measurement v = 0. Call only while the vehicle is known to be stationary.
 * @param f Filter. @return False if not initialized. */
bool AtlasVf_UpdateZeroVelocity(AtlasVf *f)
{
    if (f == NULL || !f->initialized) return false;
    scalar_update(f, 1U, 0.0f, f->cfg.sigma_zero_velocity_m_s * f->cfg.sigma_zero_velocity_m_s, false);
    return true;
}

/** @brief Copy the estimate and diagnostics. @param f Filter. @param out Result (zeroed if f is NULL). */
void AtlasVf_Get(const AtlasVf *f, AtlasVfOutput *out)
{
    if (out == NULL) return;
    memset(out, 0, sizeof(*out));
    if (f == NULL) return;
    out->h_m = f->x[0]; out->v_m_s = f->x[1]; out->bias_m_s2 = f->x[2];
    out->var_h = f->p[0][0]; out->var_v = f->p[1][1]; out->var_bias = f->p[2][2];
    out->var_hv = f->p[0][1];
    out->last_innovation_m = f->last_innovation;
    out->last_innovation_sigma_m = sqrtf(f->last_s > 0.0f ? f->last_s : 0.0f);
    out->last_nis = f->last_nis;
    out->baro_applied = f->applied; out->baro_rejected = f->rejected;
    out->baro_skipped = f->skipped; out->baro_reacquired = f->reacquired;
    out->consecutive_rejects = f->consecutive;
    out->initialized = f->initialized;
}
