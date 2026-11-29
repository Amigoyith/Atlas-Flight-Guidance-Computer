/**
 * @file atlas_fin_control.c
 * @brief Fin-tab control: gating, CFD allocation over four fins, limits and servo map; see
 *        atlas_fin_control.h.
 *
 * Major functions: AtlasFinControl_DefaultConfig, AtlasFinControl_Init, AtlasFinControl_Reset,
 * AtlasFinControl_Step, AtlasFinControl_Hold.
 */
#include "atlas_fin_control.h"

#include <math.h>
#include <string.h>

#define FIN_GN_STEPS 3U
/* Fin i at azimuth 90 deg x i about body +Y: cos and sin of the azimuth. */
static const float fin_cos[ATLAS_FIN_COUNT] = {1.0f, 0.0f, -1.0f, 0.0f};
static const float fin_sin[ATLAS_FIN_COUNT] = {0.0f, 1.0f, 0.0f, -1.0f};

/** @brief Fill test-flight defaults. @param c Result. */
void AtlasFinControl_DefaultConfig(AtlasFinControlConfig *c)
{
    memset(c, 0, sizeof(*c));
    AtlasAttitude_DefaultConfig(&c->law);
    c->cg_y_m = AtlasFinModel_CfdCgY();  /* MEASURE: the CFD assumed 0.66 m above the base. */
    c->max_deflection_deg = 10.0f;       /* CFD covers 30; 10 deg already gives ~6 N m of roll at 200 m/s. */
    c->slew_deg_per_s = 400.0f;          /* Below the KST X10's no-load speed at 8.4 V. */
    c->min_airspeed_m_s = AtlasFinModel_MinAirspeed();
    c->max_airspeed_std_m_s = 30.0f;
    c->max_tilt_std_rad = 0.1f;          /* 5.7 deg. */
    /* Weights 1/I: when the tabs cannot satisfy every axis, the low-inertia roll axis wins (a
     * spinning rocket cannot hold its nose). The effort term also pins the one tab pattern that
     * makes no moment at all (fins 0+2 against 1+3) at zero. */
    for (unsigned k = 0U; k < 3U; ++k) c->moment_weight[k] = 1.0f / c->law.inertia_kg_m2[k];
    c->effort_weight = 1.0e-4f;
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
    {
        c->servo_neutral_us[i] = 1500.0f;
        c->servo_us_per_deg[i] = 10.0f;  /* KST X10: 10 us/deg; sign from the pad fin check. */
    }
    c->min_pulse_us = 1000.0f;
    c->max_pulse_us = 2000.0f;
}

/** @brief Validate and reset. @param s State. @param c Configuration.
 * @return False on an invalid configuration. */
bool AtlasFinControl_Init(AtlasFinControl *s, const AtlasFinControlConfig *c)
{
    memset(s, 0, sizeof(*s));
    if (c == NULL || !(c->max_deflection_deg > 0.0f) || c->max_deflection_deg > AtlasFinModel_MaxDeflection() ||
        !(c->slew_deg_per_s > 0.0f) || !(c->min_airspeed_m_s >= AtlasFinModel_MinAirspeed()) ||
        !(c->max_airspeed_std_m_s > 0.0f) || !(c->max_tilt_std_rad > 0.0f) || !(c->effort_weight > 0.0f) ||
        !isfinite(c->cg_y_m) || !(c->min_pulse_us > 0.0f) || !(c->max_pulse_us > c->min_pulse_us))
        return false;
    for (unsigned i = 0U; i < 3U; ++i) if (!(c->moment_weight[i] > 0.0f)) return false;
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
        if (!(c->servo_neutral_us[i] >= c->min_pulse_us) || !(c->servo_neutral_us[i] <= c->max_pulse_us) ||
            !isfinite(c->servo_us_per_deg[i]) || c->servo_us_per_deg[i] == 0.0f)
            return false;
    if (!AtlasAttitude_Init(&s->law, &c->law)) return false;
    s->config = *c;
    s->configured = true;
    return true;
}

/** @brief Fins to 0 deg, control law cleared. @param s State. */
void AtlasFinControl_Reset(AtlasFinControl *s)
{
    AtlasAttitude_Reset(&s->law);
    memset(s->deflection_deg, 0, sizeof(s->deflection_deg));
    memset(s->applied_moment_n_m, 0, sizeof(s->applied_moment_n_m));
}

/** @brief Rotate a fin-axis vector into body axes. @param i Fin. @param v Fin axes (x span, y body, z normal).
 * @param o Body axes. */
static void fin_to_body(unsigned i, const float v[3], float o[3])
{
    o[0] = v[0] * fin_cos[i] + v[2] * fin_sin[i];
    o[1] = v[1];
    o[2] = -v[0] * fin_sin[i] + v[2] * fin_cos[i];
}

/** @brief Body wrench of all fins about the vehicle CG, and optionally the moment Jacobian.
 * @param s State (model point set). @param d Deflections. @param w Result. @param J Optional
 * dMoment/dd (3 x 4, N m/deg). */
static void fin_wrench(const AtlasFinControl *s, const float d[ATLAS_FIN_COUNT], AtlasWrench *w,
                       float J[3][ATLAS_FIN_COUNT])
{
    const float dy = s->config.cg_y_m - AtlasFinModel_CfdCgY();
    memset(w, 0, sizeof(*w));
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
    {
        float loads[ATLAS_FIN_LOAD_COUNT], fb[3], mb[3];
        AtlasFinModel_Loads(&s->model, d[i], loads);
        fin_to_body(i, &loads[ATLAS_FIN_FX], fb);
        fin_to_body(i, &loads[ATLAS_FIN_MX], mb);
        /* Move the moment from the CFD CG to the vehicle CG: M -= (0, dy, 0) x F. */
        mb[0] -= dy * fb[2];
        mb[2] += dy * fb[0];
        for (unsigned k = 0U; k < 3U; ++k) { w->force_n[k] += fb[k]; w->moment_n_m[k] += mb[k]; }
        if (J != NULL)
        {
            float sl[ATLAS_FIN_LOAD_COUNT], sf[3], sm[3];
            for (unsigned k = 0U; k < (unsigned)ATLAS_FIN_LOAD_COUNT; ++k)
                sl[k] = AtlasFinModel_LoadSlope(&s->model, (AtlasFinLoad)k, d[i]);
            fin_to_body(i, &sl[ATLAS_FIN_FX], sf);
            fin_to_body(i, &sl[ATLAS_FIN_MX], sm);
            J[0][i] = sm[0] - dy * sf[2];
            J[1][i] = sm[1];
            J[2][i] = sm[2] + dy * sf[0];
        }
    }
}

/** @brief Solve A x = b (4 x 4, partial pivoting). @param A Matrix (destroyed). @param b Right side,
 * replaced by x. @return False if singular. */
static bool fin_solve4(float A[ATLAS_FIN_COUNT][ATLAS_FIN_COUNT], float b[ATLAS_FIN_COUNT])
{
    for (unsigned c = 0U; c < ATLAS_FIN_COUNT; ++c)
    {
        unsigned p = c;
        for (unsigned r = c + 1U; r < ATLAS_FIN_COUNT; ++r) if (fabsf(A[r][c]) > fabsf(A[p][c])) p = r;
        if (!(fabsf(A[p][c]) > 1e-12f)) return false;
        if (p != c)
        {
            for (unsigned k = 0U; k < ATLAS_FIN_COUNT; ++k) { const float t = A[c][k]; A[c][k] = A[p][k]; A[p][k] = t; }
            const float t = b[c]; b[c] = b[p]; b[p] = t;
        }
        for (unsigned r = c + 1U; r < ATLAS_FIN_COUNT; ++r)
        {
            const float f = A[r][c] / A[c][c];
            for (unsigned k = c; k < ATLAS_FIN_COUNT; ++k) A[r][k] -= f * A[c][k];
            b[r] -= f * b[c];
        }
    }
    for (unsigned c = ATLAS_FIN_COUNT; c-- > 0U;)
    {
        float acc = b[c];
        for (unsigned k = c + 1U; k < ATLAS_FIN_COUNT; ++k) acc -= A[c][k] * b[k];
        b[c] = acc / A[c][c];
    }
    return true;
}

/** @brief Deflections that produce a moment: projected Gauss-Newton on
 * sum_k w_k (M_k(d) - M_cmd_k)^2 + effort |d|^2 with |d_i| <= limit.
 * @param s State (model point set). @param m_cmd Desired moment. @param d In: warm start; out: result.
 * @return True if any deflection ended at the limit. */
static bool fin_allocate(const AtlasFinControl *s, const float m_cmd[3], float d[ATLAS_FIN_COUNT])
{
    const AtlasFinControlConfig *c = &s->config;
    const float lim = c->max_deflection_deg;
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i) d[i] = d[i] > lim ? lim : (d[i] < -lim ? -lim : d[i]);
    for (unsigned it = 0U; it < FIN_GN_STEPS; ++it)
    {
        AtlasWrench w;
        float J[3][ATLAS_FIN_COUNT], A[ATLAS_FIN_COUNT][ATLAS_FIN_COUNT], b[ATLAS_FIN_COUNT], r[3];
        fin_wrench(s, d, &w, J);
        for (unsigned k = 0U; k < 3U; ++k) r[k] = m_cmd[k] - w.moment_n_m[k];
        for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
        {
            float bi = -c->effort_weight * d[i];
            for (unsigned k = 0U; k < 3U; ++k) bi += J[k][i] * c->moment_weight[k] * r[k];
            b[i] = bi;
            for (unsigned j = 0U; j < ATLAS_FIN_COUNT; ++j)
            {
                float a = (i == j) ? c->effort_weight : 0.0f;
                for (unsigned k = 0U; k < 3U; ++k) a += J[k][i] * c->moment_weight[k] * J[k][j];
                A[i][j] = a;
            }
        }
        if (!fin_solve4(A, b)) break;
        for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
        {
            const float n = d[i] + b[i];
            d[i] = n > lim ? lim : (n < -lim ? -lim : n);
        }
    }
    bool sat = false;
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i) sat = sat || fabsf(d[i]) >= lim - 1e-3f;
    return sat;
}

/** @brief Servo pulses for the current deflections. @param s State. @param out Result. */
static void fin_pulses(const AtlasFinControl *s, AtlasFinControlOutput *out)
{
    const AtlasFinControlConfig *c = &s->config;
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
    {
        out->deflection_deg[i] = s->deflection_deg[i];
        float us = c->servo_neutral_us[i] + c->servo_us_per_deg[i] * s->deflection_deg[i];
        if (us < c->min_pulse_us) us = c->min_pulse_us;
        if (us > c->max_pulse_us) us = c->max_pulse_us;
        out->pulse_us[i] = (uint16_t)lroundf(us);
    }
}

/** @brief Move every fin toward its target at the slew limit. @param s State.
 * @param target Targets, deg. @param dt_s Interval (<= 0 jumps). @return True if limited. */
static bool fin_slew(AtlasFinControl *s, const float target[ATLAS_FIN_COUNT], float dt_s)
{
    bool limited = false;
    const float step = s->config.slew_deg_per_s * dt_s;
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
    {
        const float delta = target[i] - s->deflection_deg[i];
        if (dt_s > 0.0f && fabsf(delta) > step)
        {
            s->deflection_deg[i] += delta > 0.0f ? step : -step;
            limited = true;
        }
        else s->deflection_deg[i] = target[i];
    }
    return limited;
}

/** @brief One control step. @param s State. @param est Estimate. @param dt_s Interval.
 * @param enable Permission. @param out Result. */
void AtlasFinControl_Step(AtlasFinControl *s, const AtlasStateEstimate *est, float dt_s, bool enable,
                          AtlasFinControlOutput *out)
{
    memset(out, 0, sizeof(*out));
    if (!s->configured) { out->state = ATLAS_FIN_CONTROL_NOT_CONFIGURED; return; }
    const AtlasFinControlConfig *c = &s->config;
    const bool dt_ok = dt_s > 0.0f && dt_s <= 0.1f;
    const float dt = dt_ok ? dt_s : 0.0f;
    const bool need_attitude = c->law.tilt_active || (c->law.roll_active && c->law.roll_mode == ATLAS_ROLL_ANGLE_HOLD);
    const uint32_t need = ATLAS_STATE_BODY_RATES | ATLAS_STATE_AIRSPEED | ATLAS_STATE_ALTITUDE |
                          (need_attitude ? ATLAS_STATE_ATTITUDE : 0U);
    out->airspeed_m_s = est->airspeed_m_s;
    out->altitude_msl_m = est->altitude_msl_m;
    if (!enable) out->state = ATLAS_FIN_CONTROL_OFF;
    else if (!dt_ok || (est->valid & need) != need || !isfinite(est->airspeed_m_s) || !isfinite(est->altitude_msl_m))
        out->state = ATLAS_FIN_CONTROL_INVALID_INPUT;
    else if (!(est->airspeed_std_m_s <= c->max_airspeed_std_m_s) || (need_attitude && !(est->tilt_std_rad <= c->max_tilt_std_rad)))
        out->state = ATLAS_FIN_CONTROL_UNCERTAIN;
    else if (est->airspeed_m_s < c->min_airspeed_m_s) out->state = ATLAS_FIN_CONTROL_LOW_AIRSPEED;
    else out->state = ATLAS_FIN_CONTROL_ACTIVE;

    float target[ATLAS_FIN_COUNT] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (out->state != ATLAS_FIN_CONTROL_ACTIVE)
    {
        AtlasAttitude_Reset(&s->law);
        memset(s->applied_moment_n_m, 0, sizeof(s->applied_moment_n_m));
        out->rate_limited = fin_slew(s, target, dt);
        fin_pulses(s, out);
        return;
    }

    AtlasFinModel_At(&s->model, est->airspeed_m_s, est->altitude_msl_m);
    out->airspeed_m_s = s->model.airspeed_m_s;
    out->altitude_msl_m = s->model.altitude_m;
    out->airspeed_clamped = s->model.airspeed_clamped;
    out->altitude_clamped = s->model.altitude_clamped;
    static const float identity[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    const float *q = (est->valid & ATLAS_STATE_ATTITUDE) ? est->attitude_body_to_enu : identity;
    if (!AtlasAttitude_Step(&s->law, q, est->body_rate_rad_s, dt, s->applied_moment_n_m, &out->law))
    {
        out->state = ATLAS_FIN_CONTROL_INVALID_INPUT;
        AtlasAttitude_Reset(&s->law);
        out->rate_limited = fin_slew(s, target, dt);
        fin_pulses(s, out);
        return;
    }
    if (!c->law.tilt_active)
    {
        /* Roll only: pure differential deflection. Every tab gets the same CFD angle (equal size;
         * opposite fins therefore move opposite ways in body axes), each making a quarter of the
         * roll moment. By symmetry the four tabs then cancel in pitch and yaw exactly. */
        bool sat = false;
        const float d = AtlasFinModel_DeflectionForRoll(&s->model, 0.25f * out->law.requested.moment_n_m[1],
                                                        c->max_deflection_deg, &sat);
        for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i) target[i] = d;
        out->saturated = sat;
    }
    else
    {
        memcpy(target, s->deflection_deg, sizeof(target));
        out->saturated = fin_allocate(s, out->law.requested.moment_n_m, target);
    }
    out->rate_limited = fin_slew(s, target, dt);
    fin_wrench(s, s->deflection_deg, &out->achieved, NULL);
    memcpy(s->applied_moment_n_m, out->achieved.moment_n_m, sizeof(s->applied_moment_n_m));
    fin_pulses(s, out);
}

/** @brief Command fixed deflections. @param s State. @param deflection_deg Per fin. @param out Result. */
void AtlasFinControl_Hold(AtlasFinControl *s, const float deflection_deg[ATLAS_FIN_COUNT], AtlasFinControlOutput *out)
{
    memset(out, 0, sizeof(*out));
    if (!s->configured) { out->state = ATLAS_FIN_CONTROL_NOT_CONFIGURED; return; }
    const float m = s->config.max_deflection_deg;
    AtlasAttitude_Reset(&s->law);
    memset(s->applied_moment_n_m, 0, sizeof(s->applied_moment_n_m));
    for (unsigned i = 0U; i < ATLAS_FIN_COUNT; ++i)
    {
        float d = isfinite(deflection_deg[i]) ? deflection_deg[i] : 0.0f;
        s->deflection_deg[i] = d > m ? m : (d < -m ? -m : d);
    }
    out->state = ATLAS_FIN_CONTROL_OFF;
    fin_pulses(s, out);
}
