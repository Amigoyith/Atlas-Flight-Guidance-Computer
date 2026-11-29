/**
 * @file compare_roll_laws.c
 * @brief Study (not a pass/fail test): the reference repository's roll PD law against this
 *        repository's LADRC roll loop, on the same CFD rocket simulator.
 *
 * Reference law (smichaelson/Atlas-Repository, Control Algorithm/roll.c, defaults):
 *   e = wrap(roll reference - roll), p = roll rate
 *   a = wn^2 e - 2 zeta wn p + Ki * integral(e)   (wn 12, zeta 0.8, Ki 0)
 *   M = I a,  per-fin moment M / 4 -> CFD My inverse -> same tab angle on all four fins.
 * LADRC law: AtlasFinControl_Step (roll only, rate-zero, ESO disturbance on).
 *
 * Both laws see the true state, the same 400 deg/s slew limit, the same pure delay and the same
 * first-order servo, and drive the same rocket (roll inertia 0.18 kg m^2 assumed by both).
 * Major functions: run_case, main.
 */
#include "atlas_fin_control.h"
#include "atlas_fin_model.h"
#include "sim_rocket.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI_F 3.14159265f
#define I_MODEL 0.18f
#define SIM_MS 8000
static float adrc_wc = 6.0f, adrc_wo = 20.0f; /* argv override */

typedef enum { LAW_PD_960, LAW_PD_100, LAW_PD_I_960, LAW_D_960, LAW_ADRC_100 } Law;
static const char *const law_name[] = {"PD 960 Hz (ref)", "PD 100 Hz", "PID 960 Hz", "D only 960 Hz", "ADRC 100 Hz"};

typedef struct
{
    float settle_s;     /* Last time |p| left 0.05 rad/s (SIM_MS/1000 + 1 = never settled). */
    float final_rate;   /* rad/s at the end. */
    float overshoot;    /* Peak roll rate in the reverse direction, rad/s. */
    float tab_rate_rms; /* RMS tab rate over the last 3 s, deg/s (chatter, servo wear). */
    float sat_frac;     /* Fraction of steps at the deflection limit. */
} Result;

typedef struct
{
    const char *name;
    float inertia_scale, v, lag, eff, delay_s, spin, noise, cap_deg;
} Case;

static float wrap(float a)
{
    while (a > PI_F) a -= 2.0f * PI_F;
    while (a <= -PI_F) a += 2.0f * PI_F;
    return a;
}

static uint32_t rng = 7U;
static float gauss(void)
{
    float s = 0.0f;
    for (int i = 0; i < 12; ++i) { rng = rng * 1664525U + 1013904223U; s += (float)(rng >> 8) / 16777216.0f; }
    return s - 6.0f;
}

static Result run_case(const Case *k, Law law)
{
    SimRocket r;
    Sim_Init(&r, 1U);
    for (unsigned i = 0U; i < 3U; ++i) r.inertia[i] *= k->inertia_scale;
    r.inertia[1] = I_MODEL * k->inertia_scale;
    r.servo_tau = k->lag;
    r.fin_effectiveness = k->eff;
    r.w[1] = k->spin;
    r.dist_moment[1] = 0.3f * k->inertia_scale; /* Fin cant / misalignment torque. */

    AtlasFinControlConfig c;
    AtlasFinControl s;
    AtlasFinControlOutput out;
    AtlasFinControl_DefaultConfig(&c);
    c.law.inertia_kg_m2[1] = I_MODEL;
    c.law.wc_rad_s[1] = adrc_wc;
    c.law.wo_rad_s[1] = adrc_wo;
    c.max_deflection_deg = k->cap_deg;
    (void)AtlasFinControl_Init(&s, &c);

    const unsigned period_ms = (law == LAW_PD_100 || law == LAW_ADRC_100) ? 10U : 1U;
    const float dt = 0.001f * (float)period_ms;
    enum { DELAY_MAX = 64 };
    float fifo[DELAY_MAX][4] = {{0}};
    const unsigned delay = (unsigned)lroundf(k->delay_s * 1000.0f);
    float want[4] = {0}, slewed[4] = {0}, prev_applied = 0.0f;
    float roll = 0.0f, integral = 0.0f;
    double rate2 = 0.0;
    unsigned rate_n = 0U, sat = 0U, steps = 0U;
    Result res = {(float)SIM_MS / 1000.0f + 1.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    for (unsigned ms = 0U; ms < SIM_MS; ++ms)
    {
        r.v[0] = r.v[1] = 0.0f; r.v[2] = k->v; r.p[2] = 400.0f; /* Held speed and altitude. */
        const float p_meas = r.w[1] + k->noise * gauss();
        if (ms % period_ms == 0U)
        {
            ++steps;
            if (law == LAW_ADRC_100)
            {
                AtlasStateEstimate e;
                memset(&e, 0, sizeof(e));
                e.valid = ATLAS_STATE_ATTITUDE | ATLAS_STATE_BODY_RATES | ATLAS_STATE_AIRSPEED | ATLAS_STATE_ALTITUDE;
                memcpy(e.attitude_body_to_enu, r.q, sizeof(r.q));
                e.body_rate_rad_s[0] = r.w[0]; e.body_rate_rad_s[1] = p_meas; e.body_rate_rad_s[2] = r.w[2];
                e.airspeed_m_s = k->v;
                e.altitude_msl_m = r.pad_msl + r.p[2];
                e.tilt_std_rad = 0.01f;
                e.airspeed_std_m_s = 2.0f;
                AtlasFinControl_Step(&s, &e, dt, true, &out);
                memcpy(slewed, out.deflection_deg, sizeof(slewed)); /* Already slew limited. */
                sat += out.saturated ? 1U : 0U;
            }
            else
            {
                /* Reference law: angle error to the pad reference (roll = 0), wrapped. */
                const float wn = 12.0f, zeta = 0.8f, ki = (law == LAW_PD_I_960) ? 0.1f * wn * wn * wn : 0.0f;
                const float err = (law == LAW_D_960) ? 0.0f : wrap(-roll);
                const float a = wn * wn * err - 2.0f * zeta * wn * p_meas + ki * integral;
                AtlasFinModelPoint pt;
                AtlasFinModel_At(&pt, k->v, r.pad_msl + r.p[2]);
                bool limited = false;
                const float d = AtlasFinModel_DeflectionForRoll(&pt, 0.25f * I_MODEL * a, k->cap_deg, &limited);
                for (unsigned i = 0U; i < 4U; ++i) want[i] = d;
                if (!limited) integral = fmaxf(-1.0f, fminf(1.0f, integral + err * dt)); /* Their conditional I. */
                sat += limited ? 1U : 0U;
                const float step = 400.0f * dt;
                for (unsigned i = 0U; i < 4U; ++i) slewed[i] += fmaxf(-step, fminf(step, want[i] - slewed[i]));
            }
        }
        memcpy(fifo[ms % DELAY_MAX], slewed, sizeof(slewed));
        const float *applied = fifo[(ms + DELAY_MAX - delay) % DELAY_MAX];
        Sim_Step(&r, applied, 0.001f);
        roll += r.w[1] * 0.001f;
        if (fabsf(r.w[1]) > 0.05f) res.settle_s = (float)(ms + 1U) / 1000.0f;
        res.overshoot = fmaxf(res.overshoot, -copysignf(1.0f, k->spin) * r.w[1]);
        if (ms >= SIM_MS - 3000U)
        {
            const double tr = (applied[0] - prev_applied) * 1000.0;
            rate2 += tr * tr;
            ++rate_n;
        }
        prev_applied = applied[0];
    }
    res.final_rate = r.w[1];
    res.tab_rate_rms = (float)sqrt(rate2 / (double)(rate_n ? rate_n : 1U));
    res.sat_frac = (float)sat / (float)steps;
    if (res.settle_s < 0.002f) res.settle_s = 0.0f;
    return res;
}

#include <stdlib.h>
int main(int argc, char **argv)
{
    if (argc > 2) { adrc_wc = (float)atof(argv[1]); adrc_wo = (float)atof(argv[2]); }
    printf("ADRC roll wc %.1f, wo %.1f rad/s\n", adrc_wc, adrc_wo);
    static const Case cases[] = {
        /* name                       I     V    lag   eff  delay  spin  noise  cap */
        {"nominal 1 rev/s",          1.0f, 200, 0.03f, 1.0f, 0.005f, 6.28f, 0.0f, 10},
        {"low speed 80 m/s",         1.0f,  80, 0.03f, 1.0f, 0.005f, 6.28f, 0.0f, 10},
        {"high speed 320 m/s",       1.0f, 320, 0.03f, 1.0f, 0.005f, 6.28f, 0.0f, 10},
        {"inertia x0.5 (I high)",    0.5f, 250, 0.03f, 1.0f, 0.005f, 6.28f, 0.0f, 10},
        {"inertia x2 (I low)",       2.0f, 250, 0.03f, 1.0f, 0.005f, 6.28f, 0.0f, 10},
        {"slow servo 60 ms",         1.0f, 250, 0.06f, 1.0f, 0.005f, 6.28f, 0.0f, 10},
        {"fins x0.6 vs CFD",         1.0f, 250, 0.03f, 0.6f, 0.005f, 6.28f, 0.0f, 10},
        {"fins x1.4 vs CFD",         1.0f, 250, 0.03f, 1.4f, 0.005f, 6.28f, 0.0f, 10},
        {"delay 20 ms",              1.0f, 250, 0.03f, 1.0f, 0.020f, 6.28f, 0.0f, 10},
        {"I x0.5 + 60 ms + 20 ms",   0.5f, 250, 0.06f, 1.4f, 0.020f, 6.28f, 0.0f, 10},
        {"gyro noise 0.02 rad/s",    1.0f, 200, 0.03f, 1.0f, 0.005f, 6.28f, 0.02f, 10},
        {"80 m/s, 2 rad/s spin",     1.0f,  80, 0.03f, 1.0f, 0.005f, 2.0f, 0.0f, 10},
        {"120 m/s, 1 rev/s",         1.0f, 120, 0.03f, 1.0f, 0.005f, 6.28f, 0.0f, 10},
        {"slow spin 1 rad/s",        1.0f, 200, 0.03f, 1.0f, 0.005f, 1.0f, 0.0f, 10},
        {"nominal, 30 deg cap",      1.0f, 200, 0.03f, 1.0f, 0.005f, 6.28f, 0.0f, 30},
        {"I x0.5+lag+delay, 30 cap", 0.5f, 250, 0.06f, 1.4f, 0.020f, 6.28f, 0.0f, 30},
    };
    const Law laws[] = {LAW_PD_960, LAW_PD_100, LAW_PD_I_960, LAW_D_960, LAW_ADRC_100};
    printf("Roll-law comparison on the CFD rocket (true state, 0.3*I N m cant torque, 8 s).\n");
    printf("settle = last time |p| > 0.05 rad/s; overshoot = peak reverse roll rate;\n");
    printf("tab rate = RMS tab speed over the last 3 s (chatter); sat = share of steps at the limit.\n\n");
    for (unsigned i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        printf("%s\n", cases[i].name);
        for (unsigned j = 0U; j < sizeof(laws) / sizeof(laws[0]); ++j)
        {
            const Result x = run_case(&cases[i], laws[j]);
            char settle[16];
            if (x.settle_s > (float)SIM_MS / 1000.0f) snprintf(settle, sizeof(settle), "never");
            else snprintf(settle, sizeof(settle), "%.2f s", x.settle_s);
            printf("  %-16s settle %-7s final %+8.4f rad/s  overshoot %5.2f rad/s  tab rate %7.1f deg/s  sat %3.0f%%\n",
                   law_name[laws[j]], settle, x.final_rate, x.overshoot, x.tab_rate_rms, 100.0f * x.sat_frac);
        }
    }
    return 0;
}
