/**
 * @file test_fin_control.c
 * @brief Host tests for the CFD fin model, the attitude/ADRC control law and the four-fin CFD
 *        allocation; main also runs the EKF and full-stack tests (test_ekf.c).
 * Major functions: main runs the model-vs-equation check, symmetry, slope, inverse round trip,
 * allocation (roll, pitch, combined, CG shift), gating, closed-loop roll and tilt with true
 * state (inertia, speed, servo lag and model error spread), and prints the bench tables.
 */
#define ATLAS_FIN_MODEL_CHECKS 1
#include "atlas_fin_model.c" /* Reaches fin_poly() and the generated reference values. */
#include "atlas_fin_control.h"
#include "sim_rocket.h"
#include <stdio.h>

int ekf_tests(void);

static int failures;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, msg); ++failures; } } while (0)

/** @brief The float model reproduces the equation text (double) at the generated check points. */
static void model_matches_equations(void)
{
    for (unsigned i = 0U; i < ATLAS_FIN_MODEL_CHECK_COUNT; ++i)
    {
        const AtlasFinModelCheck *k = &atlas_fin_model_checks[i];
        AtlasFinModelPoint p;
        AtlasFinModel_At(&p, k->v_m_s, k->h_m);
        for (unsigned l = 0U; l < (unsigned)ATLAS_FIN_LOAD_COUNT; ++l)
        {
            const double got = fin_poly(&p, (AtlasFinLoad)l, k->d_deg);
            if (fabs(got - k->load[l]) > 2e-3 + 1e-5 * fabs(k->load[l]))
            {
                printf("  point %u load %u: %.6f vs %.6f\n", i, l, got, k->load[l]);
                CHECK(0, "model differs from the CFD equations");
            }
        }
    }
}

/** @brief Symmetry rules, continuity, clamping, and the slope against a numerical derivative. */
static void model_symmetry_and_slope(void)
{
    AtlasFinModelPoint p;
    AtlasFinModel_At(&p, 220.0f, 900.0f);
    CHECK(AtlasFinModel_Load(&p, ATLAS_FIN_MY, 0.0f) == 0.0f && AtlasFinModel_Load(&p, ATLAS_FIN_FZ, 0.0f) == 0.0f, "odd loads 0 at 0 deg");
    for (float d = 0.25f; d <= 30.0f; d += 1.75f)
    {
        CHECK(AtlasFinModel_Load(&p, ATLAS_FIN_MY, -d) == -AtlasFinModel_Load(&p, ATLAS_FIN_MY, d), "My odd");
        CHECK(AtlasFinModel_Load(&p, ATLAS_FIN_FY, -d) == AtlasFinModel_Load(&p, ATLAS_FIN_FY, d), "Fy even");
        CHECK(AtlasFinModel_Load(&p, ATLAS_FIN_MY, d) < 0.0f, "positive deflection gives negative roll moment");
    }
    CHECK(fabsf(AtlasFinModel_Load(&p, ATLAS_FIN_MY, 0.99999f) - AtlasFinModel_Load(&p, ATLAS_FIN_MY, 1.0f)) < 1e-3f, "continuous at 1 deg");
    float worst = 0.0f;
    for (unsigned l = 0U; l < (unsigned)ATLAS_FIN_LOAD_COUNT; ++l)
        for (float d = -27.0f; d <= 27.0f; d += 2.3f)
        {
            if (fabsf(fabsf(d) - 1.0f) < 0.05f || fabsf(d) < 0.05f) continue;
            const float h = 1e-2f;
            const float num = (AtlasFinModel_Load(&p, (AtlasFinLoad)l, d + h) - AtlasFinModel_Load(&p, (AtlasFinLoad)l, d - h)) / (2.0f * h);
            const float an = AtlasFinModel_LoadSlope(&p, (AtlasFinLoad)l, d);
            const float err = fabsf(num - an) / (1.0f + fabsf(an));
            if (err > worst) worst = err;
        }
    CHECK(worst < 2e-3f, "slope matches the numerical derivative");
    AtlasFinModel_At(&p, 20.0f, 3000.0f);
    CHECK(p.airspeed_clamped && p.altitude_clamped && p.airspeed_m_s == 50.0f && p.altitude_m == 1400.0f, "clamped");
}

/** @brief Moment -> deflection -> moment over the envelope (single-fin roll inverse). */
static void inverse_round_trip(void)
{
    static const float ds[] = {0.3f, 1.5f, 4.0f, 9.0f, 14.0f, -2.0f, -11.0f};
    float worst = 0.0f;
    for (float v = 60.0f; v <= 330.0f; v += 30.0f)
        for (float h = 100.0f; h <= 1400.0f; h += 650.0f)
        {
            AtlasFinModelPoint p;
            AtlasFinModel_At(&p, v, h);
            for (unsigned i = 0U; i < sizeof(ds) / sizeof(ds[0]); ++i)
            {
                const float d = AtlasFinModel_DeflectionForRoll(&p, AtlasFinModel_Load(&p, ATLAS_FIN_MY, ds[i]), 20.0f, NULL);
                if (fabsf(d - ds[i]) > worst) worst = fabsf(d - ds[i]);
            }
        }
    CHECK(worst < 0.01f, "inverse accurate to 0.01 deg");
}

/** @brief Estimate with every field valid, level flight-like values.
 * @param rate Body rates. @param v Airspeed. @return Estimate. */
static AtlasStateEstimate estimate(const float rate[3], float v)
{
    AtlasStateEstimate e;
    memset(&e, 0, sizeof(e));
    e.attitude_body_to_enu[0] = 0.70710678f; e.attitude_body_to_enu[1] = 0.70710678f; /* Nose up. */
    memcpy(e.body_rate_rad_s, rate, sizeof(e.body_rate_rad_s));
    e.airspeed_m_s = v;
    e.altitude_msl_m = 1000.0f;
    e.valid = ATLAS_STATE_ATTITUDE | ATLAS_STATE_BODY_RATES | ATLAS_STATE_AIRSPEED | ATLAS_STATE_ALTITUDE;
    e.airspeed_std_m_s = 2.0f;
    e.tilt_std_rad = 0.01f;
    return e;
}

/** @brief Allocation: roll -> equal tabs; pitch/yaw -> opposite pairs; combined; CG shift. */
static void allocation(void)
{
    AtlasFinControlConfig c;
    AtlasFinControl s;
    AtlasFinControlOutput out;
    AtlasFinControl_DefaultConfig(&c);
    c.law.tilt_active = true;
    c.law.use_disturbance = false;
    CHECK(AtlasFinControl_Init(&s, &c), "init");
    const float spin[3] = {0.0f, 1.0f, 0.0f};
    AtlasStateEstimate e = estimate(spin, 200.0f);
    for (int k = 0; k < 30; ++k) AtlasFinControl_Step(&s, &e, 0.01f, true, &out);
    CHECK(out.law.requested.moment_n_m[1] < 0.0f, "counterclockwise spin asks for a clockwise moment");
    CHECK(out.deflection_deg[0] > 0.0f && fabsf(out.deflection_deg[0] - out.deflection_deg[2]) < 1e-3f &&
          fabsf(out.deflection_deg[1] - out.deflection_deg[3]) < 1e-3f && fabsf(out.deflection_deg[0] - out.deflection_deg[1]) < 1e-3f,
          "pure roll: four equal positive tabs");
    CHECK(fabsf(out.achieved.moment_n_m[1] - out.law.requested.moment_n_m[1]) < 0.02f * fabsf(out.law.requested.moment_n_m[1]) + 1e-3f,
          "roll moment achieved");
    CHECK(fabsf(out.achieved.moment_n_m[0]) < 0.05f && fabsf(out.achieved.moment_n_m[2]) < 0.05f, "no pitch/yaw from pure roll");

    const float pitch[3] = {0.05f, 0.0f, 0.0f};
    AtlasFinControl_Reset(&s);
    e = estimate(pitch, 200.0f);
    for (int k = 0; k < 30; ++k) AtlasFinControl_Step(&s, &e, 0.01f, true, &out);
    printf("allocation pitch (body X rate 0.05 rad/s, 200 m/s): request %.2f N m, tabs %.2f %.2f %.2f %.2f deg, achieved %.2f %.3f %.2f\n",
           out.law.requested.moment_n_m[0], out.deflection_deg[0], out.deflection_deg[1], out.deflection_deg[2], out.deflection_deg[3],
           out.achieved.moment_n_m[0], out.achieved.moment_n_m[1], out.achieved.moment_n_m[2]);
    CHECK(fabsf(out.deflection_deg[0] + out.deflection_deg[2]) < 0.05f, "pitch about X: fins 0 and 2 opposite");
    CHECK(fabsf(out.achieved.moment_n_m[1]) < 0.05f, "pitch: no roll");
    CHECK(fabsf(out.achieved.moment_n_m[0] - out.law.requested.moment_n_m[0]) < 0.05f * fabsf(out.law.requested.moment_n_m[0]) ||
          out.saturated, "pitch moment achieved (or saturated)");

    /* CG 10 cm forward of the CFD's: more pitch moment per degree, so smaller tabs. */
    AtlasFinControlConfig c2 = c;
    c2.cg_y_m = AtlasFinModel_CfdCgY() + 0.10f;
    AtlasFinControl s2;
    AtlasFinControlOutput out2;
    (void)AtlasFinControl_Init(&s2, &c2);
    const float small[3] = {0.01f, 0.0f, 0.0f};
    e = estimate(small, 200.0f);
    AtlasFinControl_Reset(&s);
    for (int k = 0; k < 30; ++k) { AtlasFinControl_Step(&s, &e, 0.01f, true, &out); AtlasFinControl_Step(&s2, &e, 0.01f, true, &out2); }
    CHECK(fabsf(out2.deflection_deg[0]) < fabsf(out.deflection_deg[0]) && !out.saturated, "CG shift changes the allocation");
}

/** @brief Gating: disabled, invalid, uncertain, low airspeed; config validation; hold. */
static void gating(void)
{
    AtlasFinControlConfig c;
    AtlasFinControl s;
    AtlasFinControlOutput out;
    AtlasFinControl_DefaultConfig(&c);
    c.servo_us_per_deg[1] = -10.0f;
    CHECK(AtlasFinControl_Init(&s, &c), "init");
    const float spin[3] = {0.0f, 3.0f, 0.0f};
    AtlasStateEstimate e = estimate(spin, 200.0f);
    for (int k = 0; k < 10; ++k) AtlasFinControl_Step(&s, &e, 0.01f, true, &out);
    CHECK(out.state == ATLAS_FIN_CONTROL_ACTIVE && out.pulse_us[0] > 1500U && out.pulse_us[1] < 1500U, "active; servo direction applied");
    AtlasFinControl_Step(&s, &e, 0.01f, false, &out);
    CHECK(out.state == ATLAS_FIN_CONTROL_OFF, "disabled");
    AtlasStateEstimate bad = e;
    bad.valid &= ~ATLAS_STATE_AIRSPEED;
    AtlasFinControl_Step(&s, &bad, 0.01f, true, &out);
    CHECK(out.state == ATLAS_FIN_CONTROL_INVALID_INPUT, "missing airspeed");
    bad = e;
    bad.valid &= ~ATLAS_STATE_ATTITUDE;
    AtlasFinControl_Step(&s, &bad, 0.01f, true, &out);
    CHECK(out.state == ATLAS_FIN_CONTROL_ACTIVE, "roll-rate mode does not need attitude");
    bad = e;
    bad.airspeed_std_m_s = 50.0f;
    AtlasFinControl_Step(&s, &bad, 0.01f, true, &out);
    CHECK(out.state == ATLAS_FIN_CONTROL_UNCERTAIN, "airspeed too uncertain");
    bad = e;
    bad.airspeed_m_s = 40.0f;
    for (int k = 0; k < 20; ++k) AtlasFinControl_Step(&s, &bad, 0.01f, true, &out);
    CHECK(out.state == ATLAS_FIN_CONTROL_LOW_AIRSPEED && out.deflection_deg[0] == 0.0f, "low airspeed: fins to 0");
    const float hold[4] = {5.0f, 0.0f, 0.0f, 50.0f};
    AtlasFinControl_Hold(&s, hold, &out);
    CHECK(out.pulse_us[0] == 1550U && out.pulse_us[1] == 1500U && out.deflection_deg[3] == 10.0f, "hold per fin, clamped");
    AtlasFinControlConfig badc;
    AtlasFinControl_DefaultConfig(&badc);
    badc.max_deflection_deg = 35.0f;
    CHECK(!AtlasFinControl_Init(&s, &badc), "beyond the CFD range rejected");
}

/** @brief Closed loop with the true state: the CFD rocket with servo lag, disturbance and model
 * error. @param inertia_scale Real/assumed inertia. @param v Airspeed (held). @param lag Servo tau.
 * @param eff Real/CFD fin effect. @param tilt Tilt control on (pitch torque applied).
 * @param final_roll Result. @param final_tilt_deg Result. */
static void truth_loop(float inertia_scale, float v, float lag, float eff, bool tilt, float *final_roll, float *final_tilt_deg)
{
    SimRocket r;
    Sim_Init(&r, 1U);
    for (unsigned i = 0U; i < 3U; ++i) r.inertia[i] *= inertia_scale;
    r.servo_tau = lag;
    r.fin_effectiveness = eff;
    r.w[1] = 6.0f;
    r.dist_moment[1] = 0.3f * inertia_scale;
    if (tilt) r.dist_moment[0] = 3.0f;
    AtlasFinControlConfig c;
    AtlasFinControl s;
    AtlasFinControlOutput out;
    AtlasFinControl_DefaultConfig(&c);
    c.law.tilt_active = tilt;
    (void)AtlasFinControl_Init(&s, &c);
    float cmd[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    for (int ms = 0; ms < 5000; ++ms)
    {
        r.v[0] = r.v[1] = 0.0f; r.v[2] = v; r.p[2] = 400.0f; /* Held speed and altitude. */
        if (ms % 10 == 0)
        {
            AtlasStateEstimate e = estimate(r.w, v);
            memcpy(e.attitude_body_to_enu, r.q, sizeof(r.q));
            e.altitude_msl_m = r.pad_msl + r.p[2];
            AtlasFinControl_Step(&s, &e, 0.01f, true, &out);
            memcpy(cmd, out.deflection_deg, sizeof(cmd));
        }
        Sim_Step(&r, cmd, 0.001f);
    }
    float n[3];
    Sim_NoseEnu(&r, n);
    *final_roll = r.w[1];
    *final_tilt_deg = acosf(n[2] > 1.0f ? 1.0f : n[2]) * 57.29578f;
}

/** @brief Robustness spread of the closed loop. */
static void closed_loop(void)
{
    static const struct { float inertia, v, lag, eff; bool tilt; } cases[] = {
        {1.0f, 200.0f, 0.03f, 1.0f, false}, {1.0f, 80.0f, 0.03f, 1.0f, false}, {1.0f, 320.0f, 0.03f, 1.0f, false},
        {0.5f, 250.0f, 0.03f, 1.0f, false}, {2.0f, 250.0f, 0.03f, 1.0f, false}, {1.0f, 250.0f, 0.06f, 1.0f, false},
        {1.0f, 250.0f, 0.03f, 0.6f, false}, {1.0f, 250.0f, 0.03f, 1.4f, false},
        {1.0f, 250.0f, 0.03f, 1.0f, true}, {1.0f, 150.0f, 0.05f, 0.7f, true},
    };
    for (unsigned i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        float roll, tilt;
        truth_loop(cases[i].inertia, cases[i].v, cases[i].lag, cases[i].eff, cases[i].tilt, &roll, &tilt);
        printf("closed loop %u: I x%.1f V %.0f lag %.2f fin effect x%.1f%s: roll 6.00 -> %.4f rad/s, tilt %.2f deg\n", i,
               cases[i].inertia, cases[i].v, cases[i].lag, cases[i].eff, cases[i].tilt ? " tilt on" : "", roll, tilt);
        CHECK(fabsf(roll) < 0.05f, "roll stopped within 5 s");
        if (cases[i].tilt) CHECK(tilt < 0.5f, "nose held vertical within 0.5 deg");
    }
}

/** @brief Angle hold from a spin: stop first (no reverse spin), then hold the angle where it stopped
 * against the cant torque. Roll only, so the four tabs must be exactly equal. */
static void angle_hold(void)
{
    SimRocket r;
    Sim_Init(&r, 2U);
    r.w[1] = 6.0f;
    r.dist_moment[1] = 0.3f;
    AtlasFinControlConfig c;
    AtlasFinControl s;
    AtlasFinControlOutput out;
    AtlasFinControl_DefaultConfig(&c);
    c.law.roll_mode = ATLAS_ROLL_ANGLE_HOLD;
    (void)AtlasFinControl_Init(&s, &c);
    float cmd[4] = {0.0f, 0.0f, 0.0f, 0.0f}, reverse = 0.0f, roll = 0.0f, roll_at_capture = 0.0f, spread = 0.0f;
    bool captured = false;
    for (int ms = 0; ms < 6000; ++ms)
    {
        r.v[0] = r.v[1] = 0.0f; r.v[2] = 200.0f; r.p[2] = 400.0f;
        if (ms % 10 == 0)
        {
            AtlasStateEstimate e = estimate(r.w, 200.0f);
            memcpy(e.attitude_body_to_enu, r.q, sizeof(r.q));
            e.altitude_msl_m = r.pad_msl + r.p[2];
            AtlasFinControl_Step(&s, &e, 0.01f, true, &out);
            memcpy(cmd, out.deflection_deg, sizeof(cmd));
            for (unsigned i = 1U; i < 4U; ++i) spread = fmaxf(spread, fabsf(cmd[i] - cmd[0]));
            if (!captured && s.law.have_roll_ref) { captured = true; roll_at_capture = roll; }
        }
        Sim_Step(&r, cmd, 0.001f);
        roll += r.w[1] * 0.001f;
        reverse = fmaxf(reverse, -r.w[1]);
    }
    const float held_err_deg = (roll - roll_at_capture) * 57.29578f;
    printf("angle hold: spin 6.00 -> %.4f rad/s, reverse spin %.3f rad/s, angle drift since capture %.2f deg, tab spread %.4f deg\n",
           r.w[1], reverse, held_err_deg, spread);
    CHECK(captured, "angle captured once the spin stopped");
    CHECK(reverse < 0.3f, "no wind-back reverse spin");
    CHECK(fabsf(r.w[1]) < 0.02f && fabsf(held_err_deg) < 3.0f, "angle held where the spin stopped");
    CHECK(spread < 1e-4f, "roll only: the four tabs are exactly equal (differential)");
}

/** @brief Bench tables, as the FinGroundTest image runs: airspeed 100 m/s, no disturbance
 * cancellation, tilt active. Prints the deflection for a hand turn rate and a held tilt. */
static void bench_tables(void)
{
    AtlasFinControlConfig c;
    AtlasFinControl_DefaultConfig(&c);
    c.law.use_disturbance = false;
    c.law.tilt_active = true;
    static const float rates[] = {10.0f, 30.0f, 60.0f, 90.0f, 180.0f};
    printf("bench (100 m/s): turn deg/s -> all four tabs deg:");
    float last = 0.0f;
    for (unsigned i = 0U; i < sizeof(rates) / sizeof(rates[0]); ++i)
    {
        AtlasFinControl s;
        AtlasFinControlOutput out;
        (void)AtlasFinControl_Init(&s, &c);
        const float w[3] = {0.0f, rates[i] * 0.017453293f, 0.0f};
        AtlasStateEstimate e = estimate(w, 100.0f);
        for (int k = 0; k < 40; ++k) AtlasFinControl_Step(&s, &e, 0.01f, true, &out);
        printf(" %.0f->%.2f", rates[i], out.deflection_deg[0]);
        CHECK(out.deflection_deg[0] >= last && fabsf(out.deflection_deg[0] - out.deflection_deg[3]) < 1e-3f, "grows, all equal");
        last = out.deflection_deg[0];
    }
    printf("\n");
    static const float tilts[] = {1.0f, 2.0f, 5.0f};
    for (unsigned i = 0U; i < sizeof(tilts) / sizeof(tilts[0]); ++i)
    {
        AtlasFinControl s;
        AtlasFinControlOutput out;
        (void)AtlasFinControl_Init(&s, &c);
        const float zero[3] = {0.0f, 0.0f, 0.0f};
        AtlasStateEstimate e = estimate(zero, 100.0f);
        /* Nose tipped toward fin 1 (body -Z): rotate the upright attitude about body +X by -tilt. */
        const float a = -tilts[i] * 0.017453293f * 0.5f;
        const float d[4] = {cosf(a), sinf(a), 0.0f, 0.0f};
        const float *q = e.attitude_body_to_enu;
        const float r[4] = {q[0] * d[0] - q[1] * d[1], q[0] * d[1] + q[1] * d[0], q[2] * d[0] + q[3] * d[1], q[3] * d[0] - q[2] * d[1]};
        memcpy(e.attitude_body_to_enu, r, sizeof(r));
        for (int k = 0; k < 40; ++k) AtlasFinControl_Step(&s, &e, 0.01f, true, &out);
        printf("bench (100 m/s): nose tipped %.0f deg toward fin 1 -> tabs %.2f %.2f %.2f %.2f deg\n", tilts[i],
               out.deflection_deg[0], out.deflection_deg[1], out.deflection_deg[2], out.deflection_deg[3]);
        CHECK(out.deflection_deg[0] * out.deflection_deg[2] <= 0.0f && fabsf(out.deflection_deg[1]) < fabsf(out.deflection_deg[0]) + 1e-3f,
              "tilt toward fin 1: fins 0 and 2 opposite");
    }
}

/** @brief Runs every case. @return Process exit status. */
int main(void)
{
    model_matches_equations();
    model_symmetry_and_slope();
    inverse_round_trip();
    allocation();
    gating();
    closed_loop();
    angle_hold();
    bench_tables();
    failures += ekf_tests();
    if (failures == 0) printf("fin control tests passed\n");
    return failures == 0 ? 0 : 1;
}
