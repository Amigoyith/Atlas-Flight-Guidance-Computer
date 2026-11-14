/**
 * @file test_navigation.c
 * @brief Host tests for AtlasNav and the AtlasState -> canard endpoint.
 *
 * Major functions:
 * - main(): pad hold, boost integration vs analytic, tilted-frame rotation, baro and GNSS
 *   correction of a drifting estimate, rejection paths, and the canard adapter round trip.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "atlas_canard_fusion.h"
#include "atlas_navigation.h"

#define G0 9.80665f

static AtlasNavInertial sample(uint32_t t_us, float az_g, bool launched)
{
    AtlasNavInertial s;
    memset(&s, 0, sizeof(s));
    s.quaternion[0] = 1.0f; /* Sensor axes == ENU. */
    s.accel_g[2] = az_g;
    s.timestamp_us = t_us;
    s.launched = launched;
    return s;
}

int main(void)
{
    AtlasNav n;
    AtlasState st;
    assert(AtlasNav_Init(&n, NULL));
    assert(!AtlasNav_GetState(&n, &st) && st.flags == 0U);

    /* Pad: 1 g up gives exactly zero motion, even with a 1 s run. */
    uint32_t t = 4000000000U; /* Start near the 32-bit wrap to prove wrap safety. */
    for (unsigned i = 0; i < 1000; ++i, t += 1000U)
    {
        AtlasNavInertial s = sample(t, 1.0f, false);
        assert(AtlasNav_Propagate(&n, &s));
    }
    assert(AtlasNav_GetState(&n, &st));
    assert(st.velocity_m_s[2] == 0.0f && st.position_m[2] == 0.0f && !(st.flags & ATLAS_STATE_LAUNCHED));

    /* Boost: constant 5 g reading = 4 g net = 39.2 m/s^2 for 2 s. Compare with v=at, p=at^2/2. */
    for (unsigned i = 0; i < 2000; ++i, t += 1000U)
    {
        AtlasNavInertial s = sample(t, 5.0f, true);
        assert(AtlasNav_Propagate(&n, &s));
    }
    assert(AtlasNav_GetState(&n, &st));
    const float a = 4.0f * G0;
    assert(fabsf(st.velocity_m_s[2] - a * 2.0f) < 0.1f);
    assert(fabsf(st.position_m[2] - 0.5f * a * 4.0f) < 0.2f);
    assert(st.flags & ATLAS_STATE_LAUNCHED);

    /* Frame: +90 deg about Y sends sensor Z to ENU +X. */
    AtlasNav m;
    assert(AtlasNav_Init(&m, NULL));
    const float h = sqrtf(0.5f);
    AtlasNavInertial r = sample(0, 0.0f, true);
    r.quaternion[0] = h; r.quaternion[2] = h;
    r.accel_g[0] = 0.0f; r.accel_g[2] = 5.0f;
    AtlasNav_Propagate(&m, &r);
    r.timestamp_us = 1000U;
    AtlasNav_Propagate(&m, &r);
    AtlasNav_GetState(&m, &st);
    /* Rotation +90 about Y sends sensor Z to ENU +X, so 5 g on Z is horizontal: +X net, Z only -g. */
    assert(st.accel_earth_m_s2[0] > 4.9f * G0 && st.accel_earth_m_s2[2] < -0.9f * G0);

    /* Baro corrects a biased vertical estimate: truth is 100 m, estimator thinks 0 with a 1 g error. */
    AtlasNav b;
    assert(AtlasNav_Init(&b, NULL));
    t = 0;
    for (unsigned i = 0; i < 50; ++i, t += 100000U) AtlasNav_UpdateBaro(&b, 101325.0f, t); /* pad pressure */
    AtlasNavInertial s = sample(t, 1.0f, true);
    AtlasNav_Propagate(&b, &s);
    const float p100 = 101325.0f * powf(1.0f - 100.0f / 44330.77f, 1.0f / 0.190263f);
    unsigned applied = 0;
    for (unsigned i = 0; i < 200; ++i)
    {
        for (unsigned k = 0; k < 100; ++k) { t += 1000U; s.timestamp_us = t; AtlasNav_Propagate(&b, &s); }
        applied += AtlasNav_UpdateBaro(&b, p100, t) ? 1U : 0U;
    }
    AtlasNav_GetState(&b, &st);
    assert(applied == 200U && fabsf(st.position_m[2] - 100.0f) < 1.0f && (st.flags & ATLAS_STATE_BARO_AIDED));
    /* Above the speed gate the baro is ignored. */
    b.vel[2] = 300.0f;
    assert(!AtlasNav_UpdateBaro(&b, p100, t + 100000U));

    /* GNSS: pad origin, then a fix 100 m east / 50 m north / 20 m up moves the estimate toward it. */
    AtlasNav gn;
    AtlasNavGnss g;
    memset(&g, 0, sizeof(g));
    g.fix_type = 3; g.fix_ok = true; g.horizontal_accuracy_mm = 2000; g.vertical_accuracy_mm = 3000;
    g.latitude_1e7_deg = 300000000; g.longitude_1e7_deg = -970000000; g.height_msl_mm = 100000;
    assert(AtlasNav_Init(&gn, NULL));
    assert(!AtlasNav_UpdateGnss(&gn, &g, 0U)); /* Pad: origin only. */
    s = sample(1000U, 1.0f, true);
    AtlasNav_Propagate(&gn, &s);
    g.latitude_1e7_deg += 4497;   /* 50 m north at 0.011119 m per 1e-7 deg */
    g.longitude_1e7_deg += 10385; /* 100 m east at 30 deg latitude */
    g.height_msl_mm += 20000;
    for (unsigned i = 0; i < 300; ++i)
    {
        for (unsigned k = 0; k < 100; ++k) { s.timestamp_us += 1000U; AtlasNav_Propagate(&gn, &s); }
        assert(AtlasNav_UpdateGnss(&gn, &g, 100000U * (i + 1U)));
    }
    AtlasNav_GetState(&gn, &st);
    assert(fabsf(st.position_m[0] - 100.0f) < 3.0f && fabsf(st.position_m[1] - 50.0f) < 1.5f && fabsf(st.position_m[2] - 20.0f) < 0.5f);
    assert(fabsf(st.velocity_m_s[1]) < 0.3f && (st.flags & ATLAS_STATE_GNSS_AIDED));
    /* A 10 m/s northward velocity fix pulls the velocity estimate to it. */
    g.velocity_north_mm_s = 10000;
    for (unsigned i = 300; i < 340; ++i)
    {
        for (unsigned k = 0; k < 100; ++k) { s.timestamp_us += 1000U; AtlasNav_Propagate(&gn, &s); }
        assert(AtlasNav_UpdateGnss(&gn, &g, 100000U * (i + 1U)));
    }
    AtlasNav_GetState(&gn, &st);
    assert(fabsf(st.velocity_m_s[1] - 10.0f) < 0.3f);
    g.fix_type = 2;
    assert(!AtlasNav_UpdateGnss(&gn, &g, 40000000U)); /* No 3-D fix: rejected. */
    g.fix_type = 3; g.horizontal_accuracy_mm = 50000;
    assert(!AtlasNav_UpdateGnss(&gn, &g, 40000000U)); /* Poor accuracy: rejected. */

    /* Bad inputs are refused and leave the state alone. */
    AtlasNavInertial bad = sample(t + 1000U, 1.0f, true);
    bad.accel_g[1] = NAN;
    assert(!AtlasNav_Propagate(&b, &bad));
    bad = sample(t + 5000000U, 1.0f, true); /* 5 s gap. */
    assert(!AtlasNav_Propagate(&b, &bad));
    bad = sample(t + 5001000U, 1.0f, true);
    bad.quaternion[0] = 0.0f; /* Zero quaternion. */
    assert(!AtlasNav_Propagate(&b, &bad));
    AtlasNavConfig cfg;
    AtlasNav_DefaultConfig(&cfg);
    cfg.gnss_vel_gain = 2.0f;
    assert(!AtlasNav_Init(&gn, &cfg));

    /* Endpoint -> canard: tilted state, 3 g net along ENU +Z, airspeed from velocity. */
    AtlasState in_state;
    memset(&in_state, 0, sizeof(in_state));
    in_state.flags = ATLAS_STATE_ATTITUDE_VALID | ATLAS_STATE_VELOCITY_VALID | ATLAS_STATE_LAUNCHED;
    in_state.quaternion[0] = 1.0f;
    in_state.accel_earth_m_s2[2] = 3.0f * G0;
    in_state.velocity_m_s[0] = 30.0f; in_state.velocity_m_s[2] = 40.0f;
    AtlasCanardInput ci;
    assert(AtlasCanard_InputFromState(&in_state, -1.0f, true, &ci));
    assert(fabsf(ci.airspeed_m_s - 50.0f) < 1e-3f && fabsf(ci.linear_accel_g[2] - 3.0f) < 1e-4f && ci.enable);
    in_state.flags = 0;
    assert(!AtlasCanard_InputFromState(&in_state, -1.0f, true, &ci));
    puts("test_navigation passed");
    return 0;
}
