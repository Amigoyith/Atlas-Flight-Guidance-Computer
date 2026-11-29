/**
 * @file test_ekf.c
 * @brief Host tests for the reference EKF and the full stack (simulated sensors -> EKF ->
 *        attitude/ADRC control -> CFD allocation -> simulated rocket).
 * Major functions: ekf_tests() runs alignment with a turned IMU, boost and coast accuracy,
 * ADXL375 substitution while the LSM6 clips, barometer outlier gating, GNSS use, polar form,
 * and closed-loop roll stop (and tilt hold) with the EKF in the loop and fin model error.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "atlas_ekf.h"
#include "atlas_fin_control.h"
#include "sim_rocket.h"

static int ekf_failures;
#define CHECK(c, msg) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, msg); ++ekf_failures; } } while (0)

#define IMU_DT (1.0f / 480.0f)

/** @brief Nose (body +Y) of a body->ENU quaternion. @param q Quaternion. @param n Result. */
static void nose_of(const float q[4], float n[3])
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    n[0] = 2 * (x * y - w * z);
    n[1] = 1 - 2 * (x * x + z * z);
    n[2] = 2 * (y * z + w * x);
}

/** @brief Angle between two unit vectors. @param a Vector. @param b Vector. @return Radians. */
static float angle_between(const float a[3], const float b[3])
{
    float c = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    c = c > 1.0f ? 1.0f : (c < -1.0f ? -1.0f : c);
    return acosf(c);
}

/** @brief Run the simulator with the EKF fed at sensor rates, optionally with fin control.
 * @param s Simulator. @param e EKF. @param seconds Duration. @param fins Controller or NULL.
 * @param enable_after_s Control enabled after this sim time (and only if fins). @param gnss Feed GNSS at 5 Hz. */
static void run(SimRocket *s, AtlasEkf *e, float seconds, AtlasFinControl *fins, float enable_after_s, bool gnss)
{
    static float cmd[4];
    const int n = (int)(seconds / IMU_DT + 0.5f);
    for (int k = 0; k < n; ++k)
    {
        Sim_Step(s, cmd, IMU_DT);
        float g[3], a[3], h[3];
        Sim_Imu(s, g, a);
        Sim_Adxl(s, h);
        AtlasEkf_AddHighG(e, h);
        (void)AtlasEkf_AddImu(e, (uint32_t)(s->t_s * 1e6f), g, a);
        const int step = (int)(s->t_s / IMU_DT + 0.5f);
        if (step % 48 == 0) (void)AtlasEkf_AddBaro(e, Sim_Pressure(s));
        if (gnss && step % 96 == 0)
        {
            const double lat0 = 34.0, lon0 = -117.0, k = 3.14159265358979 / 180.0 * 6371000.0;
            const float vned[3] = {s->v[1], s->v[0], -s->v[2]};
            (void)AtlasEkf_AddGnss(e, lat0 + s->p[1] / k, lon0 + s->p[0] / (k * cos(lat0 * 3.14159265358979 / 180.0)),
                                   s->pad_msl + s->p[2], vned, 2.0f, 3.0f, 0.3f);
        }
        /* Control at 100 Hz, as in the firmware: every 4.8 IMU samples on average. */
        if (fins != NULL && (int)(s->t_s * 100.0f) != (int)((s->t_s - IMU_DT) * 100.0f))
        {
            AtlasStateEstimate est;
            AtlasFinControlOutput out;
            AtlasEkf_GetState(e, &est);
            AtlasFinControl_Step(fins, &est, 0.01f, s->t_s > enable_after_s, &out);
            memcpy(cmd, out.deflection_deg, sizeof(cmd));
        }
    }
}

/** @brief Pad alignment with the board on its side and turned. */
static void alignment(void)
{
    SimRocket s;
    AtlasEkf e;
    AtlasEkfConfig c;
    Sim_Init(&s, 7U);
    AtlasEkf_DefaultConfig(&c);
    /* Mounting hint: fin 0 (body +X) is IMU +Y for this board (imu_from_body column 0). */
    c.fin0_axis_imu[0] = 0.0f; c.fin0_axis_imu[1] = 1.0f; c.fin0_axis_imu[2] = 0.0f;
    CHECK(AtlasEkf_Init(&e, &c), "init");
    run(&s, &e, 0.5f, NULL, 0.0f, false);
    CHECK(!AtlasEkf_Aligned(&e), "not aligned after 0.5 s");
    run(&s, &e, 3.0f, NULL, 0.0f, false);
    CHECK(AtlasEkf_Aligned(&e), "aligned after 3.5 s still");
    AtlasStateEstimate est;
    AtlasEkf_GetState(&e, &est);
    float n[3], t[3];
    nose_of(est.attitude_body_to_enu, n);
    Sim_NoseEnu(&s, t);
    printf("ekf pad: nose error %.3f deg, tilt sigma %.2f deg, altitude %.2f m, rates %.4f %.4f %.4f rad/s\n",
           angle_between(n, t) * 57.29578f, est.tilt_std_rad * 57.29578f, est.altitude_msl_m,
           est.body_rate_rad_s[0], est.body_rate_rad_s[1], est.body_rate_rad_s[2]);
    CHECK(angle_between(n, t) < 0.3f / 57.29578f, "nose within 0.3 deg on the pad");
    CHECK(fabsf(est.body_rate_rad_s[1]) < 0.01f, "gyro bias removed (roll rate ~0)");
    CHECK(fabsf(est.altitude_msl_m - 600.0f) < 2.0f, "pad altitude");
    CHECK((est.valid & (ATLAS_STATE_ATTITUDE | ATLAS_STATE_BODY_RATES | ATLAS_STATE_AIRSPEED | ATLAS_STATE_ALTITUDE)) ==
          (ATLAS_STATE_ATTITUDE | ATLAS_STATE_BODY_RATES | ATLAS_STATE_AIRSPEED | ATLAS_STATE_ALTITUDE), "valid bits");
    CHECK((est.valid & ATLAS_STATE_HEADING) == 0U, "no heading without magnetometer/GNSS");
    CHECK(est.heading_std_rad > 0.5f && est.tilt_std_rad < 0.03f, "tilt known, heading unknown");
    CHECK(e.body_to_imu[1][0] > 0.99f, "body X found along IMU +Y");
}

/** @brief Boost (8 g, 3 s) and coast with a roll spin: velocity, altitude, attitude, roll rate.
 * @param thrust Thrust acceleration. @param burn Burn time. @param label Name. @param speed_tol Relative speed tolerance. */
static void flight(float thrust, float burn, const char *label, float speed_tol)
{
    SimRocket s;
    AtlasEkf e;
    AtlasEkfConfig c;
    Sim_Init(&s, 11U);
    AtlasEkf_DefaultConfig(&c);
    c.fin0_axis_imu[0] = 0.0f; c.fin0_axis_imu[1] = 1.0f; c.fin0_axis_imu[2] = 0.0f;
    (void)AtlasEkf_Init(&e, &c);
    run(&s, &e, 3.0f, NULL, 0.0f, false);
    s.thrust_m_s2 = thrust;
    s.burn_s = s.t_s + burn;
    s.dist_moment[1] = 0.02f; /* Spins the rocket up slowly. */
    run(&s, &e, burn + 6.0f, NULL, 0.0f, false);
    AtlasStateEstimate est;
    AtlasEkf_GetState(&e, &est);
    const float speed = sqrtf(s.v[0] * s.v[0] + s.v[1] * s.v[1] + s.v[2] * s.v[2]);
    float n[3], t[3];
    nose_of(est.attitude_body_to_enu, n);
    Sim_NoseEnu(&s, t);
    printf("ekf %s: speed %.1f vs %.1f m/s (sigma %.1f), altitude %.1f vs %.1f m, nose error %.2f deg, roll %.3f vs %.3f rad/s, clipped=%d\n",
           label, est.airspeed_m_s, speed, est.airspeed_std_m_s, est.altitude_msl_m, s.pad_msl + s.p[2],
           angle_between(n, t) * 57.29578f, est.body_rate_rad_s[1], s.w[1], (int)e.clipped);
    CHECK(fabsf(est.airspeed_m_s - speed) < speed_tol * speed, "airspeed");
    CHECK(fabsf(est.altitude_msl_m - (s.pad_msl + s.p[2])) < 15.0f, "altitude");
    CHECK(angle_between(n, t) < 1.0f / 57.29578f, "nose within 1 deg");
    CHECK(fabsf(est.body_rate_rad_s[1] - s.w[1]) < 0.02f, "roll rate");
}

/** @brief Barometer outlier rejected; GNSS fix accepted; polar form. */
static void gating_gnss_polar(void)
{
    SimRocket s;
    AtlasEkf e;
    AtlasEkfConfig c;
    Sim_Init(&s, 5U);
    AtlasEkf_DefaultConfig(&c);
    (void)AtlasEkf_Init(&e, &c);
    run(&s, &e, 3.0f, NULL, 0.0f, true);
    CHECK(e.gnss_used, "GNSS fix used");
    const uint32_t before = e.rejected;
    const float p_out = 101325.0f * powf(1.0f - 1600.0f / 44330.77f, 1.0f / 0.190263f); /* +1000 m. */
    CHECK(!AtlasEkf_AddBaro(&e, p_out) && e.rejected == before + 1U, "barometer outlier rejected");
    AtlasStateEstimate est;
    memset(&est, 0, sizeof(est));
    est.position_enu_m[0] = 100.0f; est.position_enu_m[1] = 100.0f; est.position_enu_m[2] = 0.0f;
    est.velocity_enu_m_s[2] = 50.0f;
    AtlasStatePolar p;
    AtlasState_Polar(&est, &p);
    CHECK(fabsf(p.azimuth_rad - 0.7853982f) < 1e-4f && fabsf(p.range_m - 141.42136f) < 1e-2f, "polar position");
    CHECK(fabsf(p.flight_path_rad - 1.5707963f) < 1e-4f && fabsf(p.speed_m_s - 50.0f) < 1e-4f, "polar velocity");
}

/** @brief Full stack, roll only: EKF in the loop, fin cant torque, 20 % less fin effect than the CFD.
 * @param tilt Also hold the nose vertical against a pitch disturbance. */
static void full_stack(bool tilt)
{
    SimRocket s;
    AtlasEkf e;
    AtlasEkfConfig c;
    Sim_Init(&s, 3U);
    s.fin_effectiveness = 0.8f;
    AtlasEkf_DefaultConfig(&c);
    c.fin0_axis_imu[0] = 0.0f; c.fin0_axis_imu[1] = 1.0f; c.fin0_axis_imu[2] = 0.0f;
    (void)AtlasEkf_Init(&e, &c);
    AtlasFinControl fins;
    AtlasFinControlConfig fc;
    AtlasFinControl_DefaultConfig(&fc);
    fc.law.tilt_active = tilt;
    CHECK(AtlasFinControl_Init(&fins, &fc), "control init");
    run(&s, &e, 3.0f, &fins, 1e9f, false);
    s.thrust_m_s2 = 80.0f;
    s.burn_s = s.t_s + 3.0f;
    s.dist_moment[1] = 0.3f;              /* Fin misalignment: spins at ~1 rev/s within a few seconds. */
    run(&s, &e, 3.5f, &fins, 1e9f, false); /* Boost, control off: the spin builds up. */
    const float spin_before = s.w[1];
    float t0[3];
    Sim_NoseEnu(&s, t0);
    run(&s, &e, 2.5f, &fins, 0.0f, false); /* Coast, control on: the spin is stopped first. */
    const float spin_after_2s = s.w[1];
    /* Then a steady pitch torque (the sim has no passive fin stability). By now the coast is down to
     * about 100 m/s, where the fin 0/2 pair at 10 deg gives about 3 N m (at 80 % effect). */
    if (tilt) s.dist_moment[0] = 1.0f;
    run(&s, &e, 3.5f, &fins, 0.0f, false);
    AtlasStateEstimate est;
    AtlasFinControlOutput out;
    AtlasEkf_GetState(&e, &est);
    AtlasFinControl_Step(&fins, &est, 0.01f, true, &out);
    float n[3];
    Sim_NoseEnu(&s, n);
    static const float up[3] = {0.0f, 0.0f, 1.0f};
    printf("full stack%s: spin %.2f -> %.3f (2.5 s) -> %.3f rad/s, roll disturbance estimate %.2f rad/s^2 (true torque %.2f), "
           "tilt %.2f -> %.2f deg, tabs %.2f %.2f %.2f %.2f deg, state %d\n",
           tilt ? " (tilt on)" : "", spin_before, spin_after_2s, s.w[1], out.law.disturbance_rad_s2[1], s.dist_moment[1] / s.inertia[1],
           angle_between(t0, up) * 57.29578f, angle_between(n, up) * 57.29578f,
           out.deflection_deg[0], out.deflection_deg[1], out.deflection_deg[2], out.deflection_deg[3], (int)out.state);
    CHECK(fabsf(spin_before) > 2.0f, "the spin built up during boost");
    CHECK(out.state == ATLAS_FIN_CONTROL_ACTIVE, "control active in coast");
    CHECK(fabsf(spin_after_2s) < 0.3f, "spin from about 2 rev/s stopped within 2.5 s of coast (roll first)");
    CHECK(fabsf(s.w[1]) < 0.1f, "roll stopped with the EKF in the loop and 20 % model error");
    if (tilt) CHECK(angle_between(n, up) < 1.0f / 57.29578f, "nose held within 1 deg against a pitch torque");
    else CHECK(fabsf(out.deflection_deg[0] - out.deflection_deg[2]) < 0.05f, "roll only: tabs stay equal");
}

/** @brief Runs every EKF and full-stack case. @return Failures. */
int ekf_tests(void)
{
    alignment();
    flight(80.0f, 3.0f, "boost 8 g", 0.02f);
    flight(200.0f, 1.2f, "boost 20 g (LSM6 clips, ADXL375 used)", 0.05f);
    gating_gnss_polar();
    full_stack(false);
    full_stack(true);
    if (ekf_failures == 0) printf("EKF and full-stack tests passed\n");
    return ekf_failures;
}
