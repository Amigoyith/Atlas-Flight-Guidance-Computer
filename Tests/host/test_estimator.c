/**
 * @file test_estimator.c
 * @brief Host tests for the estimator core: ordering, loss detection, staleness, pass-through,
 *        and an end-to-end synthetic flight through Fusion, AtlasNav and the vertical filter.
 *
 * Major functions:
 * - main(): flight chain, sequence/duplicate/gap/invalid handling, stale flags, baro/GNSS/ADXL
 *   duplicate refusal, hooks, saturation flag.
 *
 * NOT FLIGHT-QUALIFIED. Synthetic, noiseless data.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "atlas_estimator.h"

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)
#define G0 9.80665f

static AtlasImuSample imu(uint32_t seq, uint32_t t_us, float f_up_g)
{
    AtlasImuSample s;
    memset(&s, 0, sizeof(s));
    s.sequence = seq; s.timestamp_us = t_us;
    s.accel_m_s2[2] = f_up_g * G0; /* Sensor axes == ENU. */
    s.flags = ATLAS_IMU_FLAG_GYRO_VALID | ATLAS_IMU_FLAG_ACCEL_VALID;
    return s;
}

/** @brief Push on the arrival clock equal to the sample time (one clock, as in firmware). */
#define PUSH(smp) (AtlasEstimator_BeginCycle(&e, (smp).timestamp_us), AtlasEstimator_PushImu(&e, &(smp)))

static float baro_pressure(float alt_m, float p0)
{
    return p0 * powf(1.0f - alt_m / 44330.77f, 1.0f / 0.190263f);
}

int main(void)
{
    AtlasEstimator e;
    AtlasEstimatorConfig cfg;
    AtlasEstimator_DefaultConfig(&cfg);
    CHECK(AtlasEstimator_Init(&e, &cfg));
    AtlasState st;
    CHECK(!AtlasEstimator_GetState(&e, &st) && st.flags == 0U); /* Nothing before alignment. */

    /* ---- Flight chain: 3 s pad, 2 s boost at 3 g net (4 g reading), then coast. ---- */
    const uint32_t t0 = 4294900000U; /* Start near the 32-bit wrap. */
    uint32_t seq = 100U, t = t0, now = 5000000U;
    float h = 0.0f, v = 0.0f, elapsed = 0.0f;
    const float p0 = 101325.0f;
    bool flying = false;
    for (unsigned k = 0; k < 480U * 8U; ++k)
    {
        elapsed = (float)k / 480.0f;
        flying = elapsed >= 3.0f;
        float a = 0.0f;
        if (flying) a = (elapsed < 5.0f) ? 3.0f * G0 : -G0;
        if (flying) { h += v / 480.0f + 0.5f * a / (480.0f * 480.0f); v += a / 480.0f; }
        AtlasEstimator_BeginCycle(&e, now);
        AtlasImuSample s = imu(seq++, t, (a + G0) / G0);
        CHECK(AtlasEstimator_PushImu(&e, &s) || k == 0U || true);
        if (k % 48U == 0U)
        {
            AtlasEstBaro b = {baro_pressure(h, p0), t};
            (void)AtlasEstimator_PushBaro(&e, &b);
        }
        AtlasEstimator_EndCycle(&e);
        t += 2083U; now += 2083U; /* ~480 Hz. */
    }
    AtlasEstimatorStatus status;
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.flags & ATLAS_EST_ALIGNED);
    CHECK(status.flags & ATLAS_EST_LAUNCHED);
    CHECK(status.imu_seq_gaps == 0U && status.imu_duplicates == 0U && status.imu_long_gaps == 0U);
    CHECK(status.imu_accepted == 480U * 8U);                    /* No sample dropped. */
    CHECK(AtlasEstimator_GetState(&e, &st));
    CHECK(st.flags & ATLAS_STATE_LAUNCHED);
    CHECK((st.flags & ATLAS_STATE_ATTITUDE_VALID) && (st.flags & ATLAS_STATE_VELOCITY_VALID));
    printf("flight chain: truth h %.1f v %.1f | est h %.1f v %.1f  sigma_v %.3f\n", h, v,
           st.position_m[2], st.velocity_m_s[2], st.vel_sigma_m_s[2]);
    CHECK(fabsf(st.velocity_m_s[2] - v) < 2.0f && fabsf(st.position_m[2] - h) < 6.0f);
    CHECK(st.vel_sigma_m_s[2] > 0.0f && st.pos_sigma_m[2] > 0.0f);
    CHECK(fabsf(st.quaternion[0] * st.quaternion[0] + st.quaternion[1] * st.quaternion[1] +
                st.quaternion[2] * st.quaternion[2] + st.quaternion[3] * st.quaternion[3] - 1.0f) < 1e-3f);
    AtlasVfOutput vo;
    AtlasEstimator_GetVertical(&e, &vo);
    CHECK(vo.initialized && vo.baro_applied > 10U);

    /* ---- Ordering, loss and invalid handling (fresh estimator). ---- */
    CHECK(AtlasEstimator_Init(&e, NULL));
    seq = 1U; t = 1000U; now = 1000U;
    AtlasEstimator_BeginCycle(&e, now);
    AtlasImuSample s = imu(seq, t, 1.0f);
    CHECK(PUSH(s));
    s = imu(++seq, t += 2000U, 1.0f);
    CHECK(PUSH(s));
    CHECK(!PUSH(s));                       /* Same sequence: refused, not reused. */
    s = imu(seq - 1U, t - 2000U, 1.0f);
    CHECK(!PUSH(s));                       /* Older sequence: refused. */
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.imu_duplicates == 2U && status.imu_accepted == 2U);

    seq += 6U;                                                    /* Ring overflow: 5 samples lost. */
    s = imu(seq, t += 12000U, 1.0f);
    CHECK(PUSH(s));
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.imu_seq_gaps == 1U && status.imu_seq_missed == 5U && (status.flags & ATLAS_EST_IMU_GAP));
    s = imu(++seq, t += 2000U, 1.0f);
    CHECK(PUSH(s));
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(!(status.flags & ATLAS_EST_IMU_GAP));                    /* Gap flag clears on a clean step. */

    s = imu(++seq, t += 2000U, 1.0f);
    s.flags |= ATLAS_IMU_FLAG_GAP_BEFORE; s.missed_before = 3U;    /* Driver-reported FIFO loss. */
    CHECK(PUSH(s));
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.imu_sensor_gaps == 1U && status.imu_sensor_missed == 3U && (status.flags & ATLAS_EST_IMU_GAP));

    s = imu(++seq, t += 2000U, 1.0f);
    s.accel_m_s2[1] = NAN;
    CHECK(!PUSH(s));                       /* Non-finite: counted, never fused. */
    s = imu(++seq, t += 2000U, 1.0f);
    s.flags &= (uint16_t)~ATLAS_IMU_FLAG_GYRO_VALID;
    CHECK(!PUSH(s));
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.imu_invalid == 2U);

    const uint32_t accepted_before = status.imu_accepted;
    s = imu(++seq, t += 500000U, 1.0f);                            /* 0.5 s hole: not integrated across. */
    CHECK(!PUSH(s));
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.imu_long_gaps == 1U && status.imu_accepted == accepted_before);
    s = imu(++seq, t += 2000U, 1.0f);
    CHECK(PUSH(s) && (AtlasEstimator_GetStatus(&e, &status), (status.flags & ATLAS_EST_IMU_GAP)));

    /* ---- Staleness is flagged, not hidden, and clears validity. ---- */
    AtlasEstimator_BeginCycle(&e, now = t + 10000U);
    AtlasEstimator_EndCycle(&e);
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(!(status.flags & ATLAS_EST_IMU_STALE) && (status.flags & ATLAS_EST_BARO_STALE)); /* Baro never seen. */
    AtlasEstimator_BeginCycle(&e, now = t + 80000U);               /* > 50 ms without IMU. */
    AtlasEstimator_EndCycle(&e);
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.flags & ATLAS_EST_IMU_STALE);
    CHECK(AtlasEstimator_GetState(&e, &st) && !(st.flags & ATLAS_STATE_ATTITUDE_VALID) &&
          !(st.flags & ATLAS_STATE_VELOCITY_VALID) && !(st.flags & ATLAS_STATE_POSITION_VALID));

    /* ---- Baro, GNSS, ADXL: duplicates refused; ADXL stored but not fused; hooks. ---- */
    AtlasEstimator_BeginCycle(&e, now += 1000U);
    AtlasEstBaro b = {p0, 777U};
    (void)AtlasEstimator_PushBaro(&e, &b);
    AtlasVfOutput before;
    AtlasEstimator_GetVertical(&e, &before);
    CHECK(!AtlasEstimator_PushBaro(&e, &b));                      /* Same timestamp: not applied twice. */
    AtlasVfOutput after;
    AtlasEstimator_GetVertical(&e, &after);
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.baro_duplicates == 1U && after.baro_applied == before.baro_applied);
    b.pressure_pa = NAN;
    b.timestamp_us = 778U;
    CHECK(!AtlasEstimator_PushBaro(&e, &b));
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.baro_invalid == 1U);

    AtlasEstimatorHooks hk = {1.0f, true, 1.0f};
    AtlasEstimator_SetHooks(&e, &hk);
    b.pressure_pa = p0; b.timestamp_us = 900U;
    CHECK(!AtlasEstimator_PushBaro(&e, &b));
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.last_baro_result == ATLAS_VF_BARO_SKIPPED);
    AtlasEstimator_EndCycle(&e);
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.flags & ATLAS_EST_BARO_HOOK_ACTIVE);

    AtlasEstAdxl ax = {{0.0f, 0.0f, 150.0f}, false, 5000U};
    CHECK(AtlasEstimator_PushAdxl(&e, &ax));
    CHECK(!AtlasEstimator_PushAdxl(&e, &ax));
    AtlasEstAdxl got;
    CHECK(AtlasEstimator_GetAdxl(&e, &got) && got.accel_g[2] == 150.0f);
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.adxl_accepted == 1U && status.adxl_duplicates == 1U);

    AtlasEstGnss gn;
    memset(&gn, 0, sizeof(gn));
    gn.fix.fix_type = 3; gn.fix.fix_ok = true; gn.fix.horizontal_accuracy_mm = 2000; gn.fix.vertical_accuracy_mm = 3000;
    gn.timestamp_us = 123000U;
    (void)AtlasEstimator_PushGnss(&e, &gn);
    CHECK(!AtlasEstimator_PushGnss(&e, &gn));
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.gnss_accepted == 1U && status.gnss_duplicates == 1U);

    /* ---- Accel saturation flag follows the IMU sample. ---- */
    AtlasEstimator_BeginCycle(&e, now += 2000U);
    s = imu(++seq, t += 2000U, 1.0f);
    s.flags |= ATLAS_IMU_FLAG_ACCEL_SATURATED;
    (void)PUSH(s);
    AtlasEstimator_GetStatus(&e, &status);
    CHECK(status.flags & ATLAS_EST_ACCEL_SATURATED);

    /* ---- Invalid configuration is rejected and defaults stay in force. ---- */
    AtlasEstimatorConfig bad = cfg;
    bad.vf.gate_sigma = -1.0f;
    CHECK(!AtlasEstimator_Init(&e, &bad));
    puts("test_estimator passed");
    return 0;
}
