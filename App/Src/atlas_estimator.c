/**
 * @file atlas_estimator.c
 * @brief Estimator core. NOT FLIGHT-QUALIFIED; tuning values are UNTUNED placeholders.
 *
 * Major functions:
 * - AtlasEstimator_PushImu(): sequence/time-checked IMU step into Fusion, AtlasNav, vertical filter.
 * - AtlasEstimator_PushBaro(): pad-pressure learning, ISA altitude, gated vertical update.
 * - AtlasEstimator_PushGnss()/PushAdxl(): duplicate-refusing feeds.
 * - AtlasEstimator_EndCycle(): staleness evaluation.
 * - AtlasEstimator_GetState(): AtlasState with the vertical channel from the Kalman filter.
 */
#include "atlas_estimator.h"
#include <math.h>
#include <string.h>

#define EST_G0 9.80665f
#define EST_RAD_TO_DEG 57.29577951308232f
#define EST_ALIGN_MIN_G 0.85f
#define EST_ALIGN_MAX_G 1.15f
#define EST_AIDED_FRESH_US 1000000U

static bool finite3(const float v[3]) { return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]); }
static float norm3(const float v[3]) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

/** @brief UNTUNED placeholders. @param c Output. */
void AtlasEstimator_DefaultConfig(AtlasEstimatorConfig *c)
{
    if (c == NULL) return;
    memset(c, 0, sizeof(*c));
    AtlasVf_DefaultConfig(&c->vf);
    AtlasNav_DefaultConfig(&c->nav);
    c->imu_rate_hz = 480.0f;
    c->ahrs_gain = 2.0f;               /* About a 0.5 s accelerometer time constant, as the bench estimator. */
    c->ahrs_reject_deg = 10.0f;
    c->ahrs_timeout_s = 5.0f;
    c->launch_g = 3.0f;                /* UNTUNED, bench-measure before use */
    c->launch_samples = 24U;           /* UNTUNED: 50 ms at 480 Hz */
    c->imu_max_step_us = 100000U;
    c->imu_stale_us = 50000U;          /* RTOS freshness baselines: LSM6 50, baro 500, GNSS 1000, ADXL 50 ms. */
    c->baro_stale_us = 500000U;
    c->gnss_stale_us = 1000000U;
    c->adxl_stale_us = 50000U;
    c->baro_pressure_min_pa = 1000.0f;
    c->baro_pressure_max_pa = 120000.0f;
}

/** @brief Configure and clear. @param e Estimator. @param c Config or NULL for defaults.
 * @return False if a sub-configuration is invalid; defaults are then in force. */
bool AtlasEstimator_Init(AtlasEstimator *e, const AtlasEstimatorConfig *c)
{
    if (e == NULL) return false;
    memset(e, 0, sizeof(*e));
    AtlasEstimator_DefaultConfig(&e->cfg);
    e->hooks.baro_r_scale = 1.0f;
    e->hooks.accel_noise_scale = 1.0f;
    bool ok = true;
    if (c != NULL)
    {
        AtlasVf probe_vf;
        AtlasNav probe_nav;
        ok = AtlasVf_Init(&probe_vf, &c->vf) && AtlasNav_Init(&probe_nav, &c->nav) &&
             isfinite(c->imu_rate_hz) && c->imu_rate_hz > 0.0f && isfinite(c->ahrs_gain) && c->ahrs_gain > 0.0f &&
             isfinite(c->ahrs_reject_deg) && c->ahrs_reject_deg >= 0.0f && isfinite(c->ahrs_timeout_s) &&
             c->ahrs_timeout_s > 0.0f && isfinite(c->launch_g) && c->launch_g > 1.0f && c->launch_samples > 0U &&
             c->imu_max_step_us > 0U && finite3(c->gyro_bias_dps) && isfinite(c->baro_pressure_min_pa) &&
             isfinite(c->baro_pressure_max_pa) && c->baro_pressure_min_pa > 0.0f &&
             c->baro_pressure_max_pa > c->baro_pressure_min_pa;
        if (ok) e->cfg = *c;
    }
    (void)AtlasVf_Init(&e->vf, &e->cfg.vf);
    (void)AtlasNav_Init(&e->nav, &e->cfg.nav);
    e->q[0] = 1.0f;
    return ok;
}

/** @brief Set caller policy. @param e Estimator. @param h Hooks (copied; values below 1 are clamped). */
void AtlasEstimator_SetHooks(AtlasEstimator *e, const AtlasEstimatorHooks *h)
{
    if (e == NULL || h == NULL) return;
    e->hooks.baro_r_scale = (isfinite(h->baro_r_scale) && h->baro_r_scale > 1.0f) ? h->baro_r_scale : 1.0f;
    e->hooks.accel_noise_scale = (isfinite(h->accel_noise_scale) && h->accel_noise_scale > 1.0f) ? h->accel_noise_scale : 1.0f;
    e->hooks.baro_skip = h->baro_skip;
}

/** @brief Start a control cycle. @param e Estimator. @param now_us Arrival clock, same for every sensor. */
void AtlasEstimator_BeginCycle(AtlasEstimator *e, uint32_t now_us)
{
    if (e != NULL) e->now_us = now_us;
}

/** @brief Age of a source on the arrival clock; stale if never seen or older than the limit.
 * @param have Seen at least once. @param arrival Arrival time. @param now Now. @param limit Limit.
 * @param age Output age (0 if never seen). @return True if stale. */
static bool stale(bool have, uint32_t arrival, uint32_t now, uint32_t limit, uint32_t *age)
{
    *age = have ? (uint32_t)(now - arrival) : 0U;
    return !have || *age > limit;
}

/** @brief End a control cycle: evaluate staleness and refresh ages and flags. @param e Estimator. */
void AtlasEstimator_EndCycle(AtlasEstimator *e)
{
    if (e == NULL) return;
    AtlasEstimatorStatus *s = &e->status;
    uint32_t keep = s->flags & (ATLAS_EST_IMU_GAP | ATLAS_EST_ACCEL_SATURATED | ATLAS_EST_ATTITUDE_BAD);
    if (e->aligned) keep |= ATLAS_EST_ALIGNED;
    if (e->launched) keep |= ATLAS_EST_LAUNCHED;
    if (stale(e->have_imu, e->imu_arrival_us, e->now_us, e->cfg.imu_stale_us, &s->imu_age_us)) keep |= ATLAS_EST_IMU_STALE;
    if (stale(e->have_baro, e->baro_arrival_us, e->now_us, e->cfg.baro_stale_us, &s->baro_age_us)) keep |= ATLAS_EST_BARO_STALE;
    if (stale(e->have_gnss, e->gnss_arrival_us, e->now_us, e->cfg.gnss_stale_us, &s->gnss_age_us)) keep |= ATLAS_EST_GNSS_STALE;
    if (stale(e->have_adxl, e->adxl_arrival_us, e->now_us, e->cfg.adxl_stale_us, &s->adxl_age_us)) keep |= ATLAS_EST_ADXL_STALE;
    if (e->hooks.baro_skip || e->hooks.baro_r_scale > 1.0f) keep |= ATLAS_EST_BARO_HOOK_ACTIVE;
    s->flags = keep;
}

/** @brief Start Fusion at the measured up vector. @param e Estimator. @param a Accel (g), norm in range. */
static void start_attitude(AtlasEstimator *e, const float a[3])
{
    FusionAhrsSettings settings = fusionAhrsDefaultSettings;
    settings.convention = FusionConventionEnu;
    settings.sampleRate = e->cfg.imu_rate_hz;
    settings.gain = e->cfg.ahrs_gain;
    settings.accelerationRejection = e->cfg.ahrs_reject_deg;
    settings.rejectionTimeout = e->cfg.ahrs_timeout_s;
    FusionAhrsInitialise(&e->ahrs);
    FusionAhrsSetSettings(&e->ahrs, &settings);
    const float n = norm3(a);
    const float ux = a[0] / n, uy = a[1] / n, uz = a[2] / n;
    /* Third row of the attitude matrix is up in sensor axes: q=(w,x,y,0), w=sqrt((1+uz)/2). */
    FusionQuaternion q = {.element = {0.0f, 1.0f, 0.0f, 0.0f}};
    if (uz > -0.999f)
    {
        const float w = sqrtf(0.5f * (1.0f + uz));
        q.element.w = w; q.element.x = uy / (2.0f * w); q.element.y = -ux / (2.0f * w); q.element.z = 0.0f;
    }
    FusionAhrsSetQuaternion(&e->ahrs, FusionQuaternionNormalise(q));
    FusionAhrsSkipStartup(&e->ahrs);
}

/** @brief Feed one IMU sample, in arrival order. @param e Estimator. @param s Sample.
 * @return True if it advanced the estimate. False means it was refused or not integrated; the
 * reason is in the status counters. */
bool AtlasEstimator_PushImu(AtlasEstimator *e, const AtlasImuSample *s)
{
    if (e == NULL || s == NULL) return false;
    AtlasEstimatorStatus *st = &e->status;
    const uint16_t need = ATLAS_IMU_FLAG_GYRO_VALID | ATLAS_IMU_FLAG_ACCEL_VALID;
    float a[3], w[3];
    for (unsigned i = 0U; i < 3U; ++i)
    {
        a[i] = s->accel_m_s2[i] * (1.0f / EST_G0);
        w[i] = s->gyro_rad_s[i] * EST_RAD_TO_DEG - e->cfg.gyro_bias_dps[i];
    }

    /* Ordering: refuse repeats and reversals, count every kind of loss. */
    if (e->have_imu)
    {
        const int32_t dseq = (int32_t)(s->sequence - e->imu_seq);
        if (dseq <= 0) { ++st->imu_duplicates; return false; }
        if (dseq > 1) { ++st->imu_seq_gaps; st->imu_seq_missed += (uint32_t)(dseq - 1); e->gap_pending = true; }
    }
    if ((s->flags & ATLAS_IMU_FLAG_GAP_BEFORE) != 0U)
    {
        ++st->imu_sensor_gaps; st->imu_sensor_missed += s->missed_before; e->gap_pending = true;
    }
    const bool valid = (s->flags & need) == need && finite3(a) && finite3(w);
    if (!valid)
    {
        ++st->imu_invalid; e->imu_seq = s->sequence; e->have_imu = true; e->gap_pending = true;
        return false;
    }
    const bool saturated = (s->flags & ATLAS_IMU_FLAG_ACCEL_SATURATED) != 0U;
    if (saturated) st->flags |= ATLAS_EST_ACCEL_SATURATED; else st->flags &= ~ATLAS_EST_ACCEL_SATURATED;

    const uint32_t step_us = e->have_imu ? (uint32_t)(s->timestamp_us - e->imu_ts_us) : 0U;
    const bool first = !e->have_imu;
    e->imu_seq = s->sequence; e->have_imu = true;
    e->imu_arrival_us = e->now_us;
    if (!first && step_us == 0U) { ++st->imu_duplicates; return false; }
    e->imu_ts_us = s->timestamp_us;
    if (!first && step_us > e->cfg.imu_max_step_us)
    {
        ++st->imu_long_gaps; e->gap_pending = true; /* Do not integrate across a hole. */
        return false;
    }

    const float an = norm3(a);
    if (!e->aligned)
    {
        if (an < EST_ALIGN_MIN_G || an > EST_ALIGN_MAX_G) { ++st->imu_unaligned; return false; }
        start_attitude(e, a);
        AtlasVf_Reset(&e->vf, 0.0f, 0.0f);
        e->aligned = true;
    }
    else
    {
        if (!e->launched)
        {
            e->launch_count = (an >= e->cfg.launch_g) ? e->launch_count + 1U : 0U;
            if (e->launch_count >= e->cfg.launch_samples) e->launched = true;
        }
        /* Before launch the accelerometer corrects tilt only while it plausibly reads gravity;
         * after launch attitude coasts on the gyro (specific force is not gravity). */
        const bool use_accel = !e->launched && an >= EST_ALIGN_MIN_G && an <= EST_ALIGN_MAX_G;
        const FusionVector gyro = {.array = {w[0], w[1], w[2]}};
        const FusionVector accel = use_accel ? (FusionVector){.array = {a[0], a[1], a[2]}} : FUSION_VECTOR_ZERO;
        FusionAhrsSetSamplePeriod(&e->ahrs, (float)step_us * 1.0e-6f);
        FusionAhrsUpdate(&e->ahrs, gyro, accel, FUSION_VECTOR_ZERO);
    }

    const FusionQuaternion raw = FusionAhrsGetQuaternion(&e->ahrs);
    const float qn = FusionQuaternionNorm(raw);
    if (!isfinite(qn) || qn < 0.5f) { st->flags |= ATLAS_EST_ATTITUDE_BAD; return false; }
    st->flags &= ~ATLAS_EST_ATTITUDE_BAD;
    const float inv = 1.0f / qn;
    e->q[0] = raw.element.w * inv; e->q[1] = raw.element.x * inv; e->q[2] = raw.element.y * inv; e->q[3] = raw.element.z * inv;

    /* World-vertical specific force minus gravity: row 3 of the sensor->ENU rotation . f - g. */
    const float qx = e->q[1], qy = e->q[2], qz = e->q[3], qw = e->q[0];
    const float a_up = (2.0f * (qx * qz - qw * qy) * a[0] + 2.0f * (qy * qz + qw * qx) * a[1] +
                        (1.0f - 2.0f * (qx * qx + qy * qy)) * a[2]) * EST_G0 - EST_G0;

    AtlasNavInertial in;
    memcpy(in.quaternion, e->q, sizeof(in.quaternion));
    memcpy(in.accel_g, a, sizeof(in.accel_g));
    memcpy(in.gyro_dps, w, sizeof(in.gyro_dps));
    in.timestamp_us = s->timestamp_us;
    in.launched = e->launched;
    (void)AtlasNav_Propagate(&e->nav, &in);

    if (!first)
    {
        const AtlasVfAccelInput ai = {a_up, saturated, e->hooks.accel_noise_scale};
        (void)AtlasVf_Predict(&e->vf, (float)step_us * 1.0e-6f, &ai);
    }
    ++st->imu_accepted;
    if (e->gap_pending) st->flags |= ATLAS_EST_IMU_GAP; else st->flags &= ~ATLAS_EST_IMU_GAP;
    e->gap_pending = false;
    return true;
}

/** @brief Feed a baro sample; a repeated timestamp is counted and refused.
 * @param e Estimator. @param b Sample. @return True if applied to the vertical filter. */
bool AtlasEstimator_PushBaro(AtlasEstimator *e, const AtlasEstBaro *b)
{
    if (e == NULL || b == NULL) return false;
    AtlasEstimatorStatus *st = &e->status;
    if (!isfinite(b->pressure_pa) || b->pressure_pa < e->cfg.baro_pressure_min_pa ||
        b->pressure_pa > e->cfg.baro_pressure_max_pa) { ++st->baro_invalid; return false; }
    if (e->have_baro && b->timestamp_us == e->baro_ts_us) { ++st->baro_duplicates; return false; }
    e->baro_ts_us = b->timestamp_us; e->have_baro = true; e->baro_arrival_us = e->now_us;
    ++st->baro_accepted;

    const bool on_pad = !e->launched && e->launch_count == 0U;
    if (!e->launched)
    {
        if (!e->have_pad_pressure) { e->pad_pressure_pa = b->pressure_pa; e->have_pad_pressure = true; }
        else e->pad_pressure_pa += e->cfg.nav.pad_pressure_blend * (b->pressure_pa - e->pad_pressure_pa);
    }
    if (!e->have_pad_pressure || !e->aligned || !e->vf.initialized) { st->last_baro_result = ATLAS_VF_BARO_INVALID; return false; }

    /* International Standard Atmosphere pressure altitude relative to the pad reading. */
    const AtlasVfBaroInput bi = {44330.77f * (1.0f - powf(b->pressure_pa / e->pad_pressure_pa, 0.190263f)),
                                 e->hooks.baro_r_scale, e->hooks.baro_skip};
    const AtlasVfBaroResult r = AtlasVf_UpdateBaro(&e->vf, &bi);
    st->last_baro_result = r;
    const bool applied = r == ATLAS_VF_BARO_APPLIED || r == ATLAS_VF_BARO_REACQUIRED;
    if (applied) e->baro_applied_us = e->now_us;
    if (on_pad) (void)AtlasVf_UpdateZeroVelocity(&e->vf);
    return applied;
}

/** @brief Feed a GNSS fix; a repeated timestamp is counted and refused. @param e Estimator.
 * @param g Fix. @return True if AtlasNav applied a correction. */
bool AtlasEstimator_PushGnss(AtlasEstimator *e, const AtlasEstGnss *g)
{
    if (e == NULL || g == NULL) return false;
    AtlasEstimatorStatus *st = &e->status;
    if (e->have_gnss && g->timestamp_us == e->gnss_ts_us) { ++st->gnss_duplicates; return false; }
    e->gnss_ts_us = g->timestamp_us; e->have_gnss = true; e->gnss_arrival_us = e->now_us;
    ++st->gnss_accepted;
    const bool applied = AtlasNav_UpdateGnss(&e->nav, &g->fix, g->timestamp_us);
    if (applied) ++st->gnss_applied;
    return applied;
}

/** @brief Store an ADXL375 sample for logging; a repeated timestamp is counted and refused.
 * @param e Estimator. @param a Sample. @return True if stored. */
bool AtlasEstimator_PushAdxl(AtlasEstimator *e, const AtlasEstAdxl *a)
{
    if (e == NULL || a == NULL) return false;
    if (e->have_adxl && a->timestamp_us == e->adxl_ts_us) { ++e->status.adxl_duplicates; return false; }
    if (!finite3(a->accel_g)) return false;
    e->adxl = *a; e->adxl_ts_us = a->timestamp_us; e->have_adxl = true; e->adxl_arrival_us = e->now_us;
    ++e->status.adxl_accepted;
    return true;
}

/** @brief Fill the endpoint record. @param e Estimator. @param out Result.
 * @return False (out zeroed) until attitude is aligned. */
bool AtlasEstimator_GetState(const AtlasEstimator *e, AtlasState *out)
{
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));
    if (e == NULL || !e->aligned || !AtlasNav_GetState(&e->nav, out)) { if (out != NULL) memset(out, 0, sizeof(*out)); return false; }
    AtlasVfOutput v;
    AtlasVf_Get(&e->vf, &v);
    out->position_m[2] = v.h_m;
    out->velocity_m_s[2] = v.v_m_s;
    out->pos_sigma_m[2] = sqrtf(v.var_h);
    out->vel_sigma_m_s[2] = sqrtf(v.var_v);
    out->flags &= ~(ATLAS_STATE_BARO_AIDED | ATLAS_STATE_LAUNCHED);
    if (e->launched) out->flags |= ATLAS_STATE_LAUNCHED;
    if (e->baro_applied_us != 0U && (uint32_t)(e->now_us - e->baro_applied_us) < EST_AIDED_FRESH_US) out->flags |= ATLAS_STATE_BARO_AIDED;
    if ((e->status.flags & (ATLAS_EST_IMU_STALE | ATLAS_EST_ATTITUDE_BAD)) != 0U)
        out->flags &= ~(ATLAS_STATE_ATTITUDE_VALID | ATLAS_STATE_VELOCITY_VALID | ATLAS_STATE_POSITION_VALID);
    return true;
}

/** @brief Copy the vertical filter output. @param e Estimator. @param out Result. */
void AtlasEstimator_GetVertical(const AtlasEstimator *e, AtlasVfOutput *out)
{
    AtlasVf_Get(e != NULL ? &e->vf : NULL, out);
}

/** @brief Copy status counters and flags. @param e Estimator. @param out Result. */
void AtlasEstimator_GetStatus(const AtlasEstimator *e, AtlasEstimatorStatus *out)
{
    if (out == NULL) return;
    if (e == NULL) { memset(out, 0, sizeof(*out)); return; }
    *out = e->status;
}

/** @brief Latest stored ADXL375 sample (logging path). @param e Estimator. @param out Result.
 * @return False if none has been stored yet. */
bool AtlasEstimator_GetAdxl(const AtlasEstimator *e, AtlasEstAdxl *out)
{
    if (e == NULL || out == NULL || !e->have_adxl) return false;
    *out = e->adxl;
    return true;
}
