/**
 * @file atlas_ekf.c
 * @brief 15-state error-state EKF; see atlas_ekf.h for the model, sensors and alignment.
 *
 * Error-state dynamics (attitude error in the IMU frame, R = IMU -> ENU):
 *   d(dtheta)/dt = -[w]x dtheta - dbg          w = gyro - bg
 *   d(dv)/dt     = -R [f]x dtheta - R dba      f = accel - ba
 *   d(dp)/dt     = dv,  d(dbg)/dt = d(dba)/dt = 0 (+ random walk)
 * Discrete F = I + A dt over a block of cov_decimation samples; P = F P F' + Q.
 *
 * Major functions: AtlasEkf_DefaultConfig, AtlasEkf_Init, AtlasEkf_AddImu, AtlasEkf_AddHighG,
 * AtlasEkf_AddBaro, AtlasEkf_AddGnss, AtlasEkf_AddMag, AtlasEkf_Aligned, AtlasEkf_GetState,
 * AtlasState_Polar.
 */
#include "atlas_ekf.h"

#include <math.h>
#include <string.h>

#define N ATLAS_EKF_N
#define EKF_G 9.80665f
#define EKF_TH 0U /* Error-state offsets. */
#define EKF_V 3U
#define EKF_P 6U
#define EKF_BG 9U
#define EKF_BA 12U
#define EKF_EARTH_R 6371000.0

/* ---------------------------------------------------------------- small vector helpers */

/** @brief Dot product. @param a Vector. @param b Vector. @return a.b. */
static float v_dot(const float a[3], const float b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

/** @brief Cross product. @param a Vector. @param b Vector. @param o Result a x b. */
static void v_cross(const float a[3], const float b[3], float o[3])
{
    const float x = a[1] * b[2] - a[2] * b[1], y = a[2] * b[0] - a[0] * b[2], z = a[0] * b[1] - a[1] * b[0];
    o[0] = x; o[1] = y; o[2] = z;
}

/** @brief Normalize in place. @param a Vector. @return Original length. */
static float v_norm(float a[3])
{
    const float n = sqrtf(v_dot(a, a));
    if (n > 0.0f) { a[0] /= n; a[1] /= n; a[2] /= n; }
    return n;
}

/** @brief Rotation matrix of a unit quaternion (w, x, y, z). @param q Quaternion. @param R Result. */
static void q_to_R(const float q[4], float R[3][3])
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    R[0][0] = 1 - 2 * (y * y + z * z); R[0][1] = 2 * (x * y - w * z);     R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z);     R[1][1] = 1 - 2 * (x * x + z * z); R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y);     R[2][1] = 2 * (y * z + w * x);     R[2][2] = 1 - 2 * (x * x + y * y);
}

/** @brief Unit quaternion of a rotation matrix (Shepperd). @param R Matrix. @param q Result. */
static void R_to_q(const float R[3][3], float q[4])
{
    const float t = R[0][0] + R[1][1] + R[2][2];
    if (t > 0.0f)
    {
        const float s = sqrtf(t + 1.0f) * 2.0f;
        q[0] = 0.25f * s; q[1] = (R[2][1] - R[1][2]) / s; q[2] = (R[0][2] - R[2][0]) / s; q[3] = (R[1][0] - R[0][1]) / s;
    }
    else if (R[0][0] > R[1][1] && R[0][0] > R[2][2])
    {
        const float s = sqrtf(1.0f + R[0][0] - R[1][1] - R[2][2]) * 2.0f;
        q[0] = (R[2][1] - R[1][2]) / s; q[1] = 0.25f * s; q[2] = (R[0][1] + R[1][0]) / s; q[3] = (R[0][2] + R[2][0]) / s;
    }
    else if (R[1][1] > R[2][2])
    {
        const float s = sqrtf(1.0f + R[1][1] - R[0][0] - R[2][2]) * 2.0f;
        q[0] = (R[0][2] - R[2][0]) / s; q[1] = (R[0][1] + R[1][0]) / s; q[2] = 0.25f * s; q[3] = (R[1][2] + R[2][1]) / s;
    }
    else
    {
        const float s = sqrtf(1.0f + R[2][2] - R[0][0] - R[1][1]) * 2.0f;
        q[0] = (R[1][0] - R[0][1]) / s; q[1] = (R[0][2] + R[2][0]) / s; q[2] = (R[1][2] + R[2][1]) / s; q[3] = 0.25f * s;
    }
    if (q[0] < 0.0f) for (unsigned i = 0U; i < 4U; ++i) q[i] = -q[i];
}

/** @brief q = q (x) Exp(theta), renormalized. @param q Quaternion. @param th Rotation vector (rad). */
static void q_rotate(float q[4], const float th[3])
{
    const float a = sqrtf(v_dot(th, th));
    float d[4] = {1.0f, 0.5f * th[0], 0.5f * th[1], 0.5f * th[2]};
    if (a > 1e-6f)
    {
        const float s = sinf(0.5f * a) / a;
        d[0] = cosf(0.5f * a); d[1] = s * th[0]; d[2] = s * th[1]; d[3] = s * th[2];
    }
    const float w = q[0] * d[0] - q[1] * d[1] - q[2] * d[2] - q[3] * d[3];
    const float x = q[0] * d[1] + q[1] * d[0] + q[2] * d[3] - q[3] * d[2];
    const float y = q[0] * d[2] - q[1] * d[3] + q[2] * d[0] + q[3] * d[1];
    const float z = q[0] * d[3] + q[1] * d[2] - q[2] * d[1] + q[3] * d[0];
    const float n = sqrtf(w * w + x * x + y * y + z * z);
    q[0] = w / n; q[1] = x / n; q[2] = y / n; q[3] = z / n;
}

/** @brief o = R v. @param R Matrix. @param v Vector. @param o Result. */
static void m_mul(const float R[3][3], const float v[3], float o[3])
{
    for (unsigned i = 0U; i < 3U; ++i) o[i] = R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2];
}

/** @brief o = R' v. @param R Matrix. @param v Vector. @param o Result. */
static void m_tmul(const float R[3][3], const float v[3], float o[3])
{
    for (unsigned i = 0U; i < 3U; ++i) o[i] = R[0][i] * v[0] + R[1][i] * v[1] + R[2][i] * v[2];
}

/** @brief ISA pressure altitude. @param pa Pressure. @return Metres MSL. */
static float ekf_pressure_altitude(float pa)
{
    return 44330.77f * (1.0f - powf(pa / 101325.0f, 0.190263f));
}

/* ---------------------------------------------------------------- configuration */

/** @brief Fill defaults (LSM6DSV16B datasheet noise inflated for flight vibration). @param c Result. */
void AtlasEkf_DefaultConfig(AtlasEkfConfig *c)
{
    memset(c, 0, sizeof(*c));
    c->gyro_noise = 1.0e-3f;       /* Datasheet 5e-5 rad/s/sqrt(Hz); x20 for motor vibration. */
    c->accel_noise = 0.05f;        /* Datasheet 6e-4 m/s^2/sqrt(Hz); inflated. */
    c->gyro_bias_walk = 2.0e-5f;
    c->accel_bias_walk = 1.0e-3f;
    c->baro_std_m = 1.5f;
    c->baro_fast_std_m = 30.0f;
    c->baro_fast_speed_m_s = 200.0f;
    c->gnss_min_pos_std_m = 2.5f;
    c->gnss_min_vel_std_m_s = 0.3f;
    c->mag_std = 0.05f;
    c->use_magnetometer = false;   /* MMC5983MA-to-IMU map not verified yet. */
    c->zupt_std_m_s = 0.03f;
    c->gravity_std_m_s2 = 0.15f;
    c->still_gyro_rad_s = 0.05f;
    c->still_accel_m_s2 = 0.4f;
    c->still_time_s = 0.5f;
    c->align_time_s = 1.0f;
    c->accel_clip_m_s2 = 150.0f;   /* LSM6 full scale 16 g = 156.9 m/s^2. */
    c->gate_chi2 = 25.0f;          /* 5 sigma. */
    c->cov_decimation = 4U;        /* 120 Hz covariance at the 480 Hz FIFO rate. */
    c->fin0_axis_imu[1] = -1.0f;   /* Rev. 0.1 mounting: LSM6 -y toward fin 0 (body +X). */
}

/** @brief Reset to unaligned. @param e Filter. @param c Configuration.
 * @return False on an invalid configuration. */
bool AtlasEkf_Init(AtlasEkf *e, const AtlasEkfConfig *c)
{
    memset(e, 0, sizeof(*e));
    if (c == NULL || !(c->gyro_noise > 0.0f) || !(c->accel_noise > 0.0f) || !(c->baro_std_m > 0.0f) ||
        !(c->zupt_std_m_s > 0.0f) || !(c->gravity_std_m_s2 > 0.0f) || !(c->align_time_s > 0.0f) ||
        c->cov_decimation == 0U || !(c->gate_chi2 > 0.0f) || !(c->mag_std > 0.0f))
        return false;
    e->config = *c;
    e->q[0] = 1.0f;
    e->configured = true;
    return true;
}

/** @brief Aligned. @param e Filter. @return True once initialized on the pad. */
bool AtlasEkf_Aligned(const AtlasEkf *e)
{
    return e->aligned;
}

/* ---------------------------------------------------------------- filter core */

/** @brief Apply an error-state correction to the nominal state. @param e Filter. @param dx Correction. */
static void ekf_inject(AtlasEkf *e, const float dx[N])
{
    q_rotate(e->q, &dx[EKF_TH]);
    for (unsigned i = 0U; i < 3U; ++i)
    {
        e->v[i] += dx[EKF_V + i];
        e->p[i] += dx[EKF_P + i];
        e->bg[i] += dx[EKF_BG + i];
        e->ba[i] += dx[EKF_BA + i];
    }
}

/** @brief Sequential scalar update z - h(x) = r with sensitivity H and variance R, chi-square
 * gated, injected at once. @param e Filter. @param H Sensitivity. @param r Innovation.
 * @param R Measurement variance. @return True if applied. */
static bool ekf_scalar(AtlasEkf *e, const float H[N], float r, float R)
{
    float ph[N], dx[N];
    float s = R;
    for (unsigned i = 0U; i < N; ++i)
    {
        float acc = 0.0f;
        for (unsigned j = 0U; j < N; ++j) acc += e->P[i][j] * H[j];
        ph[i] = acc;
        s += H[i] * acc;
    }
    if (!(s > 0.0f) || !isfinite(r)) return false;
    if (r * r / s > e->config.gate_chi2) { ++e->rejected; return false; }
    for (unsigned i = 0U; i < N; ++i) dx[i] = ph[i] / s * r;
    for (unsigned i = 0U; i < N; ++i)
        for (unsigned j = 0U; j < N; ++j) e->P[i][j] -= ph[i] * ph[j] / s;
    ekf_inject(e, dx);
    ++e->updates;
    return true;
}

/** @brief Update of one component k (0-2) of a 3-vector measured as z = a + B*dtheta + error
 * where B = [m]x for direction-type measurements. Helper for gravity and magnetometer.
 * @param e Filter. @param m Predicted vector (no bias). @param k Component. @param r Innovation.
 * @param R Variance. @param with_ba Include the accelerometer bias (gravity). @return True if applied. */
static bool ekf_direction(AtlasEkf *e, const float m[3], unsigned k, float r, float R, bool with_ba)
{
    float H[N];
    memset(H, 0, sizeof(H));
    /* Row k of [m]x. */
    const float sk[3][3] = {{0.0f, -m[2], m[1]}, {m[2], 0.0f, -m[0]}, {-m[1], m[0], 0.0f}};
    for (unsigned j = 0U; j < 3U; ++j) H[EKF_TH + j] = sk[k][j];
    if (with_ba) H[EKF_BA + k] = 1.0f;
    return ekf_scalar(e, H, r, R);
}

/** @brief Propagate the covariance over the accumulated block. @param e Filter. */
static void ekf_propagate_cov(AtlasEkf *e)
{
    const AtlasEkfConfig *c = &e->config;
    const float dt = e->block_dt;
    if (!(dt > 0.0f)) return;
    float w[3], f[3], R[3][3];
    for (unsigned i = 0U; i < 3U; ++i)
    {
        w[i] = e->block_gyro[i] / (float)e->block_n - e->bg[i];
        f[i] = e->block_accel[i] / (float)e->block_n - e->ba[i];
    }
    q_to_R(e->q, R);
    static float F[N][N], FP[N][N]; /* Static: keeps 1.8 KB off the task stack. */
    memset(F, 0, sizeof(F));
    for (unsigned i = 0U; i < N; ++i) F[i][i] = 1.0f;
    /* dtheta: -[w]x dt, -I dt (gyro bias). */
    F[0][1] = w[2] * dt;  F[0][2] = -w[1] * dt;
    F[1][0] = -w[2] * dt; F[1][2] = w[0] * dt;
    F[2][0] = w[1] * dt;  F[2][1] = -w[0] * dt;
    for (unsigned i = 0U; i < 3U; ++i) F[EKF_TH + i][EKF_BG + i] = -dt;
    /* dv: -R [f]x dt, -R dt (accel bias). */
    const float fx[3][3] = {{0.0f, -f[2], f[1]}, {f[2], 0.0f, -f[0]}, {-f[1], f[0], 0.0f}};
    for (unsigned i = 0U; i < 3U; ++i)
        for (unsigned j = 0U; j < 3U; ++j)
        {
            float acc = 0.0f;
            for (unsigned k = 0U; k < 3U; ++k) acc += R[i][k] * fx[k][j];
            F[EKF_V + i][EKF_TH + j] = -acc * dt;
            F[EKF_V + i][EKF_BA + j] = -R[i][j] * dt;
        }
    for (unsigned i = 0U; i < 3U; ++i) F[EKF_P + i][EKF_V + i] = dt;
    for (unsigned i = 0U; i < N; ++i)
        for (unsigned j = 0U; j < N; ++j)
        {
            float acc = 0.0f;
            for (unsigned k = 0U; k < N; ++k) acc += F[i][k] * e->P[k][j];
            FP[i][j] = acc;
        }
    for (unsigned i = 0U; i < N; ++i)
        for (unsigned j = i; j < N; ++j)
        {
            float acc = 0.0f;
            for (unsigned k = 0U; k < N; ++k) acc += FP[i][k] * F[j][k];
            e->P[i][j] = e->P[j][i] = acc;
        }
    const float an = e->block_clipped ? 10.0f * c->accel_noise : c->accel_noise;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        e->P[EKF_TH + i][EKF_TH + i] += c->gyro_noise * c->gyro_noise * dt;
        e->P[EKF_V + i][EKF_V + i] += an * an * dt;
        e->P[EKF_BG + i][EKF_BG + i] += c->gyro_bias_walk * c->gyro_bias_walk * dt;
        e->P[EKF_BA + i][EKF_BA + i] += c->accel_bias_walk * c->accel_bias_walk * dt;
    }
}

/** @brief Zero-velocity and gravity updates while still on the pad. @param e Filter. */
static void ekf_still_updates(AtlasEkf *e)
{
    const AtlasEkfConfig *c = &e->config;
    float H[N];
    for (unsigned k = 0U; k < 3U; ++k)
    {
        memset(H, 0, sizeof(H));
        H[EKF_V + k] = 1.0f;
        (void)ekf_scalar(e, H, -e->v[k], c->zupt_std_m_s * c->zupt_std_m_s);
    }
    for (unsigned k = 0U; k < 3U; ++k)
    {
        float R[3][3], fhat[3];
        static const float up[3] = {0.0f, 0.0f, EKF_G};
        q_to_R(e->q, R);
        m_tmul(R, up, fhat);
        const float r = e->accel[k] - (fhat[k] + e->ba[k]);
        (void)ekf_direction(e, fhat, k, r, c->gravity_std_m_s2 * c->gravity_std_m_s2, true);
    }
}

/** @brief Initialize attitude, mounting, biases and covariance from the still averages. @param e Filter. */
static void ekf_align(AtlasEkf *e)
{
    const AtlasEkfConfig *c = &e->config;
    float y[3] = {e->align_accel[0], e->align_accel[1], e->align_accel[2]};
    if (v_norm(y) < 1.0f) return;
    float x[3] = {c->fin0_axis_imu[0], c->fin0_axis_imu[1], c->fin0_axis_imu[2]};
    float d = v_dot(x, y);
    for (unsigned i = 0U; i < 3U; ++i) x[i] -= d * y[i];
    if (v_norm(x) < 0.3f)
    {
        /* Hint nearly along the nose: use the IMU axis most perpendicular to it. */
        unsigned k = 0U;
        for (unsigned i = 1U; i < 3U; ++i) if (fabsf(y[i]) < fabsf(y[k])) k = i;
        x[0] = x[1] = x[2] = 0.0f;
        x[k] = 1.0f;
        d = v_dot(x, y);
        for (unsigned i = 0U; i < 3U; ++i) x[i] -= d * y[i];
        (void)v_norm(x);
    }
    float z[3];
    v_cross(x, y, z);
    for (unsigned i = 0U; i < 3U; ++i)
    {
        e->body_to_imu[i][0] = x[i];
        e->body_to_imu[i][1] = y[i];
        e->body_to_imu[i][2] = z[i];
    }
    /* Arbitrary heading: body X east, Y (nose) up, so Z = X x Y points south. */
    static const float body_to_enu[3][3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}, {0.0f, 1.0f, 0.0f}};
    float R[3][3];
    for (unsigned i = 0U; i < 3U; ++i)
        for (unsigned j = 0U; j < 3U; ++j)
        {
            float acc = 0.0f;
            for (unsigned k = 0U; k < 3U; ++k) acc += body_to_enu[i][k] * e->body_to_imu[j][k];
            R[i][j] = acc; /* (body -> ENU) (IMU -> body) = IMU -> ENU. */
        }
    R_to_q(R, e->q);
    for (unsigned i = 0U; i < 3U; ++i)
    {
        e->bg[i] = e->align_gyro[i];
        e->ba[i] = 0.0f;
        e->v[i] = e->p[i] = 0.0f;
    }
    if (e->align_baro_n > 0U) e->pad_msl_m = e->align_baro_m;
    if (e->have_adxl && v_dot(e->align_adxl, e->align_adxl) > 25.0f)
    {
        memcpy(e->adxl_up, e->align_adxl, sizeof(e->adxl_up));
        (void)v_norm(e->adxl_up);
        e->adxl_aligned = true;
    }
    /* Covariance: tilt 2 deg, heading 1 rad (unknown) in world axes, rotated to IMU axes. */
    memset(e->P, 0, sizeof(e->P));
    const float world[3] = {0.035f * 0.035f, 0.035f * 0.035f, 1.0f};
    for (unsigned i = 0U; i < 3U; ++i)
        for (unsigned j = 0U; j < 3U; ++j)
        {
            float acc = 0.0f;
            for (unsigned k = 0U; k < 3U; ++k) acc += R[k][i] * world[k] * R[k][j];
            e->P[EKF_TH + i][EKF_TH + j] = acc;
        }
    for (unsigned i = 0U; i < 3U; ++i)
    {
        e->P[EKF_V + i][EKF_V + i] = 0.01f;
        e->P[EKF_P + i][EKF_P + i] = 0.01f;
        e->P[EKF_BG + i][EKF_BG + i] = 1.0e-4f;
        e->P[EKF_BA + i][EKF_BA + i] = 0.04f;
    }
    e->aligned = true;
}

/** @brief Propagate with one IMU sample; align when still long enough.
 * @param e Filter. @param timestamp_us Time. @param gyro_rad_s Gyro. @param accel_m_s2 Accelerometer.
 * @return True if the state advanced. */
bool AtlasEkf_AddImu(AtlasEkf *e, uint32_t timestamp_us, const float gyro_rad_s[3], const float accel_m_s2[3])
{
    if (!e->configured) return false;
    const AtlasEkfConfig *c = &e->config;
    const float dt = e->have_time ? (float)(uint32_t)(timestamp_us - e->last_us) * 1e-6f : 0.0f;
    e->last_us = timestamp_us;
    e->have_time = true;
    memcpy(e->gyro, gyro_rad_s, sizeof(e->gyro));
    float f[3] = {accel_m_s2[0], accel_m_s2[1], accel_m_s2[2]};
    e->clipped = fabsf(f[0]) > c->accel_clip_m_s2 || fabsf(f[1]) > c->accel_clip_m_s2 || fabsf(f[2]) > c->accel_clip_m_s2;
    if (e->clipped && e->adxl_aligned && e->have_adxl)
    {
        /* Replace the acceleration along the nose with the ADXL375's. */
        float nose[3] = {e->body_to_imu[0][1], e->body_to_imu[1][1], e->body_to_imu[2][1]};
        const float lsm = v_dot(f, nose), adxl = v_dot(e->adxl, e->adxl_up);
        for (unsigned i = 0U; i < 3U; ++i) f[i] += (adxl - lsm) * nose[i];
    }
    memcpy(e->accel, f, sizeof(e->accel));
    if (!(dt > 0.0f) || dt > 0.1f) return false;
    ++e->imu_samples;

    /* Still detection (bias removed once aligned). */
    float w[3];
    for (unsigned i = 0U; i < 3U; ++i) w[i] = gyro_rad_s[i] - (e->aligned ? e->bg[i] : 0.0f);
    const float a = sqrtf(v_dot(accel_m_s2, accel_m_s2));
    const bool quiet = sqrtf(v_dot(w, w)) < (e->aligned ? c->still_gyro_rad_s : 2.0f * c->still_gyro_rad_s) &&
                       fabsf(a - EKF_G) < c->still_accel_m_s2;
    e->still_s = quiet ? e->still_s + dt : 0.0f;
    e->still = e->still_s >= c->still_time_s;

    if (!e->aligned)
    {
        if (!quiet) { e->align_s = 0.0f; e->align_baro_n = 0U; return false; }
        const float k = dt / (e->align_s + dt);
        for (unsigned i = 0U; i < 3U; ++i)
        {
            e->align_accel[i] += k * (accel_m_s2[i] - e->align_accel[i]);
            e->align_gyro[i] += k * (gyro_rad_s[i] - e->align_gyro[i]);
            e->align_adxl[i] += k * (e->adxl[i] - e->align_adxl[i]);
        }
        e->align_s += dt;
        if (e->align_s >= c->align_time_s) ekf_align(e);
        return false;
    }

    /* Nominal strapdown. */
    float R[3][3], fe[3], wb[3];
    for (unsigned i = 0U; i < 3U; ++i) { wb[i] = (gyro_rad_s[i] - e->bg[i]) * dt; f[i] -= e->ba[i]; }
    q_to_R(e->q, R);
    m_mul(R, f, fe);
    fe[2] -= EKF_G;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        e->p[i] += e->v[i] * dt + 0.5f * fe[i] * dt * dt;
        e->v[i] += fe[i] * dt;
    }
    q_rotate(e->q, wb);

    /* Covariance block. */
    e->block_dt += dt;
    for (unsigned i = 0U; i < 3U; ++i) { e->block_gyro[i] += gyro_rad_s[i]; e->block_accel[i] += e->accel[i]; }
    e->block_clipped = e->block_clipped || e->clipped;
    if (++e->block_n >= c->cov_decimation)
    {
        ekf_propagate_cov(e);
        e->block_n = 0U;
        e->block_dt = 0.0f;
        memset(e->block_gyro, 0, sizeof(e->block_gyro));
        memset(e->block_accel, 0, sizeof(e->block_accel));
        e->block_clipped = false;
        if (e->still && !e->clipped) ekf_still_updates(e);
    }
    return true;
}

/** @brief Latest ADXL375 sample. @param e Filter. @param accel_m_s2 Acceleration (its axes). */
void AtlasEkf_AddHighG(AtlasEkf *e, const float accel_m_s2[3])
{
    memcpy(e->adxl, accel_m_s2, sizeof(e->adxl));
    e->have_adxl = true;
}

/** @brief Barometer update. @param e Filter. @param pressure_pa Pressure. @return True if applied. */
bool AtlasEkf_AddBaro(AtlasEkf *e, float pressure_pa)
{
    if (!e->configured || !(pressure_pa > 1000.0f) || !isfinite(pressure_pa)) return false;
    const float h = ekf_pressure_altitude(pressure_pa);
    if (!e->aligned)
    {
        /* Averaged with the alignment still time. */
        e->align_baro_m += (h - e->align_baro_m) / (float)(++e->align_baro_n);
        return false;
    }
    if (e->align_baro_n == 0U && !e->baro_used) { e->pad_msl_m = h - e->p[2]; e->align_baro_n = 1U; }
    const float speed = sqrtf(v_dot(e->v, e->v));
    const float sd = speed > e->config.baro_fast_speed_m_s ? e->config.baro_fast_std_m : e->config.baro_std_m;
    float H[N];
    memset(H, 0, sizeof(H));
    H[EKF_P + 2] = 1.0f;
    const bool ok = ekf_scalar(e, H, (h - e->pad_msl_m) - e->p[2], sd * sd);
    e->baro_used = e->baro_used || ok;
    return ok;
}

/** @brief GNSS update. @param e Filter. @param lat_deg Latitude. @param lon_deg Longitude.
 * @param h_msl_m Height. @param vel_ned_m_s Velocity NED. @param h_acc_m Horizontal accuracy.
 * @param v_acc_m Vertical accuracy. @param s_acc_m_s Speed accuracy. @return True if any part applied. */
bool AtlasEkf_AddGnss(AtlasEkf *e, double lat_deg, double lon_deg, float h_msl_m, const float vel_ned_m_s[3],
                      float h_acc_m, float v_acc_m, float s_acc_m_s)
{
    if (!e->aligned) return false;
    const AtlasEkfConfig *c = &e->config;
    const double k = 3.14159265358979 / 180.0 * EKF_EARTH_R;
    if (!e->gnss_origin_set)
    {
        /* Origin chosen so the first fix agrees with the current position estimate. */
        e->gnss_lat0 = lat_deg - (double)e->p[1] / k;
        e->gnss_lon0 = lon_deg - (double)e->p[0] / (k * cos(lat_deg * 3.14159265358979 / 180.0));
        e->gnss_h0 = h_msl_m - e->p[2];
        e->gnss_origin_set = true;
    }
    const float z[3] = {(float)((lon_deg - e->gnss_lon0) * k * cos(e->gnss_lat0 * 3.14159265358979 / 180.0)),
                        (float)((lat_deg - e->gnss_lat0) * k), h_msl_m - e->gnss_h0};
    const float zv[3] = {vel_ned_m_s[1], vel_ned_m_s[0], -vel_ned_m_s[2]};
    const float hs = fmaxf(h_acc_m, c->gnss_min_pos_std_m), vs = fmaxf(v_acc_m, c->gnss_min_pos_std_m);
    const float ss = fmaxf(s_acc_m_s, c->gnss_min_vel_std_m_s);
    bool ok = false;
    float H[N];
    for (unsigned i = 0U; i < 3U; ++i)
    {
        memset(H, 0, sizeof(H));
        H[EKF_P + i] = 1.0f;
        const float sd = i < 2U ? hs : vs;
        ok = ekf_scalar(e, H, z[i] - e->p[i], sd * sd) || ok;
        memset(H, 0, sizeof(H));
        H[EKF_V + i] = 1.0f;
        ok = ekf_scalar(e, H, zv[i] - e->v[i], ss * ss) || ok;
    }
    e->gnss_used = e->gnss_used || ok;
    return ok;
}

/** @brief Magnetometer update. @param e Filter. @param field_imu Field in IMU axes. @return True if applied. */
bool AtlasEkf_AddMag(AtlasEkf *e, const float field_imu[3])
{
    if (!e->aligned || !e->config.use_magnetometer) return false;
    float m[3] = {field_imu[0], field_imu[1], field_imu[2]};
    if (v_norm(m) <= 0.0f) return false;
    float R[3][3];
    q_to_R(e->q, R);
    if (!e->mag_ref_set)
    {
        m_mul(R, m, e->mag_ref_enu);
        e->mag_ref_set = true;
        return false;
    }
    bool ok = false;
    for (unsigned k = 0U; k < 3U; ++k)
    {
        float mhat[3];
        q_to_R(e->q, R);
        m_tmul(R, e->mag_ref_enu, mhat);
        ok = ekf_direction(e, mhat, k, m[k] - mhat[k], e->config.mag_std * e->config.mag_std, false) || ok;
    }
    e->mag_used = e->mag_used || ok;
    return ok;
}

/** @brief The estimate in body axes. @param e Filter. @param out Result. */
void AtlasEkf_GetState(const AtlasEkf *e, AtlasStateEstimate *out)
{
    memset(out, 0, sizeof(*out));
    out->timestamp_us = e->last_us;
    out->attitude_body_to_enu[0] = 1.0f;
    if (!e->aligned) return;
    float R[3][3], Rb[3][3];
    q_to_R(e->q, R);
    for (unsigned i = 0U; i < 3U; ++i)
        for (unsigned j = 0U; j < 3U; ++j)
        {
            float acc = 0.0f;
            for (unsigned k = 0U; k < 3U; ++k) acc += R[i][k] * e->body_to_imu[k][j];
            Rb[i][j] = acc;
        }
    R_to_q(Rb, out->attitude_body_to_enu);
    float w[3], f[3];
    for (unsigned i = 0U; i < 3U; ++i) { w[i] = e->gyro[i] - e->bg[i]; f[i] = e->accel[i] - e->ba[i]; }
    m_tmul(e->body_to_imu, w, out->body_rate_rad_s);
    m_mul(R, f, out->acceleration_enu_m_s2);
    out->acceleration_enu_m_s2[2] -= EKF_G;
    memcpy(out->position_enu_m, e->p, sizeof(e->p));
    memcpy(out->velocity_enu_m_s, e->v, sizeof(e->v));
    const float speed = sqrtf(v_dot(e->v, e->v));
    out->airspeed_m_s = speed;
    float var_v = e->P[EKF_V][EKF_V] + e->P[EKF_V + 1][EKF_V + 1] + e->P[EKF_V + 2][EKF_V + 2];
    out->velocity_std_m_s = sqrtf(var_v);
    if (speed > 1.0f)
    {
        float s = 0.0f;
        for (unsigned i = 0U; i < 3U; ++i)
            for (unsigned j = 0U; j < 3U; ++j) s += e->v[i] * e->P[EKF_V + i][EKF_V + j] * e->v[j];
        out->airspeed_std_m_s = sqrtf(fmaxf(s, 0.0f)) / speed;
    }
    else out->airspeed_std_m_s = out->velocity_std_m_s;
    out->altitude_msl_m = e->pad_msl_m + e->p[2];
    out->altitude_std_m = sqrtf(e->P[EKF_P + 2][EKF_P + 2]);
    /* Attitude sigma in world axes: tilt (east/north axes) and heading (up axis). */
    float Pw[3];
    for (unsigned a = 0U; a < 3U; ++a)
    {
        float acc = 0.0f;
        for (unsigned i = 0U; i < 3U; ++i)
            for (unsigned j = 0U; j < 3U; ++j) acc += R[a][i] * e->P[EKF_TH + i][EKF_TH + j] * R[a][j];
        Pw[a] = acc;
    }
    out->tilt_std_rad = sqrtf(fmaxf(fmaxf(Pw[0], Pw[1]), 0.0f));
    out->heading_std_rad = sqrtf(fmaxf(Pw[2], 0.0f));
    out->valid = ATLAS_STATE_ATTITUDE | ATLAS_STATE_BODY_RATES | ATLAS_STATE_VELOCITY | ATLAS_STATE_POSITION |
                 ATLAS_STATE_ACCELERATION | ATLAS_STATE_AIRSPEED;
    if (e->align_baro_n > 0U || e->baro_used) out->valid |= ATLAS_STATE_ALTITUDE;
    if (e->mag_used || (e->gnss_used && sqrtf(e->v[0] * e->v[0] + e->v[1] * e->v[1]) > 10.0f))
        out->valid |= ATLAS_STATE_HEADING;
}

/** @brief Polar form of position, velocity and acceleration. @param s Estimate. @param p Result. */
void AtlasState_Polar(const AtlasStateEstimate *s, AtlasStatePolar *p)
{
    const float *v3[3] = {s->position_enu_m, s->velocity_enu_m_s, s->acceleration_enu_m_s2};
    float out[3][3];
    for (unsigned k = 0U; k < 3U; ++k)
    {
        const float *v = v3[k];
        const float h = sqrtf(v[0] * v[0] + v[1] * v[1]);
        out[k][0] = sqrtf(h * h + v[2] * v[2]);
        out[k][1] = atan2f(v[0], v[1]); /* From north toward east. */
        out[k][2] = atan2f(v[2], h);
    }
    p->range_m = out[0][0]; p->azimuth_rad = out[0][1]; p->elevation_rad = out[0][2];
    p->speed_m_s = out[1][0]; p->heading_rad = out[1][1]; p->flight_path_rad = out[1][2];
    p->accel_m_s2 = out[2][0]; p->accel_heading_rad = out[2][1]; p->accel_elevation_rad = out[2][2];
}
