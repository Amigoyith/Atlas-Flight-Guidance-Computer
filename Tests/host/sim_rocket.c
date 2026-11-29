/**
 * @file sim_rocket.c
 * @brief Host-test rocket simulator; see sim_rocket.h.
 * Major functions: Sim_Init, Sim_Step, Sim_Imu, Sim_Adxl, Sim_Pressure, Sim_NoseEnu.
 */
#include "sim_rocket.h"

#include <math.h>
#include <string.h>

#include "atlas_fin_model.h"

#define SIM_G 9.80665f

/** @brief Uniform (0, 1). @param s Simulator. @return Sample. */
static float sim_uniform(SimRocket *s)
{
    s->rng = s->rng * 1664525U + 1013904223U;
    return ((float)(s->rng >> 8) + 0.5f) / 16777216.0f;
}

/** @brief Standard normal (Box-Muller). @param s Simulator. @return Sample. */
static float sim_normal(SimRocket *s)
{
    const float u = sim_uniform(s), v = sim_uniform(s);
    return sqrtf(-2.0f * logf(u)) * cosf(6.2831853f * v);
}

/** @brief Rotation matrix of q. @param q Quaternion. @param R Result. */
static void sim_R(const float q[4], float R[3][3])
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    R[0][0] = 1 - 2 * (y * y + z * z); R[0][1] = 2 * (x * y - w * z);     R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z);     R[1][1] = 1 - 2 * (x * x + z * z); R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y);     R[2][1] = 2 * (y * z + w * x);     R[2][2] = 1 - 2 * (x * x + y * y);
}

/** @brief Pad state. @param s Simulator. @param seed Noise seed. */
void Sim_Init(SimRocket *s, uint32_t seed)
{
    memset(s, 0, sizeof(*s));
    /* Upright: body X east, Y (nose) up, Z south. */
    s->q[0] = 0.70710678f; s->q[1] = 0.70710678f;
    s->inertia[0] = s->inertia[2] = 14.0f;
    s->inertia[1] = 0.18f;
    s->cg_y = AtlasFinModel_CfdCgY();
    s->servo_tau = 0.03f;
    s->fin_effectiveness = 1.0f;
    s->drag_k = 0.0004f;
    s->pad_msl = 600.0f;
    /* Board mounted on its side and turned: IMU = M body (a proper rotation). */
    const float M[3][3] = {{0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}};
    const float A[3][3] = {{0.0f, -1.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    memcpy(s->imu_from_body, M, sizeof(M));
    memcpy(s->adxl_from_body, A, sizeof(A));
    s->gyro_bias[0] = 0.01f; s->gyro_bias[1] = -0.006f; s->gyro_bias[2] = 0.004f;
    s->gyro_sigma = 0.002f;
    s->accel_sigma = 0.05f;
    s->baro_sigma_m = 0.5f;
    s->rng = seed ? seed : 1U;
}

/** @brief Nose direction in ENU. @param s Simulator. @param n Result. */
void Sim_NoseEnu(const SimRocket *s, float n[3])
{
    float R[3][3];
    sim_R(s->q, R);
    for (unsigned i = 0U; i < 3U; ++i) n[i] = R[i][1];
}

/** @brief Total acceleration (ENU) at the current state. @param s Simulator. @param a Result. */
static void sim_accel(const SimRocket *s, float a[3])
{
    float n[3];
    Sim_NoseEnu(s, n);
    const float speed = sqrtf(s->v[0] * s->v[0] + s->v[1] * s->v[1] + s->v[2] * s->v[2]);
    const float thrust = s->t_s < s->burn_s ? s->thrust_m_s2 : 0.0f;
    const bool on_pad = s->p[2] <= 0.0f && thrust < SIM_G && s->v[2] <= 0.0f;
    for (unsigned i = 0U; i < 3U; ++i) a[i] = on_pad ? 0.0f : thrust * n[i] - s->drag_k * speed * s->v[i];
    if (!on_pad) a[2] -= SIM_G;
}

/** @brief Advance dt. @param s Simulator. @param cmd Commanded deflections. @param dt Seconds. */
void Sim_Step(SimRocket *s, const float cmd[4], float dt)
{
    static const float fc[4] = {1.0f, 0.0f, -1.0f, 0.0f}, fs[4] = {0.0f, 1.0f, 0.0f, -1.0f};
    for (unsigned i = 0U; i < 4U; ++i) s->servo[i] += (cmd[i] - s->servo[i]) * (1.0f - expf(-dt / s->servo_tau));
    float M[3] = {s->dist_moment[0], s->dist_moment[1], s->dist_moment[2]};
    const float speed = sqrtf(s->v[0] * s->v[0] + s->v[1] * s->v[1] + s->v[2] * s->v[2]);
    if (speed >= AtlasFinModel_MinAirspeed())
    {
        AtlasFinModelPoint pt;
        AtlasFinModel_At(&pt, speed, s->pad_msl + s->p[2]);
        const float dy = s->cg_y - AtlasFinModel_CfdCgY();
        float zero[ATLAS_FIN_LOAD_COUNT];
        for (unsigned i = 0U; i < 4U; ++i)
        {
            float l[ATLAS_FIN_LOAD_COUNT];
            AtlasFinModel_Loads(&pt, s->servo[i], l);
            AtlasFinModel_Loads(&pt, 0.0f, zero);
            /* Effectiveness scales the deflection-dependent part only. */
            for (unsigned k = 0U; k < (unsigned)ATLAS_FIN_LOAD_COUNT; ++k) l[k] = zero[k] + s->fin_effectiveness * (l[k] - zero[k]);
            const float fb[3] = {l[0] * fc[i] + l[2] * fs[i], l[1], -l[0] * fs[i] + l[2] * fc[i]};
            const float mb[3] = {l[3] * fc[i] + l[5] * fs[i], l[4], -l[3] * fs[i] + l[5] * fc[i]};
            M[0] += mb[0] - dy * fb[2];
            M[1] += mb[1];
            M[2] += mb[2] + dy * fb[0];
        }
    }
    float Iw[3] = {s->inertia[0] * s->w[0], s->inertia[1] * s->w[1], s->inertia[2] * s->w[2]};
    const float gyro[3] = {s->w[1] * Iw[2] - s->w[2] * Iw[1], s->w[2] * Iw[0] - s->w[0] * Iw[2], s->w[0] * Iw[1] - s->w[1] * Iw[0]};
    for (unsigned i = 0U; i < 3U; ++i) s->w[i] += (M[i] - gyro[i]) / s->inertia[i] * dt;
    /* q = q (x) Exp(w dt). */
    const float th[3] = {s->w[0] * dt, s->w[1] * dt, s->w[2] * dt};
    const float an = sqrtf(th[0] * th[0] + th[1] * th[1] + th[2] * th[2]);
    float d[4] = {1.0f, 0.5f * th[0], 0.5f * th[1], 0.5f * th[2]};
    if (an > 1e-9f) { const float k = sinf(0.5f * an) / an; d[0] = cosf(0.5f * an); d[1] = k * th[0]; d[2] = k * th[1]; d[3] = k * th[2]; }
    const float *q = s->q;
    float r[4] = {q[0] * d[0] - q[1] * d[1] - q[2] * d[2] - q[3] * d[3], q[0] * d[1] + q[1] * d[0] + q[2] * d[3] - q[3] * d[2],
                  q[0] * d[2] - q[1] * d[3] + q[2] * d[0] + q[3] * d[1], q[0] * d[3] + q[1] * d[2] - q[2] * d[1] + q[3] * d[0]};
    const float n = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]);
    for (unsigned i = 0U; i < 4U; ++i) s->q[i] = r[i] / n;
    float a[3];
    sim_accel(s, a);
    for (unsigned i = 0U; i < 3U; ++i) { s->p[i] += s->v[i] * dt + 0.5f * a[i] * dt * dt; s->v[i] += a[i] * dt; }
    if (s->p[2] < 0.0f && s->t_s < 0.5f) { s->p[2] = 0.0f; s->v[2] = 0.0f; }
    s->t_s += dt;
}

/** @brief Specific force in body axes. @param s Simulator. @param f Result. */
static void sim_specific_force(const SimRocket *s, float f[3])
{
    float a[3], R[3][3];
    sim_accel(s, a);
    a[2] += SIM_G; /* f = a - g. */
    sim_R(s->q, R);
    for (unsigned i = 0U; i < 3U; ++i) f[i] = R[0][i] * a[0] + R[1][i] * a[1] + R[2][i] * a[2];
}

/** @brief LSM6 sample. @param s Simulator. @param gyro Result rad/s. @param accel Result m/s^2. */
void Sim_Imu(SimRocket *s, float gyro[3], float accel[3])
{
    float f[3];
    sim_specific_force(s, f);
    for (unsigned i = 0U; i < 3U; ++i)
    {
        float g = 0.0f, a = 0.0f;
        for (unsigned j = 0U; j < 3U; ++j) { g += s->imu_from_body[i][j] * s->w[j]; a += s->imu_from_body[i][j] * f[j]; }
        gyro[i] = g + s->gyro_bias[i] + s->gyro_sigma * sim_normal(s);
        a += s->accel_sigma * sim_normal(s);
        accel[i] = a > 156.9f ? 156.9f : (a < -156.9f ? -156.9f : a);
    }
}

/** @brief ADXL375 sample. @param s Simulator. @param accel Result. */
void Sim_Adxl(SimRocket *s, float accel[3])
{
    float f[3];
    sim_specific_force(s, f);
    for (unsigned i = 0U; i < 3U; ++i)
    {
        float a = 0.0f;
        for (unsigned j = 0U; j < 3U; ++j) a += s->adxl_from_body[i][j] * f[j];
        accel[i] = a + 0.5f * sim_normal(s);
    }
}

/** @brief MS5611 pressure. @param s Simulator. @return Pa. */
float Sim_Pressure(SimRocket *s)
{
    const float h = s->pad_msl + s->p[2] + s->baro_sigma_m * sim_normal(s);
    return 101325.0f * powf(1.0f - h / 44330.77f, 1.0f / 0.190263f);
}
