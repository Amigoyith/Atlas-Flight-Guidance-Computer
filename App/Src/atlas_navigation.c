/**
 * @file atlas_navigation.c
 * @brief Fixed-gain position/velocity observer over a caller-supplied attitude.
 *
 * Major functions:
 * - AtlasNav_Propagate(): ENU strapdown of specific force; zero held until launch.
 * - AtlasNav_UpdateBaro(): ISA pressure altitude relative to the learned pad pressure.
 * - AtlasNav_UpdateGnss(): geodetic fix to pad-relative ENU, then gain-weighted correction.
 * - AtlasNav_GetState(): packs the AtlasState endpoint.
 */
#include "atlas_navigation.h"
#include <math.h>
#include <string.h>

#define NAV_G0 9.80665f
#define NAV_MAX_DT_S 0.1f
#define NAV_MAX_AID_DT_S 1.0f
#define NAV_AID_STALE_US 1000000U
/** Metres per 1e-7 degree of latitude on a 6371 km sphere. */
#define NAV_M_PER_1E7_DEG (6371000.0f * 0.017453292519943295f * 1.0e-7f)
#define NAV_DEG_TO_RAD 0.017453292519943295f

static bool finite3(const float v[3])
{
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static bool config_ok(const AtlasNavConfig *c)
{
    return c != NULL && isfinite(c->baro_corner_rad_s) && c->baro_corner_rad_s >= 0.0f &&
           isfinite(c->gnss_pos_corner_rad_s) && c->gnss_pos_corner_rad_s >= 0.0f &&
           isfinite(c->gnss_vel_gain) && c->gnss_vel_gain >= 0.0f && c->gnss_vel_gain <= 1.0f &&
           isfinite(c->baro_max_speed_m_s) && c->baro_max_speed_m_s > 0.0f &&
           isfinite(c->gnss_max_hacc_m) && c->gnss_max_hacc_m > 0.0f &&
           isfinite(c->gnss_max_vacc_m) && c->gnss_max_vacc_m > 0.0f &&
           isfinite(c->pad_pressure_blend) && c->pad_pressure_blend > 0.0f && c->pad_pressure_blend <= 1.0f;
}

static float clamp01(float v)
{
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

/** @brief Conservative defaults. @param c Output. */
void AtlasNav_DefaultConfig(AtlasNavConfig *c)
{
    if (c == NULL) return;
    c->baro_corner_rad_s = 1.0f;
    c->gnss_pos_corner_rad_s = 0.5f;
    c->gnss_vel_gain = 0.2f;
    c->baro_max_speed_m_s = 250.0f;
    c->gnss_max_hacc_m = 20.0f;
    c->gnss_max_vacc_m = 40.0f;
    c->pad_pressure_blend = 0.02f;
}

/** @brief Clear all state, keeping the configuration. @param n State. */
void AtlasNav_Reset(AtlasNav *n)
{
    if (n == NULL) return;
    const AtlasNavConfig cfg = n->cfg;
    memset(n, 0, sizeof(*n));
    n->cfg = cfg;
    n->q[0] = 1.0f;
}

/** @brief Configure and clear. @param n State. @param c Config or NULL for defaults.
 * @return False if a gain is non-finite or out of range; state is then cleared with defaults. */
bool AtlasNav_Init(AtlasNav *n, const AtlasNavConfig *c)
{
    if (n == NULL) return false;
    memset(n, 0, sizeof(*n));
    AtlasNav_DefaultConfig(&n->cfg);
    n->q[0] = 1.0f;
    if (c == NULL) return true;
    if (!config_ok(c)) return false;
    n->cfg = *c;
    return true;
}

/** @brief Integrate one inertial sample. Holds zero on the pad; integrates after launch.
 * @param n State. @param in Sample. @return False (state held) on non-finite data, a non-unit
 * quaternion, or a time step outside 0 < dt <= 0.1 s. */
bool AtlasNav_Propagate(AtlasNav *n, const AtlasNavInertial *in)
{
    if (n == NULL || in == NULL) return false;
    if (!finite3(in->accel_g) || !finite3(in->gyro_dps) || !finite3(in->quaternion + 1) ||
        !isfinite(in->quaternion[0])) return false;
    const float w = in->quaternion[0], x = in->quaternion[1], y = in->quaternion[2], z = in->quaternion[3];
    const float norm2 = w * w + x * x + y * y + z * z;
    if (!(norm2 > 0.25f && norm2 < 2.25f)) return false; /* Fusion keeps |q| only approximately 1. */
    const float s = 1.0f / sqrtf(norm2);
    const float qw = w * s, qx = x * s, qy = y * s, qz = z * s;

    float dt = 0.0f;
    if (n->have_time)
    {
        const uint32_t step_us = in->timestamp_us - n->last_us; /* Wrap-safe. */
        dt = (float)step_us * 1.0e-6f;
        if (step_us == 0U || dt > NAV_MAX_DT_S)
        {
            n->last_us = in->timestamp_us; /* Hold the state but do not lock out later samples. */
            return false;
        }
    }

    /* Rotate specific force into ENU (third-row form of the Fusion matrix) and remove gravity. */
    const float ax = in->accel_g[0] * NAV_G0, ay = in->accel_g[1] * NAV_G0, az = in->accel_g[2] * NAV_G0;
    const float ex = (1.0f - 2.0f * (qy * qy + qz * qz)) * ax + 2.0f * (qx * qy - qw * qz) * ay + 2.0f * (qx * qz + qw * qy) * az;
    const float ey = 2.0f * (qx * qy + qw * qz) * ax + (1.0f - 2.0f * (qx * qx + qz * qz)) * ay + 2.0f * (qy * qz - qw * qx) * az;
    const float ez = 2.0f * (qx * qz - qw * qy) * ax + 2.0f * (qy * qz + qw * qx) * ay + (1.0f - 2.0f * (qx * qx + qy * qy)) * az - NAV_G0;

    if (in->launched) n->launched = true;
    if (!n->launched)
    {
        memset(n->pos, 0, sizeof(n->pos)); /* Pad: stationary by definition (zero-velocity update). */
        memset(n->vel, 0, sizeof(n->vel));
        memset(n->acc, 0, sizeof(n->acc));
    }
    else if (n->have_time)
    {
        const float a[3] = {ex, ey, ez};
        for (unsigned i = 0U; i < 3U; ++i)
        {
            n->pos[i] += n->vel[i] * dt + 0.5f * a[i] * dt * dt;
            n->vel[i] += a[i] * dt;
            n->acc[i] = a[i];
        }
    }
    n->q[0] = qw; n->q[1] = qx; n->q[2] = qy; n->q[3] = qz;
    memcpy(n->rate_dps, in->gyro_dps, sizeof(n->rate_dps));
    n->last_us = in->timestamp_us;
    n->have_time = true;
    return true;
}

/** @brief Barometer update. On the pad it only learns the reference pressure.
 * @param n State. @param pressure_pa Compensated pressure. @param timestamp_us Sample time.
 * @return True if the vertical channel was corrected. */
bool AtlasNav_UpdateBaro(AtlasNav *n, float pressure_pa, uint32_t timestamp_us)
{
    if (n == NULL || !isfinite(pressure_pa) || pressure_pa < 1000.0f || pressure_pa > 120000.0f) return false;
    if (!n->launched)
    {
        if (!n->have_pad_pressure) { n->pad_pressure_pa = pressure_pa; n->have_pad_pressure = true; }
        else n->pad_pressure_pa += n->cfg.pad_pressure_blend * (pressure_pa - n->pad_pressure_pa);
        n->last_baro_us = timestamp_us;
        return false;
    }
    const uint32_t step_us = timestamp_us - n->last_baro_us;
    n->last_baro_us = timestamp_us;
    const float dt = (float)step_us * 1.0e-6f;
    if (!n->have_pad_pressure || step_us == 0U || dt > NAV_MAX_AID_DT_S) return false;
    const float speed2 = n->vel[0] * n->vel[0] + n->vel[1] * n->vel[1] + n->vel[2] * n->vel[2];
    if (speed2 > n->cfg.baro_max_speed_m_s * n->cfg.baro_max_speed_m_s) return false;

    /* International Standard Atmosphere pressure altitude relative to the pad reading. */
    const float height = 44330.77f * (1.0f - powf(pressure_pa / n->pad_pressure_pa, 0.190263f));
    const float r = height - n->pos[2];
    const float wc = n->cfg.baro_corner_rad_s;
    n->pos[2] += clamp01(2.0f * wc * dt) * r;
    n->vel[2] += wc * wc * dt * r;
    n->baro_ok = true;
    n->baro_ok_us = n->last_us;
    return true;
}

/** @brief GNSS update. On the pad it only sets the origin; after launch it corrects.
 * @param n State. @param g Fix. @param timestamp_us Receipt time. @return True if applied. */
bool AtlasNav_UpdateGnss(AtlasNav *n, const AtlasNavGnss *g, uint32_t timestamp_us)
{
    if (n == NULL || g == NULL || g->fix_type < 3U || !g->fix_ok) return false;
    if ((float)g->horizontal_accuracy_mm * 1.0e-3f > n->cfg.gnss_max_hacc_m ||
        (float)g->vertical_accuracy_mm * 1.0e-3f > n->cfg.gnss_max_vacc_m) return false;
    if (!n->launched)
    {
        n->lat0 = g->latitude_1e7_deg; n->lon0 = g->longitude_1e7_deg; n->msl0_mm = g->height_msl_mm;
        n->cos_lat0 = cosf((float)g->latitude_1e7_deg * 1.0e-7f * NAV_DEG_TO_RAD);
        n->have_origin = true;
        n->last_gnss_us = timestamp_us;
        return false;
    }
    const uint32_t step_us = timestamp_us - n->last_gnss_us;
    n->last_gnss_us = timestamp_us;
    const float dt = (float)step_us * 1.0e-6f;
    if (!n->have_origin || step_us == 0U || dt > NAV_MAX_AID_DT_S) return false;

    /* Integer differences keep full precision; floats only hold the small metre offsets. */
    const float meas_p[3] = {
        (float)(g->longitude_1e7_deg - n->lon0) * NAV_M_PER_1E7_DEG * n->cos_lat0,
        (float)(g->latitude_1e7_deg - n->lat0) * NAV_M_PER_1E7_DEG,
        (float)(g->height_msl_mm - n->msl0_mm) * 1.0e-3f};
    const float meas_v[3] = {(float)g->velocity_east_mm_s * 1.0e-3f, (float)g->velocity_north_mm_s * 1.0e-3f,
                             -(float)g->velocity_down_mm_s * 1.0e-3f};
    const float kp = clamp01(2.0f * n->cfg.gnss_pos_corner_rad_s * dt);
    for (unsigned i = 0U; i < 3U; ++i)
    {
        n->pos[i] += kp * (meas_p[i] - n->pos[i]);
        n->vel[i] += n->cfg.gnss_vel_gain * (meas_v[i] - n->vel[i]);
    }
    n->gnss_ok = true;
    n->gnss_ok_us = n->last_us;
    return true;
}

/** @brief Fill the endpoint record. @param n State. @param out Result.
 * @return False if no inertial sample has been accepted yet (out is zeroed). */
bool AtlasNav_GetState(const AtlasNav *n, AtlasState *out)
{
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));
    if (n == NULL || !n->have_time) return false;
    memcpy(out->quaternion, n->q, sizeof(out->quaternion));
    memcpy(out->rate_dps, n->rate_dps, sizeof(out->rate_dps));
    memcpy(out->position_m, n->pos, sizeof(out->position_m));
    memcpy(out->velocity_m_s, n->vel, sizeof(out->velocity_m_s));
    memcpy(out->accel_earth_m_s2, n->acc, sizeof(out->accel_earth_m_s2));
    out->timestamp_us = n->last_us;
    out->flags = ATLAS_STATE_ATTITUDE_VALID | ATLAS_STATE_VELOCITY_VALID | ATLAS_STATE_POSITION_VALID;
    if (n->launched) out->flags |= ATLAS_STATE_LAUNCHED;
    if (n->have_origin) out->flags |= ATLAS_STATE_GNSS_ORIGIN;
    if (n->baro_ok && (uint32_t)(n->last_us - n->baro_ok_us) < NAV_AID_STALE_US) out->flags |= ATLAS_STATE_BARO_AIDED;
    if (n->gnss_ok && (uint32_t)(n->last_us - n->gnss_ok_us) < NAV_AID_STALE_US) out->flags |= ATLAS_STATE_GNSS_AIDED;
    return true;
}
