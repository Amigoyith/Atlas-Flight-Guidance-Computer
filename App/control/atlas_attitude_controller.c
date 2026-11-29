/**
 * @file atlas_attitude_controller.c
 * @brief Attitude outer loop and ADRC rate loops; see atlas_attitude_controller.h.
 *
 * Discrete first-order ESO per axis (both poles at exp(-wo dt)):
 *   predict z1 += dt (z2 + a_applied);  e = w - z1;  z1 += l1 e;  z2 += l2 e
 *   l1 = 1 - beta^2, l2 = (1 - beta)^2 / dt, beta = exp(-wo dt).
 *
 * Major functions: AtlasAttitude_DefaultConfig, AtlasAttitude_Init, AtlasAttitude_Reset,
 * AtlasAttitude_SetTarget, AtlasAttitude_Step.
 */
#include "atlas_attitude_controller.h"

#include <math.h>
#include <string.h>

/** @brief Fill defaults. @param c Result. */
void AtlasAttitude_DefaultConfig(AtlasAttitudeConfig *c)
{
    memset(c, 0, sizeof(*c));
    c->inertia_kg_m2[0] = 14.0f;  /* ESTIMATE (earlier airframe, burnout): measure before flight. */
    c->inertia_kg_m2[1] = 0.18f;  /* ESTIMATE: roll, the built rocket's (smichaelson/Atlas-Repository). */
    c->inertia_kg_m2[2] = 14.0f;
    c->roll_active = true;
    c->tilt_active = false;       /* Test flight: roll only. */
    c->roll_mode = ATLAS_ROLL_RATE_ZERO;
    c->k_roll_per_s = 2.0f;
    c->roll_capture_rad_s = 0.2f;   /* ~11 deg/s: the spin is essentially stopped. */
    c->k_tilt_per_s = 1.5f;
    c->max_rate_cmd_rad_s[0] = c->max_rate_cmd_rad_s[2] = 0.5f;
    c->max_rate_cmd_rad_s[1] = 3.0f;
    c->wc_rad_s[0] = c->wc_rad_s[2] = 3.0f;
    c->wc_rad_s[1] = 6.0f;
    c->wo_rad_s[0] = c->wo_rad_s[2] = 12.0f;
    c->wo_rad_s[1] = 20.0f;
    c->use_disturbance = true;
    c->max_disturbance_rad_s2 = 50.0f;
    c->max_moment_n_m[0] = c->max_moment_n_m[2] = 60.0f;
    c->max_moment_n_m[1] = 20.0f;
    c->tilt_full_roll_rad_s = 1.0f;
    c->tilt_zero_roll_rad_s = 2.0f;
}

/** @brief Validate and reset. @param s State. @param c Configuration.
 * @return False on an invalid configuration. */
bool AtlasAttitude_Init(AtlasAttitudeController *s, const AtlasAttitudeConfig *c)
{
    memset(s, 0, sizeof(*s));
    if (c == NULL || !(c->k_roll_per_s >= 0.0f) || !(c->roll_capture_rad_s > 0.0f) || !(c->k_tilt_per_s >= 0.0f) || !(c->max_disturbance_rad_s2 >= 0.0f) ||
        !(c->tilt_full_roll_rad_s >= 0.0f) || !(c->tilt_zero_roll_rad_s > c->tilt_full_roll_rad_s))
        return false;
    for (unsigned i = 0U; i < 3U; ++i)
        if (!(c->inertia_kg_m2[i] > 0.0f) || !(c->wc_rad_s[i] > 0.0f) || !(c->wo_rad_s[i] > 0.0f) ||
            !(c->max_rate_cmd_rad_s[i] > 0.0f) || !(c->max_moment_n_m[i] > 0.0f))
            return false;
    s->config = *c;
    s->target_nose_enu[2] = 1.0f;
    s->configured = true;
    return true;
}

/** @brief Clear the observer and the captured roll reference. @param s State. */
void AtlasAttitude_Reset(AtlasAttitudeController *s)
{
    memset(s->z1, 0, sizeof(s->z1));
    memset(s->z2, 0, sizeof(s->z2));
    s->have_eso = false;
    s->have_roll_ref = false;
}

/** @brief Set the nose target. @param s State. @param nose_enu Direction. @return False if zero. */
bool AtlasAttitude_SetTarget(AtlasAttitudeController *s, const float nose_enu[3])
{
    const float n = sqrtf(nose_enu[0] * nose_enu[0] + nose_enu[1] * nose_enu[1] + nose_enu[2] * nose_enu[2]);
    if (!(n > 0.0f) || !isfinite(n)) return false;
    for (unsigned i = 0U; i < 3U; ++i) s->target_nose_enu[i] = nose_enu[i] / n;
    return true;
}

/** @brief Bound a value. @param x Value. @param m Positive bound. @return Bounded value. */
static float att_limit(float x, float m)
{
    return x > m ? m : (x < -m ? -m : x);
}

/** @brief Column j of the rotation matrix of q (body axis j in ENU). @param q Quaternion.
 * @param j Axis. @param o Result. */
static void att_axis(const float q[4], unsigned j, float o[3])
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    const float R[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
                           {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
                           {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}};
    for (unsigned i = 0U; i < 3U; ++i) o[i] = R[i][j];
}

/** @brief Cross product. @param a Vector. @param b Vector. @param o Result. */
static void att_cross(const float a[3], const float b[3], float o[3])
{
    o[0] = a[1] * b[2] - a[2] * b[1];
    o[1] = a[2] * b[0] - a[0] * b[2];
    o[2] = a[0] * b[1] - a[1] * b[0];
}

/** @brief One control update. @param s State. @param q_body_to_enu Attitude.
 * @param rate_rad_s Body rates. @param dt_s Interval. @param applied_moment_n_m Last applied moment.
 * @param out Result. @return False if not configured or an input is invalid. */
bool AtlasAttitude_Step(AtlasAttitudeController *s, const float q_body_to_enu[4], const float rate_rad_s[3],
                        float dt_s, const float applied_moment_n_m[3], AtlasAttitudeOutput *out)
{
    memset(out, 0, sizeof(*out));
    if (!s->configured || !(dt_s > 0.0f) || dt_s > 0.1f) return false;
    for (unsigned i = 0U; i < 3U; ++i)
        if (!isfinite(rate_rad_s[i]) || !isfinite(applied_moment_n_m[i])) return false;
    const float qn = q_body_to_enu[0] * q_body_to_enu[0] + q_body_to_enu[1] * q_body_to_enu[1] +
                     q_body_to_enu[2] * q_body_to_enu[2] + q_body_to_enu[3] * q_body_to_enu[3];
    if (!(fabsf(qn - 1.0f) < 0.01f)) return false;
    const AtlasAttitudeConfig *c = &s->config;
    const float *I = c->inertia_kg_m2;

    /* Outer loop. */
    float nose[3], xb[3], e_w[3];
    att_axis(q_body_to_enu, 1U, nose);
    att_axis(q_body_to_enu, 0U, xb);
    att_cross(nose, s->target_nose_enu, e_w); /* Rotation (world) that brings the nose to the target. */
    const float cosang = nose[0] * s->target_nose_enu[0] + nose[1] * s->target_nose_enu[1] + nose[2] * s->target_nose_enu[2];
    out->tilt_error_rad = acosf(att_limit(cosang, 1.0f));
    float zb[3];
    att_axis(q_body_to_enu, 2U, zb);
    const float e_x = xb[0] * e_w[0] + xb[1] * e_w[1] + xb[2] * e_w[2];   /* World error in body X... */
    const float e_z = zb[0] * e_w[0] + zb[1] * e_w[1] + zb[2] * e_w[2];   /* ...and body Z. */
    if (c->tilt_active)
    {
        out->rate_cmd_rad_s[0] = att_limit(c->k_tilt_per_s * e_x, c->max_rate_cmd_rad_s[0]);
        out->rate_cmd_rad_s[2] = att_limit(c->k_tilt_per_s * e_z, c->max_rate_cmd_rad_s[2]);
    }
    if (c->roll_active && c->roll_mode == ATLAS_ROLL_ANGLE_HOLD)
    {
        /* Stop first: rate 0 until the spin is down, then capture and hold that angle. Capturing
         * at activation instead would drive a spinning rocket back up to 180 deg (reverse spin). */
        if (!s->have_roll_ref && fabsf(rate_rad_s[1]) <= c->roll_capture_rad_s)
        {
            memcpy(s->roll_ref_enu, xb, sizeof(xb));
            s->have_roll_ref = true;
        }
        if (s->have_roll_ref)
        {
            float cr[3];
            att_cross(xb, s->roll_ref_enu, cr);
            const float sn = cr[0] * nose[0] + cr[1] * nose[1] + cr[2] * nose[2];
            const float cs = xb[0] * s->roll_ref_enu[0] + xb[1] * s->roll_ref_enu[1] + xb[2] * s->roll_ref_enu[2];
            out->roll_error_rad = atan2f(sn, cs);
            out->rate_cmd_rad_s[1] = att_limit(c->k_roll_per_s * out->roll_error_rad, c->max_rate_cmd_rad_s[1]);
        }
    }

    /* Applied angular acceleration from the applied moment: a = I^-1 (M - w x I w). */
    float Iw[3], gyro[3];
    for (unsigned i = 0U; i < 3U; ++i) Iw[i] = I[i] * rate_rad_s[i];
    att_cross(rate_rad_s, Iw, gyro);
    float a_cmd[3];
    for (unsigned i = 0U; i < 3U; ++i)
    {
        const float a_applied = (applied_moment_n_m[i] - gyro[i]) / I[i];
        if (!s->have_eso) { s->z1[i] = rate_rad_s[i]; s->z2[i] = 0.0f; }
        else
        {
            const float beta = expf(-c->wo_rad_s[i] * dt_s);
            const float l1 = 1.0f - beta * beta, l2 = (1.0f - beta) * (1.0f - beta) / dt_s;
            s->z1[i] += dt_s * (s->z2[i] + a_applied);
            const float err = rate_rad_s[i] - s->z1[i];
            s->z1[i] += l1 * err;
            s->z2[i] = att_limit(s->z2[i] + l2 * err, c->max_disturbance_rad_s2);
        }
        out->disturbance_rad_s2[i] = s->z2[i];
        a_cmd[i] = c->wc_rad_s[i] * (out->rate_cmd_rad_s[i] - s->z1[i]) - (c->use_disturbance ? s->z2[i] : 0.0f);
    }
    s->have_eso = true;
    const bool active[3] = {c->tilt_active, c->roll_active, c->tilt_active};
    /* Roll first: pitch/yaw authority fades out with the roll rate. */
    float tilt_share = 1.0f;
    if (c->roll_active)
    {
        const float r = fabsf(rate_rad_s[1]);
        tilt_share = r <= c->tilt_full_roll_rad_s ? 1.0f :
                     (r >= c->tilt_zero_roll_rad_s ? 0.0f :
                      (c->tilt_zero_roll_rad_s - r) / (c->tilt_zero_roll_rad_s - c->tilt_full_roll_rad_s));
    }
    for (unsigned i = 0U; i < 3U; ++i)
    {
        const float m = active[i] ? att_limit(I[i] * a_cmd[i] + gyro[i], c->max_moment_n_m[i]) : 0.0f;
        out->requested.moment_n_m[i] = (i == 1U) ? m : tilt_share * m;
    }
    return true;
}
