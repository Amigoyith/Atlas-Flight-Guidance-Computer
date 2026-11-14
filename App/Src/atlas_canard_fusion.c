/**
 * @file atlas_canard_fusion.c
 * @brief Adapter from AtlasStabilization (Fusion AHRS, ENU) to AtlasCanardInput.
 *
 * Major functions:
 * - AtlasCanard_InputFromState(): same input from any estimator's AtlasState.
 * - AtlasCanard_InputFromEstimator(): copies Fusion's quaternion and derives
 *   linear (sensor axes) and earth (ENU) acceleration from the raw sample.
 */
#include "atlas_canard_fusion.h"
#include <math.h>
#include <string.h>

/** @brief Fill a canard input from the estimator after it consumed this sample.
 * @param est Estimator, already updated with sample (Fusion must be ENU).
 * @param sample The IMU sample just given to AtlasStabilization_Update().
 * @param bias Calibration whose gyro bias the estimator used, or NULL.
 * @param airspeed_m_s Measured airspeed, or negative for the controller's estimate.
 * @param enable Flight-phase and safety permission for the canards.
 * @param in Result.
 * @return False if the estimator has no attitude, the sample is invalid or Fusion is not ENU. */
bool AtlasCanard_InputFromEstimator(const AtlasStabilization *est, const AtlasStabilizationSample *sample,
                                    const AtlasStabilizationConfig *bias, float airspeed_m_s, bool enable,
                                    AtlasCanardInput *in)
{
    if (est == NULL || sample == NULL || in == NULL) return false;
    memset(in, 0, sizeof(*in));
    /* FusionAhrs members are documented as private; the convention is read only to
       refuse a frame the controller does not use (it needs Z = up and ENU headings). */
    if (!est->initialized || !sample->valid || est->ahrs.convention != FusionConventionEnu) return false;

    /* Fusion keeps |q| only approximately 1 (fast inverse square root); normalize so a
       5 g boost is not mis-scaled. Its third matrix row is "up" in sensor axes. */
    const FusionQuaternion raw = FusionAhrsGetQuaternion(&est->ahrs);
    const float norm = FusionQuaternionNorm(raw);
    if (!isfinite(norm) || norm < 0.5f) return false;
    const FusionQuaternion q = FusionQuaternionScale(raw, 1.0f / norm);
    const FusionMatrix r = FusionQuaternionToMatrix(q);
    const FusionVector accel = {.array = {sample->accel_g[0], sample->accel_g[1], sample->accel_g[2]}};
    const FusionVector up_sensor = {.array = {r.element.zx, r.element.zy, r.element.zz}};
    const FusionVector linear = FusionVectorSubtract(accel, up_sensor);
    FusionVector earth = FusionMatrixMultiply(r, accel);
    earth.axis.z -= 1.0f; /* Remove gravity: at rest the accelerometer reads +1 g up. */

    memcpy(in->quaternion, q.array, sizeof(in->quaternion));
    memcpy(in->linear_accel_g, linear.array, sizeof(in->linear_accel_g));
    memcpy(in->earth_accel_g, earth.array, sizeof(in->earth_accel_g));
    for (unsigned i = 0U; i < 3U; ++i)
        in->gyro_dps[i] = sample->gyro_dps[i] - (bias != NULL ? bias->bias_dps[i] : 0.0f);
    in->airspeed_m_s = airspeed_m_s;
    in->timestamp_us = sample->timestamp_ms * 1000U; /* Differences stay exact across wrap. */
    in->enable = enable;
    return true;
}

/** @brief Fill a canard input from any estimator's AtlasState.
 * @param st State. @param airspeed_m_s Measured airspeed, or negative to derive it from velocity.
 * @param enable Flight-phase and safety permission. @param in Result.
 * @return False (in zeroed) if attitude is invalid or the quaternion is not finite/near unit. */
bool AtlasCanard_InputFromState(const AtlasState *st, float airspeed_m_s, bool enable, AtlasCanardInput *in)
{
    if (st == NULL || in == NULL) return false;
    memset(in, 0, sizeof(*in));
    if ((st->flags & ATLAS_STATE_ATTITUDE_VALID) == 0U) return false;
    const float w = st->quaternion[0], x = st->quaternion[1], y = st->quaternion[2], z = st->quaternion[3];
    const float n2 = w * w + x * x + y * y + z * z;
    if (!isfinite(n2) || n2 < 0.25f || n2 > 2.25f) return false;
    const float s = 1.0f / sqrtf(n2), qw = w * s, qx = x * s, qy = y * s, qz = z * s;
    const float g = 1.0f / 9.80665f;
    const float e[3] = {st->accel_earth_m_s2[0] * g, st->accel_earth_m_s2[1] * g, st->accel_earth_m_s2[2] * g};
    /* Sensor-axis vector = R^T * earth vector, R from the quaternion (sensor -> ENU). */
    in->linear_accel_g[0] = (1.0f - 2.0f * (qy * qy + qz * qz)) * e[0] + 2.0f * (qx * qy + qw * qz) * e[1] + 2.0f * (qx * qz - qw * qy) * e[2];
    in->linear_accel_g[1] = 2.0f * (qx * qy - qw * qz) * e[0] + (1.0f - 2.0f * (qx * qx + qz * qz)) * e[1] + 2.0f * (qy * qz + qw * qx) * e[2];
    in->linear_accel_g[2] = 2.0f * (qx * qz + qw * qy) * e[0] + 2.0f * (qy * qz - qw * qx) * e[1] + (1.0f - 2.0f * (qx * qx + qy * qy)) * e[2];
    in->quaternion[0] = qw; in->quaternion[1] = qx; in->quaternion[2] = qy; in->quaternion[3] = qz;
    memcpy(in->earth_accel_g, e, sizeof(in->earth_accel_g));
    memcpy(in->gyro_dps, st->rate_dps, sizeof(in->gyro_dps));
    in->airspeed_m_s = airspeed_m_s;
    if (airspeed_m_s < 0.0f && (st->flags & (ATLAS_STATE_LAUNCHED | ATLAS_STATE_VELOCITY_VALID)) ==
                                   (ATLAS_STATE_LAUNCHED | ATLAS_STATE_VELOCITY_VALID))
    {
        const float *v = st->velocity_m_s;
        const float sp = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (isfinite(sp)) in->airspeed_m_s = sp;
    }
    in->timestamp_us = st->timestamp_us;
    in->enable = enable;
    return true;
}
