/**
 * @file test_vertical_filter.c
 * @brief Host tests for AtlasVf on a synthetic boost/coast/apogee/descent flight with known truth.
 *
 * Major functions:
 * - simulate(): 480 Hz predict, 10 Hz baro, seeded Gaussian noise, optional faults.
 * - main(): nominal noise, bias convergence, baro dropout, transonic-style baro spike with and
 *   without the hooks, accel saturation with and without the hook. Prints max errors per case.
 *
 * NOT FLIGHT-QUALIFIED. Noise levels are placeholders, not measured sensor data.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "atlas_vertical_filter.h"

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)
#define G0 9.80665f
#define DT (1.0f / 480.0f)

/** @brief Fixed-seed generator: xorshift32 plus Box-Muller. Same sequence on every platform. */
typedef struct { uint32_t s; } Rng;
static float uni(Rng *r)
{
    r->s ^= r->s << 13; r->s ^= r->s >> 17; r->s ^= r->s << 5;
    return ((float)(r->s >> 8) + 0.5f) / 16777216.0f;
}
static float gauss(Rng *r)
{
    const float u1 = uni(r), u2 = uni(r);
    return sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}

typedef struct
{
    float accel_sigma, accel_bias, baro_sigma;
    float boost_s, boost_a;          /**< Net upward acceleration during boost, m/s^2. */
    float dropout_t0, dropout_t1;    /**< Baro missing in [t0, t1), 0 = none. */
    float spike_t0, spike_t1, spike_m;/**< Baro altitude error added in [t0, t1). */
    bool spike_hook_scale, spike_hook_skip;
    bool clip_accel, sat_hook;       /**< Clip the 16 g reading; tell the filter. */
    float pad_s;                     /**< Stationary seconds before launch. */
    float end_s;                     /**< Seconds after launch. */
    float zupt;                      /**< Nonzero: apply the pad v=0 update. */
} Case;

typedef struct
{
    float max_h_err, max_v_err, max_v_err_after_burn;
    float bias_at_launch, bias_end, sigma_v_before, sigma_v_after;
    float truth_cross_s, est_cross_s;  /**< First v <= 0 after burnout (flight time). */
    float v_err_at_truth_apogee;
    uint32_t rejected, reacquired, skipped;
    bool early_cross;                  /**< Estimated v hit zero while truth was still > 20 m/s. */
    float max_v_err_over_sigma;        /**< Worst |v error| / reported sigma_v: honesty of the covariance. */
} Result;

static Result simulate(const Case *c, uint32_t seed)
{
    Rng rng = {seed};
    AtlasVf f;
    AtlasVfConfig cfg;
    AtlasVf_DefaultConfig(&cfg);
    CHECK(AtlasVf_Init(&f, &cfg));
    AtlasVf_Reset(&f, 0.0f, 0.0f);
    Result r = {0};
    float h = 0.0f, v = 0.0f, t = -c->pad_s;
    const uint32_t baro_every = 48U; /* 10 Hz. */
    uint32_t step = 0U;
    bool crossed = false, tcrossed = false;
    float burn_v_max = 0.0f;
    while (t < c->end_s)
    {
        const bool flying = t >= 0.0f;
        float a = 0.0f;
        if (flying) a = (t < c->boost_s) ? c->boost_a : -G0;
        h += v * DT + 0.5f * a * DT * DT;
        v += a * DT;
        if (!flying) { h = 0.0f; v = 0.0f; }
        /* Specific force = a + g. The IMU clips at 16 g. */
        float sf = a + G0 + (flying ? 0.0f : 0.0f);
        if (!flying) sf = G0;
        bool sat = false;
        if (c->clip_accel && sf > 16.0f * G0) { sf = 16.0f * G0; sat = true; }
        const float a_meas = sf - G0 + c->accel_bias + c->accel_sigma * gauss(&rng);
        AtlasVfAccelInput ai = {a_meas, sat && c->sat_hook, 1.0f};
        CHECK(AtlasVf_Predict(&f, DT, &ai));
        if ((step % baro_every) == 0U)
        {
            const bool lost = c->dropout_t1 > 0.0f && t >= c->dropout_t0 && t < c->dropout_t1;
            if (!lost)
            {
                float z = h + c->baro_sigma * gauss(&rng);
                AtlasVfBaroInput bi = {0.0f, 1.0f, false};
                if (c->spike_m != 0.0f && t >= c->spike_t0 && t < c->spike_t1)
                {
                    z += c->spike_m;
                    if (c->spike_hook_scale) bi.r_scale = 1.0e6f;
                    if (c->spike_hook_skip) bi.skip = true;
                }
                bi.altitude_m = z;
                (void)AtlasVf_UpdateBaro(&f, &bi);
            }
            if (!flying && c->zupt != 0.0f) (void)AtlasVf_UpdateZeroVelocity(&f);
        }
        AtlasVfOutput o;
        AtlasVf_Get(&f, &o);
        if (flying)
        {
            const float eh = fabsf(o.h_m - h), ev = fabsf(o.v_m_s - v);
            if (eh > r.max_h_err) r.max_h_err = eh;
            if (ev > r.max_v_err) r.max_v_err = ev;
            if (t > c->boost_s + 0.5f && ev > r.max_v_err_after_burn) r.max_v_err_after_burn = ev;
            if (v > burn_v_max) burn_v_max = v;
            { const float ratio = ev / sqrtf(o.var_v); if (ratio > r.max_v_err_over_sigma) r.max_v_err_over_sigma = ratio; }
            if (!tcrossed && t > c->boost_s && v <= 0.0f)
            {
                tcrossed = true; r.truth_cross_s = t; r.v_err_at_truth_apogee = o.v_m_s - v;
            }
            if (!crossed && t > 1.0f && o.v_m_s <= 0.0f)
            {
                crossed = true; r.est_cross_s = t;
                if (v > 20.0f) r.early_cross = true;
            }
            if (t < 0.01f + DT) { r.bias_at_launch = o.bias_m_s2; r.sigma_v_before = sqrtf(o.var_v); }
        }
        else if (t > -DT * 2.0f) { r.bias_at_launch = o.bias_m_s2; }
        r.sigma_v_after = sqrtf(o.var_v);
        r.bias_end = o.bias_m_s2;
        r.rejected = o.baro_rejected; r.reacquired = o.baro_reacquired; r.skipped = o.baro_skipped;
        t += DT; ++step;
    }
    return r;
}

static Case base(void)
{
    Case c = {0};
    c.accel_sigma = 0.3f; c.accel_bias = 0.3f; c.baro_sigma = 1.0f;
    c.boost_s = 3.0f; c.boost_a = 40.0f; /* 4 g net, 5 g reading. */
    c.pad_s = 10.0f; c.end_s = 30.0f; c.zupt = 1.0f;
    return c;
}

static void show(const char *name, const Result *r)
{
    printf("%-32s max|h err| %7.2f m  max|v err| %6.2f m/s  v@apogee err %6.2f  "
           "cross truth %5.2fs est %5.2fs  max|v err|/sigma_v %5.1f  rej %u reacq %u skip %u\n",
           name, r->max_h_err, r->max_v_err, r->v_err_at_truth_apogee,
           r->truth_cross_s, r->est_cross_s, r->max_v_err_over_sigma, r->rejected, r->reacquired, r->skipped);
}

int main(void)
{
    /* Config validation. */
    AtlasVf bad; AtlasVfConfig bc; AtlasVf_DefaultConfig(&bc);
    bc.gate_sigma = -1.0f;
    CHECK(!AtlasVf_Init(&bad, &bc));
    CHECK(!AtlasVf_Predict(&bad, DT, &(AtlasVfAccelInput){0}));  /* Uninitialized refuses. */

    /* 1. Nominal noise: converges, v error bounded, crossing close to truth. */
    Case c = base();
    Result nominal = simulate(&c, 12345U);
    show("nominal", &nominal);
    CHECK(nominal.max_v_err < 3.0f && nominal.max_h_err < 8.0f);
    CHECK(fabsf(nominal.est_cross_s - nominal.truth_cross_s) < 0.5f && !nominal.early_cross);

    /* 2. Constant accel bias converges, on the pad and stays correct in flight. */
    c = base(); c.accel_bias = 0.5f;
    Result bias = simulate(&c, 777U);
    show("bias 0.5 m/s^2", &bias);
    CHECK(fabsf(bias.bias_at_launch - 0.5f) < 0.05f);
    CHECK(fabsf(bias.bias_end - 0.5f) < 0.15f);

    /* 3. Baro dropout of 400 ms in coast: degrades, sigma_v grows, no blow-up. */
    c = base(); c.dropout_t0 = 8.0f; c.dropout_t1 = 8.4f;
    Result drop = simulate(&c, 4242U);
    show("baro dropout 400 ms", &drop);
    CHECK(drop.max_v_err < 6.0f && drop.max_h_err < 15.0f);
    c = base(); c.dropout_t0 = 5.0f; c.dropout_t1 = 15.0f;  /* 10 s: must degrade visibly, stay finite. */
    Result longdrop = simulate(&c, 4242U);
    show("baro dropout 10 s", &longdrop);
    CHECK(isfinite(longdrop.max_v_err) && longdrop.max_v_err < 80.0f);

    /* 4. Transonic-style baro error (+250 m for 2 s while the vehicle is fast). */
    c = base(); c.spike_t0 = 4.0f; c.spike_t1 = 6.0f; c.spike_m = 250.0f;
    Result spike_none = simulate(&c, 99U);
    show("spike +250 m, no hook", &spike_none);
    c.spike_hook_scale = true;
    Result spike_scale = simulate(&c, 99U);
    show("spike +250 m, r_scale hook", &spike_scale);
    c.spike_hook_scale = false; c.spike_hook_skip = true;
    Result spike_skip = simulate(&c, 99U);
    show("spike +250 m, skip hook", &spike_skip);
    CHECK(spike_scale.max_v_err < 4.0f && !spike_scale.early_cross);
    CHECK(spike_skip.max_v_err < 4.0f && !spike_skip.early_cross);
    CHECK(spike_skip.skipped > 0U);
    CHECK(!spike_none.early_cross); /* The gate alone must keep a 250 m error from faking apogee. */
    CHECK(spike_none.rejected > 0U);

    /* 5. Accel saturation in boost: 20 g net for 2 s, the 16 g IMU clips it.
     * Behavior: the clipped reading under-reports acceleration, so v and h lag truth. The hook
     * inflates accel noise and freezes bias learning so the baro can pull v back quickly. */
    c = base(); c.boost_s = 2.0f; c.boost_a = 20.0f * G0; c.clip_accel = true; c.end_s = 60.0f;
    Result sat_off = simulate(&c, 31337U);
    show("saturation, filter not told", &sat_off);
    c.sat_hook = true;
    Result sat_on = simulate(&c, 31337U);
    show("saturation, hook active", &sat_on);
    /* The clipped impulse is missing from the accelerometer. With the hook the filter all but
     * ignores the accelerometer (noise x1000) and follows the baro: v is noisy but the covariance
     * covers it and apogee timing is recovered. Without it the filter is confidently wrong and
     * apogee is late by many seconds. */
    CHECK(fabsf(sat_on.est_cross_s - sat_on.truth_cross_s) < 0.5f);
    CHECK(fabsf(sat_on.v_err_at_truth_apogee) < 2.0f);
    CHECK(sat_off.est_cross_s - sat_off.truth_cross_s > 5.0f);
    CHECK(sat_on.max_v_err_over_sigma < 3.0f);
    CHECK(sat_on.max_v_err < 30.0f && sat_off.max_v_err > 3.0f * sat_on.max_v_err);
    CHECK(sat_off.max_v_err_over_sigma > 3.0f * sat_on.max_v_err_over_sigma);
    CHECK(fabsf(sat_on.bias_end - 0.3f) < 0.3f); /* Bias not corrupted by the clipped period. */

    /* 6. Determinism: identical seed, identical result. */
    c = base();
    Result again = simulate(&c, 12345U);
    CHECK(again.max_v_err == nominal.max_v_err && again.max_h_err == nominal.max_h_err);
    puts("test_vertical_filter passed");
    return 0;
}
