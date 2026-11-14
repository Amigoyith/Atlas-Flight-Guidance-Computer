/**
 * @file atlas_application.c
 * @brief Control-hook wiring: RTOS sensor data into the estimator core. NOT FLIGHT-QUALIFIED.
 *
 * Major functions:
 * - AtlasRtos_ApplicationStep(): drains the IMU ring, forwards new baro/GNSS/ADXL data, flags
 *   stale sensors. Overrides the weak no-op in atlas_rtos.c.
 * - AtlasApplication_GetEstimator(): read-only access for code running in the same hook.
 *
 * This file only translates types and units; every ordering, loss and staleness decision is in
 * atlas_estimator.c, which has host tests. It commands no output: no PWM, pyro, LED or radio.
 *
 * Timing and limits that matter:
 * - At most ATLAS_APP_IMU_BATCH IMU samples are processed per 10 ms call (about 67 ms of data at
 *   480 Hz), so execution is bounded and a backlog is caught up over several calls. A late hook
 *   makes the RTOS inhibit outputs for the rest of the boot, so keep that bound conservative.
 * - The RTOS skips this hook while outputs are not permitted (stale required sensor, maintenance,
 *   sensor recovery). The IMU ring keeps filling meanwhile; on resume the sequence jump and any
 *   time gap are counted in AtlasEstimatorStatus rather than hidden.
 * - Baro, GNSS and ADXL arrive as latest-value snapshots. A snapshot that has not changed is
 *   recognised by its sample timestamp and not applied twice.
 */
#include <math.h>
#include <string.h>
#include "atlas_application.h"
#include "atlas_estimator.h"
#include "atlas_rtos.h"
#include "atlas_time.h"

/** IMU samples consumed per hook call; sizes a static buffer (single consumer, off the task stack). */
#define ATLAS_APP_IMU_BATCH (32U)
/** ADXL375 full scale is +/-200 g; report saturation within 2 percent of it. */
#define ATLAS_APP_ADXL_SATURATION_G (196.0F)

static AtlasEstimator atlas_application_estimator;
static AtlasImuSample atlas_application_batch[ATLAS_APP_IMU_BATCH];
static bool atlas_application_initialized;

/**
 * @brief Report the estimator for read-only use from the same task as the hook.
 * @return Pointer to the single estimator instance, or NULL before the first hook call.
 * @note Not thread-safe: call only from AtlasRtos_ApplicationStep() context. A cross-task
 *       publication path is separate, not yet written work.
 */
const AtlasEstimator *AtlasApplication_GetEstimator(void)
{
    return atlas_application_initialized ? &atlas_application_estimator : NULL;
}

/**
 * @brief Largest absolute axis of an ADXL375 sample.
 * @param a Sample.
 * @return Maximum |axis| in g.
 */
static float atlas_application_adxl_peak(const AtlasAdxl375Sample *a)
{
    return fmaxf(fabsf(a->x_g), fmaxf(fabsf(a->y_g), fabsf(a->z_g)));
}

/**
 * @brief 100 Hz control step: feed the estimator from the RTOS data path.
 * @param snapshot Coherent sensor snapshot, valid only for this call.
 * @param now_ms HAL millisecond tick (unused; staleness uses the microsecond timebase).
 */
void AtlasRtos_ApplicationStep(const AtlasRtosSnapshot *snapshot, uint32_t now_ms)
{
    (void)now_ms;
    if (snapshot == NULL) return;
    if (!atlas_application_initialized)
    {
        (void)AtlasEstimator_Init(&atlas_application_estimator, NULL);
        atlas_application_initialized = true;
    }
    AtlasEstimator *const est = &atlas_application_estimator;
    AtlasEstimator_BeginCycle(est, AtlasTime_NowUs());

    /* IMU: ring in arrival order; the estimator checks sequence, time and validity. */
    const size_t count = AtlasRtos_ReadImuSamples(atlas_application_batch, ATLAS_APP_IMU_BATCH);
    for (size_t i = 0U; i < count; ++i) (void)AtlasEstimator_PushImu(est, &atlas_application_batch[i]);

    /* Baro: only a successful, validated reading; the midpoint timestamp identifies new data. */
    if ((snapshot->valid_mask & ATLAS_RTOS_VALID_MS5611) != 0U && snapshot->ms5611_status == ATLAS_OK)
    {
        const AtlasEstBaro baro = {
            (float)snapshot->ms5611.pressure_pa,
            (snapshot->ms5611.timestamp_us != 0U) ? snapshot->ms5611.timestamp_us
                                                  : snapshot->ms5611.timestamp_ms * 1000U};
        (void)AtlasEstimator_PushBaro(est, &baro);
    }

    /* GNSS: NAV-PVT flags bit 0 is gnssFixOK. received_at_ms identifies a new fix. */
    if ((snapshot->valid_mask & ATLAS_RTOS_VALID_GNSS_NAV_PVT) != 0U)
    {
        const AtlasGnssNavPvt *p = &snapshot->gnss_nav_pvt;
        AtlasEstGnss gnss;
        memset(&gnss, 0, sizeof(gnss));
        gnss.fix.latitude_1e7_deg = p->latitude_1e7_deg;
        gnss.fix.longitude_1e7_deg = p->longitude_1e7_deg;
        gnss.fix.height_msl_mm = p->height_msl_mm;
        gnss.fix.velocity_north_mm_s = p->velocity_north_mm_s;
        gnss.fix.velocity_east_mm_s = p->velocity_east_mm_s;
        gnss.fix.velocity_down_mm_s = p->velocity_down_mm_s;
        gnss.fix.horizontal_accuracy_mm = p->horizontal_accuracy_mm;
        gnss.fix.vertical_accuracy_mm = p->vertical_accuracy_mm;
        gnss.fix.fix_type = p->fix_type;
        gnss.fix.fix_ok = (p->flags & 0x01U) != 0U;
        gnss.timestamp_us = p->received_at_ms * 1000U;
        (void)AtlasEstimator_PushGnss(est, &gnss);
    }

    /* ADXL375: carried through for logging and later high-g use; the estimator does not fuse it. */
    if ((snapshot->valid_mask & ATLAS_RTOS_VALID_ADXL375) != 0U && snapshot->adxl375_status == ATLAS_OK)
    {
        const AtlasEstAdxl adxl = {
            {snapshot->adxl375.x_g, snapshot->adxl375.y_g, snapshot->adxl375.z_g},
            atlas_application_adxl_peak(&snapshot->adxl375) >= ATLAS_APP_ADXL_SATURATION_G,
            snapshot->adxl375.timestamp_ms * 1000U};
        (void)AtlasEstimator_PushAdxl(est, &adxl);
    }

    AtlasEstimator_EndCycle(est);
}
