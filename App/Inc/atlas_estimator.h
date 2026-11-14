/**
 * @file atlas_estimator.h
 * @brief Estimator core: sensor feeds in, AtlasState plus the vertical-filter output out.
 *
 * NOT FLIGHT-QUALIFIED. Tuning values are UNTUNED placeholders: bench-measure before use.
 *
 * Major functions:
 * - AtlasEstimator_Init(): configure and clear.
 * - AtlasEstimator_BeginCycle()/EndCycle(): one control cycle; EndCycle flags stale sensors.
 * - AtlasEstimator_PushImu(): ordered, gap-checked IMU sample into Fusion attitude, AtlasNav
 *   (horizontal) and the vertical filter. Never reuses or silently drops a sample.
 * - AtlasEstimator_PushBaro()/PushGnss()/PushAdxl(): newest-value sensors, duplicates refused.
 * - AtlasEstimator_SetHooks(): transonic and accel-source policy supplied by the caller.
 * - AtlasEstimator_GetState()/GetVertical()/GetStatus(): the outputs consumers read.
 *
 * Pure C: no HAL, no RTOS, no allocation, bounded work per call. It drives FusionAhrs directly
 * (not AtlasStabilization_Update) because that wrapper takes millisecond timestamps and skips a
 * repeated millisecond, which would silently drop about 40 percent of a 480 Hz IMU stream.
 *
 * Clocks: all sample timestamps are microseconds on the MCU timebase and only differences are
 * used. Staleness is measured on the arrival clock given to BeginCycle(), one clock for all
 * sensors, so mixing HAL-tick and TIM2 sources cannot fake or hide an age.
 *
 * Known approximations (see the summary in the task notes): baro latency is not compensated, the
 * ADXL375 is stored for logging and never fused, gyro bias comes from the configuration only.
 */
#ifndef ATLAS_ESTIMATOR_H
#define ATLAS_ESTIMATOR_H
#include <stdbool.h>
#include <stdint.h>
#include "FusionAhrs.h"
#include "atlas_navigation.h"
#include "atlas_sensor_samples.h"
#include "atlas_state.h"
#include "atlas_vertical_filter.h"

/** @brief AtlasEstimatorStatus.flags bits. Instantaneous; counters are sticky. */
#define ATLAS_EST_ALIGNED        (1U << 0)  /**< Attitude started from a stationary gravity measurement. */
#define ATLAS_EST_LAUNCHED       (1U << 1)
#define ATLAS_EST_IMU_STALE      (1U << 2)  /**< No new IMU sample for imu_stale_us. */
#define ATLAS_EST_BARO_STALE     (1U << 3)
#define ATLAS_EST_GNSS_STALE     (1U << 4)
#define ATLAS_EST_ADXL_STALE     (1U << 5)
#define ATLAS_EST_IMU_GAP        (1U << 6)  /**< Samples were lost since the previous accepted sample. */
#define ATLAS_EST_ACCEL_SATURATED (1U << 7) /**< Latest IMU sample was at full scale. */
#define ATLAS_EST_BARO_HOOK_ACTIVE (1U << 8)/**< Caller is inflating or skipping baro. */
#define ATLAS_EST_ATTITUDE_BAD   (1U << 9)  /**< Fusion produced a non-finite quaternion. */

/** @brief Tuning. Values from DefaultConfig are UNTUNED placeholders. */
typedef struct
{
    AtlasVfConfig vf;
    AtlasNavConfig nav;
    float gyro_bias_dps[3];       /**< Subtracted from every gyro sample. Zero = uncalibrated. */
    float imu_rate_hz;            /**< Nominal rate, only scales Fusion's rejection timeout. */
    float ahrs_gain;              /**< Fusion gain (1/s). */
    float ahrs_reject_deg;        /**< Fusion acceleration rejection angle. */
    float ahrs_timeout_s;         /**< Fusion rejection timeout. */
    float launch_g;               /**< |specific force| at or above this counts toward launch. */
    uint32_t launch_samples;      /**< Consecutive such samples to latch launch. */
    uint32_t imu_max_step_us;     /**< A longer IMU gap is not integrated across. */
    uint32_t imu_stale_us, baro_stale_us, gnss_stale_us, adxl_stale_us;
    float baro_pressure_min_pa, baro_pressure_max_pa;
} AtlasEstimatorConfig;

/** @brief Caller-owned policy, applied to subsequent baro and accel steps. */
typedef struct
{
    float baro_r_scale;           /**< Baro variance multiplier (>= 1). Use for transonic or suspect baro. */
    bool baro_skip;               /**< Drop baro updates. */
    float accel_noise_scale;      /**< Extra accel-noise multiplier (>= 1), e.g. a high-vibration phase. */
} AtlasEstimatorHooks;

/** @brief Baro feed: compensated pressure. */
typedef struct { float pressure_pa; uint32_t timestamp_us; } AtlasEstBaro;
/** @brief GNSS feed; timestamp_us only needs to change per fix and wrap consistently. */
typedef struct { AtlasNavGnss fix; uint32_t timestamp_us; } AtlasEstGnss;
/** @brief ADXL375 feed, stored for logging; not fused. */
typedef struct
{
    float accel_g[3];
    bool saturated;               /**< Any axis near +/-200 g. */
    uint32_t timestamp_us;
} AtlasEstAdxl;

/** @brief Counters and flags; nothing here is hidden or reset implicitly. */
typedef struct
{
    uint32_t flags;
    uint32_t imu_accepted, imu_invalid, imu_duplicates;
    uint32_t imu_seq_gaps, imu_seq_missed;          /**< Ring overflow: sequence jumps and samples lost. */
    uint32_t imu_sensor_gaps, imu_sensor_missed;    /**< FIFO loss reported by the driver. */
    uint32_t imu_long_gaps;                         /**< Steps over imu_max_step_us, not integrated. */
    uint32_t imu_unaligned;                         /**< Samples seen while waiting to align. */
    uint32_t baro_accepted, baro_invalid, baro_duplicates;
    uint32_t gnss_accepted, gnss_duplicates, gnss_applied;
    uint32_t adxl_accepted, adxl_duplicates;
    AtlasVfBaroResult last_baro_result;
    uint32_t imu_age_us, baro_age_us, gnss_age_us, adxl_age_us; /**< At the last EndCycle(). */
} AtlasEstimatorStatus;

/** @brief Private state; one owner, no HAL. */
typedef struct
{
    AtlasEstimatorConfig cfg;
    AtlasEstimatorHooks hooks;
    AtlasEstimatorStatus status;
    FusionAhrs ahrs;
    AtlasNav nav;
    AtlasVf vf;
    AtlasEstAdxl adxl;
    float q[4];
    float pad_pressure_pa;
    uint32_t imu_seq, imu_ts_us, baro_ts_us, gnss_ts_us, adxl_ts_us;
    uint32_t now_us, imu_arrival_us, baro_arrival_us, gnss_arrival_us, adxl_arrival_us;
    uint32_t baro_applied_us, launch_count;
    bool have_imu, have_baro, have_gnss, have_adxl, have_pad_pressure, aligned, launched, gap_pending;
} AtlasEstimator;

/** @brief UNTUNED placeholders. @param c Output. */
void AtlasEstimator_DefaultConfig(AtlasEstimatorConfig *c);
/** @brief Configure and clear. @param e Estimator. @param c Config or NULL for defaults.
 * @return False if a sub-configuration is invalid; defaults are then in force. */
bool AtlasEstimator_Init(AtlasEstimator *e, const AtlasEstimatorConfig *c);
/** @brief Set caller policy. @param e Estimator. @param h Hooks (copied; values below 1 are clamped). */
void AtlasEstimator_SetHooks(AtlasEstimator *e, const AtlasEstimatorHooks *h);
/** @brief Start a control cycle. @param e Estimator. @param now_us Arrival clock, same for every sensor. */
void AtlasEstimator_BeginCycle(AtlasEstimator *e, uint32_t now_us);
/** @brief End a control cycle: evaluate staleness and refresh ages and flags. @param e Estimator. */
void AtlasEstimator_EndCycle(AtlasEstimator *e);
/** @brief Feed one IMU sample, in arrival order. @param e Estimator. @param s Sample.
 * @return True if it advanced the estimate. False means it was refused or not integrated; the
 * reason is in the status counters. */
bool AtlasEstimator_PushImu(AtlasEstimator *e, const AtlasImuSample *s);
/** @brief Feed a baro sample; a repeated timestamp is counted and refused.
 * @param e Estimator. @param b Sample. @return True if applied to the vertical filter. */
bool AtlasEstimator_PushBaro(AtlasEstimator *e, const AtlasEstBaro *b);
/** @brief Feed a GNSS fix; a repeated timestamp is counted and refused. @param e Estimator.
 * @param g Fix. @return True if AtlasNav applied a correction. */
bool AtlasEstimator_PushGnss(AtlasEstimator *e, const AtlasEstGnss *g);
/** @brief Store an ADXL375 sample for logging; a repeated timestamp is counted and refused.
 * @param e Estimator. @param a Sample. @return True if stored. */
bool AtlasEstimator_PushAdxl(AtlasEstimator *e, const AtlasEstAdxl *a);
/** @brief Fill the endpoint record. Vertical position, speed and sigmas come from the vertical
 * filter; validity bits are cleared while the IMU is stale. @param e Estimator. @param out Result.
 * @return False (out zeroed) until attitude is aligned. */
bool AtlasEstimator_GetState(const AtlasEstimator *e, AtlasState *out);
/** @brief Copy the vertical filter output (covariance and last innovation for a detector).
 * @param e Estimator. @param out Result. */
void AtlasEstimator_GetVertical(const AtlasEstimator *e, AtlasVfOutput *out);
/** @brief Copy status counters and flags. @param e Estimator. @param out Result. */
void AtlasEstimator_GetStatus(const AtlasEstimator *e, AtlasEstimatorStatus *out);
/** @brief Latest stored ADXL375 sample (logging path). @param e Estimator. @param out Result.
 * @return False if none has been stored yet. */
bool AtlasEstimator_GetAdxl(const AtlasEstimator *e, AtlasEstAdxl *out);
#endif
