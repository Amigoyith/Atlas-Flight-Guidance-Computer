/**
 * @file atlas_flight_app.c
 * @brief Normal (flight) image application: phase state machine, EKF state estimation,
 *        fin-tab control and LoRa (RFD900x) telemetry in every phase.
 *
 * Every 10 ms, AtlasRtos_ApplicationStep():
 * 1. State estimation: every new LSM6DSV16B FIFO sample (480 Hz) goes to the EKF
 *    (App/control/atlas_ekf.h), with the ADXL375, MS5611, GNSS and (if enabled) MMC5983MA
 *    updates. The older Fusion estimator still runs for the legacy calibration and display words.
 * 2. Steps the flight state machine from the ADXL375 and MS5611 only (state transitions).
 * 3. Fin-tab control (App/control): the EKF's AtlasStateEstimate -> attitude + ADRC control law
 *    -> desired moments -> CFD allocation over the four tabs, enabled only in COAST. On the pad,
 *    once, the pad fin check moves each tab in turn to +5 deg. CHUTE returns the tabs to 0 deg
 *    and stops their PWM signal 20 s later. Each step also times the controller, the EKF and
 *    ATLAS_FIN_COMPUTE_STRESS synthetic control steps with the cycle counter.
 *    Ground-test image (ATLAS_FIN_GROUND_TEST): no flight stages; control is armed once the EKF
 *    has aligned and the pad fin check is done, with a fixed test airspeed.
 * 4. Drives the four fin-tab PWM channels (FLIGHT_OUTPUTS_QUALIFIED).
 * 5. Beeps the buzzer every 2 s once LANDED.
 * 6. Appends a snapshot to the SD card (FLTnnnn.BIN, one file per boot) every 100 ms.
 * 7. Sends a telemetry snapshot over the radio about once per second.
 *
 * Major functions: AtlasRtos_ApplicationStep() (overrides the weak hook).
 */
#include "atlas_build.h"
#if !ATLAS_BRINGUP
#include <math.h>
#include <string.h>
#include "atlas_buzzer.h"
#include "atlas_ekf.h"
#include "atlas_fin_control.h"
#include "atlas_flight.h"
#include "atlas_flight_estimator.h"
#include "atlas_io.h"
#include "atlas_sensor_api.h"
#include "atlas_stabilization.h"
#include "atlas_storage.h"
#include "atlas_telemetry.h"
#include "atlas_time.h"
#include "fatfs.h"
#include "stm32h7xx_hal.h"

/* ---------------------------------------------------------------------------------------
 * Vehicle configuration. Every value marked PLACEHOLDER must be replaced with measured or
 * structures-team values before flight; see docs/FLIGHT_STATE_MACHINE.md.
 * ------------------------------------------------------------------------------------- */

/** 1: the fin-tab PWM channels are configured with flight_pwm[] and driven (test flight).
 * 0: the image computes and transmits everything but never configures or enables PWM.
 * The limits below are conservative defaults (+-10 deg around the KST 1500 us neutral);
 * check each linkage on the pad before launch. */
#define FLIGHT_OUTPUTS_QUALIFIED 1

#define FLIGHT_FINS ATLAS_FIN_COUNT
/** CHECK ON PAD (pad fin check): zero-based PWM channels driving fin tabs 0-3, which must sit
 * counterclockwise seen from above starting at fin 0 (body +X): PCB PWM 3, 4, 5, 6 (J21, J6, J15,
 * J16 = PE9/PE11/PE13/PE14, TIM1 CH1-4), the fin-tab servos of the built rocket
 * (smichaelson/Atlas-Repository Core/BOARD.md). Which tab each one moves is confirmed by the pad check. */
static const uint8_t flight_channel[FLIGHT_FINS] = {2U, 3U, 4U, 5U};
/** IMU axis that points toward fin 0, i.e. body +X; the EKF makes it perpendicular to the nose
 * measured on the pad. Rev. 0.1 mounting (Atlas Sensor Orientation drawing): LSM6DSV16B +x = nose,
 * -y = body +X (fin 0 span), +z = body +Z. Matters only when pitch/yaw is active. */
static const float flight_fin0_axis_imu[3] = {0.0f, -1.0f, 0.0f};
/** CMake ATLAS_FLIGHT_ROLL_CONTROL (default ON). OFF (preset ReleaseNeutral): the tabs are held
 * at 0 deg in flight; the pad fin check, estimation, phases, logging and telemetry are unchanged.
 * Use it when the tab directions have not been checked. */
#ifndef ATLAS_FLIGHT_ROLL_CONTROL
#define ATLAS_FLIGHT_ROLL_CONTROL 1
#endif
/** CMake ATLAS_FIN_COMPUTE_STRESS (default 1; preset ComputeStress = 100): synthetic active
 * fin-control steps timed every 10 ms, whatever the phase, to measure compute headroom on the
 * bench. They never drive an output. */
#ifndef ATLAS_FIN_COMPUTE_STRESS
#define ATLAS_FIN_COMPUTE_STRESS 1
#endif
/** CMake ATLAS_FIN_GROUND_TEST (preset FinGroundTest; default OFF): bench test of the full
 * control path with no flight stages. The phase machine is not run. Once the EKF has aligned
 * (rocket still, nose up) and the pad fin check is done, control is ARMED and runs continuously
 * on the EKF estimate, with the airspeed replaced by FLIGHT_GROUND_TEST_AIRSPEED_M_S (it is 0 on
 * the bench). Pitch/yaw is active so tilting exercises the four-fin allocation; the observer's
 * disturbance cancellation is off because the tabs cannot move the rocket on the bench. */
#ifndef ATLAS_FIN_GROUND_TEST
#define ATLAS_FIN_GROUND_TEST 0
#endif
#define FLIGHT_GROUND_TEST_AIRSPEED_M_S 100.0f
/** CHECK ON PAD (pad fin check): +1 or -1 per tab so that a positive deflection turns that tab's
 * trailing edge COUNTERCLOCKWISE seen from above (nose up). That is the CFD's positive
 * deflection: lift toward the fin's +z, a clockwise roll moment. Default +1 = a higher pulse
 * gives a positive deflection. NOT confirmed on the rocket: see docs/GROUND_TEST.md. */
static const float flight_direction[FLIGHT_FINS] = {1.0f, 1.0f, 1.0f, 1.0f};
/** CHECK ON PAD: minimum/neutral/maximum pulse of each tab linkage (KST X10 V8.0: 333 Hz,
 * 1520 us = 0 deg, 10 us/deg, 1:1 linkage). The controller stays within +-10 deg (1420-1620 us);
 * the tabs travel +-30 deg mechanically. Trim a tab by moving its neutral. */
static const AtlasPwmCalibration flight_pwm[FLIGHT_FINS] = {
    {1420U, 1520U, 1620U}, {1420U, 1520U, 1620U}, {1420U, 1520U, 1620U}, {1420U, 1520U, 1620U}};
/** Pad fin check: once per boot, on the pad, FLIGHT_FIN_CHECK_DELAY_MS after the PWM is enabled,
 * fin 0, 1, 2, 3 in turn go to +5 deg for FLIGHT_FIN_CHECK_MS each (order and direction check). */
#define FLIGHT_FIN_CHECK_DEG 5.0f
#define FLIGHT_FIN_CHECK_DELAY_MS 2000U
#define FLIGHT_FIN_CHECK_MS 1500U
/** After CHUTE the tabs are held at 0 deg, then their PWM signal stops (servos limp). */
#define FLIGHT_RECOVERY_SIGNAL_OFF_MS 20000U

#define FLIGHT_IMU_BATCH 32U
#define FLIGHT_RADIO_CHUNK 50U  /* 50 bytes at 57600 baud = 8.7 ms, under the 10 ms TX limit. */
#define FLIGHT_TM_PROFILE 2U    /* TM_PROFILE: 0 bringup, 1 ServoBench, 2 flight. */
#define FLIGHT_TM_VERSION 0x020400U
#define FLIGHT_BEEP_PERIOD_MS 2000U /* LANDED heartbeat: one beep every 2 s... */
#define FLIGHT_BEEP_MS 200U         /* ...200 ms long at the buzzer's resonant frequency. */
#define FLIGHT_LOG_PERIOD_MS 100U   /* SD log: one 512-byte snapshot every 100 ms (5 KB/s, 18 MB/h)... */
#define FLIGHT_LOG_RETRY_MS 1000U   /* ...an unmounted card is re-mounted at most this often... */
#define FLIGHT_LOG_MAX_FILE 9999U   /* ...and the last file name is appended once all are used. */

static bool flight_started;
static AtlasFlight flight;
static AtlasFlightEstimator estimator;    /* Legacy Fusion estimator: calibration/display words only. */
static AtlasEkf ekf;                      /* State estimation for control. */
static AtlasStateEstimate state;          /* What control was given. */
static bool ekf_ready_at_launch;
static uint32_t ekf_baro_ms, ekf_gnss_ms, ekf_cycles, ekf_cycles_max;
static AtlasFinControl fins;
static AtlasFinControlOutput fin_out;
static bool fins_configured;
static uint32_t fin_last_us;              /* Timestamp of the IMU sample of the last control step. */
static bool fin_check_done, fin_check_active, recovery_signal_off;
static uint8_t fin_check_fin;             /* Tab being moved by the pad fin check. */
static uint32_t fin_check_ms, chute_ms;
static bool chute_seen;
static AtlasFinControl stress_fins;       /* Scratch copy for the synthetic compute probe. */
static AtlasFinControlOutput stress_out;
static uint32_t control_cycles, control_cycles_max, stress_cycles, stress_cycles_max;
static bool ground_armed;                 /* Ground test: control running. */
static AtlasTelemetry telemetry;
static bool telemetry_ready;
static AtlasImuSample imu_batch[FLIGHT_IMU_BATCH];
static AtlasMagSample mag_batch[ATLAS_RTOS_MAG_RING_CAPACITY];
static AtlasIoSnapshot io_snapshot;
static AtlasRtosHealth rtos_health;
static uint32_t output_attempt_ms;
static bool output_config_sent, output_signal_off;
static uint32_t step_us, step_max_us; /* Duration of this hook (last, worst) vs its 10 ms period. */
static uint32_t beep_ms;
static uint32_t snapshot_words[ATLAS_TM_WORDS]; /* Shared by radio and SD snapshots (same task). */

/** SD flight log state (flight_log_step). */
typedef enum { FLIGHT_LOG_FIND = 0, FLIGHT_LOG_RUN } FlightLogState;
static struct
{
    FlightLogState state;
    uint16_t file;                      /* FLTnnnn.BIN number being probed, then written. */
    uint32_t outstanding;               /* Requests submitted and not yet completed. */
    uint32_t due_ms, mount_ms;
    uint32_t written, failed, dropped;  /* Records appended, append errors, records not submitted. */
} flight_log;
static AtlasStorageRequest log_request;
static AtlasStorageResult log_result;
static AtlasStorageHealth log_health;

/** @brief Log file name FLTnnnn.BIN. @param name Result (13 bytes). @param n File number. */
static void flight_log_name(char name[13], uint16_t n)
{
    memcpy(name, "FLT0000.BIN", 12U);
    for (unsigned i = 6U; i >= 3U; --i) { name[i] = (char)('0' + n % 10U); n /= 10U; }
}

/** Calibration word (telemetry TM_BNO_IO) bits; the ground waits for CAL_READY before launch. */
#define CAL_STARTED     (1U << 0) /* Fusion has an initial attitude. */
#define CAL_CONVERGED   (1U << 1) /* Fusion's 3 s startup ramp is over. */
#define CAL_BIAS_DONE   (1U << 2) /* Enough still time for the gyro bias. */
#define CAL_READY       (1U << 3) /* All of the above: ready to launch. */
#define CAL_STILL       (1U << 4) /* Rocket currently still (bias is being learned). */

/** @brief Fin-tab control for the test flight: roll only, +-10 deg, CFD allocation. Vehicle
 * constants (inertia, CG) are the atlas_attitude_controller.c / atlas_fin_control.c defaults,
 * all ESTIMATES to be measured. @param c Result. */
static void flight_fin_config(AtlasFinControlConfig *c)
{
    AtlasFinControl_DefaultConfig(c);
    for (unsigned i = 0U; i < FLIGHT_FINS; ++i)
    {
        c->servo_neutral_us[i] = (float)flight_pwm[i].neutral_us;
        c->servo_us_per_deg[i] = 10.0f * flight_direction[i]; /* KST X10: 10 us/deg. */
    }
    c->min_pulse_us = 1000.0f; /* Final clamp is the flight_pwm[] range. */
    c->max_pulse_us = 2000.0f;
#if ATLAS_FIN_GROUND_TEST
    c->law.use_disturbance = false; /* No air on the bench: the observer would only wind up. */
    c->law.tilt_active = true;      /* Exercise pitch/yaw allocation by tilting the rocket. */
#endif
}

/** @brief Start the cycle counter (DWT CYCCNT, 480 MHz core clock) for compute timing. */
static void flight_cycle_counter_start(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55U; /* Unlock DWT writes on the Cortex-M7. */
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/** @brief One-time setup on the first hook call. @param now_ms Tick. */
static void flight_start(uint32_t now_ms)
{
    AtlasFlightConfig fc;
    AtlasFlight_DefaultConfig(&fc);
    (void)AtlasFlight_Init(&flight, &fc, now_ms);
    AtlasFlightEstimatorConfig ec;
    AtlasFlightEstimator_DefaultConfig(&ec);
    /* Same magnetometer setting as the stabilization estimator: CMake ATLAS_STAB_USE_MAGNETOMETER
     * (default OFF) and its unverified axis map/offset. */
    static const float mag_map[9] = ATLAS_STAB_MAG_TO_IMU, mag_offset[3] = ATLAS_STAB_MAG_OFFSET_GAUSS;
    ec.use_magnetometer = ATLAS_STAB_USE_MAGNETOMETER != 0;
    memcpy(ec.mag_to_imu, mag_map, sizeof(mag_map));
    memcpy(ec.mag_offset_gauss, mag_offset, sizeof(mag_offset));
    (void)AtlasFlightEstimator_Init(&estimator, &ec);
    AtlasEkfConfig kc;
    AtlasEkf_DefaultConfig(&kc);
    memcpy(kc.fin0_axis_imu, flight_fin0_axis_imu, sizeof(kc.fin0_axis_imu));
    kc.use_magnetometer = ATLAS_STAB_USE_MAGNETOMETER != 0;
    (void)AtlasEkf_Init(&ekf, &kc);
    AtlasFinControlConfig fin_config;
    flight_fin_config(&fin_config);
    fins_configured = AtlasFinControl_Init(&fins, &fin_config);
    static const float zero[FLIGHT_FINS] = {0.0f, 0.0f, 0.0f, 0.0f};
    AtlasFinControl_Hold(&fins, zero, &fin_out);
    flight_cycle_counter_start();
    const uint32_t uid[3] = {HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2()};
    uint32_t boot[2];
    AtlasTelemetry_NewBoot(boot);
    AtlasTelemetry_Init(&telemetry, uid, boot, now_ms);
    AtlasTelemetry_SetStreaming(&telemetry, true);
    telemetry_ready = true;
    flight_started = true;
}

/** @brief State estimation: every new IMU and magnetometer sample to the legacy estimator and
 * the EKF; ADXL375, MS5611 (each new sample) and GNSS (each new 3D fix) to the EKF.
 * @param s Snapshot. */
static void flight_estimate(const AtlasRtosSnapshot *s)
{
    const uint32_t start = DWT->CYCCNT;
    /* EKF magnetometer map: Rev. 0.1 mounting from the Atlas Sensor Orientation drawing (LSM6 +x,+y,+z
     * along body +Y,-X,+Z; MMC5983MA along -X,-Y,+Z, so IMU = (-my, mx, mz)). UNVERIFIED on the vehicle;
     * the magnetometer stays off (ATLAS_STAB_USE_MAGNETOMETER) until it is checked. */
    static const float mag_map[9] = {0.0f, -1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    static const float mag_offset[3] = ATLAS_STAB_MAG_OFFSET_GAUSS;
    const size_t mags = AtlasRtos_ReadMagSamples(mag_batch, ATLAS_RTOS_MAG_RING_CAPACITY);
    for (size_t i = 0U; i < mags; ++i)
    {
        AtlasFlightEstimator_AddMag(&estimator, &mag_batch[i]);
        float m[3], f[3];
        for (unsigned k = 0U; k < 3U; ++k) m[k] = mag_batch[i].field_gauss[k] - mag_offset[k];
        for (unsigned r = 0U; r < 3U; ++r) f[r] = mag_map[3U * r] * m[0] + mag_map[3U * r + 1U] * m[1] + mag_map[3U * r + 2U] * m[2];
        (void)AtlasEkf_AddMag(&ekf, f); /* Ignored unless ATLAS_STAB_USE_MAGNETOMETER. */
    }
    if ((s->valid_mask & ATLAS_RTOS_VALID_ADXL375) != 0U && s->adxl375_status == ATLAS_OK)
    {
        const float a[3] = {s->adxl375.x_g * 9.80665f, s->adxl375.y_g * 9.80665f, s->adxl375.z_g * 9.80665f};
        AtlasEkf_AddHighG(&ekf, a);
    }
    size_t n;
    do
    {
        n = AtlasRtos_ReadImuSamples(imu_batch, FLIGHT_IMU_BATCH);
        for (size_t i = 0U; i < n; ++i)
        {
            (void)AtlasFlightEstimator_AddImu(&estimator, &imu_batch[i]);
            (void)AtlasEkf_AddImu(&ekf, imu_batch[i].timestamp_us, imu_batch[i].gyro_rad_s, imu_batch[i].accel_m_s2);
        }
    } while (n == FLIGHT_IMU_BATCH);
    if ((s->valid_mask & ATLAS_RTOS_VALID_MS5611) != 0U && s->ms5611.timestamp_ms != ekf_baro_ms)
    {
        ekf_baro_ms = s->ms5611.timestamp_ms;
        (void)AtlasEkf_AddBaro(&ekf, (float)s->ms5611.pressure_pa);
    }
    const AtlasGnssNavPvt *g = &s->gnss_nav_pvt;
    if (g->received_at_ms != ekf_gnss_ms && g->fix_type == 3U && (g->flags & 1U) != 0U)
    {
        ekf_gnss_ms = g->received_at_ms;
        const float vned[3] = {g->velocity_north_mm_s * 1e-3f, g->velocity_east_mm_s * 1e-3f, g->velocity_down_mm_s * 1e-3f};
        (void)AtlasEkf_AddGnss(&ekf, g->latitude_1e7_deg * 1e-7, g->longitude_1e7_deg * 1e-7, g->height_msl_mm * 1e-3f, vned,
                               g->horizontal_accuracy_mm * 1e-3f, g->vertical_accuracy_mm * 1e-3f, g->speed_accuracy_mm_s * 1e-3f);
    }
    ekf_cycles = DWT->CYCCNT - start;
    if (ekf_cycles > ekf_cycles_max) ekf_cycles_max = ekf_cycles;
    AtlasEkf_GetState(&ekf, &state);
#if ATLAS_FIN_GROUND_TEST
    /* Bench: the real airspeed is 0; pretend to fly at the test airspeed. */
    state.airspeed_m_s = FLIGHT_GROUND_TEST_AIRSPEED_M_S;
    state.airspeed_std_m_s = 0.0f;
    if (AtlasEkf_Aligned(&ekf)) state.valid |= ATLAS_STATE_AIRSPEED;
#endif
}

#if !ATLAS_FIN_GROUND_TEST
/** @brief Step the phase machine from the ADXL375 and barometer (state transitions).
 * @param s Snapshot. @param now_ms Tick. */
static void flight_transitions(const AtlasRtosSnapshot *s, uint32_t now_ms)
{
    const AtlasFlightPhase before = flight.phase;
    AtlasFlightInput in = {0};
    in.adxl_g[0] = s->adxl375.x_g; in.adxl_g[1] = s->adxl375.y_g; in.adxl_g[2] = s->adxl375.z_g;
    in.adxl_ms = s->adxl375.timestamp_ms;
    in.adxl_valid = (s->valid_mask & ATLAS_RTOS_VALID_ADXL375) != 0U && s->adxl375_status == ATLAS_OK;
    in.pressure_pa = s->ms5611.pressure_pa;
    in.baro_ms = s->ms5611.timestamp_ms;
    in.baro_valid = (s->valid_mask & ATLAS_RTOS_VALID_MS5611) != 0U;
    in.now_ms = now_ms;
    const AtlasFlightPhase after = AtlasFlight_Step(&flight, &in);
    if (in.adxl_valid) (void)AtlasFlightEstimator_AddHighG(&estimator, in.adxl_g, in.adxl_ms);
    if (before == ATLAS_FLIGHT_PAD && after != ATLAS_FLIGHT_PAD)
    {
        /* Launch: control needs an EKF aligned on the pad. */
        ekf_ready_at_launch = AtlasEkf_Aligned(&ekf);
        AtlasFlightEstimator_SetMode(&estimator, ATLAS_FEST_GYRO_MAG);
    }
    if (flight.phase >= ATLAS_FLIGHT_CHUTE && !chute_seen) { chute_seen = true; chute_ms = now_ms; }
}
#endif

/** @brief Synthetic active control steps on a scratch copy (200 m/s, 1000 m, spinning and
 * tilted), timed, so the cost of the full control path is measured in every phase. */
static void flight_compute_probe(void)
{
    static AtlasStateEstimate probe;
    if (probe.valid == 0U)
    {
        probe.valid = ATLAS_STATE_ATTITUDE | ATLAS_STATE_BODY_RATES | ATLAS_STATE_AIRSPEED | ATLAS_STATE_ALTITUDE;
        probe.attitude_body_to_enu[0] = 0.7071068f; probe.attitude_body_to_enu[1] = 0.7071068f;
        probe.body_rate_rad_s[0] = 0.05f; probe.body_rate_rad_s[1] = 1.0f; probe.body_rate_rad_s[2] = -0.03f;
        probe.airspeed_m_s = 200.0f;
        probe.altitude_msl_m = 1000.0f;
        probe.airspeed_std_m_s = 1.0f;
        probe.tilt_std_rad = 0.01f;
    }
    const uint32_t start = DWT->CYCCNT;
    for (unsigned i = 0U; i < (unsigned)ATLAS_FIN_COMPUTE_STRESS; ++i)
    {
        stress_fins = fins;
        AtlasFinControl_Step(&stress_fins, &probe, 0.01f, true, &stress_out);
    }
    stress_cycles = DWT->CYCCNT - start;
    if (stress_cycles > stress_cycles_max) stress_cycles_max = stress_cycles;
}

/** @brief Pad fin check: once per boot, FLIGHT_FIN_CHECK_DELAY_MS after all fin PWM channels are
 * enabled, fins 0-3 in turn go to +FLIGHT_FIN_CHECK_DEG for FLIGHT_FIN_CHECK_MS. @param now_ms Tick. */
static void flight_pad_fin_check(uint32_t now_ms)
{
    const uint8_t mask = io_snapshot.pwm_enabled_mask;
    bool all_enabled = true;
    for (unsigned i = 0U; i < FLIGHT_FINS; ++i) all_enabled = all_enabled && (mask & (1U << flight_channel[i])) != 0U;
    float hold[FLIGHT_FINS] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (all_enabled)
    {
        if (fin_check_ms == 0U) fin_check_ms = now_ms | 1U;
        const uint32_t t = now_ms - fin_check_ms;
        fin_check_active = t >= FLIGHT_FIN_CHECK_DELAY_MS && t < FLIGHT_FIN_CHECK_DELAY_MS + FLIGHT_FINS * FLIGHT_FIN_CHECK_MS;
        fin_check_done = t >= FLIGHT_FIN_CHECK_DELAY_MS + FLIGHT_FINS * FLIGHT_FIN_CHECK_MS;
        if (fin_check_active)
        {
            fin_check_fin = (uint8_t)((t - FLIGHT_FIN_CHECK_DELAY_MS) / FLIGHT_FIN_CHECK_MS);
            hold[fin_check_fin] = FLIGHT_FIN_CHECK_DEG;
        }
    }
    AtlasFinControl_Hold(&fins, hold, &fin_out);
}

/** @brief Fin-tab control on the newest IMU sample. Flight image: pad fin check, coast-only
 * control, recovery hold. Ground test: pad fin check, then armed once the EKF has aligned, and
 * control runs continuously. @param now_ms Tick. */
static void flight_control(uint32_t now_ms)
{
    static const float zero[FLIGHT_FINS] = {0.0f, 0.0f, 0.0f, 0.0f};
    flight_compute_probe();
    if (!fins_configured) return;
    if (chute_seen)
    {
        AtlasFinControl_Hold(&fins, zero, &fin_out);
        recovery_signal_off = (uint32_t)(now_ms - chute_ms) >= FLIGHT_RECOVERY_SIGNAL_OFF_MS;
        return;
    }
    if (flight.phase == ATLAS_FLIGHT_PAD && !fin_check_done) { flight_pad_fin_check(now_ms); return; }
    fin_check_active = false;
#if ATLAS_FIN_GROUND_TEST
    ground_armed = ground_armed || AtlasEkf_Aligned(&ekf);
    const bool enable = ATLAS_FLIGHT_ROLL_CONTROL && ground_armed;
#else
    if (flight.phase == ATLAS_FLIGHT_PAD) { AtlasFinControl_Hold(&fins, zero, &fin_out); return; }
    const bool enable = ATLAS_FLIGHT_ROLL_CONTROL && flight.phase == ATLAS_FLIGHT_COAST && ekf_ready_at_launch;
#endif
    if (state.timestamp_us == fin_last_us) return; /* No new IMU sample: keep the last command. */
    const float dt = fin_last_us != 0U ? (float)(uint32_t)(state.timestamp_us - fin_last_us) * 1e-6f : 0.0f;
    fin_last_us = state.timestamp_us;
    const uint32_t start = DWT->CYCCNT;
    AtlasFinControl_Step(&fins, &state, dt, enable, &fin_out);
    control_cycles = DWT->CYCCNT - start;
    if (control_cycles > control_cycles_max) control_cycles_max = control_cycles;
}

/** @brief Configure, enable, update and finally disable the fin-tab PWM channels.
 * @param now_ms Tick. */
static void flight_outputs(uint32_t now_ms)
{
    AtlasIoResult result;
    while (AtlasIo_Receive(&result)) {} /* Sole consumer; results are observed via the snapshot. */
    if (!FLIGHT_OUTPUTS_QUALIFIED || output_signal_off) return;
    uint8_t mask = 0U;
    for (unsigned i = 0U; i < FLIGHT_FINS; ++i) mask |= (uint8_t)(1U << flight_channel[i]);
    AtlasIoCommand cmd;
    memset(&cmd, 0, sizeof(cmd));

    if (recovery_signal_off)
    {
        cmd.type = ATLAS_IO_PWM_DISABLE;
        cmd.arguments.channel_mask = mask;
        if (AtlasIo_Submit(&cmd, NULL) == ATLAS_OK) output_signal_off = true;
        return;
    }
    if (!AtlasIo_GetSnapshot(&io_snapshot) || !AtlasRtos_OutputsPermitted()) return;
    if (!io_snapshot.configured)
    {
        if (output_config_sent && (uint32_t)(now_ms - output_attempt_ms) < 1000U) return;
        cmd.type = ATLAS_IO_CONFIGURE;
        cmd.arguments.configuration.electrical_review_complete = true;
        cmd.arguments.configuration.pwm_allowed_mask = mask;
        for (unsigned i = 0U; i < FLIGHT_FINS; ++i)
            cmd.arguments.configuration.pwm[flight_channel[i]] = flight_pwm[i];
        output_config_sent = AtlasIo_Submit(&cmd, NULL) == ATLAS_OK;
        output_attempt_ms = now_ms;
        return;
    }
    if ((io_snapshot.pwm_enabled_mask & mask) != mask)
    {
        /* Enable at neutral on the pad so the tabs are held through boost; retried after
         * any permission loss (which stops PWM). */
        if ((uint32_t)(now_ms - output_attempt_ms) < 1000U) return;
        cmd.type = ATLAS_IO_PWM_ENABLE;
        cmd.arguments.channel_mask = mask;
        (void)AtlasIo_Submit(&cmd, NULL);
        output_attempt_ms = now_ms;
        return;
    }
    cmd.type = ATLAS_IO_PWM_SET_MULTI;
    cmd.arguments.pwm_multi.channel_mask = mask;
    for (unsigned i = 0U; i < FLIGHT_FINS; ++i)
    {
        const AtlasPwmCalibration *p = &flight_pwm[i];
        uint16_t us = fins_configured ? fin_out.pulse_us[i] : p->neutral_us;
        if (us < p->minimum_us) us = p->minimum_us;
        if (us > p->maximum_us) us = p->maximum_us;
        cmd.arguments.pwm_multi.pulse_us[flight_channel[i]] = us;
    }
    (void)AtlasIo_Submit(&cmd, NULL);
}

/** @brief Radio send callback: split one frame into bounded RFD900x writes.
 * @param context Unused. @param bytes Frame. @param length Bytes. @return Queue status. */
static AtlasStatus flight_radio_send(void *context, const uint8_t *bytes, size_t length)
{
    (void)context;
    AtlasStatus status = ATLAS_OK;
    for (size_t at = 0U; at < length && status == ATLAS_OK; at += FLIGHT_RADIO_CHUNK)
    {
        AtlasRtosCommandRequest r;
        memset(&r, 0, sizeof(r));
        r.type = ATLAS_RTOS_COMMAND_RADIO_WRITE;
        r.arguments.stream.length = (uint16_t)((length - at) < FLIGHT_RADIO_CHUNK ? (length - at) : FLIGHT_RADIO_CHUNK);
        memcpy(r.arguments.stream.bytes, bytes + at, r.arguments.stream.length);
        r.arguments.stream.timeout_ms = ATLAS_RTOS_MAX_STREAM_TX_TIMEOUT_MS;
        status = AtlasRtos_SubmitCommand(&r, 0U, NULL);
    }
    return status;
}

/** @brief Encode a scaled value; INT32_MIN marks unavailable. @param v Value. @param scale Multiplier.
 * @return Signed bits. */
static uint32_t flight_tm(float v, float scale)
{
    const float n = roundf(v * scale);
    return (isfinite(n) && n > -2147483520.0f && n < 2147483520.0f) ? (uint32_t)(int32_t)n : UINT32_C(0x80000000);
}

/** @brief Build one snapshot (radio telemetry and SD log share it). Sensor words keep the bench
 * layout; the BNO085 words (unused, BNO disabled) carry the flight state. The CRC word is left 0.
 * @param s Snapshot. @param now_ms Tick. @param w Result, ATLAS_TM_WORDS words. */
static void flight_snapshot(const AtlasRtosSnapshot *s, uint32_t now_ms, uint32_t *w)
{
    memset(w, 0, ATLAS_TM_WORDS * sizeof(w[0]));
    w[TM_MAGIC] = ATLAS_TM_MAGIC; w[TM_UPTIME] = now_ms; w[TM_VERSION] = FLIGHT_TM_VERSION;
    w[TM_PROFILE] = FLIGHT_TM_PROFILE;
    w[TM_SAMPLE_STATUS] = s->adxl375_status; w[TM_SAMPLE_STATUS + 1] = s->lsm6dsv16b_status;
    w[TM_SAMPLE_STATUS + 2] = s->mmc5983ma_status; w[TM_SAMPLE_STATUS + 3] = s->ms5611_status;
    w[TM_TIME] = s->adxl375.timestamp_ms; w[TM_TIME + 1] = s->lsm6dsv16b.timestamp_ms;
    w[TM_TIME + 2] = s->mmc5983ma.timestamp_ms; w[TM_TIME + 3] = s->ms5611.timestamp_ms;
    w[TM_ADXL] = flight_tm(s->adxl375.x_g, 1000.0f); w[TM_ADXL + 1] = flight_tm(s->adxl375.y_g, 1000.0f);
    w[TM_ADXL + 2] = flight_tm(s->adxl375.z_g, 1000.0f);
    for (unsigned i = 0U; i < 3U; ++i)
    {
        w[TM_LSM_ACCEL + i] = flight_tm(estimator.accel_g[i], 1000.0f);
        w[TM_LSM_GYRO + i] = flight_tm(estimator.gyro_dps[i], 1000.0f);
    }
    w[TM_MMC] = flight_tm(s->mmc5983ma.x_gauss, 100000.0f); w[TM_MMC + 1] = flight_tm(s->mmc5983ma.y_gauss, 100000.0f);
    w[TM_MMC + 2] = flight_tm(s->mmc5983ma.z_gauss, 100000.0f);
    w[TM_BARO_PA] = (uint32_t)s->ms5611.pressure_pa; w[TM_BARO_TEMP] = (uint32_t)s->ms5611.temperature_centi_c;
    /* Flight state in the BNO085 words. */
    w[TM_BNO_COUNT] = (uint32_t)flight.phase; w[TM_BNO_COUNT + 1] = (uint32_t)flight.reason;
    w[TM_BNO_COUNT + 2] = now_ms - flight.phase_since_ms; w[TM_BNO_COUNT + 3] = flight.launch_ms;
    w[TM_BNO_TIME] = flight_tm(flight.altitude_m, 100.0f); w[TM_BNO_TIME + 1] = flight_tm(flight.climb_m_s, 100.0f);
    w[TM_BNO_TIME + 2] = flight_tm(flight.max_altitude_m, 100.0f); w[TM_BNO_TIME + 3] = flight_tm(flight.accel_g, 1000.0f);
    w[TM_BNO_ACCURACY] = (uint32_t)estimator.started | ((uint32_t)AtlasFlightEstimator_Ready(&estimator) << 1U) |
        ((uint32_t)estimator.mode << 2U) | ((uint32_t)ekf_ready_at_launch << 3U) |
        ((uint32_t)fin_out.state << 8U) | ((uint32_t)recovery_signal_off << 16U) |
        ((uint32_t)fin_check_active << 17U) | ((uint32_t)fin_out.saturated << 18U) |
        ((uint32_t)FLIGHT_OUTPUTS_QUALIFIED << 19U) | ((uint32_t)AtlasRtos_OutputsPermitted() << 20U) |
        ((uint32_t)(ATLAS_FLIGHT_ROLL_CONTROL != 0) << 21U) | ((uint32_t)fin_out.rate_limited << 22U) |
        ((uint32_t)fin_out.airspeed_clamped << 23U) | ((uint32_t)fin_out.altitude_clamped << 24U) |
        ((uint32_t)fin_check_done << 25U) | ((uint32_t)(ATLAS_FIN_GROUND_TEST != 0) << 26U) |
        ((uint32_t)ground_armed << 27U) | ((uint32_t)(fin_check_fin & 3U) << 28U) |
        ((uint32_t)fins.config.law.tilt_active << 30U);
    w[TM_BNO_ACCEL] = flight_tm(estimator.axial_velocity_m_s, 100.0f);
    w[TM_BNO_ACCEL + 1] = flight_tm(estimator.adxl_axial_g, 1000.0f);
    w[TM_BNO_ACCEL + 2] = flight_tm(estimator.cos_tilt, 1000.0f);
    /* EKF state and fin-tab control (BNO085 words and the unused ADC millivolt words). */
    for (unsigned i = 0U; i < 3U; ++i)
    {
        w[TM_BNO_GYRO + i] = flight_tm(state.body_rate_rad_s[i] * 57.29578f, 1000.0f);    /* mdeg/s, body X Y Z */
        w[TM_MV + 3U + i] = flight_tm(fin_out.law.requested.moment_n_m[i], 1000.0f);     /* mN m requested */
        w[TM_MV + 6U + i] = flight_tm(fin_out.achieved.moment_n_m[i], 1000.0f);          /* mN m from the CFD */
    }
    w[TM_BNO_MAG] = flight_tm(fin_out.deflection_deg[0], 1000.0f);                       /* mdeg, fin 0 */
    for (unsigned i = 1U; i < FLIGHT_FINS; ++i) w[TM_MV + i - 1U] = flight_tm(fin_out.deflection_deg[i], 1000.0f);
    w[TM_BNO_MAG + 1] = flight_tm(state.airspeed_m_s, 100.0f);                            /* cm/s */
    w[TM_BNO_MAG + 2] = flight_tm(state.altitude_msl_m, 10.0f);                           /* dm MSL */
    for (unsigned i = 0U; i < 4U; ++i)
        w[TM_BNO_Q + i] = flight_tm(AtlasEkf_Aligned(&ekf) ? state.attitude_body_to_enu[i] : NAN, 1000000.0f);
    const float tilt_dd = fminf(state.tilt_std_rad * 572.9578f, 255.0f), speed_cm = fminf(state.airspeed_std_m_s * 100.0f, 65535.0f);
    w[TM_MV + 9] = (uint32_t)ekf.aligned | ((uint32_t)ekf.still << 1U) | ((uint32_t)ekf.baro_used << 2U) |
        ((uint32_t)ekf.gnss_used << 3U) | ((uint32_t)ekf.mag_used << 4U) | ((uint32_t)ekf.clipped << 5U) |
        ((uint32_t)((state.valid & ATLAS_STATE_HEADING) != 0U) << 6U) | ((uint32_t)tilt_dd << 8U) | ((uint32_t)speed_cm << 16U);
    w[TM_INIT + 11] = flight_tm(fin_out.law.disturbance_rad_s2[1], 1000.0f);               /* mrad/s^2, roll ESO */
    w[TM_ATTEMPTED] = ekf_cycles_max;
    w[TM_GNSS_DROPPED] = flight_tm(state.velocity_enu_m_s[2], 100.0f);                     /* cm/s up */
    w[TM_PPS_COUNT] = control_cycles; w[TM_PPS_US] = control_cycles_max;                   /* CPU cycles, 480 MHz */
    w[TM_GNSS_CRC] = stress_cycles; w[TM_GNSS_UART] = stress_cycles_max;
    const AtlasGnssNavPvt *g = &s->gnss_nav_pvt;
    w[TM_GNSS_TIME] = g->received_at_ms;
    w[TM_GNSS_FIX] = g->fix_type | ((uint32_t)g->flags << 8U) | ((uint32_t)g->satellites_used << 16U);
    w[TM_LAT] = (uint32_t)g->latitude_1e7_deg; w[TM_LON] = (uint32_t)g->longitude_1e7_deg;
    w[TM_ALT] = (uint32_t)g->height_msl_mm; w[TM_HACC] = g->horizontal_accuracy_mm; w[TM_TOW] = g->time_of_week_ms;
    /* Calibration status for the ground: launch only once CAL_READY is set. */
    const AtlasFlightEstimatorConfig *ec = &estimator.config;
    float progress = estimator.bias_still_s / ec->bias_ready_s;
    if (progress > 1.0f) progress = 1.0f;
    uint32_t cal = (estimator.started ? CAL_STARTED : 0U) |
        ((estimator.started && !FusionAhrsGetFlags(&estimator.ahrs).startup) ? CAL_CONVERGED : 0U) |
        (estimator.bias_still_s >= ec->bias_ready_s ? CAL_BIAS_DONE : 0U) |
        (AtlasFlightEstimator_Ready(&estimator) ? CAL_READY : 0U) | (estimator.still ? CAL_STILL : 0U);
    cal |= (uint32_t)(progress * 100.0f) << 8U;
    w[TM_BNO_IO] = cal;
    w[TM_BNO_PROTOCOL] = (uint32_t)(estimator.bias_still_s * 1000.0f);
    /* Supervision: why outputs are blocked, error counters and the hook's timing margin. */
    if (AtlasRtos_GetHealth(&rtos_health, 0U))
    {
        w[TM_FAULT] = (uint32_t)rtos_health.fault | ((uint32_t)rtos_health.output_block << 8U);
        w[TM_ERRORS] = rtos_health.sampling_errors; w[TM_ERRORS + 1] = rtos_health.service_errors;
        w[TM_ERRORS + 2] = rtos_health.io_deadline_misses; w[TM_ERRORS + 3] = rtos_health.application_deadline_misses;
    }
    w[TM_COUNT] = step_us; w[TM_COUNT + 1] = step_max_us;
    w[TM_COUNT + 2] = estimator.samples; w[TM_COUNT + 3] = estimator.mag_used;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        w[TM_INIT + i] = flight_tm(estimator.adxl_pad_g[i], 1000.0f);     /* ADXL375 pad mean (mg) */
        w[TM_INIT + 3U + i] = flight_tm(estimator.pad_up_imu[i], 1000.0f); /* nose in IMU axes */
    }
    w[TM_INIT + 6] = estimator.accel_saturated;
    w[TM_INIT + 7] = (uint32_t)(estimator.pad_still_s * 1000.0f);
    w[TM_INIT + 8] = ekf.aligned ? 1U : 0U;
    w[TM_INIT + 9] = flight.apogee_ms;
    w[TM_INIT + 10] = ATLAS_FIN_COMPUTE_STRESS;
    w[TM_STABILIZATION] = estimator.gaps;
    for (unsigned i = 0U; i < 3U; ++i) w[TM_UP + i] = flight_tm(ekf.bg[i] * 57.29578f, 1000.0f); /* EKF gyro bias, mdeg/s */
    for (unsigned i = 0U; i < 4U; ++i)
        w[TM_PWM + i] = io_snapshot.commanded_pwm_us[2U * i] | ((uint32_t)io_snapshot.commanded_pwm_us[2U * i + 1U] << 16U);
    w[TM_GPIO] = (uint32_t)io_snapshot.pwm_enabled_mask << 17U;
    w[TM_TX_PACKETS] = telemetry.view.stats.tx_packets;
    /* SD log status: card/mounted/logging bits and file number; records written, failed, dropped. */
    w[TM_SD] = (uint32_t)log_health.card_detected | ((uint32_t)log_health.mounted << 1U) |
        ((uint32_t)(flight_log.state == FLIGHT_LOG_RUN) << 2U) | ((uint32_t)flight_log.file << 16U);
    w[TM_SD_ERRORS] = flight_log.written; w[TM_SERVICE] = flight_log.failed; w[TM_STARTUP] = flight_log.dropped;
}

/** @brief Start the next radio telemetry snapshot. @param s Snapshot. @param now_ms Tick. */
static void flight_telemetry_begin(const AtlasRtosSnapshot *s, uint32_t now_ms)
{
    flight_snapshot(s, now_ms, snapshot_words);
    (void)AtlasTelemetry_Begin(&telemetry, snapshot_words, now_ms);
}

/** @brief Submit a mount request when the card is present but not mounted (at most once per
 * FLIGHT_LOG_RETRY_MS). @param now_ms Tick. */
static void flight_log_mount(uint32_t now_ms)
{
    if (!log_health.card_detected || (uint32_t)(now_ms - flight_log.mount_ms) < FLIGHT_LOG_RETRY_MS) return;
    memset(&log_request, 0, sizeof(log_request));
    log_request.operation = ATLAS_STORAGE_MOUNT;
    if (AtlasStorage_Submit(&log_request, NULL) == ATLAS_OK) ++flight_log.outstanding;
    flight_log.mount_ms = now_ms;
}

/** @brief SD flight log: find the first unused FLTnnnn.BIN, then append one CRC-checked 512-byte
 * snapshot (the radio format) every FLIGHT_LOG_PERIOD_MS. Never waits: a missing, full or slow
 * card only drops records, and the storage owner runs below every flight task.
 * @param s Snapshot. @param now_ms Tick. */
static void flight_log_step(const AtlasRtosSnapshot *s, uint32_t now_ms)
{
    (void)AtlasStorage_GetHealth(&log_health);
    while (AtlasStorage_Receive(&log_result)) /* Sole consumer in the flight image. */
    {
        if (flight_log.outstanding != 0U) --flight_log.outstanding;
        if (log_result.operation == ATLAS_STORAGE_APPEND)
        {
            if (log_result.status == ATLAS_OK) ++flight_log.written; else ++flight_log.failed;
        }
        else if (log_result.operation == ATLAS_STORAGE_READ && flight_log.state == FLIGHT_LOG_FIND)
        {
            if (log_result.status == ATLAS_OK && flight_log.file < FLIGHT_LOG_MAX_FILE) ++flight_log.file;
            else if (log_result.status == ATLAS_OK || log_result.filesystem_result == (uint8_t)FR_NO_FILE)
                flight_log.state = FLIGHT_LOG_RUN; /* Unused name found (or the last one, appended). */
        }
    }
    if (!log_health.mounted) flight_log_mount(now_ms);
    if (flight_log.state == FLIGHT_LOG_FIND)
    {
        /* One probe at a time: a READ of FLTnnnn.BIN that fails with "no file" picks that name. */
        if (flight_log.outstanding != 0U || !log_health.mounted) return;
        memset(&log_request, 0, sizeof(log_request));
        log_request.operation = ATLAS_STORAGE_READ;
        flight_log_name(log_request.filename, flight_log.file);
        log_request.length = 1U;
        if (AtlasStorage_Submit(&log_request, NULL) == ATLAS_OK) ++flight_log.outstanding;
        return;
    }
    if ((uint32_t)(now_ms - flight_log.due_ms) < FLIGHT_LOG_PERIOD_MS) return;
    flight_log.due_ms = now_ms;
    if (!log_health.mounted) { ++flight_log.dropped; return; }
    flight_snapshot(s, now_ms, snapshot_words);
    memset(&log_request, 0, sizeof(log_request));
    log_request.operation = ATLAS_STORAGE_APPEND;
    flight_log_name(log_request.filename, flight_log.file);
    log_request.length = ATLAS_STORAGE_DATA_CAPACITY;
    memcpy(log_request.data, snapshot_words, 4U * TM_CRC); /* Little-endian words, as on the radio. */
    const uint32_t crc = AtlasTelemetry_Crc(log_request.data, 4U * TM_CRC);
    memcpy(log_request.data + 4U * TM_CRC, &crc, sizeof(crc));
    if (AtlasStorage_Submit(&log_request, NULL) == ATLAS_OK) ++flight_log.outstanding; else ++flight_log.dropped;
}

/** @brief Drain the radio and send the next telemetry packet when due.
 * @param s Snapshot. @param now_ms Tick. */
static void flight_telemetry(const AtlasRtosSnapshot *s, uint32_t now_ms)
{
    uint8_t rx[64];
    size_t n;
    while ((n = AtlasRtos_ReadRadio(rx, sizeof(rx), 0U)) != 0U) AtlasTelemetry_Feed(&telemetry, rx, n, now_ms);
    if (s->radio_command_mode) return;
    if (AtlasTelemetry_Due(&telemetry, now_ms)) flight_telemetry_begin(s, now_ms);
    AtlasTelemetry_Service(&telemetry, now_ms, flight_radio_send, NULL);
}

/** @brief LANDED heartbeat for recovery: one beep every FLIGHT_BEEP_PERIOD_MS. A full command
 * queue just retries on the next step. @param now_ms Tick. */
static void flight_buzzer(uint32_t now_ms)
{
    if (flight.phase != ATLAS_FLIGHT_LANDED || (uint32_t)(now_ms - beep_ms) < FLIGHT_BEEP_PERIOD_MS) return;
    AtlasRtosCommandRequest r;
    memset(&r, 0, sizeof(r));
    r.type = ATLAS_RTOS_COMMAND_BUZZER_BEEP;
    r.arguments.buzzer.frequency_hz = ATLAS_BUZZER_RESONANT_FREQUENCY_HZ;
    r.arguments.buzzer.duration_ms = FLIGHT_BEEP_MS;
    if (AtlasRtos_SubmitCommand(&r, 0U, NULL) == ATLAS_OK) beep_ms = now_ms;
}

/** @brief 100 Hz flight application. @param snapshot Coherent sensor snapshot. @param now_ms Tick. */
void AtlasRtos_ApplicationStep(const AtlasRtosSnapshot *snapshot, uint32_t now_ms)
{
    const uint32_t start_us = AtlasTime_NowUs();
    if (!flight_started) flight_start(now_ms);
    flight_estimate(snapshot);
#if !ATLAS_FIN_GROUND_TEST
    flight_transitions(snapshot, now_ms); /* Ground test: no flight stages (phase stays PAD). */
#endif
    flight_control(now_ms);
    flight_outputs(now_ms);
    flight_buzzer(now_ms);
    flight_log_step(snapshot, now_ms);
    if (telemetry_ready) flight_telemetry(snapshot, now_ms);
    step_us = AtlasTime_NowUs() - start_us;
    if (step_us > step_max_us) step_max_us = step_us;
}
#endif
