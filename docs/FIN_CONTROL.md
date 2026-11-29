# Fin-tab control and state estimation

The rocket steers with **four fin tabs**, one KST X10 servo in each main fin. For the test flight only roll is active: stop the spin in coast. That flight checks two things:

- whether the CFD fin-load equations predict the rocket's response;
- whether the flight computer has the processing time.

The full system is built and tested, so pitch and yaw are a configuration switch:

- a reference **EKF** for state estimation;
- an **attitude controller with ADRC** rate loops;
- **CFD allocation** over all four tabs.

The code lives in [`App/control/`](../App/control/), the "Control Algorithm" folder of the Source of Truth layout. It is pure C11 with no HAL, RTOS or dynamic memory.

## Source of Truth requirements

| Requirement (Source of Truth) | Where it is met |
|---|---|
| Control interprets the current state and compares it with the desired state | [`atlas_attitude_controller.c`](../App/control/atlas_attitude_controller.c): the desired state is the nose along a target direction (vertical by default) with the roll stopped (or held). Errors come from the EKF attitude and body rates |
| Control outputs desired **moments and forces**, not fin angles | `AtlasWrench` (forces and moments, body axes, about the CG). Requested forces are 0, because four tabs cannot command lateral force independently of moment. The achieved forces and moments are computed and logged |
| PID, ADRC or MPC, using masses, moments of inertia and other constants | ADRC rate loops under an attitude loop. Moments = full inertia × commanded acceleration + gyroscopic term ω×(Iω). The vehicle CG position moves the CFD moments to the real CG |
| The CFD equations turn the moments into fin angles | [`atlas_fin_control.c`](../App/control/atlas_fin_control.c): all six CFD loads of every fin, rotated to body axes. The four angles are solved together (weighted least squares, limits) |
| Control Algorithm folder holds the controller, the CFD equations and servo drivers | `App/control/`: control law, CFD model and generated table, allocation and servo pulse map. The PWM hardware stays in the platform's output owner |
| State estimation with EKFs that weight each sensor by its reliability | [`atlas_ekf.c`](../App/control/atlas_ekf.c): 15-state error-state EKF fusing LSM6DSV16B, ADXL375, MS5611, GNSS and (optionally) MMC5983MA, with per-sensor noise and innovation gating |
| State estimation returns Cartesian and polar position, velocity, acceleration | `AtlasStateEstimate` (Cartesian) and `AtlasState_Polar()` |
| Log the requested fin deflections | All four applied deflections, requested and achieved moments, and EKF state go to the SD log and telemetry |
| Servo control is the most important thread | **Not yet:** control runs in the 100 Hz application task, below the sensor I/O task. It measured well within its deadline in tests (see Compute) |
| Command individual servos over LoRa in calibration | **Not yet** in the flight image (USB ServoBench only); this belongs to the LoRa / ground-station work |

## Pipeline

```
LSM6DSV16B 480 Hz ─┐
ADXL375 (boost)  ──┤                 AtlasStateEstimate                AtlasWrench            4 deflections
MS5611 10 Hz     ──┼─► EKF (15 states) ───────────────► attitude + ADRC ───────────► CFD allocation ──────► servo pulses
GNSS (fix)       ──┤   attitude, rates, velocity,      (inertia, roll first)        (all 6 loads × 4 fins,
MMC5983MA (opt.) ──┘   position, airspeed, altitude,                                  real CG, limits, slew)
                       uncertainties                        ▲                                │
                                                            └── moment actually produced ◄───┘ (CFD at the applied angles)
```

Every 10 ms in the flight image ([`atlas_flight_app.c`](../App/flight/atlas_flight_app.c)):

1. Every new IMU sample goes to the EKF, plus each new barometer, GNSS and ADXL375 sample.
2. The EKF estimate goes to `AtlasFinControl_Step()`.
3. The four pulses go to the servos.

Flight Stage Control (the phase machine) only supplies `enable`: coast only.

## Files

| File | Job |
|---|---|
| [`atlas_state_estimate.h`](../App/control/atlas_state_estimate.h) | **The contract** between state estimation and control: fields, frames, units, valid bits, one-sigma uncertainties |
| [`atlas_ekf.h`](../App/control/atlas_ekf.h) / [`.c`](../App/control/atlas_ekf.c) | Reference EKF |
| [`atlas_attitude_controller.h`](../App/control/atlas_attitude_controller.h) / [`.c`](../App/control/atlas_attitude_controller.c) | Control law → desired wrench |
| [`atlas_fin_model.h`](../App/control/atlas_fin_model.h) / [`.c`](../App/control/atlas_fin_model.c) | CFD fin loads, slopes, single-fin roll inverse |
| [`atlas_fin_model_terms.h`](../App/control/atlas_fin_model_terms.h) | CFD polynomials. **Generated** by [`tools/aero/gen_fin_model.py`](../tools/aero/gen_fin_model.py) from [`fin_load_equations.txt`](../tools/aero/fin_load_equations.txt) |
| [`atlas_fin_control.h`](../App/control/atlas_fin_control.h) / [`.c`](../App/control/atlas_fin_control.c) | Gating, four-fin allocation, limits, servo map |

## Axes, signs, fin numbering

These follow the Source of Truth.

- **Body frame:** origin at the centre of the rocket's base. +Y along the body toward the nose, +X along fin 0's span, +Z = X × Y.
- **World frame:** ENU, with the origin at the pad.
- **Positive roll rate:** counterclockwise seen from above.
- **Fin numbering:** fin i sits at 90° × i, **counterclockwise seen from above**, starting at fin 0 (+X). Fin 1 is at −Z, fin 2 at −X, fin 3 at +Z.
- **Positive deflection:** the CFD's sign. It gives lift toward the fin's +z, which is a clockwise roll moment seen from above. A trailing-edge tab then moves its trailing edge counterclockwise seen from above.

## State estimation: the EKF

**State.** The nominal state is:

- attitude (IMU → ENU quaternion);
- velocity and position (ENU);
- gyro bias and accelerometer bias.

The filter runs on the 15-dimensional error state: attitude error, velocity, position, gyro bias, accelerometer bias.

| Sensor | Use |
|---|---|
| LSM6DSV16B, every FIFO sample (480 Hz) | Strapdown propagation. The covariance is propagated every 4 samples |
| ADXL375 (±200 g) | When an LSM6 accelerometer axis clips (±16 g, boost), it supplies the acceleration along the nose, and the accelerometer noise is inflated. Its axes are learned from its pad reading, so no ADXL375 axis map is needed |
| Still on the pad (detected from the IMU) | Zero-velocity and gravity updates: tilt, gyro bias, accelerometer bias |
| MS5611 (10 Hz) | Altitude. Noise is raised from 1.5 m to 30 m above 200 m/s (transonic pressure error) |
| NEO-M9N (each 3D fix) | Position and velocity, with the receiver's own accuracies (floors 2.5 m, 0.3 m/s) |
| MMC5983MA (optional) | Heading. Off until its axis map is verified (`ATLAS_STAB_USE_MAGNETOMETER`) |

Every update is gated at 5σ (chi-square), so a single bad sample is rejected and counted.

**Alignment** happens after 1 s still, nose up:

- tilt from the mean accelerometer;
- gyro bias from the mean gyro;
- pad altitude from the barometer.

The body axes come from the mounting. Body +Y is the measured "up", so the board can be mounted any way round. Body +X is `flight_fin0_axis_imu`, made perpendicular to the nose.

**Rev. 0.1 mounting** (Atlas Sensor Orientation drawing, as used by the built rocket's firmware, `smichaelson/Atlas-Repository` `Core/BOARD.md`):

| Sensor | Native +x / +y / +z point along body | Used here as |
|---|---|---|
| LSM6DSV16B | +Y (nose) / −X / +Z | `flight_fin0_axis_imu` = (0, −1, 0) |
| ADXL375 | −Y / +X / +Z | Learned from the pad reading (no map needed) |
| MMC5983MA | −X / −Y / +Z | EKF map in `flight_estimate()`: IMU = (−m_y, m_x, m_z); magnetometer still off until checked |

Without the magnetometer or GNSS velocity, heading is arbitrary (`heading_std` is large). Roll rate, tilt, velocity, altitude and airspeed do not need it.

**Outputs** (`AtlasStateEstimate`):

- attitude (body → ENU), body rates;
- position, velocity, acceleration (ENU);
- airspeed: |velocity|, assuming no wind;
- altitude MSL;
- uncertainties: tilt, heading, velocity, airspeed and altitude sigmas.

Control refuses to act if a needed field is invalid, or if the airspeed sigma exceeds 30 m/s, or the tilt sigma exceeds 5.7° when attitude is used.

**Host results** (simulated sensors with noise, gyro bias and a board mounted on its side):

| Case | Result |
|---|---|
| Pad, 3.5 s | Nose error < 0.01°, bias removed, altitude within 0.01 m |
| 8 g boost then coast (9 s) | Speed error 0.0 m/s at 89 m/s, altitude 0.2 m, nose 0.1°, roll rate 0.001 rad/s |
| 20 g boost (LSM6 clips, ADXL375 used) | Speed 102.1 vs 102.1 m/s, nose 0.13° |
| Barometer outlier (+1000 m) | Rejected |

## Control law: attitude + ADRC

**Outer loop.** Attitude error → rate command (body axes).

- **Tilt (pitch/yaw):** rate = k_tilt · R'(nose × target), with k_tilt = 1.5 /s and a 0.5 rad/s limit.
- **Roll, two goals:**
  - `ATLAS_ROLL_RATE_ZERO` (default): stop the spin.
  - `ATLAS_ROLL_ANGLE_HOLD`: stop the spin first, then hold the angle where it stopped. The angle is captured once |roll rate| ≤ 0.2 rad/s; after that, rate = k_roll × angle error (k_roll = 2 /s). Capturing only after the stop avoids the wind-back reverse spin. Host test from 1 rev/s: reverse spin 0.03 rad/s, angle held to 0.00°.

**Inner loop, per axis: first-order linear ADRC.**

- The plant is ω̇ = a + f, where a is the angular acceleration the tabs apply and f is everything unknown: aerodynamic damping, fin misalignment, cross-coupling, CFD error.
- An extended state observer (bandwidth ω_o) estimates ω and f. Its input is the acceleration the applied tabs actually produce, according to the CFD. Saturation therefore cannot wind it up.
- The law is a_cmd = ω_c(ω_cmd − ẑ₁) − ẑ₂.
- Bandwidths: roll ω_c = 6 rad/s, ω_o = 20 rad/s; pitch/yaw ω_c = 3 rad/s, ω_o = 12 rad/s.

**Physics.** M = I·a_cmd + ω×(I·ω), using the full inertia: estimates 14 / 0.18 / 14 kg·m² about X / Y / Z (roll 0.18 from the built rocket), **to be measured**. A spinning rocket's gyroscopic coupling would use all the tab authority, so pitch/yaw authority fades out as the roll rate rises from 1 to 2 rad/s: **roll first**.

**Test-flight configuration:** roll active, pitch/yaw inactive. Inactive axes request zero moment, so the allocation keeps the tabs from disturbing them. In practice all four tabs stay equal.

### Why ADRC and not the built rocket's PD

The built rocket's firmware (`smichaelson/Atlas-Repository`, `Control Algorithm/roll.c`) uses one loop on the roll **angle**:

- a = ω_n²·e − 2ζω_n·p + K_i∫e, with ω_n = 12 rad/s, ζ = 0.8 and K_i = 0. The error e is the wrapped roll angle from the pad attitude.
- M = I·a, divided by 4, then the CFD My inverse. All four tabs get the same angle.
- It runs at 960 Hz.

It is not nested: the angle and rate terms act together in one PD. Both designs share the same core: a commanded angular acceleration, times the inertia, through the CFD inverse.

The study [`Tests/host/compare_roll_laws.c`](../Tests/host/compare_roll_laws.c) runs both laws on the same CFD rocket. The conditions are:

- true state;
- a 0.3·I N·m fin-cant torque;
- 5 ms delay;
- 30 ms servo;
- 10° cap;
- 1 rev/s spin at the start of coast.

Results:

| Case | PD 960 Hz: settle / reverse spin | ADRC 100 Hz: settle / reverse spin |
|---|---|---|
| 200 m/s | 0.92 s / **4.8 rad/s** | 0.92 s / 0 |
| 320 m/s | 0.62 s / 3.7 rad/s | 0.90 s / 0 |
| 120 m/s | 3.4 s / 5.8 rad/s | 1.2 s / 0 |
| **80 m/s** | **never: spin grows to 8.4 rad/s** | 2.5 s / 0 |
| Inertia ×2, fins ×0.6, servo 60 ms, delay 20 ms (each alone) | 1.2–1.8 s / 4.6–5.5 rad/s | 0.7–1.6 s / ≤ 0.56 |
| Gyro noise 0.02 rad/s | tabs move 141 °/s RMS at rest | 9 °/s RMS |
| Rate-only PD (K_p = 0) | stops at 0.087 rad/s, never zero (cant torque) | — |
| Inertia ×0.5 **and** fins ×1.4 **and** 60 ms **and** 20 ms | unstable | unstable |

Why:

1. **Angle hold spins the rocket back.** After the spin stops, the PD drives the roll back to the pad angle, up to 180°. This reverse spin is almost as fast as the original. For a stop-roll flight that wastes authority and spoils the CFD validation data. ADRC holds rate zero, or with `ATLAS_ROLL_ANGLE_HOLD` holds the angle where the spin stopped.
2. **The wrapped angle term defeats the PD when authority is short.** While the rocket spins faster than the tabs can stop it in half a turn, the angle error sweeps through ±180°. Its P term, 144 × π, outweighs the rate term, 19 × 6, and changes sign every half turn, so the average stopping moment is about zero. At 80 m/s the PD never stops a 1 rev/s spin.
3. **Something must integrate.** A constant torque (fin cant, misalignment, CFD error) needs integral action. ADRC's observer estimates the torque and cancels it. The PD gets away without K_i only because its angle term acts as the integral of rate. Remove that term and it leaves a steady spin.
4. **Noise.** ADRC filters the gyro through its observer. The PD's rate term feeds the raw gyro to the tabs at a gain of 2ζω_n·I, so every 960 Hz noise sample moves the servos.

Where the PD is better: with plenty of authority (high speed, light rocket, stronger fins) it settles 0.3–0.5 s sooner, and it is simpler. Running it at 960 Hz instead of 100 Hz gains only about 0.1 s.

**Robustness limit (both).** Neither law survives a loop gain 2.8× too high together with 80 ms of servo lag and delay. A softer ADRC (ω_c 4, ω_o 20) removes the overshoot in the single-error cases for about 0.3 s more settling time. Measuring the roll inertia and the servo step response matters more than the choice of law.

## CFD allocation

For each fin, the CFD model gives (Fx, Fy, Fz, Mx, My, Mz) at the current airspeed and altitude, rotated by the fin's azimuth into body axes. The moments are then moved from the CFD CG (0.66 m) to the vehicle CG: M − Δr × F.

**Roll only (test flight): pure differential deflection.** Every tab gets the same CFD angle, so the deflections are equal in size. Opposite fins therefore move in opposite directions in body axes, and every trailing edge turns the same way around the rocket. Each tab makes a quarter of the roll moment (CFD My inverse), and by symmetry the pitch and yaw moments cancel exactly. The host test checks that the four tabs are bit-for-bit equal. The physical direction of each servo is set by `flight_direction[]` (mirrored servo mounting) from the pad fin check.

**Pitch/yaw active:** the four deflections minimise Σ w_k (M_k(d) − M_cmd,k)² + λ|d|², subject to |d| ≤ 10°.

- **Solver:** 3 projected Gauss-Newton steps with analytic CFD slopes, warm-started from the applied angles.
- **Weights:** w_k = 1/I_k, so roll wins when the tabs cannot satisfy every axis.
- **Effort term λ:** pins the one tab pattern that makes no moment at all (fins 0+2 against 1+3) at zero.
- **Then:** a 400 °/s slew limit and the servo map (10 µs/deg, a per-servo sign).

The CFD wrench of the applied angles is fed back to the ADRC observer and logged.

**Servo output and jitter.**

- The pulse width comes from hardware TIM1 with compare preload, so it does not jitter, whichever task writes it.
- All four fin channels are written as one atomic frame: update events are blocked (UDIS) during the writes, so every tab switches at the same 3 ms boundary and the differential pattern is never torn.
- The PWM writes run in the highest-priority outputs task (priority 6). Command-to-pulse latency is 0–5 ms of output-task polling plus 0–3 ms to the frame boundary. At the 6 rad/s roll bandwidth that costs about 3° of phase, and the simulations covered 20 ms of delay.

Results:
- **Pure roll:** four equal tabs.
- **Pitch about X:** fins 0 and 2 in opposite directions, fins 1 and 3 near 0.
- **Achieved vs. requested:** within 2 %.

## Gating

| State | When | Tabs |
|---|---|---|
| OFF | `enable` false (not in coast; not armed) | Slew to 0°, controller reset |
| INVALID_INPUT | A needed estimate field is not valid, or the time step is bad | 0° |
| UNCERTAIN | Airspeed sigma > 30 m/s, or tilt sigma > 5.7° (when attitude is used) | 0° |
| LOW_AIRSPEED | Below 50 m/s (the lowest CFD airspeed) | 0° |
| ACTIVE | Otherwise | Controlled |

Airspeed outside 50–330 m/s and altitude outside 100–1400 m MSL are clamped for the CFD and flagged.

## Closed-loop tests (host)

The rocket simulator (`Tests/host/sim_rocket.c`) uses the CFD loads as the real aerodynamics, with:

- servo lag;
- a fin-cant torque;
- a scalable fin effectiveness, to model CFD error.

| Case | Result |
|---|---|
| True state, 1 rev/s spin, 80–320 m/s, inertia ×0.5 to ×2, servo lag 30–60 ms, fin effect ×0.6 to ×1.4 | Spin stopped (< 0.05 rad/s) within 5 s in every case |
| True state, pitch torque 3 N·m, tilt on | Nose held vertical within 0.5° |
| **Full stack:** simulated sensors → EKF → control → rocket; 2 rev/s spin from boost, fin effect ×0.8 | Spin stopped within 2.5 s of coast |
| Same, tilt on | Roll first, then the nose held within 0.2° against a 1 N·m pitch torque |

The simulator has no passive fin stability, so pitch results are conservative.

## Compute

Every 10 ms the cycle counter (480 MHz) measures:

- the EKF;
- the control step;
- `ATLAS_FIN_COMPUTE_STRESS` synthetic control steps (spinning and tilted, 200 m/s; never drive outputs).

The dashboard's **Control compute** row shows them. Preset `ComputeStress` runs 100 synthetic steps per 10 ms (bench only).

Measured stack: the deepest new call chain is about 600 bytes of the 4 KB application stack.

## Bench testing (no flight)

Build preset `FinGroundTest`. It has **no flight stages**:

1. After the pad fin check and EKF alignment, control is **armed** and runs continuously.
2. It uses the EKF estimate with the airspeed replaced by 100 m/s; the real airspeed is 0.
3. Pitch/yaw is active, so tilting exercises the four-fin allocation.
4. The observer's disturbance cancellation is off, because without air the tabs cannot move the rocket.

Expected deflections (the host test prints the same numbers):

| Turn about the nose, counterclockwise from above | 10 °/s | 30 °/s | 60 °/s | 90 °/s | 180 °/s |
|---|---|---|---|---|---|
| All four tabs | +1.1° | +3.5° | +7.9° | +10° (limit) | +10° (limit) |

| Nose tipped toward fin 1 | 1° | 2° | 5° |
|---|---|---|---|
| Fin 0 / fin 2 | −2.2° / +2.2° | −4.9° / +4.8° | −10° / +10° |
| Fins 1 and 3 | about 0 | about 0 | about 0 |

The step-by-step procedure and results sheet are in [Ground test](GROUND_TEST.md#2c-control-bench-test-fingroundtest).

## Telemetry and SD log (version 2.4.0)

| Word | Content |
|---|---|
| `TM_BNO_ACCURACY` | Bits 3 EKF aligned at launch; 8–15 control state (0–5); 16 PWM off; 17 pad fin check now; 18 saturated; 21 roll control built; 22 rate limited; 23/24 airspeed/altitude outside CFD; 25 pad fin check done; 26 ground-test image; 27 armed; 28–29 fin being checked; 30 pitch/yaw active |
| `TM_BNO_GYRO` +0..2 | Body rates X, Y (roll), Z (mdeg/s) |
| `TM_BNO_MAG` +0..2 | Fin 0 deflection (mdeg), airspeed (cm/s), altitude MSL (dm) |
| `TM_MV` +0..2 | Fin 1–3 deflections (mdeg) |
| `TM_MV` +3..5, +6..8 | Requested moment and CFD moment of the applied tabs, X / Y / Z (mN·m) |
| `TM_MV` +9 | EKF status: aligned, still, baro, GNSS, mag, accel clipped, heading (bits 0–6); tilt sigma in 0.1° (bits 8–15); airspeed sigma in cm/s (bits 16–31) |
| `TM_BNO_Q` +0..3 | EKF attitude body → ENU (×10⁶) |
| `TM_INIT` +8, +10, +11 | EKF aligned; compute probe count; roll disturbance estimate (mrad/s²) |
| `TM_UP` +0..2 | EKF gyro bias (mdeg/s) |
| `TM_ATTEMPTED`, `TM_GNSS_DROPPED` | EKF worst cycles per 10 ms; EKF vertical velocity (cm/s) |
| `TM_PPS_COUNT`, `TM_PPS_US`, `TM_GNSS_CRC`, `TM_GNSS_UART` | Control step cycles (last, worst); probe cycles (last, worst) |

**CFD validation after flight.** From the SD log, compare:
- the measured roll acceleration × I_roll;
- the CFD roll moment of the applied tabs, plus the ADRC disturbance estimate.

A consistent ratio other than 1 means the inertia or the fit is off.

## Before flight

| Item | Where |
|---|---|
| Inertia (X, Y, Z) | `inertia_kg_m2` in [`atlas_attitude_controller.c`](../App/control/atlas_attitude_controller.c) |
| CG height above the base | `cg_y_m` in [`atlas_fin_control.c`](../App/control/atlas_fin_control.c) (CFD assumed 0.66 m) |
| Tab order and directions | Pad fin check → `flight_channel[]` and `flight_direction[]` in [`atlas_flight_app.c`](../App/flight/atlas_flight_app.c) |
| IMU axis toward fin 0 | `flight_fin0_axis_imu` (matters for pitch/yaw only); confirmed by the tilt bench check |
| Trim | `flight_pwm[]` neutral, 10 µs per degree |
| Launch rail angle | The EKF takes the pad "up" as the nose axis, so a rail tilt becomes a mounting error of the same angle |

## Not done yet

- Servo control as its own highest-priority task.
- Servo commands over LoRa.
- Magnetometer axis map (heading).
- Wind (airspeed = ground speed).
- Hardware validation of the EKF.

The older Fusion estimator still runs for the legacy calibration and display words.
