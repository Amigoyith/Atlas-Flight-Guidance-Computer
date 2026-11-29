# Ground test

Every check to pass before the flight image goes on the pad, in order. Each step says which program or firmware image to use, what to do, and what counts as a pass. Write results in the [results sheet](#results-sheet) at the end.

**Safety for every step:** pyro loads disconnected, J5 open, nothing in the fin-tab path when servos are powered.

## 1. Computer-only tests (no board)

Run on the laptop from the repository folder, in PowerShell:

```powershell
$b="$env:LOCALAPPDATA\stm32cube\bundles"
$env:PATH="$b\cmake\4.3.1+st.1\bin;$b\ninja\1.13.2+st.1\bin;$b\gnu-tools-for-stm32\14.3.1+st.2\bin;$env:PATH"
powershell -NoProfile -ExecutionPolicy Bypass -File Tests\host\run_tests.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File Tests\bringup\run_bringup_tests.ps1
cmake --build --preset Release
cmake --build --preset ServoBench
```

The host tests need a `gcc` on `PATH`. The bring-up tests need the dashboard's `.venv` (run `Start Atlas Dashboard.cmd --check` once).

| Check | Pass |
|---|---|
| 1.1 Host tests | Ends with `Flight FSM tests passed`, `Flight estimator tests passed` and `fin control tests passed`; every `roll sim` line ends below 0.05 rad/s |
| 1.2 Bring-up tests | Exit without `FAIL`; includes `PASS remote UI` |
| 1.3 Both firmware builds | No `warning` or `error`; `build/Release/Atlas.hex` and `build/ServoBench/Atlas-ServoBench.hex` have a new time |

## 2. Rocket board on the bench (ServoBench image)

Firmware: ServoBench, flashed from the dashboard (**Start Atlas Dashboard.cmd → Firmware update**). Board mounted in the rocket as it will fly, USB-C to the laptop, battery on.

| Check | How | Pass |
|---|---|---|
| 2.1 Sensors | Dashboard → **Sensors** | ADXL375, LSM6, MMC5983, MS5611 all CURRENT; pressure near local value |
| 2.2 Trim | **Servo workbench** → each channel (PWM 3, 4, 5, 6) → 0° | Each fin tab at 0°, or note the angle where it is |
| 2.3 Range | Same, ±10° on each channel | No binding; the tab moves freely over the full ±10° |

Set any `flight_pwm[]` neutral trim (10 µs per degree) in [`atlas_flight_app.c`](../App/flight/atlas_flight_app.c) and rebuild Release (step 1.3).

## 2b. Pad fin check (choose the flight program)

The flight image checks the tab order and directions itself. Once per boot, 2 s after the four PWM channels are enabled on the pad, **fin 0, 1, 2 and 3 in turn go to +5° for 1.5 s each**, then back to 0°. The dashboard's **Pad fin check** row names the fin and PWM channel moving (`NOW: fin 1 (PWM 8) at +5°`).

1. Flash `build\Release\Atlas.hex` (step 4). Rocket nose-up, all four servos plugged in, battery on, ground station connected.
2. Power on. Stand over the nose and look straight down at the fins.
3. Watch which tab moves and which way its **trailing (bottom) edge** goes.

| Check | Pass | Fix |
|---|---|---|
| Order | The moving tab steps **counterclockwise** around the rocket (seen from above): fin 0, then the next fin counterclockwise, and so on | Reorder `flight_channel[]` in [`atlas_flight_app.c`](../App/flight/atlas_flight_app.c) |
| Direction | Every tab's trailing edge moves **counterclockwise** (seen from above) | Flip that tab's `flight_direction[]` entry (+1 ↔ −1) |

Rebuild and repeat after any fix. If unsure, binding, or not done, fly `build\ReleaseNeutral\Atlas.hex` (`cmake --preset ReleaseNeutral`, `cmake --build --preset ReleaseNeutral`).

**Why counterclockwise:**
- The CFD's positive deflection gives lift toward each fin's +z (x span out, y to the nose, z = x × y), which is a clockwise roll moment seen from above.
- A trailing-edge tab makes that force by moving its trailing edge the opposite way.
- Confirm with the CFD/CAD team that the fit's positive deflection is a trailing-edge deflection toward −z.

**Remote Atlas → Flight state → Flight program** shows which image is on the board.

## 2c. Control bench test (FinGroundTest)

This tests the whole control path on the real board:

- real sensors → EKF → attitude/ADRC control → CFD allocation → servos.

It has **no flight stages**. It is never for flight. Full description: [Fin-tab control](FIN_CONTROL.md#bench-testing-no-flight).

**Easy way:** double-click **Atlas Fin Bench.cmd** in the repository root. Its menu does every step below:

- laptop tests;
- build and flash, asking before any write;
- open the dashboard;
- a guided pass/fail checklist, saved to `bench_results/`;
- SD log to CSV.

The commands below do the same by hand.

**Build and flash:**

```powershell
cmake --preset FinGroundTest
cmake --build --preset FinGroundTest
& "$env:LOCALAPPDATA\stm32cube\bundles\programmer\2.23.0\bin\STM32_Programmer_CLI.exe" -c port=USB1 -d build\FinGroundTest\Atlas.hex -v
```

Use BOOT0 DFU as in step 4. Rocket nose-up and still at power-on: the EKF learns the nose axis from gravity. Servos plugged in, pyro disconnected, J5 open, ground station on **Remote Atlas → Flight state**.

What the image does:

1. Servos stiff at 0°.
2. The pad fin check (2b).
3. Once the EKF has aligned (1 s still), control is **ARMED** and runs continuously.
4. It uses the EKF estimate with a fixed 100 m/s airspeed (the real one is 0), and pitch/yaw active.
5. The observer's disturbance cancellation is off, because the tabs cannot move the rocket without air. The tabs therefore follow the current rate and tilt, they do not integrate.

| # | Step | Pass |
|---|---|---|
| 1 | Power on, keep still | **Flight program** `GROUND TEST · … not armed yet`; **EKF** row reaches `aligned` |
| 2 | Pad fin check | As in 2b |
| 3 | Wait, still | `control ARMED`; **Fin tabs** `ACTIVE`, all within ±0.3°; **EKF** tilt σ under 2° |
| 4 | Turn the rocket slowly **counterclockwise** (from above) about its long axis | **Body rates** roll positive; all four tabs positive and equal, trailing edges moving the same way as the turn; size as in the table |
| 5 | Turn it **clockwise** | Roll rate negative; all four tabs negative |
| 6 | Stop turning, hold upright | Tabs back to 0° |
| 7 | Tip the nose about 2° toward **fin 1**, hold | **Fin 0 and fin 2** deflect in opposite directions, about 5°; fins 1 and 3 stay near 0 |
| 8 | Tip toward **fin 0** | Now **fins 1 and 3** deflect in opposite directions; fins 0 and 2 near 0 |
| 9 | **Moment requested / from CFD** while turning steadily | The two agree unless **SATURATED** |
| 10 | **Control compute** row | Step, probe and EKF worst all far below 10000 µs |

Expected deflection (same numbers as the host test prints):

| Turn rate | 10 °/s | 30 °/s | 60 °/s | 90 °/s | 180 °/s |
|---|---|---|---|---|---|
| All four tabs | 1.1° | 3.5° | 7.9° | 10° (limit) | 10° (limit) |

| Nose tipped toward fin 1 | 1° | 2° | 5° |
|---|---|---|---|
| Fin 0 / fin 2 | −2.2° / +2.2° | −4.9° / +4.8° | −10° / +10° |

**If something is wrong:**

| Symptom | Cause | Fix |
|---|---|---|
| Step 4: all four tabs move the wrong way, but 2b was right | Roll-rate sign (gyro or mounting) | Stop and report; do not flip servos |
| Step 7 moves fins 1 and 3 instead of 0 and 2 | `flight_fin0_axis_imu` points at the wrong fin | Set it to the IMU axis pointing at fin 0 and rebuild |
| Step 7: the pair moves the other way round | Fin order is mirrored | Recheck 2b order |
| Tabs creep at rest | The EKF aligned while the rocket moved | Power-cycle and keep still for the first seconds |

For a compute stress test, flash preset `ComputeStress` (100 control steps per 10 ms). Probe and step worst must stay under 10000 µs, with no late 100 Hz cycles in the errors row.

## 3. Radio link (still on the bench image)

Second Atlas board as the ground station on the laptop's USB; both RFD900x radios on J9; rocket board on battery.

| Check | How | Pass |
|---|---|---|
| 3.1 Link | Dashboard → **Communications → Connect & monitor → Test round trip** | "Connected" |
| 3.2 Remote data | Dashboard → **Remote Atlas** | "Receiving · remote Atlas"; loss under 5 % |
| 3.3 Range | Carry the rocket board 300 m or more away, line of sight | Snapshots keep arriving; note the loss % |

## 4. Flight image on the bench

Flash `build/Release/Atlas.hex` over factory DFU: hold BOOT0 high, plug USB, then

```powershell
& "$env:LOCALAPPDATA\stm32cube\bundles\programmer\2.23.0\bin\STM32_Programmer_CLI.exe" -c port=USB1 -d build\Release\Atlas.hex -v
```

Release BOOT0 and power-cycle. The flight image has no USB dashboard; watch it through the ground board: **Remote Atlas → Flight state**.

| Check | How | Pass |
|---|---|---|
| 4.1 Version | Remote Atlas source line | `2.4.0 · Flight` |
| 4.2 Calibration | Rocket nose-up, still, after power-on | Phase shows CALIBRATING, then badge **READY TO LAUNCH** within about 5 s |
| 4.3 Moving blocks ready | Pick the rocket up during calibration | Progress stops; "MOVING"; resumes when still |
| 4.4 Pad reading | **ADXL375 pad reading** | 900–1100 mg |
| 4.5 Servos held | After the pad fin check, look at and gently push each tab | All four at 0° and stiff; pulses about 1520 µs on PWM 3 / 4 / 5 / 6; **Pad fin check** row says done |
| 4.6 GPS | Outdoors, clear sky, wait up to 5 min | Flight state **GPS** row shows a position, 6 or more satellites, under ±10 m |
| 4.6a SD log | Card inserted before power-on; watch **SD log** row | `FLTnnnn.BIN`, records rising about 10 per second, 0 failed |
| 4.6b SD without card | Power-cycle with no card | Row says NO CARD; READY TO LAUNCH still shown; insert card, row starts logging within a few seconds |
| 4.7 Errors | Flight state rows | Supervisor fault `none`; error counters not rising; control step worst under 10000 µs |
| 4.8 Power endurance | Leave powered at the pad state for the expected pad wait plus 30 min | Still READY; battery voltage (multimeter) above the servo rail minimum |
| 4.9 Control compute | **Control compute (480 MHz)** row | Probe ×1 worst well under 10000 µs; note the cycles |
| 4.10 Compute stress (bench only) | Flash `build\ComputeStress\Atlas.hex` (`cmake --preset ComputeStress`, `cmake --build --preset ComputeStress`); then reflash Release | Probe ×100 worst and **Control step** worst both under 10000 µs; no late 100 Hz cycles in the error counters. Note probe cycles ÷ 100 = one full CFD control step |

## 5. Phase walk-through (optional, recommended)

Checks BOOST → COAST → DESCENT → LANDED and the buzzer on the real board. It needs a sustained 5 g for 0.1 s, which hand shaking will not produce (on purpose).

1. Put the powered board (battery attached, servos **disconnected**) in a padded box, tied to a 1 m cord. Clear the area.
2. **BOOST:** swing the box in a circle at 1.5 turns per second or faster for a few seconds (about 9 g). Flight state → phase **BOOST**.
3. **COAST:** stop, then drop the box onto a cushion from about 50 cm (0.3 s of free fall). Phase **COAST**.
4. **DESCENT:** leave it still. The barometer sees no descent, so the 60 s backstop gives **DESCENT** (reason "coast timeout 60 s").
5. **LANDED:** about 10 s later, phase **LANDED** (reason "altitude steady 10 s") and the buzzer beeps every 2 s.
6. Apogee row shows a time; power-cycle and confirm the board is back in PAD/CALIBRATING.
7. **Log check:** power off, copy the newest `FLTnnnn.BIN` from the card, run `.venv\Scripts\python.exe tools\bringup\flight_log.py FLTnnnn.BIN`, and open the CSV. The `flight.phase` column shows 0 → 1 → 2 → 3 → 4 with no gaps in `ms` larger than about 200.

The fin tabs may move during COAST here, because the swing makes the speed estimate large; that is why servos stay disconnected.

## 6. Full rehearsal

Everything assembled as for flight, rocket on its stand or rail, ground station at its planned distance. Follow the pad steps in [Flight state machine](FLIGHT_STATE_MACHINE.md#before-the-pad-remaining-items): power on, watch the pad fin check, wait for **READY TO LAUNCH**, check the tabs stiff at 0°, GPS fixed, then power off. Time how long the whole procedure takes.

## Results sheet

| Step | Result (pass / fail / value) | Initials |
|---|---|---|
| 1.1 Host tests | | |
| 1.2 Bring-up tests | | |
| 1.3 Builds | | |
| 2.1 Sensors | | |
| 2.2 Trim: PWM 3 / 4 / 5 / 6 | | |
| 2.3 Range, no binding | | |
| 2b Pad fin check: order CCW, directions PWM 3 / 4 / 5 / 6 (CCW / CW) | | |
| 2b Flight program chosen | | |
| 2c Armed, tabs at rest (°), EKF tilt σ | | |
| 2c Turn CCW / CW: tab signs, deflection at ~30 °/s | | |
| 2c Tilt toward fin 1 / fin 0: which pair moves | | |
| 2c Compute: step / probe / EKF worst (µs) | | |
| 3.1 Link | | |
| 3.2 Remote data, loss % | | |
| 3.3 Range (m), loss % | | |
| 4.1 Version | | |
| 4.2 READY time (s) | | |
| 4.3 Moving blocks ready | | |
| 4.4 Pad reading (mg) | | |
| 4.5 Servos held, pad fin check done | | |
| 4.6 GPS satellites / accuracy | | |
| 4.6a SD log file / records | | |
| 4.6b No-card behaviour | | |
| 4.7 Errors | | |
| 4.8 Endurance (h), battery V before / after | | |
| 4.9 Control compute worst (cycles) | | |
| 4.10 Stress: probe ×100 worst (cycles), control step worst (µs) | | |
| 5 Phase walk-through | | |
| 5.7 Log converts, phases 0–4 | | |
| 6 Rehearsal time | | |
