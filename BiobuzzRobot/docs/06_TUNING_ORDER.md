# 06 — Tuning order: from a new robot to competition-ready

Most of the time goes into tuning, and the **order** matters: each step depends on the one before it.
Use a **charged battery (> 12.8 V)** for every step. Panels (http://192.168.43.1:8001) lets you change
values live, but **Panels changes are not saved**. Copy good values into the Java file.

| # | What | Tool | Result goes into | Done when |
|---|---|---|---|---|
| 0 | Configuration names | Driver Hub | (README table) | Every OpMode inits without errors |
| 1 | Motors, encoders, servo, odometry signs | `TEST: Hardware Check` (robot on blocks) | `pedro/Constants` (drive), `config/RobotConfig` (others) | Every wheel rolls forward; flywheel velocities positive; push forward → x up, left → y up, turn left → heading up |
| 2 | Drive motor directions | AutoTune → **1. Mecanum Tuner** | `drivetrainConfig` | Paste matches |
| 3 | Odometry pods | AutoTune → **2. Pinpoint Tuner** | `localizerConfig` | Offsets and directions pasted |
| 4 | Odometry check | AutoTune → **4. Tests** (Localization / Odometry), `TUNE: Pose Recorder` | — | Drive a lap, come back to the start: error < 1 in, < 1° |
| 5 | Path following | AutoTune → **3. Foresight Tuner** (4+ tiles of space!) | `foresightConfig` (replace `null`) | 4. Tests → Hold / Line / Curve look good |
| 6 | Gate + flower opener positions | `TUNE: Servo Positions` | `Gate.OPEN / CLOSED`, `FlowerOpener.OPEN / CLOSED` | Opens fully, closes without buzzing |
| 7 | Flywheel | `TUNE: Flywheel PIDF` (docs/02 §5) | `Flywheel.KV/KS/KP/...` | Rise < 1 s, overshoot < 50, recovery < 0.3 s |
| 8 | Turning / aim | `TUNE: Heading PID` (docs/02 §6) | `HeadingController.*` | 90° in < 0.8 s, no overshoot, faces the cell from anywhere |
| 9 | Field positions | `TUNE: Pose Recorder` | `FieldConstants.*` | Cells, starts, shoot spots, pickups and park measured |
| 10 | Shot table | `TUNE: Shot LUT Finder` (docs/03) | `Targeting.LUT_DIST / LUT_VEL` | 3 volleys in a row score at every distance |
| 11 | Feed timing | TeleOp + Panels → `Shooter` | `Shooter.*` | 4 balls in < 2 s, all scoring |
| 12 | Auto | `AUTO RED/BLUE: score` and `park only` (docs/05 §6) | `ScoringAuto.*`, `ParkAuto.*`, `FieldConstants.*` | 10/10 runs, both alliances, no path timeouts |
| 13 | Drivers | TeleOp | `MainTeleOp.*` (expo, turn speed, slow) | Drivers are happy |

## Feed timing (step 11), in Panels → Configurables → Shooter

| Symptom | Change |
|---|---|
| Two balls go in together | Lower `Intake.FEED_POWER`, or lower `SHOT_DIP` so the dip is seen sooner |
| Later balls fall short | Raise `RECOVER_MIN_SEC`, lower `RECOVER_TOLERANCE` (wait for a fuller recovery) |
| Volley too slow | Raise `RECOVER_TOLERANCE`, lower `RECOVER_MAX_SEC` |
| A ball stays inside | Raise `CLEAR_SEC` |
| Stops before all balls are out ("empty after 2") | Raise `NO_BALL_TIMEOUT_SEC` |
| Ball counting unreliable | Set `ONE_BALL_AT_A_TIME = false` (continuous feed for `CONTINUOUS_FEED_SEC`) |
| Waits too long before the first ball | Raise `Flywheel.AT_SPEED_TOLERANCE`, or tune the heading PID |

## When to re-tune

| Something changed | Re-do |
|---|---|
| Robot weight, wheels, drive motors | 5 (Foresight), 8 |
| Odometry pods moved | 3, 4, 5 |
| Flywheel wheel, compression, motors | 7, 10 |
| New field / new event | Spot-check 9 and 2–3 points of 10 |
| New balls | Spot-check 10 |
