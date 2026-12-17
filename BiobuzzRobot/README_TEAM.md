# BIOBUZZ 2026-27 robot code — START HERE

This is the whole Android Studio project: the FTC SDK 12.0, Pedro Pathing 3, Panels and Sloth are already set up.
Our code is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.
Every file has comments that explain what it does and why.

## Read in this order

| # | Guide | What you learn |
|---|---|---|
| 1 | [docs/01_SETUP_ANDROID_STUDIO_AND_WIFI.md](docs/01_SETUP_ANDROID_STUDIO_AND_WIFI.md) | Open the project, build it, push code to the robot over Wi-Fi in about 2 s |
| 2 | [docs/00_ARCHITECTURE.md](docs/00_ARCHITECTURE.md) | How the code is organized and how to add a mechanism |
| 3 | [docs/02_PID_AND_PIDF.md](docs/02_PID_AND_PIDF.md) | PID and PIDF: theory, our code, and how to tune the flywheel and turning |
| 4 | [docs/03_LOOKUP_TABLES.md](docs/03_LOOKUP_TABLES.md) | Lookup tables: shooting from any distance and finding the correct values |
| 5 | [docs/04_STATE_MACHINES.md](docs/04_STATE_MACHINES.md) | State machines: the shooter and the auto, and how to write your own |
| 6 | [docs/05_AUTONOMOUS.md](docs/05_AUTONOMOUS.md) | Path following with Pedro, field coordinates, adding auto steps |
| 7 | [docs/06_TUNING_ORDER.md](docs/06_TUNING_ORDER.md) | The tuning checklist, from a new robot to competition-ready |
| 8 | [docs/07_LEARNING_PLAN.md](docs/07_LEARNING_PLAN.md) | A 6-week plan to write this kind of code yourself |

## Driver Hub configuration (names must match exactly)

| Name | Device | Port (from our old code) |
|---|---|---|
| `lfd` | Motor, front left drive | |
| `lba` | Motor, back left drive | |
| `rbd` | Motor, back right drive | |
| `Rfd` | Motor, front right drive (capital R) | |
| `pinpoint` | goBILDA Pinpoint Odometry Computer | I2C bus |
| `shooterLeft` | goBILDA 5202/5203 motor, 6000 rpm (encoder plugged in): **the only flywheel motor for now** | |
| `shooterRight` | *(not used: broken)* second flywheel motor. Turn back on with `RobotConfig.USE_SHOOTER_RIGHT` | |
| `flower` | Servo: flower opener (positions in `subsystems/FlowerOpener.java`) | |
| `intake` | Motor | Expansion Hub, motor port 3 |
| `gate` | Servo (goBILDA 2000-0025-0003) | Expansion Hub, servo port 1 |
| `intake2` | *(optional)* second intake motor | |

Drive and Pinpoint names live in `pedro/Constants.java`. All other names are in `config/RobotConfig.java`.

## OpModes on the Driver Hub

| Name | Type | Use it for |
|---|---|---|
| **TeleOp** | TeleOp | Matches (controls below) |
| **AUTO RED: score** / **AUTO BLUE: score** | Auto | From START 1: shoot the preload, collect + shoot flower 1, collect + shoot flower 2, stop |
| **AUTO RED: park only** / **AUTO BLUE: park only** | Auto | From START 2: drive into the loading zone and stop |
| **BACKUP AUTO: shoot + leave (no Pedro)** | Auto | Works before Foresight is tuned: shoot the preload, then drive off the wall |
| TEST: Hardware Check | Tuning | Every motor, encoder, servo and the odometry, one by one. Run this first |
| TUNE: Flywheel PIDF | Tuning | Flywheel speed control |
| TUNE: Heading PID | Tuning | Turning to aim, and heading hold |
| TUNE: Servo Positions | Tuning | Exact servo numbers (gate open and closed) |
| TUNE: Shot LUT Finder | Tuning | Fill the distance-to-speed table |
| TUNE: Pose Recorder | Tuning | Measure field positions for auto, and check odometry |
| *(web page)* Pedro AutoTune | Tuning | Drivetrain, odometry and path-following tuning at http://192.168.43.1:10158 |

## TeleOp controls

| Button (Xbox / PlayStation) | What it does |
|---|---|
| Left stick | Drive (field-centric) |
| Right stick X | Turn |
| L2 / left trigger | Intake in (harder = faster) |
| R1 / right bumper | Intake out |
| R2 / right trigger | Pre-spin the flywheel to the speed for the current distance |
| **L1 / left bumper** | **AUTO SHOT**: the robot turns to the target and spins up to the speed for this distance, then feeds the balls one by one. You can keep driving. |
| Y / Triangle | Cancel the shot |
| B / Circle (hold) | Manual fire: gate open and feed now |
| A / Cross | Aim assist on/off: the robot keeps facing the target while you drive, and the flywheel stays spun up |
| X / Square (hold) | Drive itself to the nearest shooting spot (only after Foresight is tuned) |
| D-pad up / down | Flywheel speed trim ±25 |
| D-pad left | Target cell: AUTO → 1 → 2 |
| D-pad right (hold 0.6 s) | Re-localize: the robot is on the reset spot |
| Back / Share | Reset heading: the robot faces straight away from you |
| Start / Options | Switch between field-centric and robot-centric |
| Left stick button | Slow mode |
| Right stick button (press the right stick down) | Flower opener open / closed |

Gamepad 2 can also use all the mechanism buttons (L2, R1, R2, L1, Y, B, D-pad, right stick button), so a second driver can run the shooter and the flower opener.

## What still has to be measured on the real robot

The code runs, but these numbers are placeholders until you measure them. Every one is marked `TODO` in the code.

1. **Odometry pod offsets and directions**: `pedro/Constants.java`. Run the Pinpoint Tuner.
2. **Foresight path-following config**: `pedro/Constants.java`. Run the Foresight Tuner. Until then, use BACKUP AUTO.
3. **Flywheel gains**: `subsystems/Flywheel.java`. Use TUNE: Flywheel PIDF.
4. **Heading gains**: `control/HeadingController.java`. Use TUNE: Heading PID.
5. **Gate and flower opener positions**: `subsystems/Gate.java` and `subsystems/FlowerOpener.java`. Use TUNE: Servo Positions.
6. **Shot lookup table**: `subsystems/Targeting.java`. Use TUNE: Shot LUT Finder.
7. **Field positions** (starts, shooting spots, flowers, park, the corner reset spot): `config/FieldConstants.java`. Use TUNE: Pose Recorder. The current values are another team's measurements.

The order matters. See [docs/06_TUNING_ORDER.md](docs/06_TUNING_ORDER.md).

## What changed from the old `MecanumDriveTeleOp.java`

The old file is kept for reference in `archive/` and is not compiled. Everything it did is still here, split into classes you can reuse:

| Old (one 500-line file) | New |
|---|---|
| Wheel mixing written by hand | Pedro `Mecanum` drivetrain, same names and directions |
| Heading hold with a hard-coded gain and sign | `HeadingController` (PID + kS), turn direction checked by the Pinpoint tuner |
| `MecanumShooterControl` / `MecanumShootingSequence` | `Flywheel` (PIDF with battery compensation and 2-encoder check) and `Shooter` (a state machine that feeds one ball at a time) |
| `ShotTable` saved in SharedPreferences | `Targeting` LUT in Java, filled by `TUNE: Shot LUT Finder` |
| Goal saved by touching it with D-pad right | Goal and cells in `FieldConstants`, measured with `TUNE: Pose Recorder` |
| Robot-centric only, no auto | Field-centric, aim assist, auto-drive to a shooting spot, path-following auto and a backup auto |
