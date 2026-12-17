# 07 — Learning plan: write this kind of code yourself

The advice from the experienced coder on another team, as a plan:
1. Learn **PID / PIDF**. It's everywhere: auto-aim, autonomous, flywheel speed.
2. Learn **lookup tables**: how to make one and how to find the correct values.
3. Learn **how to push code over Wi-Fi**.
4. Learn **state machines**.
5. Watch **Brogan Pratt (Coach Pratt)** videos and learn to write code yourself. Using AI is fine, but you
   have to understand and be able to change every line.
6. Expect most of the season's time to go into **tuning**: flywheel velocity, servo positions, and above all PID.

This project is built so each point has a real example in our code. Do the weeks in order. Each week ends
with something you change on the robot yourself.

| Week | Learn | Read in our code | Do it yourself |
|---|---|---|---|
| 1 | Java basics for FTC: classes, `static`, enums, `switch`, the OpMode lifecycle | `RobotOpMode`, `Intake`, `Gate` | Push code over Wi-Fi (docs/01). Change `Intake.COLLECT_POWER` and test. Add a telemetry line |
| 2 | Hardware + bulk reads, gamepad edges | `HardwareCheck`, `GamepadEx`, `Hubs` | Run Hardware Check. Write a small OpMode that toggles the gate with A (use `pressed()`) |
| 3 | **PID / PIDF** | `PIDFController`, `Flywheel`, docs/02 | Tune the flywheel with the tuner and Panels graphs. Explain each of P, I, D and F to a teammate in one sentence |
| 4 | **State machines** | `Shooter`, `ScoringAuto`, docs/04 | Exercise 1 or 2 in docs/04 (jam detector / rumble when ready) |
| 5 | Odometry + **path following** | `DriveBase`, `FieldConstants`, `AutoBase`, docs/05 | AutoTune. Measure 3 field positions with Pose Recorder. Change the auto: add a "wait for partner" step |
| 6 | **Lookup tables** + putting it together | `LookupTable`, `Targeting`, docs/03 | Fill the shot LUT with the LUT Finder. Run the full auto 10 times |

## How to use AI (Claude, etc.) without stopping your own learning
- **Ask "why", not only "write".** "Why does the flywheel need feedforward?" teaches you more than "write me a flywheel".
- **Write first, then ask for a review.** Try it yourself for 20 minutes, then ask "what's wrong with this?"
- **Never paste code you can't explain.** If you can't say what each line does, ask until you can, or don't use it.
- **Give the AI context:** the file, what the robot did, and what you expected. "It doesn't work" gets bad answers.
- **Test every change on the robot**, one change at a time. AI code compiles more often than it works.

## Resources
- **Coach Pratt (Brogan Pratt), "Learn Java for FTC"** on YouTube: Java basics, OpModes, PIDF tuning for Pedro Pathing.
- **Game Manual 0 (gm0)**: https://gm0.org: software concepts, control loops, odometry, bulk reads.
- **CTRL ALT FTC**: https://www.ctrlaltftc.com: PID, feedforward, filters, motion profiles.
- **Pedro Pathing docs**: https://pedropathing.com/docs and the visualizer at https://visualizer.pedropathing.com
- **FTC Docs**: https://ftc-docs.firstinspires.org: Android Studio, Driver Hub configuration, SDK samples.
- **SDK samples**: `FtcRobotController/src/main/java/.../external/samples/` (e.g. `ConceptMotorBulkRead`,
  `SensorGoBildaPinpoint`, `ConceptGamepadRumble`).

---

### Кратко по-русски
1. **PID/PIDF**: `control/PIDFController.java` и docs/02. Тюнинг маховика: `TUNE: Flywheel PIDF`; поворота: `TUNE: Heading PID`.
2. **Lookup table**: `control/LookupTable.java`, docs/03. Значения ищем в `TUNE: Shot LUT Finder`.
3. **Заливка кода по Wi-Fi**: docs/01 (`adb connect 192.168.43.1:5555` или Sloth `deploySloth` примерно за 2 с).
4. **State machine**: `subsystems/Shooter.java` и `opmodes/auto/ScoringAuto.java`, docs/04.
5. Смотри видео Coach Pratt и пиши код сам. ИИ используй для объяснений и ревью, а не вместо понимания.
6. Порядок тюнинга: docs/06. Батарея выше 12.8 В, значения из Panels сразу переносить в Java.
