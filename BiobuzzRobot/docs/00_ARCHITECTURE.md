# 00 — How the code is organized

## The folders

```
teamcode/
├── config/            WHERE things are
│   ├── RobotConfig        hardware names + motor directions (mechanisms)
│   └── FieldConstants     every field position (red side; blue is mirrored automatically)
├── control/           the MATH (no hardware) — the expert's "learn this" list lives here
│   ├── PIDFController     PID + feedforward, used everywhere
│   ├── HeadingController  PID for turning (aim + heading hold)
│   └── LookupTable        distance -> flywheel speed, with interpolation
├── subsystems/        one class per MECHANISM
│   ├── Subsystem          the interface they all follow: update() / stop() / addTelemetry()
│   ├── DriveBase          mecanum + Pinpoint odometry + Pedro follower
│   ├── Flywheel           2 motors, our own PIDF, battery compensation
│   ├── Intake             roller motor(s)
│   ├── Gate               servo
│   ├── Targeting          which cell, aim heading, distance, LUT speed (math only)
│   └── Shooter            STATE MACHINE that runs Flywheel + Gate + Intake together
├── robot/
│   └── Robot              builds every subsystem once; read() / write()
├── opmodes/           what shows up on the Driver Hub
│   ├── RobotOpMode        base class: read -> your code -> write, every loop
│   ├── teleop/MainTeleOp
│   ├── auto/              ScoringAuto + ParkAuto (Pedro paths, one OpMode per alliance), BackupAuto (no Pedro), AutoBase, AutoMenu
│   └── tuning/            HardwareCheck, FlywheelTuner, HeadingTuner, ServoTuner, ShotLutFinder, PoseRecorder
├── util/              small helpers (GamepadEx, Alliance, PoseStorage, Hubs, Battery, Graphs, ...)
└── pedro/             Pedro Pathing config (Constants) + AutoTune (Tuning, procedures/)
```

## The 3 rules that make it scalable

**1. OpModes say WHAT, subsystems decide HOW.**
TeleOp says `robot.shooter.requestShot()`. It does not know there are two motors, a servo and a PIDF
behind that. If you change the gate to a different servo, you change `Gate.java`, and the TeleOp,
both autos and the tuners all keep working.

**2. Every loop is READ → DECIDE → WRITE.** (`RobotOpMode.loop()`)
```
robot.read();    // clear the bulk cache, battery, odometry, targeting math
onLoop();        // YOUR code: gamepads or the auto state machine give commands
robot.write();   // shooter state machine -> flywheel PIDF, gate, intake powers
```
Every decision in a loop sees the same fresh sensor data, and each motor gets one command per loop.

**3. Tunable numbers are `public static` in the class that uses them, and the class is `@Configurable`.**
That makes them editable live in Panels (http://192.168.43.1:8001) without redeploying.
When a value works, copy it into the Java file, because Panels changes are lost when the app restarts.

## How to add a new mechanism (example: a hood servo)

1. `config/RobotConfig.java`: add `public static final String HOOD = "hood";`
2. Create `subsystems/Hood.java`:
   ```java
   @Configurable
   public class Hood implements Subsystem {
       public static double LOW = 0.2, HIGH = 0.7;     // tune with TUNE: Servo Positions
       private final Servo servo;
       private double position = LOW;
       public Hood(HardwareMap hw) { servo = hw.tryGet(Servo.class, RobotConfig.HOOD); }
       public void set(double p) { position = p; }
       @Override public void update() { if (servo != null) servo.setPosition(position); }
       @Override public void stop() { }
       @Override public void addTelemetry(Telemetry t) { t.addData("Hood", "%.2f", position); }
   }
   ```
3. `robot/Robot.java`: add the field `public final Hood hood;`, create it in the constructor
   (`hood = new Hood(hardwareMap);`), and call `hood.update()` in `write()`, `hood.stop()` in
   `stop()`, and `hood.addTelemetry(t)` in `addTelemetry()`.
4. Use it: in TeleOp, `robot.hood.set(Hood.HIGH);`. If the hood angle should depend on distance,
   add a second lookup table in `Targeting` (`LUT_HOOD`) and set it there. That is a two-dimensional
   shot: speed + angle from distance.

## Coding rules for the team

- **No `sleep()` and no `while` loops that wait in `loop()`.** Use a state machine (docs/04).
- **Never call `setPower` on a motor from an OpMode.** Go through a subsystem.
- **Field positions are written once, for RED,** in `FieldConstants`. Never write a separate blue copy.
- **Units:** inches and radians in code (Pedro), degrees only in constants that people edit. Flywheel speed in ticks/s.
- **Comment the WHY, not the WHAT.** `// stop NOW so the next ball doesn't roll in` is useful. `// set power to 0` is not.
- **Commit to git after every working session** with a message that says what changed and what was tested.

## Ideas for later upgrades (the structure is ready for them)

- **Vision aiming:** SDK 12.0 has BIOBUZZ AprilTag *clusters* whose origin is the center of the cell opening.
  A `Camera` subsystem could correct `Targeting.aimHeading()` with the tag's bearing. The tags move when
  the hive tips, so use them for aiming, not for field localization.
- **Shoot while moving:** in `Targeting`, aim at `cell - robotVelocity * flightTime`.
- **Hood:** a second lookup table (see above).
- **Ball sensor** (color or distance sensor in the intake): count balls, and let the shooter end the volley
  exactly when the robot is empty.
- **LED / gamepad rumble states** for the drivers.
