# 05 — Autonomous: path following with Pedro Pathing

## 1. "Directions" vs "following"
**Directions** (old style): "drive forward 1 s at 50%, turn 0.6 s, drive 0.8 s". It works on your table,
then fails on the field. The battery is different, the wheels slip, and a partner bumps you. Nothing corrects the error.

**Following** (what we do): odometry knows where the robot *is* (x, y, heading) 100 times a second.
Pedro compares that with where the path says it *should be* and corrects all the time, like a PID for
position along a curve. Bumped 3 inches? It drives back onto the path. Low battery? It pushes harder.

That's why odometry must be right first, and Foresight tuned second (AutoTune, docs/06).

## 2. Field coordinates
- 144 × 144 inches, `(0, 0)` = a field corner. Headings: 0° = +x, 90° = +y, counter-clockwise positive.
- Everything is written **once, for RED**, in `config/FieldConstants.java`. Blue is computed by `Alliance`
  using the field's `SYMMETRY` (rotate 180° or mirror). Check which one BIOBUZZ uses on the field drawing
  in the game manual and set `FieldConstants.SYMMETRY`.
- Draw and check paths at **https://visualizer.pedropathing.com** (same coordinate system).
- Measure real positions with **TUNE: Pose Recorder**: put the robot there, press A, paste the numbers.
- The current numbers in `FieldConstants` are **another team's measurements**. Re-measure every one.

## 3. The Pedro 3 API we use
```java
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.curve;

Path p = line(startPose, endPose).linear(startHeading, endHeading); // straight, turning smoothly
Path q = curve(start, control, end).tangent();       // Bézier curve, robot faces where it drives
Path r = line(a, b).constant(Math.toRadians(90));     // keep one heading
Path s = line(a, b).reverseTangent();                 // drive backwards along the path
Path t = line(a, b).facingPoint(target);              // keep facing a point (e.g. the hive)
Path slow = p.with(Constants.foresightConfig.maxPathSpeed.at(0.5));   // half speed

robot.drive.follow(p);      // start
robot.drive.isBusy();       // false when finished (then it holds the end pose)
```
Units: inches and radians. `Alliance.pose(x, y, deg)` converts degrees for you and mirrors for blue.

## 4. How the autos are built
- **Four OpModes, nothing to choose in INIT:** `AUTO RED: score`, `AUTO BLUE: score` (`ScoringAuto`, from
  START 1) and `AUTO RED: park only`, `AUTO BLUE: park only` (`ParkAuto`, from START 2). Each red/blue
  file is 5 lines that only say which alliance; all the logic is in `ScoringAuto` / `ParkAuto`.
- **Scoring routine:** shoot the preload → drive to flower 1 → collect it (slow, intake on) → shoot →
  flower 2 → collect → shoot → stop. `FLOWERS` (0–2) sets how many flowers it collects.
  `OPEN_FLOWER_AT_PICKUP = true` opens the flower opener at each flower and closes it after.
- **State machine** (docs/04): `go(step)` starts each action. The `switch` waits for it to finish.
- **Paths start from where the robot really is** (`lineTo(target, heading)` uses the current pose), so
  one late or bumped step doesn't break all the following ones.
- **Every path has a timeout.** If you're stuck on a ball, the auto moves on.
- **Time guard:** a flower trip only starts if `FLOWER_TRIP_SEC` fits in the time left.
- **The flywheel spins up while driving** to the shooting spot, so the shot starts right away.
- **Aiming:** the robot arrives already facing the cell (the path's end heading is computed with
  `aimHeadingAt(spot)`), then `aimWhileShooting()` fine-tunes the heading with the HeadingController.
- **Pose handoff:** the pose is saved every loop, so TeleOp starts knowing where the robot is.
- `ParkAuto.DELAY_SEC` waits before moving, if your partner needs the space first.

## 5. Adding something to the auto (example: wait for a partner at the shooting spot)
1. Add a step to the enum: `WAIT_FOR_PARTNER`.
2. In `go()`: nothing to start (or `robot.drive.hold(robot.drive.pose())`).
3. In the `switch`: `if (stepSeconds() > PARTNER_WAIT) go(Step.SHOOT);`
4. Point the step before it to the new step instead of `SHOOT`.
5. Add `public static double PARTNER_WAIT = 2;` so it's tunable in Panels.

## 6. Testing an auto (do it in this order)
1. Without balls, robot on the field, Panels open: watch the step names and the pose.
2. Check every end position with a tape measure. If it's off by more than ~1 in, fix odometry or
   Foresight before blaming the path.
3. Now with balls.
4. Run it **10 times in a row**. An auto that works 6 out of 10 times is not done. Watch "Path timeouts"
   in telemetry: any timeout means a path that doesn't finish cleanly.
5. Run both the RED and the BLUE OpMode (mirroring!).

## 7. Before Foresight is tuned
Use **BACKUP AUTO: shoot + leave (no Pedro)**. It aims with the HeadingController, shoots the preload, then
drives a set distance with our own distance PID and heading hold. Read it: it's a short, complete example
of PID on a drivetrain.
