# 03 — Lookup tables (LUT): shooting from any distance

## 1. The problem
How fast should the flywheel spin to score from 40 inches? From 75? You could try to compute it with
projectile physics, but the real answer depends on air drag, how much the ball squishes, wheel slip,
backspin and wheel wear. No formula gets all of that right. So we **measure** it.

## 2. What a LUT is
A list of measured pairs, sorted by the input:

| distance (in) | 24 | 36 | 48 | 60 | 72 |
|---|---|---|---|---|---|
| speed (ticks/s) | 1250 | 1350 | 1450 | 1550 | 1650 |

For a distance *between* two measured points, draw a straight line between them (**linear interpolation**):

```
speed = y0 + (x - x0) * (y1 - y0) / (x1 - x0)

distance 42 lies between 36 (1350) and 48 (1450):
speed = 1350 + (42 - 36) * (1450 - 1350) / (48 - 36) = 1350 + 6 * 100 / 12 = 1400
```

For a distance **outside** the table we **clamp**: anything closer than 24 uses 1250, anything farther
than 72 uses 1650. We never extrapolate. A guessed speed beyond your data is how balls fly over the field wall.
Telemetry warns "distance outside the LUT" when that happens.

Code: `control/LookupTable.java` (`interpolate()` is about 10 lines, read it). The table itself is
`LUT_DIST` / `LUT_VEL` in `subsystems/Targeting.java`.

## 3. How the robot uses it (every loop, in `Targeting.update()`)
1. Odometry gives the robot position.
2. Distance = from the **shooter exit** (not the robot center: `SHOOTER_OFFSET_FORWARD`) to the target cell.
3. Speed = `LUT(distance) + driver trim`.
4. The Shooter spins the flywheel to that speed. During a volley the speed is **frozen**, so a bump doesn't
   change it halfway through.

## 4. Finding the correct values (`TUNE: Shot LUT Finder`)

**Before you start (otherwise the table will be wrong):**
- Flywheel PIDF tuned, so the wheel really runs at the speed you ask for.
- Heading PID tuned, so the robot really aims at the target.
- Odometry correct, so the distance is right. Check with `TUNE: Pose Recorder`.
- Battery above 12.8 V.
- The target cell positions in `FieldConstants` measured on the real field.

**Procedure:**
1. Start on the reset spot (or right after an Auto) so the robot knows where it is.
2. Drive to the **closest** distance you'll ever shoot from. **Stop.**
3. Press L1 (auto shot). Watch where the balls go:
   - short → D-pad UP (+25 ticks/s)
   - long → D-pad DOWN (−25)
   - left/right misses are aim (heading PID or cell position), not speed. Don't fix those with the LUT.
4. Repeat until **3 volleys in a row** score. Press **A** to record this distance and speed.
5. Drive about **12 in farther**. Repeat steps 3–4. Continue to your longest shot.
6. Where the speed changes a lot between two points, add a point in the middle. Where the speed rises
   evenly, you can use fewer points.
7. Copy the two printed lines into `Targeting.java`:
   ```java
   public static double[] LUT_DIST = { 28, 40, 52, 64, 76, 90 };
   public static double[] LUT_VEL  = { 1290, 1380, 1460, 1555, 1660, 1790 };
   ```
   START also saves them to `/sdcard/FIRST/biobuzz/shot_lut.txt` on the robot, and the table is
   auto-saved when you stop the OpMode, in case you forget to write it down.

**Sanity check:** the speeds should go up smoothly as distance goes up. A point that breaks the pattern
(1450, 1520, **1480**, 1600) is almost always a measurement mistake: re-shoot it.

## 5. Tips from experienced teams
- Re-check 2–3 points at every competition. New balls, a worn flywheel, or a different field can shift everything by 25–50.
- If the whole table is a bit off (all short), use the TeleOp trim (D-pad) during the match, then fix the table after.
- A LUT can have any input and any output: distance → hood angle, distance → speed **and** angle
  (two tables, same distances), arm position → feedforward power. Same class, same idea.
- Don't record while moving. A moving robot needs a different speed. That's an advanced upgrade (shoot on the move).
