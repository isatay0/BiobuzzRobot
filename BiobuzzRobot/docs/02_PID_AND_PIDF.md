# 02 — PID and PIDF: how they work and how to tune them

PID is used almost everywhere on our robot:

| Where | What is controlled | Controller |
|---|---|---|
| Flywheel | speed (ticks/s) | **PIDF**: `Flywheel.java` → `PIDFController` |
| Auto-aim, heading hold | robot heading (deg) | **PID + kS**: `HeadingController` |
| Backup auto | distance driven (in) | **PID**: `BackupAuto` |
| Path following (Pedro) | x, y, heading along a path | Pedro's Foresight (tuned by AutoTune) |

## 1. The idea in one picture

You want something at a **setpoint**. A sensor tells you where it **is**. The difference is the **error**.

```
           error = setpoint - measurement
setpoint ──►(+)──► [ controller ] ──► power ──► [ motor / robot ] ──┬──► measurement
            (-)                                                     │
             ▲──────────────────── sensor (encoder, odometry) ──────┘
```

Every loop (about every 10 ms) the controller looks at the error and picks a power. That is **feedback**:
it corrects whatever happens, including a ball hitting the flywheel, a bump, or a weaker battery.

## 2. The four terms

| Term | Formula | In plain words | Too small | Too big |
|---|---|---|---|---|
| **P** | `kP * error` | Push harder the farther away you are | Slow, stops short | Overshoots, oscillates |
| **I** | `kI * Σ(error·dt)` | You've been a bit short for a while, so push a bit more | Small steady error stays | Slow wobble, big overshoot (windup) |
| **D** | `kD * d(error)/dt` | You're approaching fast, so brake | Overshoots | Jittery, buzzing (noise) |
| **F** | `kF * setpoint` (+ `kS`) | You already know roughly what power this needs | P has to do all the work | Overshoots on its own |

**PID** uses only the error. **PIDF** adds **F (feedforward)**: a guess of the needed power computed from
the setpoint alone, before any error exists.

## 3. Why the flywheel needs F (PIDF)

To hold 1500 ticks/s, the motor needs about 57% power all the time, even when the error is 0.
With pure P, the power is `kP * error`. If the error is 0, the power is 0, the wheel slows down, the error
grows, and it ends up settling *below* the target, with exactly enough error to make that 57%.
That is called **steady-state error**.

With F: `power = KV * 1500` ≈ 0.57 from the start. P only fixes the small leftover. That is why the
flywheel tuning order is **F first, then P**, and why I and D usually stay 0.

`KV ≈ 1 / (top speed in ticks/s at 12 V)`. The tuner measures the top speed for you (X button).

**Battery compensation:** 57% of 13.5 V spins faster than 57% of 12 V. Our F is multiplied by
`12 V / battery voltage`, so the same command gives the same speed all match (`Battery.compensation()`).

## 4. Our PIDFController, line by line

Open `control/PIDFController.java` next to this page. Each extra in it fixes a real FTC problem:

| Feature | Problem it fixes |
|---|---|
| `dt` measured every loop | Loop time changes (10–30 ms). I and D must use real time, not "per loop" |
| **Integral zone** (`setIntegralLimits`) | During a 1-second spin-up the error is huge for a long time, so the integral would get enormous ("windup") and the wheel would overshoot by hundreds. We only integrate near the target, and cap the I term |
| **Derivative on measurement** | When the setpoint jumps (new target), `d(error)/dt` spikes for one loop ("derivative kick"). We take D from how fast the *measurement* changes, which is smooth |
| **Derivative smoothing** | Encoder velocity is noisy. Raw D amplifies the noise into a buzzing motor |
| **Output limits** | A flywheel never needs reverse power: `[0, 1]`. Turning: `[-MAX_TURN, MAX_TURN]` |
| `getP()/getI()/getD()/getF()` | The tuner shows each term separately, so you can see which one is doing what |

`HeadingController` adds three angle-specific things: **wrap-around** (179° and -179° are 2° apart, not 358°),
**D from the gyro** (the Pinpoint measures turn rate directly), and **kS** (the minimum power that makes a
mecanum robot turn at all; without it the robot stops 2–3° short).

## 5. Tuning the flywheel (`TUNE: Flywheel PIDF`)

Setup: charged battery (> 12.8 V), robot still, Panels open → Graph → tick *Flywheel target*,
*Flywheel actual*, *Flywheel power*. Controls are at the top of `FlywheelTuner.java`.

1. **Directions first.** `TEST: Hardware Check`: L1 and R1 each spin one motor. Both must spin the
   shooting way, and both velocities must be positive.
2. **Measure the top speed.** Press X (full power, no PID). Write down the suggested **KV** and
   **FULL_POWER_TPS_PER_VOLT**. Press X again to stop.
3. **Clean start:** select KP, KI, KD (D-pad left/right) and press Y on each, so all three are 0. Turn BOOST off (BACK).
4. **KV:** target 1500, press A. *Actual* should settle just under *target* (within ~30–50). Raise KV if
   it settles low, lower it if it goes above. Check at 1100 and 1900 too: one KV should be close everywhere.
   If it's good at low speeds and low at high speeds, add a little **KS** (0.02–0.05) and lower KV slightly.
5. **KP:** raise it in steps (R1) until *rise time* is short and *avg error* is ~0, **without** the graph
   bouncing above and below the target. If it starts oscillating, back off by 30%.
6. **Feed test:** hold B to shoot real balls. Each ball makes a dip on the graph. Look at *lowest* and
   *recovery*. A deep or slow dip means KP is a bit low (or turn BOOST on, which uses full power while far below).
7. **KD:** only if there's still overshoot. Use tiny steps. **KI:** only if it *always* settles a bit low,
   and use very small values.
8. Turn BOOST back on and check the dips again. Copy the printed line into `subsystems/Flywheel.java`
   (START saves it to a file on the robot too).

Good result: rise time under ~1 s, overshoot under ~50, avg error within ±20, recovery after a ball under ~0.3 s.

## 6. Tuning turning (`TUNE: Heading PID`)

Robot on the reset spot, Panels Graph → *Heading error*, *Turn power*, *Turn rate*.

1. **KS first.** Set KP = 0 (D-pad up/down). Press A (turn test). Raise KS until the robot *just*
   starts turning. Then KS is about right. (Too much KS: it rocks at the target.)
2. **KP:** raise until 45° and 90° turns finish fast (~0.5–0.8 s), without swinging past.
3. **KD:** if it overshoots ("overshoot" in the results, or the error line crosses 0 and comes back),
   raise KD. It brakes based on the measured turn rate.
4. **MAX_TURN:** lower it if the 180° turn is violent or the wheels slip.
5. **KI:** leave it at 0 unless it always stops 1–2° short. Raising KS a little is usually the better fix.
6. Press X: it should face the target cell from anywhere and hold. Copy the printed line into `control/HeadingController.java`.

## 7. Symptoms → fix

| What you see | Likely cause | Fix |
|---|---|---|
| Settles below target, never reaches it | No/low F, or P only | Raise KV (flywheel) / KS (turning) |
| Bounces around the target forever | P too high | Lower KP 30%, maybe add a little KD |
| Overshoots once, then settles | P a bit high or D too low | Raise KD, or lower KP slightly |
| Huge overshoot after a long spin-up | Integral windup | Lower KI or I_ZONE |
| Motor buzzes / jitters when "at target" | D too high (noise) or KS too high | Lower KD / KS, raise tolerance |
| Works at 13 V, short shots at 12 V | No battery compensation, or KV too low | Ours compensates. Re-check KV with a mid-charge battery |
| Everything reacts late | Slow loop (> 30 ms) | Check "Loop" in telemetry: bulk reads on, less telemetry |

## 8. Where to learn more
- gm0 "Control Loops": https://gm0.org/en/latest/docs/software/concepts/control-loops.html
- CTRL ALT FTC (PID, feedforward, filters): https://www.ctrlaltftc.com
- Coach Pratt (Brogan Pratt), "Learn Java for FTC" on YouTube: his PIDF video for Pedro Pathing walks through tuning on a real robot.
