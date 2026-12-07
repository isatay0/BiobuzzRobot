# 04 — State machines

## 1. Why we need them
`loop()` is called about 100 times a second and must return quickly. The drive, odometry and every PID run
inside it. Now try to write "open the gate, wait 0.15 s, feed until a ball goes through, wait for the flywheel
to recover, repeat 4 times" the obvious way:

```java
gate.open();
sleep(150);           // ❌ for 150 ms NOTHING else runs: no driving, no PID, no odometry
while (!ballSeen) {}  // ❌ the robot freezes until a ball shows up (and if none comes, forever)
```

A **state machine** remembers **where it is** in the sequence. Each loop it does a tiny bit of work and checks
"is it time to move to the next step?". It never waits inside `loop()`.

## 2. The recipe (3 parts)
```java
// 1. The states: every step of the sequence, as an enum
enum State { IDLE, SPIN_UP, OPEN_GATE, FEED, RECOVER, CLEAR }
State state = State.IDLE;
ElapsedTime timer = new ElapsedTime();       // time spent in the current state

// 2. One method to change state (resets the timer, so each state can time itself)
void setState(State s) { state = s; timer.reset(); }

// 3. A switch, run once per loop: do this state's job, check the exit condition
switch (state) {
    case SPIN_UP:
        flywheel.setTarget(speed);
        if (flywheel.atSpeed() && aimed) setState(State.OPEN_GATE);      // condition
        else if (timer.seconds() > 2.0)  setState(State.OPEN_GATE);      // timeout (never get stuck)
        break;
    case OPEN_GATE:
        gate.open();
        if (timer.seconds() > 0.15) setState(State.FEED);
        break;
    ...
}
```
Rules: **only one variable says where you are** (no pile of booleans that can contradict each other),
**every waiting state has a timeout**, and **each state sets all its outputs**, so you can read one
`case` and know exactly what the robot does in it.

## 3. Our shooter (`subsystems/Shooter.java`)

```
 IDLE ──requestShot()──► SPIN_UP ──at speed AND aimed (or 2 s timeout)──► OPEN_GATE
  ▲                                                                          │ 0.15 s
  │                                                                          ▼
  │                    RECOVER ◄──── speed dipped (a ball went through) ──── FEED
  │                      │ speed back within 60 t/s ─────────────────────────►│
  │                                                                          │ all balls / nothing for 0.8 s
  └──────────────────── CLEAR (0.25 s: push leftovers, then close the gate) ◄┘
```

How does it "see" a ball? When a ball touches the flywheel it steals energy, so the speed drops by 100–300
ticks/s within a few milliseconds. `peak - velocity > SHOT_DIP` = one ball shot. This needs no extra sensor.

Things to notice in the code:
- `cancel()` from any state goes straight to IDLE (the driver pressed Y, or the Auto ran out of time).
- The speed is **locked** when feeding starts, so a bump during the volley doesn't change it.
- In `IDLE` the driver controls the intake. In every other state the shooter does, so the two can never fight.

## 4. The autonomous (`opmodes/auto/MainAuto.java`)
A second state machine, one level up: its states are *whole actions* (drive a path, shoot, sweep).

```
DELAY → DRIVE_TO_SHOOT → SHOOT ─┬→ DRIVE_TO_PICKUP → SWEEP ─┐
               ▲                │                           │
               └────────────────┼───────────────────────────┘  (repeat for each cycle)
                                └→ DRIVE_TO_PARK → DONE
```
Two good habits in it:
- `go(step)` **starts** the step's action (starts a path, requests a shot) **once**. The `switch` only
  **waits** for it to finish. Keep "start" and "wait" separate and the auto stays easy to read.
- **Global guards** run before the switch: "less than 3 s left → cancel everything, go park".

Note that the auto state machine *uses* the shooter state machine: SHOOT calls `requestShot()` and waits for
`volleysFinished()` to go up. Small machines inside bigger machines is how complex robots stay simple.

## 5. Exercises (do them, it's the fastest way to learn)
1. **Intake jam detector.** Add an `Intake` state machine: `RUNNING → JAMMED (motor current > X for 0.3 s)
   → REVERSING (0.4 s) → RUNNING`. Use `DcMotorEx.getCurrent(CurrentUnit.AMPS)`.
2. **Rumble when ready.** In TeleOp, rumble the gamepad once when the flywheel *becomes* at speed (an
   edge, not every loop). Hint: remember last loop's value.
3. **Auto: a third cycle.** Add `PICKUP_3_*` to `FieldConstants`, change the Cycles menu to 0..3, and handle
   `pickup == 3` in `FieldConstants.pickupApproach()/pickupEnd()`.
4. **Draw it first.** Before coding any new sequence, draw the boxes and arrows on paper and write the
   exit condition plus the timeout on every arrow. If you can't draw it, you can't code it.
