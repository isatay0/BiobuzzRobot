package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.util.GamepadEx;
import org.firstinspires.ftc.teamcode.util.Graphs;
import org.firstinspires.ftc.teamcode.util.LoopTimer;

/**
 * ============================================================================================
 *  BASE CLASS FOR OUR OPMODES - does the boring parts the same way everywhere.
 * ============================================================================================
 *
 * We use the ITERATIVE OpMode (init / init_loop / start / loop / stop), not LinearOpMode.
 * The SDK calls loop() over and over (~100 times a second). Each call must be QUICK: no sleep(),
 * no while-loops waiting for something. Anything that takes time is a STATE MACHINE that checks
 * "am I done yet?" once per loop. (docs/04_STATE_MACHINES.md)
 *
 * Every loop this class does:  robot.read()  ->  onLoop() (YOUR code)  ->  robot.write()
 *
 * Make a new OpMode:
 *     @TeleOp(name = "My Test")
 *     public class MyTest extends RobotOpMode {
 *         protected void onInit() { }
 *         protected void onLoop() { if (driver.pressed(GamepadEx.Button.A)) robot.shooter.requestShot(); }
 *     }
 */
public abstract class RobotOpMode extends OpMode {

    protected Robot robot;
    /** gamepad1 = driver, gamepad2 = operator (optional second person). */
    protected final GamepadEx driver = new GamepadEx();
    protected final GamepadEx operator = new GamepadEx();
    protected final LoopTimer loopTimer = new LoopTimer();
    /** Seconds since START was pressed. */
    protected final ElapsedTime runtime = new ElapsedTime();

    // ---------------------------------------------------------------- hooks for subclasses --

    /** true = build the Pedro path follower too (Auto). */
    protected boolean wantFollower() { return false; }

    /** Once, when INIT is pressed (after the robot is built). */
    protected abstract void onInit();

    /** Repeats between INIT and START (choose alliance, show status...). */
    protected void onInitLoop() {}

    /** Once, when START is pressed. */
    protected void onStart() {}

    /** Every loop after START. Read buttons / run your state machine, give commands. */
    protected abstract void onLoop();

    /** Once, when STOP is pressed (or Auto time runs out). */
    protected void onStop() {}

    /** false = don't print the big robot status block (tuners with their own screens). */
    protected boolean showRobotTelemetry() { return true; }

    // ---------------------------------------------------------------- SDK methods ----------

    @Override
    public final void init() {
        robot = new Robot(hardwareMap, wantFollower());
        onInit();
    }

    @Override
    public final void init_loop() {
        robot.read();
        driver.update(gamepad1);
        operator.update(gamepad2);
        onInitLoop();
        if (robot.drive.problem() != null) telemetry.addData("!! Drive", robot.drive.problem());
        // (The SDK calls telemetry.update() for us after init_loop() and loop().)
    }

    @Override
    public final void start() {
        runtime.reset();
        onStart();
    }

    @Override
    public final void loop() {
        loopTimer.tick();
        robot.read();               // 1. sensors
        driver.update(gamepad1);
        operator.update(gamepad2);
        onLoop();                   // 2. decide (your code)
        robot.write();              // 3. act

        if (showRobotTelemetry()) robot.addTelemetry(telemetry);
        telemetry.addData("Loop", "%.0f ms (avg %.0f)", loopTimer.ms(), loopTimer.averageMs());
        Graphs.add("Loop ms", loopTimer.ms());
        Graphs.send();
    }

    @Override
    public final void stop() {
        onStop();
        if (robot != null) robot.stop();
    }
}
