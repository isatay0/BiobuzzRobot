package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static com.pedropathing.api.Paths.line;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.FieldConstants;
import org.firstinspires.ftc.teamcode.control.HeadingController;
import org.firstinspires.ftc.teamcode.opmodes.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Targeting;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.GamepadEx.Button;
import org.firstinspires.ftc.teamcode.util.Graphs;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * ============================================================================================
 *  COMPETITION TELEOP
 * ============================================================================================
 *
 * INIT:  D-pad LEFT = RED, D-pad RIGHT = BLUE (defaults to what the last Auto ran).
 *        X / Square = ignore the pose saved by Auto (start from the reset spot instead).
 *
 * GAMEPAD 1 (driver). Mechanism buttons also work on GAMEPAD 2, so a second person can shoot.
 *   Left stick         drive (field-centric by default)          Right stick X   turn
 *   L2 (trigger)       intake in (harder = faster)               R1 (bumper)     intake out
 *   R2 (trigger)       pre-spin the flywheel to the LUT speed
 *   L1 (bumper)        AUTO SHOT: turns to the target, spins to the speed for this distance,
 *                      then feeds every ball one by one. You can keep driving with the left stick.
 *   Y / Triangle       cancel the shot
 *   B / Circle (hold)  manual fire: gate open + feed right now (no aim / speed check)
 *   A / Cross          aim assist ON/OFF: robot keeps facing the target while you drive
 *                      and keeps the flywheel spun up (moving the right stick still turns;
 *                      release it and aiming takes over)
 *   X / Square (hold)  drive to the nearest shooting spot by itself (only when Foresight is tuned)
 *   D-pad UP / DOWN    flywheel speed trim +/- 25 ticks/s (if shots are short / long)
 *   D-pad LEFT         target cell: AUTO -> CELL 1 -> CELL 2 -> AUTO
 *   D-pad RIGHT (hold 0.6 s)  re-localize: robot is on the reset spot (FieldConstants.RESET_*)
 *   BACK / Share       reset heading: robot is facing straight away from you
 *   START / Options    field-centric <-> robot-centric
 *   Left stick button  slow mode ON/OFF
 *   Right stick button (press the right stick down)  flower opener OPEN <-> CLOSED
 *
 * Rotation is 100% the driver's (right stick X). Moving the left stick never turns the robot.
 * The only automatic turning is when YOU ask for it: L1 auto shot, or aim assist (A).
 * Heading hold (robot locks its heading while you drive without turning) is OFF by default:
 * set HEADING_HOLD = true (here or in Panels) to bring it back.
 */
@Configurable
@TeleOp(name = "TeleOp", group = "Competition")
public class MainTeleOp extends RobotOpMode {

    public static double DEADBAND = 0.05;
    public static double DRIVE_EXPO = 0.3;      // 0 = linear sticks, 1 = cubic (finer slow control)
    public static double TURN_SCALE = 0.75;     // max turn speed
    public static double SLOW_SCALE = 0.4;
    public static double TRIM_STEP = 25;
    public static boolean HEADING_HOLD = false; // true = PID locks heading while translating
    public static double HOLD_SETTLE_SEC = 0.20;  // wait after a turn before locking (no "snap back")
    public static double HOLD_GIVE_UP_DEG = 25;   // pushed more than this: stop fighting until sticks released

    protected Alliance alliance = Alliance.RED;
    private Pose savedPose;
    private boolean ignoreSavedPose = false;

    protected boolean fieldCentric = true;
    protected boolean slowMode = false;
    protected boolean aimAssist = false;
    private boolean autoDriving = false;

    protected final HeadingController headingController = new HeadingController();
    private enum TurnMode { DRIVER, AIM, HOLD }
    private TurnMode turnMode = TurnMode.DRIVER;
    private double heldHeading = 0;
    private double lastTurnInputSec = -1;
    private boolean holdGaveUp = false;
    private Shooter.State lastShooterState = Shooter.State.IDLE;

    // --------------------------------------------------------------- hooks for the LUT Finder --
    /** true = A, X and START are used by a subclass (LUT Finder), not for their normal jobs. */
    protected boolean faceButtonsReserved() { return false; }

    /** Extra controls for subclasses, called every loop before the drive code. */
    protected void extraControls() {}

    protected String title() { return "TeleOp"; }

    // ========================================================================= init ========

    @Override
    protected void onInit() {
        // Wants the follower only for "drive to shooting spot"; works fine without it.
        alliance = PoseStorage.loadAlliance(blackboard, Alliance.RED);
        savedPose = PoseStorage.load(blackboard);
    }

    @Override
    protected boolean wantFollower() { return true; }

    @Override
    protected void onInitLoop() {
        if (driver.pressed(Button.DPAD_LEFT)) alliance = Alliance.RED;
        if (driver.pressed(Button.DPAD_RIGHT)) alliance = Alliance.BLUE;
        if (driver.pressed(Button.X)) ignoreSavedPose = !ignoreSavedPose;

        telemetry.addLine(title());
        telemetry.addData("ALLIANCE", alliance + "   (D-pad LEFT = red, RIGHT = blue)");
        if (savedPose != null && !ignoreSavedPose) {
            telemetry.addData("Start pose", "from AUTO (%.0f s ago): x %.1f y %.1f h %.0f   (X = ignore)",
                    PoseStorage.ageSeconds(blackboard), savedPose.x(), savedPose.y(), Math.toDegrees(savedPose.heading()));
        } else {
            Pose r = FieldConstants.resetPose(alliance);
            telemetry.addData("Start pose", "RESET SPOT x %.1f y %.1f h %.0f: put the robot there%s",
                    r.x(), r.y(), Math.toDegrees(r.heading()), savedPose != null ? "  (X = use Auto pose)" : "");
        }
        telemetry.addData("Odometry", !robot.drive.hasOdometry() ? "MISSING" : robot.drive.odometryReady() ? "READY" : "not ready - keep still");
        telemetry.addData("Drive to shooting spot (X)", robot.drive.hasFollower() ? "available" : "off (Foresight not tuned)");
    }

    @Override
    protected void onStart() {
        robot.alliance = alliance;
        robot.drive.setPose(savedPose != null && !ignoreSavedPose ? savedPose : FieldConstants.resetPose(alliance));
    }

    // ========================================================================= loop ========

    @Override
    protected void onLoop() {
        double now = runtime.seconds();
        Pose pose = robot.drive.pose();
        double omega = robot.drive.velocity().omega;

        // ---------------- mechanisms (driver OR operator) ----------------
        double collect = Math.max(driver.leftTrigger(), operator.leftTrigger());
        boolean outtake = driver.down(Button.RIGHT_BUMPER) || operator.down(Button.RIGHT_BUMPER);
        robot.shooter.setDriverIntake(outtake ? Intake.REVERSE_POWER : collect * Intake.COLLECT_POWER);
        robot.shooter.setSpinUp(driver.down(Button.RIGHT_TRIGGER) || operator.down(Button.RIGHT_TRIGGER) || aimAssist);
        if (driver.pressed(Button.LEFT_BUMPER) || operator.pressed(Button.LEFT_BUMPER)) robot.shooter.requestShot();
        if (driver.pressed(Button.Y) || operator.pressed(Button.Y)) robot.shooter.cancel();
        robot.shooter.setManualFire(driver.down(Button.B) || operator.down(Button.B));

        if (driver.pressed(Button.DPAD_UP) || operator.pressed(Button.DPAD_UP)) robot.targeting.addTrim(TRIM_STEP);
        if (driver.pressed(Button.DPAD_DOWN) || operator.pressed(Button.DPAD_DOWN)) robot.targeting.addTrim(-TRIM_STEP);
        if (driver.pressed(Button.DPAD_LEFT) || operator.pressed(Button.DPAD_LEFT)) robot.targeting.nextCellChoice();

        // ---------------- driver settings ----------------
        if (!faceButtonsReserved() && driver.pressed(Button.A)) aimAssist = !aimAssist;
        if (driver.pressed(Button.LEFT_STICK_BUTTON)) slowMode = !slowMode;
        if (driver.pressed(Button.RIGHT_STICK_BUTTON) || operator.pressed(Button.RIGHT_STICK_BUTTON)) robot.flower.toggle();
        if (!faceButtonsReserved() && driver.pressed(Button.START)) fieldCentric = !fieldCentric;
        if (driver.pressed(Button.BACK)) {
            // "The robot now faces straight away from me" = the driver's forward direction.
            robot.drive.setPose(pose.withHeading(FieldConstants.driverForward(alliance)));
            headingController.reset();
            turnMode = TurnMode.DRIVER;
        }
        if (driver.heldFor(Button.DPAD_RIGHT, 0.6)) {
            robot.drive.setPose(FieldConstants.resetPose(alliance));
            gamepad1.rumble(300);
        }

        extraControls();

        // ---------------- "drive to the shooting spot" (Pedro path, X held) ----------------
        boolean wantAutoDrive = !faceButtonsReserved() && driver.down(Button.X)
                && robot.drive.hasFollower() && !robot.shooter.isBusy();
        if (wantAutoDrive && !autoDriving) {
            Pose spot = FieldConstants.shootSpot(alliance, FieldConstants.nearestShootSpot(alliance, pose));
            double endHeading = Targeting.aimHeadingFrom(spot.x(), spot.y(), robot.targeting.cellPoint());
            robot.drive.follow(line(pose, spot).linear(pose.heading(), endHeading));
            autoDriving = true;
        }
        if (!wantAutoDrive) autoDriving = false;
        if (autoDriving) {                      // Pedro drives; skip manual driving this loop
            addDriverTelemetry();
            return;
        }

        // ---------------- manual driving ----------------
        double scale = slowMode ? SLOW_SCALE : 1.0;
        double forward = shape(-driver.leftY()) * scale;       // stick up = negative y
        double strafe = shape(-driver.leftX()) * scale;        // Pedro: + = LEFT
        double turnInput = shape(-driver.rightX());            // Pedro: + = counter-clockwise
        double turn = turnInput * TURN_SCALE * scale;
        boolean translating = forward != 0 || strafe != 0;
        if (turnInput != 0) lastTurnInputSec = now;
        if (!translating && turnInput == 0) holdGaveUp = false;  // sticks released: hold may retry

        // Who controls turning this loop?
        TurnMode mode;
        if (robot.shooter.isBusy() || (aimAssist && turnInput == 0)) {
            mode = TurnMode.AIM;
        } else if (HEADING_HOLD && robot.drive.hasOdometry() && turnInput == 0 && translating
                && now - lastTurnInputSec >= HOLD_SETTLE_SEC && !holdGaveUp) {
            mode = TurnMode.HOLD;
        } else {
            mode = TurnMode.DRIVER;
        }
        if (mode != turnMode) {                 // switching: start the PID fresh
            headingController.reset();
            if (mode == TurnMode.HOLD) heldHeading = pose.heading();
            turnMode = mode;
        }

        if (mode == TurnMode.AIM) {
            turn = headingController.calculate(pose.heading(), robot.targeting.aimHeading(), omega);
        } else if (mode == TurnMode.HOLD) {
            double errorDeg = HeadingController.wrapDegrees(Math.toDegrees(heldHeading - pose.heading()));
            if (Math.abs(errorDeg) > HOLD_GIVE_UP_DEG) {
                holdGaveUp = true;              // hit by another robot: don't fight the driver
                turn = 0;
            } else {
                turn = headingController.calculate(pose.heading(), heldHeading, omega);
            }
        }
        robot.shooter.setAimReady(mode == TurnMode.AIM && headingController.atTarget());

        DrivePowers powers = (fieldCentric && robot.drive.hasOdometry())
                ? ManualDrive.fieldCentric(forward, strafe, turn, pose.heading() - FieldConstants.driverForward(alliance))
                : new DrivePowers(forward, strafe, turn);
        robot.drive.drive(powers);

        // ---------------- feedback ----------------
        Shooter.State s = robot.shooter.state();
        if (s == Shooter.State.FEED && lastShooterState == Shooter.State.OPEN_GATE) gamepad1.rumble(150);
        if (s == Shooter.State.IDLE && lastShooterState != Shooter.State.IDLE) gamepad1.rumbleBlips(2);
        lastShooterState = s;

        Graphs.add("Heading error", mode == TurnMode.DRIVER ? 0 : headingController.errorDeg());
        Graphs.add("Turn power", turn);
        addDriverTelemetry();
    }

    private void addDriverTelemetry() {
        telemetry.addLine(title() + "  |  " + alliance + (autoDriving ? "  |  AUTO-DRIVING to shooting spot" : ""));
        telemetry.addData("Drive", "%s%s  turn: %s%s",
                fieldCentric ? "FIELD" : "ROBOT", slowMode ? " SLOW" : "",
                turnMode, aimAssist ? "  (aim assist ON)" : "");
        if (turnMode != TurnMode.DRIVER) telemetry.addData("Heading error", "%.1f deg", headingController.errorDeg());
        if (holdGaveUp) telemetry.addLine("Heading hold paused (pushed >25 deg) until sticks released");
    }

    @Override
    protected void onStop() {
        PoseStorage.save(blackboard, robot.drive.pose(), alliance);
    }

    private static double shape(double v) {
        return org.firstinspires.ftc.teamcode.util.GamepadEx.shape(v, DEADBAND, DRIVE_EXPO);
    }
}
