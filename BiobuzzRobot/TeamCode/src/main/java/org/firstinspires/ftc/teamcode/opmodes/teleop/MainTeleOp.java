package org.firstinspires.ftc.teamcode.opmodes.teleop;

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
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.GamepadEx.Button;
import org.firstinspires.ftc.teamcode.util.Graphs;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * ============================================================================================
 *  COMPETITION TELEOP - simple controls
 * ============================================================================================
 *
 * INIT:  D-pad LEFT = RED, D-pad RIGHT = BLUE (defaults to what the last Auto ran).
 *        X / Square = ignore the pose saved by Auto (start from the 24, 24 spot instead).
 *
 *   Left stick          drive (field-centric)            Right stick X   turn
 *   R2 (trigger)        intake IN  (harder = faster)
 *   L2 (trigger)        intake OUT (harder = faster)
 *   R1 (bumper)         AUTO SHOT: turns to the target, sets the flywheel speed for this distance
 *                       (lookup table), then feeds every ball. You can keep driving.
 *                       Press R1 again during the shot to cancel it.
 *   L1 (bumper)         flower opener OPEN <-> CLOSED
 *   Cross  (X on Xbox: A)   hold = gate OPEN (flywheel spins up; push balls in with R2)
 *   Triangle (Xbox: Y)  hold 0.5 s = position reset: the robot is pushed into OUR FIELD CORNER
 *                       (FieldConstants.CORNER_*, mirrored for blue). Gamepad rumbles when done.
 *
 * Gamepad 2 can also use R2, L2, R1, L1 and Cross, so a second person can run the mechanisms.
 *
 * The robot only turns by itself during an R1 auto shot (to aim). Otherwise the right stick is
 * the only thing that turns it.
 */
@Configurable
@TeleOp(name = "TeleOp", group = "Competition")
public class MainTeleOp extends RobotOpMode {

    public static double DEADBAND = 0.05;
    public static double DRIVE_EXPO = 0.3;      // 0 = linear sticks, 1 = cubic (finer slow control)
    public static double TURN_SCALE = 0.75;     // max turn speed
    public static double RESET_HOLD_SEC = 0.5;  // how long to hold TRIANGLE for a position reset

    protected Alliance alliance = Alliance.RED;
    private Pose savedPose;
    private boolean ignoreSavedPose = false;

    protected final HeadingController headingController = new HeadingController();
    private boolean aiming = false;
    private Shooter.State lastShooterState = Shooter.State.IDLE;

    // --------------------------------------------------------------- hooks for the LUT Finder --
    /** true = Cross / Triangle are used by a subclass (LUT Finder), not for gate / reset. */
    protected boolean faceButtonsReserved() { return false; }

    /** Extra controls for subclasses, called every loop before the drive code. */
    protected void extraControls() {}

    protected String title() { return "TeleOp"; }

    // ========================================================================= init ========

    @Override
    protected void onInit() {
        alliance = PoseStorage.loadAlliance(blackboard, Alliance.RED);
        savedPose = PoseStorage.load(blackboard);
    }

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
            telemetry.addData("Start pose", "x %.1f y %.1f h %.0f: put the robot there%s",
                    r.x(), r.y(), Math.toDegrees(r.heading()), savedPose != null ? "  (X = use Auto pose)" : "");
        }
        telemetry.addData("Odometry", !robot.drive.hasOdometry() ? "MISSING" : robot.drive.odometryReady() ? "READY" : "not ready - keep still");
    }

    @Override
    protected void onStart() {
        robot.alliance = alliance;
        robot.drive.setPose(savedPose != null && !ignoreSavedPose ? savedPose : FieldConstants.resetPose(alliance));
    }

    // ========================================================================= loop ========

    @Override
    protected void onLoop() {
        Pose pose = robot.drive.pose();

        // ---------------- intake: R2 in, L2 out (driver OR operator) ----------------
        double in = Math.max(driver.rightTrigger(), operator.rightTrigger());
        double out = Math.max(driver.leftTrigger(), operator.leftTrigger());
        if (in < DEADBAND) in = 0;                  // a resting trigger is never exactly 0
        if (out < DEADBAND) out = 0;
        robot.shooter.setDriverIntake(out > in ? -out * Math.abs(Intake.REVERSE_POWER) : in * Intake.COLLECT_POWER);

        // ---------------- R1: auto shot (press again = cancel) ----------------
        if (driver.pressed(Button.RIGHT_BUMPER) || operator.pressed(Button.RIGHT_BUMPER)) {
            if (robot.shooter.isBusy()) robot.shooter.cancel();
            else robot.shooter.requestShot();
        }

        // ---------------- L1: flower opener open / closed ----------------
        if (driver.pressed(Button.LEFT_BUMPER) || operator.pressed(Button.LEFT_BUMPER)) robot.flower.toggle();

        // ---------------- Cross (gamepad "a"): hold = gate open ----------------
        robot.shooter.setGateHeld(!faceButtonsReserved() && (driver.down(Button.A) || operator.down(Button.A)));

        // ---------------- Triangle (gamepad "y"): hold = position reset in our corner ----------------
        if (!faceButtonsReserved() && driver.heldFor(Button.Y, RESET_HOLD_SEC)) {
            robot.drive.setPose(FieldConstants.cornerPose(alliance));
            headingController.reset();
            gamepad1.rumble(300);
        }

        extraControls();

        // ---------------- driving ----------------
        double forward = shape(-driver.leftY());              // stick up = negative y
        double strafe = shape(-driver.leftX());               // Pedro: + = LEFT
        double turn = shape(-driver.rightX()) * TURN_SCALE;   // Pedro: + = counter-clockwise

        // During an auto shot the robot turns itself to face the target.
        boolean aimNow = robot.shooter.isBusy();
        if (aimNow && !aiming) headingController.reset();
        aiming = aimNow;
        if (aiming) {
            turn = headingController.calculate(pose.heading(), robot.targeting.aimHeading(), robot.drive.velocity().omega);
        }
        robot.shooter.setAimReady(aiming && headingController.atTarget());

        DrivePowers powers = robot.drive.hasOdometry()
                ? ManualDrive.fieldCentric(forward, strafe, turn, pose.heading() - FieldConstants.driverForward(alliance))
                : new DrivePowers(forward, strafe, turn);
        robot.drive.drive(powers);

        // ---------------- feedback ----------------
        Shooter.State s = robot.shooter.state();
        if (s == Shooter.State.FEED && lastShooterState == Shooter.State.OPEN_GATE) gamepad1.rumble(150);
        if (s == Shooter.State.IDLE && lastShooterState != Shooter.State.IDLE) gamepad1.rumbleBlips(2);
        lastShooterState = s;

        Graphs.add("Heading error", aiming ? headingController.errorDeg() : 0);
        Graphs.add("Turn power", turn);
        telemetry.addLine(title() + "  |  " + alliance + (aiming ? "  |  AIMING" : ""));
    }

    @Override
    protected void onStop() {
        PoseStorage.save(blackboard, robot.drive.pose(), alliance);
    }

    private static double shape(double v) {
        return org.firstinspires.ftc.teamcode.util.GamepadEx.shape(v, DEADBAND, DRIVE_EXPO);
    }
}
