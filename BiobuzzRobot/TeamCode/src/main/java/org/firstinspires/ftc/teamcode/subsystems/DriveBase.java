package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/**
 * ============================================================================================
 *  DRIVE BASE - mecanum wheels + Pinpoint odometry (+ Pedro path follower when tuned).
 * ============================================================================================
 *
 * Two ways to drive:
 *   MANUAL  drive(new DrivePowers(forward, strafe, turn))  - TeleOp, aiming, backup auto.
 *           Pedro convention: +strafe = LEFT, +turn = COUNTER-CLOCKWISE. Robot-centric.
 *   PATHS   follow(path)  - Autonomous (and TeleOp "drive to shooting spot"). Needs Foresight.
 *
 * Odometry: the Pinpoint computer reads two "dead wheel" pods + its own gyro and tells us the
 * robot's x, y, heading on the field. Everything smart (field-centric drive, auto-aim, distance
 * to the target, path following) depends on it being right. Check it with "TUNE: Pose Recorder".
 *
 * Without a Pinpoint configured the robot still drives (robot-centric only) and shows a warning.
 */
public class DriveBase implements Subsystem {

    private final Mecanum mecanum;
    private final PinpointLocalizer localizer;          // null if the Pinpoint is missing
    private final GoBildaPinpointDriver pinpointDevice; // only for its status in telemetry
    private final Follower follower;                    // null if Foresight isn't tuned / not wanted
    private Pose fallbackPose = new Pose(0, 0, 0);       // used only without a Pinpoint
    private String problem = null;

    /**
     * @param wantFollower true in Auto (and in TeleOp for "drive to shooting spot").
     *                     The follower is only created if Foresight is tuned.
     */
    public DriveBase(HardwareMap hw, boolean wantFollower) {
        mecanum = Constants.createDrivetrain(hw);

        PinpointLocalizer loc = null;
        GoBildaPinpointDriver device = null;
        try {
            loc = Constants.createLocalizer(hw);   // recalibrates the gyro: keep the robot STILL in init
            device = hw.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        } catch (RuntimeException e) {
            problem = "Pinpoint \"" + Constants.localizerConfig.name.get() + "\" not found: no odometry, robot-centric only";
            RobotLog.ee("DriveBase", e, problem);
        }
        localizer = loc;
        pinpointDevice = device;

        follower = (wantFollower && localizer != null && Constants.foresightTuned())
                ? Constants.createFollower(localizer, mecanum) : null;
    }

    // ===================================================================== every loop =======

    /**
     * Read odometry. With a follower this also drives the current path (Pedro does both in one
     * call). Robot.read() calls this at the START of every loop.
     */
    @Override
    public void update() {
        if (follower != null) follower.update();
        else if (localizer != null) localizer.update();
    }

    // ===================================================================== commands =========

    /** Robot-centric manual driving. Cancels any path. */
    public void drive(DrivePowers powers) {
        if (follower != null) follower.manual(powers);   // applied at the next follower.update()
        else mecanum.drive(powers, true);
    }

    public void drive(double forward, double strafeLeft, double turnCCW) {
        drive(new DrivePowers(forward, strafeLeft, turnCCW));
    }

    /** Start following a path (Auto). Check isBusy() every loop to know when it's done. */
    public void follow(Path path) {
        requireFollower();
        follower.follow(path);
    }

    /** Actively hold the robot at a pose (it pushes back if hit). */
    public void hold(Pose pose) {
        requireFollower();
        follower.hold(pose);
    }

    /** true while a path is running. */
    public boolean isBusy() { return follower != null && follower.isBusy(); }

    public void stopMotors() {
        if (follower != null) follower.stop();
        mecanum.stop();
    }

    /** Tell odometry where the robot is (start of Auto, TeleOp re-localize). */
    public void setPose(Pose pose) {
        if (localizer != null) localizer.setPose(pose);
        else fallbackPose = pose;
    }

    private void requireFollower() {
        if (follower == null) {
            throw new IllegalStateException(localizer == null ? "No Pinpoint: can't follow paths"
                    : "Foresight not tuned: paste the Foresight Tuner result into pedro/Constants.java");
        }
    }

    @Override
    public void stop() { stopMotors(); }

    // ===================================================================== queries ==========

    public Pose pose() { return localizer != null ? localizer.pose() : fallbackPose; }

    /** Field-frame velocity (inches/s) and turn rate (rad/s, + = CCW). */
    public Velocity velocity() { return localizer != null ? localizer.velocity() : Velocity.zero(); }

    public boolean hasOdometry() { return localizer != null; }

    public boolean hasFollower() { return follower != null; }

    public Follower follower() { return follower; }

    public String problem() { return problem; }

    /** true when the Pinpoint says READY (not still calibrating, no faults). */
    public boolean odometryReady() {
        return pinpointDevice != null && pinpointDevice.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    @Override
    public void addTelemetry(Telemetry t) {
        Pose p = pose();
        t.addData("Pose", String.format(Locale.US, "x %.1f  y %.1f  h %.1f deg%s", p.x(), p.y(),
                Math.toDegrees(p.heading()), hasOdometry() ? (odometryReady() ? "" : "  (Pinpoint NOT READY)") : ""));
        if (problem != null) t.addData("!! Drive", problem);
    }
}
