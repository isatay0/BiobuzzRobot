package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.line;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.control.HeadingController;
import org.firstinspires.ftc.teamcode.opmodes.RobotOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Targeting;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

import java.util.Locale;

/**
 * ============================================================================================
 *  AUTO BASE - the building blocks every path-following Auto needs.
 * ============================================================================================
 *
 * An Autonomous is a STATE MACHINE: an enum of steps + a switch in loop(). Each step starts
 * something (a path, a shot) and then, every loop, asks "is it finished?" before moving on.
 * See ScoringAuto for the full example and docs/05_AUTONOMOUS.md for how to write a new one.
 *
 * Safety features built in here:
 *   - every path has a TIMEOUT: if the robot gets stuck (hit by a partner, on a ball) the Auto
 *     moves on instead of sitting there for 30 s;
 *   - paths start from where the robot REALLY is (not where we hoped it would be);
 *   - the pose is saved every loop, so TeleOp knows where the robot ended up;
 *   - the alliance mirroring is done for you (write positions for RED only).
 */
@Configurable
public abstract class AutoBase extends RobotOpMode {

    public static double AUTO_LENGTH_SEC = 30;

    protected Alliance alliance = Alliance.RED;
    protected final HeadingController headingController = new HeadingController();

    private double stepStartSec = 0;
    private double pathTimeout = 0;
    private int timeouts = 0;
    private String lastTimeout = "none";
    protected String stepName = "";

    @Override
    protected boolean wantFollower() { return true; }

    /** Is everything ready to run paths? Shown in INIT. */
    protected boolean canFollowPaths() { return robot.drive.hasFollower(); }

    protected void showReadiness() {
        if (!robot.drive.hasOdometry()) {
            telemetry.addLine("!! NO PINPOINT: this Auto can't run. Check the configuration.");
        } else if (!Constants.foresightTuned()) {
            telemetry.addLine("!! FORESIGHT NOT TUNED: paths can't run. Use \"BACKUP AUTO\" for now,");
            telemetry.addLine("   or run the Foresight Tuner (docs/06_TUNING_ORDER.md).");
        } else {
            telemetry.addData("Odometry", robot.drive.odometryReady() ? "READY" : "NOT READY - keep the robot still");
        }
    }

    // ================================================================ timing ==============

    protected double timeLeft() { return AUTO_LENGTH_SEC - runtime.seconds(); }

    /** Call when entering a new step. */
    protected void beginStep(String name) {
        stepName = name;
        stepStartSec = runtime.seconds();
    }

    protected double stepSeconds() { return runtime.seconds() - stepStartSec; }

    // ================================================================ paths ===============

    /** Start a path, with a time limit (seconds). */
    protected void startPath(Path path, double timeoutSec) {
        robot.drive.follow(path);
        pathTimeout = timeoutSec;
    }

    /** Straight line from where the robot IS to 'target', turning smoothly to 'endHeading'. */
    protected Path lineTo(Pose target, double endHeading) {
        Pose p = robot.drive.pose();
        return line(p, target).linear(p.heading(), endHeading);
    }

    /** Straight line from where the robot IS to 'target', robot front pointing where it drives. */
    protected Path lineToFacingTravel(Pose target) {
        return line(robot.drive.pose(), target).tangent();
    }

    /** Make any path slower: 0.5 = half of full speed (intake sweeps, precise moves). */
    protected Path slow(Path path, double fraction) {
        return path.with(Constants.foresightConfig.maxPathSpeed.at(fraction));
    }

    /** Field heading that aims the shooter at the current target cell from 'spot'. */
    protected double aimHeadingAt(Pose spot) {
        return Targeting.aimHeadingFrom(spot.x(), spot.y(), robot.targeting.cellPoint());
    }

    /** true when the path finished OR its time limit ran out (then it records a timeout). */
    protected boolean pathDone() {
        if (!robot.drive.isBusy()) return true;
        if (stepSeconds() > pathTimeout) {
            timeouts++;
            lastTimeout = stepName;
            return true;
        }
        return false;
    }

    /** true if the robot is already within 'inches' of the target (skip a tiny path). */
    protected boolean alreadyAt(Pose target, double inches) {
        return robot.drive.pose().distance(target) < inches;
    }

    // ================================================================ shooting ============

    /**
     * Call every loop while a volley runs: turns in place to face the target (HeadingController)
     * and tells the shooter when we are lined up.
     */
    protected void aimWhileShooting() {
        Pose p = robot.drive.pose();
        double turn = headingController.calculate(p.heading(), robot.targeting.aimHeading(), robot.drive.velocity().omega);
        robot.drive.drive(0, 0, turn);
        robot.shooter.setAimReady(headingController.atTarget());
    }

    // ================================================================ every loop ==========

    /** Subclasses call this at the start of onLoop(). */
    protected void autoHousekeeping() {
        PoseStorage.save(blackboard, robot.drive.pose(), alliance);
    }

    protected void addAutoTelemetry() {
        telemetry.addData("Step", "%s  (%.1f s)", stepName, stepSeconds());
        telemetry.addData("Time left", "%.1f s", timeLeft());
        telemetry.addData("Path timeouts", String.format(Locale.US, "%d (last: %s)", timeouts, lastTimeout));
    }

    @Override
    protected void onStop() {
        PoseStorage.save(blackboard, robot.drive.pose(), alliance);
    }
}
