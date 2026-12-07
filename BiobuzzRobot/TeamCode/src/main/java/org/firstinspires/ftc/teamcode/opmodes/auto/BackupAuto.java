package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.config.FieldConstants;
import org.firstinspires.ftc.teamcode.control.HeadingController;
import org.firstinspires.ftc.teamcode.control.PIDFController;
import org.firstinspires.ftc.teamcode.opmodes.RobotOpMode;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Graphs;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * ============================================================================================
 *  BACKUP AUTO - shoot the preload, then LEAVE. Works WITHOUT Pedro's Foresight tuning.
 * ============================================================================================
 *
 * Use it at your first competition if path following isn't tuned yet. Points: 4 preloaded pollen
 * toward a HIVE TIP + LEAVE (3). It also is a nice, small example of PID control on a drivetrain:
 *
 *   DISTANCE PID  error = how many inches are left to drive  -> forward power
 *   HEADING PID   error = how far we turned away from the start heading -> turn power
 *   (both read the Pinpoint odometry every loop and correct)
 *
 * Without a Pinpoint it still works: no aiming, and it drives for LEAVE_TIME_NO_ODO seconds.
 */
@Configurable
@Autonomous(name = "BACKUP AUTO: shoot + leave (no Pedro)", group = "Competition", preselectTeleOp = "TeleOp")
public class BackupAuto extends RobotOpMode {

    public static double DRIVE_KP = 0.05, DRIVE_KD = 0.004, DRIVE_KS = 0.06, DRIVE_MAX = 0.6;
    public static double DISTANCE_TOLERANCE_IN = 1.0;
    public static double LEAVE_TIMEOUT_SEC = 4.0;
    public static double LEAVE_TIME_NO_ODO = 1.0;
    public static double SHOT_TIMEOUT = 6.0;

    private enum Step { DELAY, SHOOT, LEAVE, DONE }

    private Step step = Step.DELAY;
    private double stepStart = 0;
    private final AutoMenu menu = new AutoMenu("backupAuto.");
    private int optAlliance, optStart, optDelay, optShoot, optDist, optDir;
    private Alliance alliance = Alliance.RED;
    private Pose leaveStart;
    private final PIDFController distancePid = new PIDFController(DRIVE_KP, 0, DRIVE_KD);
    private final HeadingController heading = new HeadingController();
    private int volleysBefore;

    @Override
    protected void onInit() {
        optAlliance = menu.add("Alliance", 0, "RED", "BLUE");
        optStart = menu.add("Start", 0, "1", "2");
        optDelay = menu.addNumber("Delay (s)", 0, 20, 1, 0);
        optShoot = menu.add("Shoot preload", 0, "YES", "NO");
        optDist = menu.addNumber("Leave distance (in)", 6, 48, 6, 24);
        optDir = menu.add("Leave direction", 0, "FORWARD", "BACKWARD");
        menu.restore(blackboard);
        robot.gate.close();      // hold the preload (check the INIT servo rule for your season)
        robot.gate.update();
    }

    @Override
    protected void onInitLoop() {
        menu.update(driver);
        menu.save(blackboard);
        alliance = menu.is(optAlliance, "RED") ? Alliance.RED : Alliance.BLUE;
        telemetry.addLine("=== BACKUP AUTO (no path following) ===");
        menu.show(telemetry);
        telemetry.addData("Odometry", robot.drive.hasOdometry() ? (robot.drive.odometryReady() ? "READY" : "not ready") : "NONE: timed drive, no aiming");
    }

    @Override
    protected void onStart() {
        robot.alliance = alliance;
        robot.drive.setPose(FieldConstants.start(alliance, menu.getInt(optStart)));
        go(Step.DELAY);
    }

    @Override
    protected void onLoop() {
        PoseStorage.save(blackboard, robot.drive.pose(), alliance);
        double t = runtime.seconds() - stepStart;
        Pose pose = robot.drive.pose();

        switch (step) {
            case DELAY:
                boolean canShoot = menu.is(optShoot, "YES") && robot.flywheel.available();
                if (t >= menu.getInt(optDelay)) go(canShoot ? Step.SHOOT : Step.LEAVE);
                break;

            case SHOOT:
                if (robot.drive.hasOdometry()) {
                    double turn = heading.calculate(pose.heading(), robot.targeting.aimHeading(), robot.drive.velocity().omega);
                    robot.drive.drive(0, 0, turn);
                    robot.shooter.setAimReady(heading.atTarget());
                } else {
                    robot.shooter.setAimReady(true);   // can't aim without odometry: shoot straight
                }
                if (robot.shooter.volleysFinished() > volleysBefore || t > SHOT_TIMEOUT) {
                    robot.shooter.cancel();
                    go(Step.LEAVE);
                }
                break;

            case LEAVE: {
                double sign = menu.is(optDir, "FORWARD") ? 1 : -1;
                if (!robot.drive.hasOdometry()) {                       // timed fallback
                    robot.drive.drive(0.4 * sign, 0, 0);
                    if (t > LEAVE_TIME_NO_ODO) go(Step.DONE);
                    break;
                }
                // How far have we driven along the start heading? (dot product with the heading)
                double h = leaveStart.heading();
                double traveled = (pose.x() - leaveStart.x()) * Math.cos(h) + (pose.y() - leaveStart.y()) * Math.sin(h);
                double target = sign * menu.getInt(optDist);
                distancePid.setGains(DRIVE_KP, 0, DRIVE_KD, 0).setKS(0).setOutputLimits(-DRIVE_MAX, DRIVE_MAX);
                double forward = distancePid.calculate(target, traveled);
                forward += Math.signum(target - traveled) * DRIVE_KS;  // beat friction near the end
                double turn = heading.calculate(pose.heading(), h, robot.drive.velocity().omega); // drive straight
                robot.drive.drive(forward, 0, turn);
                Graphs.add("Leave error (in)", target - traveled);
                if (Math.abs(target - traveled) < DISTANCE_TOLERANCE_IN || t > LEAVE_TIMEOUT_SEC) go(Step.DONE);
                break;
            }

            case DONE:
            default:
                robot.drive.drive(0, 0, 0);
                break;
        }
        telemetry.addData("Step", "%s (%.1f s)", step, t);
    }

    private void go(Step next) {
        step = next;
        stepStart = runtime.seconds();
        if (next == Step.SHOOT) {
            heading.reset();
            volleysBefore = robot.shooter.volleysFinished();
            robot.shooter.requestShot();
        }
        if (next == Step.LEAVE) {
            leaveStart = robot.drive.pose();
            distancePid.reset();
            heading.reset();
        }
    }
}
