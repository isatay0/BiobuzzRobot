package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.line;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.config.FieldConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * ============================================================================================
 *  MAIN AUTO - path following with Pedro + a state machine. Choose everything in INIT.
 * ============================================================================================
 *
 * INIT menu (D-pad UP/DOWN pick a line, LEFT/RIGHT change it):
 *   Alliance     RED / BLUE
 *   Start        1 (audience wall) / 2 (rear wall)       -> FieldConstants.START_1 / START_2
 *   Delay        0..10 s wait before moving (if your partner needs the space first)
 *   Cycles       0..2 trips to pick up more pollen and shoot again
 *   Park         YES / NO  (end in our LOADING ZONE: LEAVE 3 + PARK 5 points)
 *   Mechanisms   ON / OFF  (OFF = drive the paths only, for testing on a practice field)
 *
 * The routine (a state machine; every arrow waits for the step before it to finish):
 *
 *   DELAY -> DRIVE_TO_SHOOT -> SHOOT (4 preloaded) -+-> DRIVE_TO_PICKUP -> SWEEP (intake on, slow)
 *                                    ^              |                         |
 *                                    +- SHOOT <- DRIVE_TO_SHOOT <-------------+   (x Cycles)
 *                                                   |
 *                                                   +-> DRIVE_TO_PARK -> DONE
 *
 * While driving to a shooting spot the flywheel already spins up, so the shot starts at once.
 * Time guard: if there isn't enough time left for another cycle, it goes to park instead.
 *
 * ALL POSITIONS are in config/FieldConstants.java (RED; blue is mirrored automatically).
 */
@Configurable
@Autonomous(name = "AUTO (choose in INIT)", group = "Competition", preselectTeleOp = "TeleOp")
public class MainAuto extends AutoBase {

    // ---- Speeds (fraction of full speed) and time limits ----
    public static double SWEEP_SPEED = 0.45;          // slow while intaking, so balls go IN
    public static double DRIVE_TIMEOUT = 3.5;         // any normal drive
    public static double SWEEP_TIMEOUT = 2.5;
    public static double SHOT_TIMEOUT = 5.0;          // a whole volley
    public static double INTAKE_AFTER_SWEEP_SEC = 0.6; // keep intaking a bit while driving away
    public static double CYCLE_TIME_ESTIMATE = 9.0;   // seconds one pickup + shoot cycle takes
    public static double PARK_TIME_NEEDED = 3.0;      // seconds to drive to park from anywhere

    private enum Step {
        DELAY, DRIVE_TO_SHOOT, SHOOT, DRIVE_TO_PICKUP, SWEEP, DRIVE_TO_PARK, DONE
    }

    private Step step = Step.DELAY;
    private final AutoMenu menu = new AutoMenu("mainAuto.");
    private int optAlliance, optStart, optDelay, optCycles, optPark, optMech;
    private int cyclesDone = 0;
    private int volleysBefore = 0;
    private boolean mechanisms = true;

    // ========================================================================= init ========

    @Override
    protected void onInit() {
        optAlliance = menu.add("Alliance", 0, "RED", "BLUE");
        optStart = menu.add("Start", 0, "1", "2");
        optDelay = menu.addNumber("Delay (s)", 0, 10, 1, 0);
        optCycles = menu.addNumber("Cycles", 0, 2, 1, 1);
        optPark = menu.add("Park", 0, "YES", "NO");
        optMech = menu.add("Mechanisms", 0, "ON", "OFF (paths only)");
        menu.restore(blackboard);

        // Hold the preloaded balls: close the gate now. (Check your season's rules about servos
        // moving during INIT; if not allowed, remove these two lines.)
        robot.gate.close();
        robot.gate.update();
    }

    @Override
    protected void onInitLoop() {
        menu.update(driver);
        menu.save(blackboard);
        alliance = menu.is(optAlliance, "RED") ? Alliance.RED : Alliance.BLUE;
        robot.alliance = alliance;
        Pose start = FieldConstants.start(alliance, menu.getInt(optStart));

        telemetry.addLine("=== MAIN AUTO ===");
        menu.show(telemetry);
        telemetry.addData("Start pose", "x %.1f  y %.1f  h %.0f deg  (place the robot CENTER here)",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        showReadiness();
    }

    @Override
    protected void onStart() {
        alliance = menu.is(optAlliance, "RED") ? Alliance.RED : Alliance.BLUE;
        robot.alliance = alliance;
        mechanisms = menu.is(optMech, "ON") && robot.flywheel.available();   // no flywheel = paths only
        robot.drive.setPose(FieldConstants.start(alliance, menu.getInt(optStart)));
        go(Step.DELAY);
    }

    // ========================================================================= loop ========

    @Override
    protected void onLoop() {
        autoHousekeeping();
        if (!canFollowPaths()) {             // never move without a tuned follower
            telemetry.addLine("Auto disabled: Foresight not tuned / no Pinpoint. Use BACKUP AUTO.");
            return;
        }

        // ---- Time guard: running out of time -> drop everything and park ----
        boolean wantPark = menu.is(optPark, "YES");
        if (wantPark && timeLeft() < PARK_TIME_NEEDED && step != Step.DRIVE_TO_PARK && step != Step.DONE) {
            robot.shooter.cancel();
            go(Step.DRIVE_TO_PARK);
        }

        switch (step) {
            case DELAY:
                if (stepSeconds() >= menu.getInt(optDelay)) go(Step.DRIVE_TO_SHOOT);
                break;

            case DRIVE_TO_SHOOT:
                robot.shooter.setSpinUp(mechanisms);        // spin up on the way
                keepIntakingBriefly();
                if (pathDone()) go(Step.SHOOT);
                break;

            case SHOOT:
                if (!mechanisms) {                           // test mode: pretend we shot
                    if (stepSeconds() > 1.0) afterShot();
                    break;
                }
                aimWhileShooting();
                boolean volleyFinished = robot.shooter.volleysFinished() > volleysBefore;
                if (volleyFinished || stepSeconds() > SHOT_TIMEOUT) {
                    robot.shooter.cancel();
                    afterShot();
                }
                break;

            case DRIVE_TO_PICKUP:
                robot.shooter.setDriverIntake(mechanisms ? Intake.COLLECT_POWER : 0);
                if (pathDone()) go(Step.SWEEP);
                break;

            case SWEEP:
                robot.shooter.setDriverIntake(mechanisms ? Intake.COLLECT_POWER : 0);
                if (pathDone()) {
                    cyclesDone++;
                    go(Step.DRIVE_TO_SHOOT);
                }
                break;

            case DRIVE_TO_PARK:
                robot.shooter.setDriverIntake(0);
                robot.shooter.setSpinUp(false);
                if (pathDone()) go(Step.DONE);
                break;

            case DONE:
            default:
                robot.shooter.setDriverIntake(0);
                robot.shooter.setSpinUp(false);
                break;
        }

        telemetry.addData("Cycles done", "%d of %d", cyclesDone, menu.getInt(optCycles));
        addAutoTelemetry();
    }

    /** After a volley: another cycle if there is time, otherwise park (or stop). */
    private void afterShot() {
        boolean moreCycles = cyclesDone < menu.getInt(optCycles);
        boolean enoughTime = timeLeft() > CYCLE_TIME_ESTIMATE + PARK_TIME_NEEDED;
        if (moreCycles && enoughTime) go(Step.DRIVE_TO_PICKUP);
        else if (menu.is(optPark, "YES")) go(Step.DRIVE_TO_PARK);
        else go(Step.DONE);
    }

    /** Intake keeps running for a moment after a sweep, so the last ball gets pulled in. */
    private void keepIntakingBriefly() {
        boolean justSwept = cyclesDone > 0 && stepSeconds() < INTAKE_AFTER_SWEEP_SEC;
        robot.shooter.setDriverIntake(mechanisms && justSwept ? Intake.COLLECT_POWER : 0);
    }

    /**
     * Enter a step: this is where each step STARTS its action (path, shot). The switch above only
     * WAITS for it to finish. Keeping "start" and "wait" separate is what makes this easy to read.
     */
    private void go(Step next) {
        step = next;
        beginStep(next.name());
        int pickup = cyclesDone + 1;      // cycle 1 -> pickup 1, cycle 2 -> pickup 2

        switch (next) {
            case DRIVE_TO_SHOOT: {
                Pose spot = FieldConstants.shootSpot(alliance, FieldConstants.nearestShootSpot(alliance, robot.drive.pose()));
                if (alreadyAt(spot, 1.0)) {               // a zero-length path is pointless
                    go(Step.SHOOT);
                    return;
                }
                startPath(lineTo(spot, aimHeadingAt(spot)), DRIVE_TIMEOUT);
                break;
            }
            case SHOOT:
                headingController.reset();
                volleysBefore = robot.shooter.volleysFinished();
                if (mechanisms) robot.shooter.requestShot();
                break;

            case DRIVE_TO_PICKUP: {
                Pose approach = FieldConstants.pickupApproach(alliance, pickup);
                if (alreadyAt(approach, 1.0)) {
                    go(Step.SWEEP);
                    return;
                }
                startPath(lineToFacingTravel(approach), DRIVE_TIMEOUT);
                break;
            }

            case SWEEP: {
                Pose from = robot.drive.pose();
                Pose to = FieldConstants.pickupEnd(alliance, pickup);
                Path sweep = line(from, to).tangent();   // intake (robot front) leads the way
                startPath(slow(sweep, SWEEP_SPEED), SWEEP_TIMEOUT);
                break;
            }
            case DRIVE_TO_PARK: {
                Pose park = FieldConstants.park(alliance);
                startPath(lineTo(park, park.heading()), DRIVE_TIMEOUT);
                break;
            }
            case DONE:
                robot.drive.hold(robot.drive.pose());       // stay put, push back if hit
                break;
            default:
                break;
        }
    }
}
