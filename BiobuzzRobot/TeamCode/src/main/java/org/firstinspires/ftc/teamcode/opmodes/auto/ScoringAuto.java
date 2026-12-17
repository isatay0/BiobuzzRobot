package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.line;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.config.FieldConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * ============================================================================================
 *  SCORING AUTO - shoot the preload, collect + shoot flower 1, collect + shoot flower 2, stop.
 * ============================================================================================
 *
 * On the Driver Hub: "AUTO RED: score" and "AUTO BLUE: score" (RedScoringAuto / BlueScoringAuto).
 * Nothing to choose in INIT: put the robot on START 1 (shown on the screen) and press START.
 *
 *   DRIVE_TO_SHOOT -> SHOOT (preload)
 *     -> DRIVE_TO_FLOWER 1 -> COLLECT 1 (intake on, slow) -> DRIVE_TO_SHOOT -> SHOOT
 *     -> DRIVE_TO_FLOWER 2 -> COLLECT 2 (intake on, slow) -> DRIVE_TO_SHOOT -> SHOOT
 *     -> DONE (the robot stops and holds its position)
 *
 * Shooting = the same as TeleOp R1: turn to the target, flywheel speed from the lookup table for
 * this distance, feed every ball. The flywheel already spins up on the way to the shooting spot.
 * Time guard: a flower trip only starts if FLOWER_TRIP_SEC still fits in the 30 s.
 *
 * ALL POSITIONS are in config/FieldConstants.java (START_1, SHOOT_1/2, FLOWER_1/2), written for
 * RED; blue is mirrored automatically. Measure them with "TUNE: Pose Recorder".
 *
 * Needs Pedro's Foresight tuned (pedro/Constants.java). Until then use BACKUP AUTO.
 */
@Configurable
public abstract class ScoringAuto extends AutoBase {

    // ---- Speeds (fraction of full speed) and time limits ----
    public static double COLLECT_SPEED = 0.45;          // slow while intaking, so balls go IN
    public static double DRIVE_TIMEOUT = 3.5;           // any normal drive
    public static double COLLECT_TIMEOUT = 2.5;
    public static double SHOT_TIMEOUT = 5.0;            // a whole volley
    public static double INTAKE_AFTER_COLLECT_SEC = 0.6; // keep intaking a bit while driving away
    public static double FLOWER_TRIP_SEC = 8.0;         // seconds one flower trip + shot takes
    // true = open the flower opener on arrival at each flower and close it after collecting.
    // Leave false if the opener isn't needed to collect a flower.
    public static boolean OPEN_FLOWER_AT_PICKUP = false;
    public static int FLOWERS = 2;                      // how many flowers to collect (0..2)

    private enum Step { DRIVE_TO_SHOOT, SHOOT, DRIVE_TO_FLOWER, COLLECT, DONE }

    private Step step = Step.DRIVE_TO_SHOOT;
    private int flowersDone = 0;
    private int volleysBefore = 0;

    /** RED or BLUE: set by the small RedScoringAuto / BlueScoringAuto classes. */
    protected abstract Alliance side();

    // ========================================================================= init ========

    @Override
    protected void onInit() {
        alliance = side();
        robot.alliance = alliance;
        // Hold the preloaded balls: close the gate now. (Check your season's rules about servos
        // moving during INIT; if not allowed, remove these two lines.)
        robot.gate.close();
        robot.gate.update();
    }

    @Override
    protected void onInitLoop() {
        Pose start = FieldConstants.scoreStart(alliance);
        telemetry.addLine("=== AUTO " + alliance + ": SCORE (preload + " + FLOWERS + " flowers) ===");
        telemetry.addData("Start pose", "x %.1f  y %.1f  h %.0f deg  (place the robot CENTER here)",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        showReadiness();
    }

    @Override
    protected void onStart() {
        robot.drive.setPose(FieldConstants.scoreStart(alliance));
        go(Step.DRIVE_TO_SHOOT);
    }

    // ========================================================================= loop ========

    @Override
    protected void onLoop() {
        autoHousekeeping();
        if (!canFollowPaths()) {             // never move without a tuned follower
            telemetry.addLine("Auto disabled: Foresight not tuned / no Pinpoint. Use BACKUP AUTO.");
            return;
        }

        boolean haveShooter = robot.flywheel.available();

        switch (step) {
            case DRIVE_TO_SHOOT:
                robot.shooter.setSpinUp(haveShooter);       // spin up on the way
                keepIntakingBriefly();
                if (pathDone()) go(Step.SHOOT);
                break;

            case SHOOT:
                if (!haveShooter) {                          // no flywheel: just do the paths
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

            case DRIVE_TO_FLOWER:
                robot.shooter.setSpinUp(false);
                robot.shooter.setDriverIntake(Intake.COLLECT_POWER);
                if (pathDone()) go(Step.COLLECT);
                break;

            case COLLECT:
                robot.shooter.setDriverIntake(Intake.COLLECT_POWER);
                if (pathDone()) {
                    flowersDone++;
                    if (OPEN_FLOWER_AT_PICKUP) robot.flower.close();
                    go(Step.DRIVE_TO_SHOOT);
                }
                break;

            case DONE:
            default:
                robot.shooter.setDriverIntake(0);
                robot.shooter.setSpinUp(false);
                break;
        }

        telemetry.addData("Flowers collected", "%d of %d", flowersDone, FLOWERS);
        addAutoTelemetry();
    }

    /** After a volley: the next flower if there is one (and time for it), otherwise stop. */
    private void afterShot() {
        boolean moreFlowers = flowersDone < Math.min(2, FLOWERS);
        if (moreFlowers && timeLeft() > FLOWER_TRIP_SEC) go(Step.DRIVE_TO_FLOWER);
        else go(Step.DONE);
    }

    /** Intake keeps running for a moment after collecting, so the last ball gets pulled in. */
    private void keepIntakingBriefly() {
        boolean justCollected = flowersDone > 0 && stepSeconds() < INTAKE_AFTER_COLLECT_SEC;
        robot.shooter.setDriverIntake(justCollected ? Intake.COLLECT_POWER : 0);
    }

    /**
     * Enter a step: this is where each step STARTS its action (path, shot). The switch above only
     * WAITS for it to finish.
     */
    private void go(Step next) {
        step = next;
        beginStep(next.name() + (next == Step.DRIVE_TO_FLOWER || next == Step.COLLECT ? " " + (flowersDone + 1) : ""));
        int flower = flowersDone + 1;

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
                if (robot.flywheel.available()) robot.shooter.requestShot();
                break;

            case DRIVE_TO_FLOWER: {
                Pose approach = FieldConstants.flowerApproach(alliance, flower);
                if (alreadyAt(approach, 1.0)) {
                    go(Step.COLLECT);
                    return;
                }
                startPath(lineToFacingTravel(approach), DRIVE_TIMEOUT);
                break;
            }
            case COLLECT: {
                if (OPEN_FLOWER_AT_PICKUP) robot.flower.open();
                Pose from = robot.drive.pose();
                Pose to = FieldConstants.flowerEnd(alliance, flower);
                Path sweep = line(from, to).tangent();   // intake (robot front) leads the way
                startPath(slow(sweep, COLLECT_SPEED), COLLECT_TIMEOUT);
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
