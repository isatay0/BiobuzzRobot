package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.FieldConstants;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * ============================================================================================
 *  PARK AUTO - drive from START 2 into our LOADING ZONE and stop. Nothing else.
 * ============================================================================================
 *
 * On the Driver Hub: "AUTO RED: park only" and "AUTO BLUE: park only" (RedParkAuto / BluePark
 * Auto). Put the robot on START 2 (shown on the screen) and press START.
 *
 * Positions: FieldConstants.START_2 and PARK (RED; blue is mirrored automatically).
 * DELAY_SEC waits before moving, if your partner needs the space first.
 * Needs Pedro's Foresight tuned (pedro/Constants.java). Until then use BACKUP AUTO.
 */
@Configurable
public abstract class ParkAuto extends AutoBase {

    public static double DELAY_SEC = 0;
    public static double DRIVE_TIMEOUT = 5.0;

    private enum Step { DELAY, DRIVE_TO_PARK, DONE }

    private Step step = Step.DELAY;

    /** RED or BLUE: set by the small RedParkAuto / BlueParkAuto classes. */
    protected abstract Alliance side();

    @Override
    protected void onInit() {
        alliance = side();
        robot.alliance = alliance;
    }

    @Override
    protected void onInitLoop() {
        Pose start = FieldConstants.parkStart(alliance);
        telemetry.addLine("=== AUTO " + alliance + ": PARK ONLY ===");
        telemetry.addData("Start pose", "x %.1f  y %.1f  h %.0f deg  (place the robot CENTER here)",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        showReadiness();
    }

    @Override
    protected void onStart() {
        robot.drive.setPose(FieldConstants.parkStart(alliance));
        step = Step.DELAY;
        beginStep(step.name());
    }

    @Override
    protected void onLoop() {
        autoHousekeeping();
        if (!canFollowPaths()) {
            telemetry.addLine("Auto disabled: Foresight not tuned / no Pinpoint. Use BACKUP AUTO.");
            return;
        }

        switch (step) {
            case DELAY:
                if (stepSeconds() >= DELAY_SEC) {
                    step = Step.DRIVE_TO_PARK;
                    beginStep(step.name());
                    Pose park = FieldConstants.park(alliance);
                    startPath(lineTo(park, park.heading()), DRIVE_TIMEOUT);
                }
                break;

            case DRIVE_TO_PARK:
                if (pathDone()) {
                    step = Step.DONE;
                    beginStep(step.name());
                    robot.drive.hold(robot.drive.pose());   // stay put, push back if hit
                }
                break;

            case DONE:
            default:
                break;
        }
        addAutoTelemetry();
    }
}
