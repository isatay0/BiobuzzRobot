package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;   // used by the foresightConfig block AutoTune prints
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;              // used by the foresightConfig block AutoTune prints
import com.pedropathing.math.Vector2D;            // used by the foresightConfig block AutoTune prints
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * ============================================================================================
 *  PEDRO PATHING 3 SETUP  (drivetrain + odometry + path follower)
 * ============================================================================================
 *
 * Pedro builds a "Follower" (the thing that drives paths in Autonomous) out of 3 parts:
 *
 *   Localizer  = WHERE is the robot?        -> PinpointLocalizer + localizerConfig
 *   Drivetrain = HOW does the robot move?   -> Mecanum           + drivetrainConfig
 *   Algorithm  = HOW does it follow a path? -> Foresight         + foresightConfig
 *
 * You do NOT have to guess these numbers. Pedro's AutoTune web page measures them:
 *   1. Full install of the app, connect the laptop to the robot Wi-Fi.
 *   2. Open http://192.168.43.1:10158
 *   3. Run, in this order (they are listed in pedro/Tuning.java):
 *        "1. Mecanum Tuner"   -> paste the result over drivetrainConfig below
 *        "2. Pinpoint Tuner"  -> paste the result over localizerConfig below
 *        "4. Tests" (Localization / Odometry) -> check odometry is correct BEFORE step 3
 *        "3. Foresight Tuner" -> paste the result over foresightConfig below (replace null)
 *        "4. Tests" (Hold / Line / Curve) -> final check
 *   Full walkthrough: docs/06_TUNING_ORDER.md
 *
 * IMPORTANT: Our TeleOp only needs the Localizer + Drivetrain, so it already works BEFORE
 * Foresight is tuned. The path-following Autonomous needs all three.
 *
 * Pedro conventions (memorize these, they are used everywhere in our code):
 *   - Units: INCHES, headings in RADIANS (use Math.toRadians(deg)).
 *   - The field is 144 x 144 inches, (0,0) is a field corner.
 *   - Robot frame: +forward, +strafe = LEFT, +turn = COUNTER-CLOCKWISE (CCW).
 *     So the gamepad X axes get a minus sign:  strafe = -left_stick_x,  turn = -right_stick_x.
 */
public class Constants {

    // ------------------------------------------------------------------------------------------
    // DRIVETRAIN. Names = the names in the Driver Hub robot configuration.
    // Names + directions come from our old MecanumDriveTeleOp ("lfd", "lba", "rbd", "Rfd";
    // left side REVERSE, right side FORWARD). The "1. Mecanum Tuner" checks every direction.
    // ------------------------------------------------------------------------------------------
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lfd");
        c.backLeftName.set("lba");
        c.frontRightName.set("Rfd");
        c.backRightName.set("rbd");

        // All four were flipped on 2026-12-08: with the old values the robot drove backwards
        // (field-centric looked like the other alliance) and the right stick turned the wrong
        // way. Flipping EVERY motor fixes both at once. Check with "TEST: Hardware Check":
        // each wheel alone (A/B/X/Y) and D-pad UP must roll the robot FORWARD.
        // All four flipped 2026-12-17 (team: every wheel was rolling backwards).
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

        // BRAKE when the driver lets go of the sticks (robot stops instead of rolling).
        c.manualBrakeMode.set(true);
    });

    // ------------------------------------------------------------------------------------------
    // ODOMETRY (goBILDA Pinpoint). Measured with "2. Pinpoint Tuner" on 2026-12-18.
    //   xPodOffset = how far LEFT of the robot center the FORWARD pod is (inches, right = negative)
    //   yPodOffset = how far FORWARD of the robot center the STRAFE pod is (inches, back = negative)
    // FORWARD pod -> Pinpoint X port, STRAFE pod -> Y port. Re-run the tuner if the pods or cables move.
    // ------------------------------------------------------------------------------------------
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.xPodOffset.set(3.6137591384527257);   // Pinpoint Tuner 2026-12-18 (both pods counting cleanly)
        c.yPodOffset.set(-0.09953018248550535); // Pinpoint Tuner 2026-12-18 (both pods counting cleanly)
        c.offsetUnits.set(DistanceUnit.INCH);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD); // Pinpoint Tuner 2026-12-18
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);        // Pinpoint Tuner 2026-12-18
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);        // Pinpoint Tuner 2026-12-18
    });

    // ------------------------------------------------------------------------------------------
    // PATH FOLLOWING (Foresight). TODO: run "3. Foresight Tuner" and replace null with its block:
    //
    //   public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
    //       Controller primaryTranslationalForward = Controller.proportional(...);
    //       ...
    //       c.maxAchievableForwardVelocity.set(...);
    //       ...
    //   });
    //
    // It stays null until then on purpose: ForesightConfig refuses guessed/missing values, and
    // a wrong guess would make the robot drive dangerously in Auto.
    // ------------------------------------------------------------------------------------------
    public static ForesightConfig foresightConfig = null;

    /** true once the Foresight Tuner result has been pasted above. */
    public static boolean foresightTuned() {
        return foresightConfig != null;
    }

    /** Localizer only (works before Foresight is tuned). */
    public static PinpointLocalizer createLocalizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }

    /** Drivetrain only (works before Foresight is tuned). */
    public static Mecanum createDrivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    /** Full path follower from an existing localizer + drivetrain. Needs Foresight. */
    public static Follower createFollower(PinpointLocalizer localizer, Mecanum drivetrain) {
        if (!foresightTuned()) {
            throw new IllegalStateException("Foresight is not tuned yet. Run \"3. Foresight Tuner\" in "
                    + "AutoTune (http://192.168.43.1:10158) and paste its block into pedro/Constants.java.");
        }
        return new Follower(localizer, drivetrain, new Foresight(foresightConfig));
    }
}
