package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * Pedro AutoTune procedures. Every @Tuner method below shows up as a button on the AutoTune web
 * page the robot hosts (robot Wi-Fi -> http://192.168.43.1:10158). Run them top to bottom.
 *
 * The files in pedro/procedures/ are copied unchanged from the official Pedro Quickstart, so
 * future Pedro updates can be copied over them. Do not edit them.
 *
 * WARNING: the robot moves as soon as you click a tuner. Keep 2-4 tiles clear around it, and keep
 * someone at the Driver Hub: the tuner shows up there as a running OpMode, so STOP ends it.
 */
public class Tuning {
    @Tuner(name = "1. Mecanum Tuner")
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner(name = "2. Pinpoint Tuner")
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    @Tuner(name = "3. Foresight Tuner")
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                h -> new PinpointLocalizer(h, Constants.localizerConfig),
                h -> new Mecanum(h, Constants.drivetrainConfig));
    }

    // Localization, odometry, pose and driving tests work before Foresight is tuned.
    // Hold, line and curve tests need Foresight.
    @Tuner(name = "4. Tests")
    public static Procedure tests() {
        return new Tests(
                h -> new Mecanum(h, Constants.drivetrainConfig),
                h -> new PinpointLocalizer(h, Constants.localizerConfig),
                Constants.foresightTuned() ? () -> new Foresight(Constants.foresightConfig) : null);
    }
}
