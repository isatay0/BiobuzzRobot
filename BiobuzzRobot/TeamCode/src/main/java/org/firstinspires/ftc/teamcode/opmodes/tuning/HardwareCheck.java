package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerOpener;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.util.Battery;
import org.firstinspires.ftc.teamcode.util.Hubs;

/**
 * ============================================================================================
 *  TEST: Hardware Check - run this FIRST on a new robot / after rewiring. Robot on blocks!
 * ============================================================================================
 *
 * Checks every motor, encoder, servo and the odometry ONE BY ONE, so you find a wrong port, a
 * reversed motor or a loose encoder cable in 2 minutes instead of debugging "the auto is weird".
 *
 *   A / Cross       front-left  wheel alone (30%)   -> must roll FORWARD
 *   B / Circle      front-right wheel alone         -> must roll FORWARD
 *   X / Square      back-left   wheel alone         -> must roll FORWARD
 *   Y / Triangle    back-right  wheel alone         -> must roll FORWARD
 *   D-pad UP        all 4 wheels forward 30%        -> robot drives straight forward
 *   L1              flywheel motor (shooterLeft) 30% -> spins the SHOOTING way, velocity POSITIVE
 *   R1              second flywheel motor, only if RobotConfig.USE_SHOOTER_RIGHT = true
 *   R2 (analog)     flywheel                        -> note the top velocity at full R2
 *   BACK / Share    flower opener OPEN <-> CLOSED
 *   L2 (analog)     intake in        D-pad DOWN  intake out
 *   D-pad LEFT / RIGHT  gate CLOSED / OPEN
 *
 *   Odometry: push the robot by hand. Forward -> x goes UP. Left -> y goes UP.
 *             "RAW pod ticks" = the Pinpoint's own encoder counts, BEFORE any of our settings
 *             (only the direction sign is ours). Spin each pod wheel by hand: its number must
 *             change by thousands. If one never changes, that pod / cable / port is the problem.
 *             Turn left (counter-clockwise) -> heading goes UP. If not: Pinpoint Tuner.
 *
 * A wrong drive direction -> fix it in pedro/Constants.java (drivetrainConfig).
 * A wrong flywheel / intake direction -> fix it in config/RobotConfig.java.
 */
@TeleOp(name = "TEST: Hardware Check", group = "Tuning")
public class HardwareCheck extends OpMode {
    private static final double TEST_POWER = 0.3;

    private Hubs hubs;
    private Battery battery;
    private DcMotorEx fl, fr, bl, br, shooterL, shooterR, intake;
    private ServoImplEx gate;
    private PinpointLocalizer odo;
    private GoBildaPinpointDriver pinpointRaw;   // same device: raw encoder counts + status
    private boolean gateOpen = false;
    private Servo flower;
    private boolean flowerOpen = false, flowerMoved = false, backWasDown = false;

    @Override
    public void init() {
        hubs = new Hubs(hardwareMap);
        battery = new Battery(hardwareMap);
        fl = motor(Constants.drivetrainConfig.frontLeftName.get(), Constants.drivetrainConfig.frontLeftDirection.get());
        fr = motor(Constants.drivetrainConfig.frontRightName.get(), Constants.drivetrainConfig.frontRightDirection.get());
        bl = motor(Constants.drivetrainConfig.backLeftName.get(), Constants.drivetrainConfig.backLeftDirection.get());
        br = motor(Constants.drivetrainConfig.backRightName.get(), Constants.drivetrainConfig.backRightDirection.get());
        shooterL = motor(RobotConfig.SHOOTER_LEFT, RobotConfig.SHOOTER_LEFT_DIR);
        shooterR = RobotConfig.USE_SHOOTER_RIGHT ? motor(RobotConfig.SHOOTER_RIGHT, RobotConfig.SHOOTER_RIGHT_DIR) : null;
        flower = hardwareMap.tryGet(Servo.class, RobotConfig.FLOWER);
        intake = motor(RobotConfig.INTAKE, RobotConfig.INTAKE_DIR);
        gate = hardwareMap.tryGet(ServoImplEx.class, RobotConfig.GATE);
        try {
            odo = Constants.createLocalizer(hardwareMap);
            pinpointRaw = hardwareMap.tryGet(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        } catch (RuntimeException e) {
            odo = null;
        }
        telemetry.addLine("Put the robot ON BLOCKS (wheels off the ground) before pressing START.");
        telemetry.addLine(found("Drive", fl, fr, bl, br) + "   " + found("Flywheel", shooterL)
                + "   " + found("Intake", intake) + "   Gate " + (gate != null ? "OK" : "MISSING")
                + "   Pinpoint " + (odo != null ? "OK" : "MISSING"));
    }

    private DcMotorEx motor(String name, DcMotorSimple.Direction dir) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m != null) {
            m.setDirection(dir);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        return m;
    }

    private static String found(String label, DcMotorEx... motors) {
        int ok = 0;
        for (DcMotorEx m : motors) if (m != null) ok++;
        return label + " " + ok + "/" + motors.length;
    }

    @Override
    public void loop() {
        hubs.clearCache();
        battery.update();
        if (odo != null) odo.update();

        boolean all = gamepad1.dpad_up;
        set(fl, gamepad1.a || all ? TEST_POWER : 0);
        set(fr, gamepad1.b || all ? TEST_POWER : 0);
        set(bl, gamepad1.x || all ? TEST_POWER : 0);
        set(br, gamepad1.y || all ? TEST_POWER : 0);

        double both = gamepad1.right_trigger;
        set(shooterL, gamepad1.left_bumper ? TEST_POWER : both);
        set(shooterR, gamepad1.right_bumper ? TEST_POWER : both);
        set(intake, gamepad1.dpad_down ? -0.5 : gamepad1.left_trigger);

        if (gamepad1.dpad_left) gateOpen = false;
        if (gamepad1.dpad_right) gateOpen = true;
        if (gate != null) gate.setPosition(gateOpen ? Gate.OPEN : Gate.CLOSED);
        if (gamepad1.back && !backWasDown) { flowerOpen = !flowerOpen; flowerMoved = true; }
        backWasDown = gamepad1.back;
        if (flower != null && flowerMoved) flower.setPosition(flowerOpen ? FlowerOpener.OPEN : FlowerOpener.CLOSED);

        telemetry.addLine("Each wheel alone must roll FORWARD. A=FL  B=FR  X=BL  Y=BR  D-pad UP=all");
        show("Front left", fl);
        show("Front right", fr);
        show("Back left", bl);
        show("Back right", br);
        show("Flywheel (L1)", shooterL);
        if (RobotConfig.USE_SHOOTER_RIGHT) show("Flywheel 2 (R1)", shooterR);
        show("Intake (L2 / D-pad down)", intake);
        telemetry.addData("Gate (D-pad L/R)", gate == null ? "MISSING" : gateOpen ? "OPEN " + Gate.OPEN : "CLOSED " + Gate.CLOSED);
        telemetry.addData("Flower opener (BACK)", flower == null ? "MISSING" : !flowerMoved ? "not moved yet"
                : flowerOpen ? "OPEN " + FlowerOpener.OPEN : "CLOSED " + FlowerOpener.CLOSED);
        if (odo != null) {
            Pose p = odo.pose();
            telemetry.addData("Odometry", "x %.1f  y %.1f  heading %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addLine("Push forward: x UP.  Push left: y UP.  Turn left: heading UP.");
            if (pinpointRaw != null) {
                telemetry.addData("RAW pod ticks", "X port %d   Y port %d   (status %s)",
                        pinpointRaw.getEncoderX(), pinpointRaw.getEncoderY(), pinpointRaw.getDeviceStatus());
                telemetry.addLine("Spin each pod wheel by hand: its RAW number must change by thousands.");
            }
        } else {
            telemetry.addData("Odometry", "Pinpoint \"%s\" NOT FOUND", Constants.localizerConfig.name.get());
        }
        telemetry.addData("Battery", "%.2f V", battery.volts());
    }

    private static void set(DcMotorEx m, double power) {
        if (m != null) m.setPower(power);
    }

    private void show(String label, DcMotorEx m) {
        if (m == null) {
            telemetry.addData(label, "MISSING from configuration");
            return;
        }
        telemetry.addData(label, "pwr %.2f  enc %d  vel %.0f t/s", m.getPower(), m.getCurrentPosition(), m.getVelocity());
    }

    @Override
    public void stop() {
        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br, shooterL, shooterR, intake}) set(m, 0);
    }
}
