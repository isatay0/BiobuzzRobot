package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * INTAKE - the roller that pulls pollen in and also pushes it up into the flywheel when shooting.
 *
 * It does not decide anything by itself: the Shooter state machine (or the driver, when not
 * shooting) gives it a power every loop. Positive = in.
 */
@Configurable
public class Intake implements Subsystem {
    public static double COLLECT_POWER = 1.0;   // picking up from the floor
    public static double REVERSE_POWER = -0.6;  // spitting out (jams, too many balls)
    public static double FEED_POWER = 1.0;      // pushing balls into the flywheel while shooting

    private final DcMotorEx motor, motor2;
    private double power = 0;

    public Intake(HardwareMap hw) {
        motor = setUp(hw, RobotConfig.INTAKE, RobotConfig.INTAKE_DIR);
        motor2 = setUp(hw, RobotConfig.INTAKE_2, RobotConfig.INTAKE_2_DIR);   // optional
    }

    private static DcMotorEx setUp(HardwareMap hw, String name, DcMotor.Direction dir) {
        DcMotorEx m = hw.tryGet(DcMotorEx.class, name);
        if (m == null) return null;
        m.setDirection(dir);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // BRAKE: when a feed pulse ends, stop NOW so the next ball doesn't roll in.
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setPower(0);
        return m;
    }

    /** -1..1, positive = in. Applied in update(). */
    public void setPower(double p) {
        power = Math.max(-1, Math.min(1, p));
    }

    @Override
    public void update() {
        if (motor != null) motor.setPower(power);
        if (motor2 != null) motor2.setPower(power);
    }

    @Override
    public void stop() {
        power = 0;
        update();
    }

    public double power() { return power; }

    public boolean available() { return motor != null; }

    @Override
    public void addTelemetry(Telemetry t) {
        t.addData("Intake", motor == null ? "NOT CONFIGURED (" + RobotConfig.INTAKE + ")"
                : String.format(java.util.Locale.US, "%.0f%%  (%s)", power * 100,
                        motor2 != null ? "2 motors" : "1 motor, no \"" + RobotConfig.INTAKE_2 + "\" in config"));
    }
}
