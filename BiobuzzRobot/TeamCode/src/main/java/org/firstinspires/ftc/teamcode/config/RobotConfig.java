package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * ============================================================================================
 *  HARDWARE NAMES + DIRECTIONS (everything except the drivetrain and odometry).
 * ============================================================================================
 *
 * The NAMES must match the Driver Hub robot configuration EXACTLY (capital letters too).
 * Driver Hub: ... menu -> Configure Robot -> (your config) -> Control Hub / Expansion Hub.
 *
 * Drivetrain + Pinpoint names live in pedro/Constants.java (because Pedro's AutoTune prints them
 * there). Full table of all names: README_TEAM.md -> "Driver Hub configuration".
 *
 *   Name           Type                         Where (from our old code)
 *   lfd/lba/rbd/Rfd  goBILDA 5203 motor         drive (see pedro/Constants)
 *   pinpoint       goBILDA Pinpoint Odometry    I2C port (see pedro/Constants)
 *   shooterLeft    goBILDA 6000 rpm motor       flywheel motor 1, encoder cable plugged in
 *   shooterRight   goBILDA 6000 rpm motor       flywheel motor 2, encoder cable plugged in
 *   intake         motor                        Expansion Hub motor port 3
 *   gate           Servo (goBILDA 2000-0025-0003) Expansion Hub servo port 1
 *
 * Want to add a mechanism later? Add its name here, make a class in subsystems/, create it in
 * robot/Robot.java. That's the whole pattern. (docs/00_ARCHITECTURE.md)
 */
public final class RobotConfig {
    private RobotConfig() {}

    // ---- Flywheel (2 motors on one shaft) ----
    public static final String SHOOTER_LEFT = "shooterLeft";
    public static final String SHOOTER_RIGHT = "shooterRight";
    // Positive power must = shooting direction AND positive velocity, for EACH motor.
    // The two motors face each other, so they need OPPOSITE directions. When both were the same
    // (both REVERSE, then both FORWARD) one motor fought the other: weak shot (~30 cm) no matter
    // the target speed. Check with "TEST: Hardware Check": L1 alone and R1 alone must EACH spin
    // the wheel the shooting way. Wrong way for both -> swap these two values.
    public static final DcMotorSimple.Direction SHOOTER_LEFT_DIR = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction SHOOTER_RIGHT_DIR = DcMotorSimple.Direction.REVERSE;

    // ---- Intake ----
    public static final String INTAKE = "intake";
    public static final DcMotorSimple.Direction INTAKE_DIR = DcMotorSimple.Direction.FORWARD;
    // Optional second intake motor. If it is not in the configuration it is simply skipped.
    public static final String INTAKE_2 = "intake2";
    public static final DcMotorSimple.Direction INTAKE_2_DIR = DcMotorSimple.Direction.FORWARD;

    // ---- Gate servo ----
    public static final String GATE = "gate";
    // goBILDA 2000-0025-0003 in positional mode: 500-2500 us pulse = full 300 degree range.
    public static final double GATE_PWM_MIN_US = 500, GATE_PWM_MAX_US = 2500;
}
