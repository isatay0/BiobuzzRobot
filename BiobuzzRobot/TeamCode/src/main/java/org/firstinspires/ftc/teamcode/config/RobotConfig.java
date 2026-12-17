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
 *   shooterLeft    goBILDA 6000 rpm motor       THE flywheel motor, encoder cable plugged in
 *   (shooterRight) goBILDA 6000 rpm motor       second flywheel motor: BROKEN, not used for now
 *   flower         Servo                        flower opener (L1 in TeleOp toggles open/closed)
 *   intake         motor                        Expansion Hub motor port 3
 *   gate           Servo (goBILDA 2000-0025-0003) Expansion Hub servo port 1
 *
 * Want to add a mechanism later? Add its name here, make a class in subsystems/, create it in
 * robot/Robot.java. That's the whole pattern. (docs/00_ARCHITECTURE.md)
 */
public final class RobotConfig {
    private RobotConfig() {}

    // ---- Flywheel: ONE motor for now (the second one broke) ----
    // Positive power must = shooting direction AND positive velocity.
    // Check with "TEST: Hardware Check" (L1 spins it): wrong way -> flip SHOOTER_LEFT_DIR.
    public static final String SHOOTER_LEFT = "shooterLeft";
    public static final DcMotorSimple.Direction SHOOTER_LEFT_DIR = DcMotorSimple.Direction.FORWARD;
    // Second motor. USE_SHOOTER_RIGHT = false: it is ignored even if it is still in the Driver Hub
    // configuration. When it is replaced: set true (it faces the first motor, so it needs the
    // OPPOSITE direction, otherwise the two motors fight and the shot is weak).
    public static final boolean USE_SHOOTER_RIGHT = false;
    public static final String SHOOTER_RIGHT = "shooterRight";
    public static final DcMotorSimple.Direction SHOOTER_RIGHT_DIR = DcMotorSimple.Direction.REVERSE;

    // ---- Intake ----
    public static final String INTAKE = "intake";
    public static final DcMotorSimple.Direction INTAKE_DIR = DcMotorSimple.Direction.FORWARD;
    // Second intake motor: gets the SAME power as "intake" (R2 in / L2 out drive both).
    // If it is not in the configuration it is simply skipped. If it pulls the wrong way in
    // "TEST: Hardware Check" (left stick button = this motor alone), flip INTAKE_2_DIR.
    public static final String INTAKE_2 = "intake2";
    public static final DcMotorSimple.Direction INTAKE_2_DIR = DcMotorSimple.Direction.FORWARD;

    // ---- Flower opener servo (positions OPEN / CLOSED in subsystems/FlowerOpener.java) ----
    public static final String FLOWER = "flower";

    // ---- Gate servo ----
    public static final String GATE = "gate";
    // goBILDA 2000-0025-0003 in positional mode: 500-2500 us pulse = full 300 degree range.
    public static final double GATE_PWM_MIN_US = 500, GATE_PWM_MAX_US = 2500;
}
