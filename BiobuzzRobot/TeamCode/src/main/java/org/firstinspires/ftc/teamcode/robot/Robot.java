package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.DriveBase;
import org.firstinspires.ftc.teamcode.subsystems.FlowerOpener;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Targeting;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Battery;
import org.firstinspires.ftc.teamcode.util.Hubs;

/**
 * ============================================================================================
 *  ROBOT - builds every subsystem once, in one place. TeleOp, Auto and the tuners all use it.
 * ============================================================================================
 *
 * Every loop follows the same 3 steps (RobotOpMode does this for you):
 *
 *   1. robot.read()    sensors:  clear bulk cache, battery, odometry, targeting math
 *   2. (your OpMode)   decide:   read gamepads / auto state machine, give commands
 *   3. robot.write()   act:      shooter state machine -> flywheel PIDF, gate, intake powers
 *
 * READ -> DECIDE -> WRITE. Every decision in a loop sees the same fresh sensor data, and the
 * motors get exactly one command per loop. This structure is used by most top FTC teams.
 *
 * To add a mechanism: make a class in subsystems/ (implements Subsystem), add a field here,
 * create it in the constructor, call its update()/stop()/addTelemetry() below. Done.
 */
public class Robot {
    public final Hubs hubs;
    public final Battery battery;
    public final DriveBase drive;
    public final Flywheel flywheel;
    public final Intake intake;
    public final Gate gate;
    public final Targeting targeting;
    public final Shooter shooter;
    public final FlowerOpener flower;

    /** Which alliance we are. TeleOp/Auto set it in init. Targeting and mirroring use it. */
    public Alliance alliance = Alliance.RED;

    /**
     * @param wantFollower true = also create the Pedro path follower (if Foresight is tuned).
     */
    public Robot(HardwareMap hardwareMap, boolean wantFollower) {
        hubs = new Hubs(hardwareMap);        // FIRST: bulk reads for everything after
        battery = new Battery(hardwareMap);
        drive = new DriveBase(hardwareMap, wantFollower);
        flywheel = new Flywheel(hardwareMap, battery);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        targeting = new Targeting();
        shooter = new Shooter(flywheel, gate, intake, targeting);
        flower = new FlowerOpener(hardwareMap);
    }

    /** STEP 1 of every loop: fresh sensor data. */
    public void read() {
        hubs.clearCache();
        battery.update();
        drive.update();
        targeting.update(drive.pose(), alliance);
    }

    /** STEP 3 of every loop: run the mechanism state machines and write motor powers. */
    public void write() {
        shooter.update();   // also updates flywheel, gate, intake
        flower.update();
    }

    /** Everything to a safe state. */
    public void stop() {
        drive.stop();
        shooter.stop();
        flower.stop();
    }

    public void addTelemetry(Telemetry t) {
        drive.addTelemetry(t);
        targeting.addTelemetry(t);
        shooter.addTelemetry(t);
        flywheel.addTelemetry(t);
        intake.addTelemetry(t);
        gate.addTelemetry(t);
        flower.addTelemetry(t);
        t.addData("Battery", "%.1f V", battery.volts());
    }
}
