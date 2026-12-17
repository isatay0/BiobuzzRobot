package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.control.LookupTable;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.subsystems.Targeting;
import org.firstinspires.ftc.teamcode.util.GamepadEx.Button;
import org.firstinspires.ftc.teamcode.util.RobotFiles;

import java.util.Locale;

/**
 * ============================================================================================
 *  TUNE: Shot LUT Finder - fills the distance -> flywheel speed table. docs/03_LOOKUP_TABLES.md
 * ============================================================================================
 *
 * It is the normal TeleOp (drive, R1 auto-shot with aiming, R2 intake...) plus:
 *
 *   D-pad UP / DOWN   speed +/- 25 for THIS distance (shots short -> UP, long -> DOWN)
 *   A / Cross         RECORD: "this distance = this speed" into the live table
 *   X / Square        delete the recorded point nearest to the current distance
 *   START / Options   save the table to the robot (/sdcard/FIRST/biobuzz/shot_lut.txt)
 *
 * Procedure:
 *   0. PREREQUISITES: flywheel PIDF tuned, heading PID tuned, odometry correct, battery > 12.8 V.
 *      The robot must know where it is: start on the RESET spot (or after an Auto).
 *   1. Drive to the closest distance you will shoot from. STOP moving.
 *   2. R1 to shoot. Short? D-pad UP. Long? D-pad DOWN. Repeat until 3 volleys in a row score.
 *   3. A to record. Drive ~12 in farther. Repeat to your longest shot.
 *   4. Copy the two printed lines into subsystems/Targeting.java (LUT_DIST / LUT_VEL).
 */
@Configurable
@TeleOp(name = "TUNE: Shot LUT Finder", group = "Tuning")
public class ShotLutFinder extends MainTeleOp {

    public static double TRIM_STEP = 25;

    private LookupTable table;
    private String message = "";

    @Override
    protected boolean faceButtonsReserved() { return true; }

    @Override
    protected String title() { return "LUT FINDER"; }

    @Override
    protected void onStart() {
        super.onStart();
        table = new LookupTable(Targeting.LUT_DIST, Targeting.LUT_VEL);   // start from the current table
        robot.targeting.setOverrideTable(table);
    }

    @Override
    protected void extraControls() {
        double distance = robot.targeting.distance();
        if (driver.pressed(Button.DPAD_UP)) robot.targeting.addTrim(TRIM_STEP);
        if (driver.pressed(Button.DPAD_DOWN)) robot.targeting.addTrim(-TRIM_STEP);
        double speedNow = robot.targeting.lutSpeed();      // table value + trim

        if (driver.pressed(Button.A)) {
            double speed = Math.round(speedNow / 5.0) * 5.0;
            double dist = Math.round(distance);
            table.put(dist, speed);
            robot.targeting.resetTrim();                   // the table itself now has this speed
            message = String.format(Locale.US, "recorded %.0f in = %.0f ticks/s", dist, speed);
            RobotLog.ii("LUT", "%s\n%s", message, table.toJava("LUT_DIST", "LUT_VEL"));
        }
        if (driver.pressed(Button.X)) {
            message = table.removeNear(distance) ? "deleted the point nearest " + Math.round(distance) + " in" : "table empty";
        }
        if (driver.pressed(Button.START)) {
            message = RobotFiles.write("shot_lut.txt", table.toJava("LUT_DIST", "LUT_VEL"))
                    ? "saved to /sdcard/FIRST/biobuzz/shot_lut.txt" : "SAVE FAILED";
        }

        double speedMag = Math.hypot(robot.drive.velocity().vx, robot.drive.velocity().vy);
        telemetry.addData("Distance / speed", "%.1f in  ->  %.0f ticks/s (trim %+.0f)", distance, speedNow, robot.targeting.trim());
        if (speedMag > 2) telemetry.addLine("Robot is MOVING: stop before recording");
        if (!message.isEmpty()) telemetry.addData("Last", message);
        telemetry.addLine(table.toJava("LUT_DIST", "LUT_VEL"));
        telemetry.addLine("A = record   X = delete nearest   START = save file   D-pad UP/DOWN = speed");
    }

    @Override
    protected void onStop() {
        super.onStop();
        if (table != null) RobotFiles.write("shot_lut_autosave.txt", table.toJava("LUT_DIST", "LUT_VEL"));
    }
}
