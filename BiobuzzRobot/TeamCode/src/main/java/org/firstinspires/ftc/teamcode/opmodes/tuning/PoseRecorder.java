package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.FieldConstants;
import org.firstinspires.ftc.teamcode.opmodes.RobotOpMode;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.GamepadEx;
import org.firstinspires.ftc.teamcode.util.GamepadEx.Button;
import org.firstinspires.ftc.teamcode.util.RobotFiles;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * ============================================================================================
 *  TUNE: Pose Recorder - measure field positions for Autonomous (and check odometry).
 * ============================================================================================
 *
 * Instead of measuring the field with a tape and guessing coordinates, let the odometry do it:
 *   1. INIT: choose alliance (D-pad L/R) and the KNOWN spot the robot starts on (D-pad UP/DOWN).
 *   2. Place the robot exactly there. START.
 *   3. Drive slowly (sticks) or PUSH the robot to a place you care about (a shooting spot, the
 *      start of a pickup, the park zone...).
 *   4. A / Cross = record. It prints the pose in RED coordinates (converted if you are blue),
 *      ready to paste into config/FieldConstants.java.
 *   X / Square = delete last.   START / Options = save the list to the robot.
 *
 * Odometry check: drive a lap around the field and come back to the start spot: the pose
 * should read the start again (within ~1 inch / ~1 degree). If not, run the Pinpoint Tuner.
 */
@TeleOp(name = "TUNE: Pose Recorder", group = "Tuning")
public class PoseRecorder extends RobotOpMode {

    private static final String[] STARTS = { "START 1", "START 2", "RESET spot" };
    private Alliance alliance = Alliance.RED;
    private int startChoice = 0;
    private final List<String> records = new ArrayList<>();
    private String message = "";

    @Override
    protected void onInit() { }

    @Override
    protected void onInitLoop() {
        if (driver.pressed(Button.DPAD_LEFT)) alliance = Alliance.RED;
        if (driver.pressed(Button.DPAD_RIGHT)) alliance = Alliance.BLUE;
        if (driver.pressed(Button.DPAD_UP)) startChoice = (startChoice + STARTS.length - 1) % STARTS.length;
        if (driver.pressed(Button.DPAD_DOWN)) startChoice = (startChoice + 1) % STARTS.length;
        Pose s = startPose();
        telemetry.addData("Alliance (D-pad L/R)", alliance);
        telemetry.addData("Robot starts on (D-pad U/D)", "%s: x %.1f y %.1f h %.0f", STARTS[startChoice], s.x(), s.y(), Math.toDegrees(s.heading()));
    }

    private Pose startPose() {
        if (startChoice == 2) return FieldConstants.resetPose(alliance);
        return FieldConstants.start(alliance, startChoice + 1);
    }

    @Override
    protected void onStart() {
        robot.alliance = alliance;
        robot.drive.setPose(startPose());
    }

    @Override
    protected boolean showRobotTelemetry() { return false; }

    @Override
    protected void onLoop() {
        double slow = driver.down(Button.RIGHT_BUMPER) ? 0.25 : 0.5;
        robot.drive.drive(GamepadEx.shape(-driver.leftY(), 0.05, 0.3) * slow,
                GamepadEx.shape(-driver.leftX(), 0.05, 0.3) * slow,
                GamepadEx.shape(-driver.rightX(), 0.05, 0.3) * slow);

        Pose field = robot.drive.pose();
        Pose red = alliance.convert(field);   // converting again gives the RED-side numbers

        if (driver.pressed(Button.A)) {
            String line = String.format(Locale.US, "#%d  X = %.1f, Y = %.1f, H = %.0f;   // red coords",
                    records.size() + 1, red.x(), red.y(), Math.toDegrees(red.heading()));
            records.add(line);
            RobotLog.ii("PoseRecorder", line);
            message = "recorded " + line;
        }
        if (driver.pressed(Button.X) && !records.isEmpty()) records.remove(records.size() - 1);
        if (driver.pressed(Button.START)) {
            StringBuilder sb = new StringBuilder();
            for (String r : records) sb.append(r).append('\n');
            message = RobotFiles.write("poses.txt", sb.toString()) ? "saved /sdcard/FIRST/biobuzz/poses.txt" : "SAVE FAILED";
        }

        telemetry.addData("Field pose", "x %.1f  y %.1f  h %.1f deg", field.x(), field.y(), Math.toDegrees(field.heading()));
        telemetry.addData("RED coords", "x %.1f  y %.1f  h %.1f deg", red.x(), red.y(), Math.toDegrees(red.heading()));
        telemetry.addData("Odometry", robot.drive.odometryReady() ? "READY" : "NOT READY");
        telemetry.addLine("A = record   X = delete last   START = save   R1 = slower");
        if (!message.isEmpty()) telemetry.addLine(message);
        for (String r : records) telemetry.addLine(r);
    }
}
