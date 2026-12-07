package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.util.ReadWriteFile;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/**
 * Saves tuning results as text files ON THE ROBOT, so a value found in a tuning session survives an
 * app restart even if nobody wrote it down:
 *     /sdcard/FIRST/biobuzz/<name>
 * Read them in Android Studio: View -> Tool Windows -> Device Explorer (robot connected),
 * or on the Control Hub web page (http://192.168.43.1:8080).
 *
 * The Java files are still the "source of truth": copy the printed values into them.
 */
public final class RobotFiles {
    private RobotFiles() {}

    public static File folder() {
        File dir = new File(AppUtil.FIRST_FOLDER, "biobuzz");
        //noinspection ResultOfMethodCallIgnored
        dir.mkdirs();
        return dir;
    }

    /** Overwrites the file. Returns false (and logs) if it failed. */
    public static boolean write(String name, String text) {
        try {
            ReadWriteFile.writeFile(new File(folder(), name), text);
            return true;
        } catch (RuntimeException e) {
            RobotLog.ee("RobotFiles", e, "could not write %s", name);
            return false;
        }
    }

    /** The file's text, or "" if it doesn't exist. */
    public static String read(String name) {
        File f = new File(folder(), name);
        return f.exists() ? ReadWriteFile.readFile(f) : "";
    }
}
