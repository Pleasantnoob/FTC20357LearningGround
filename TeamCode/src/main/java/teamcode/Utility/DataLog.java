package teamcode.Utility;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Writes one CSV row per loop to /sdcard/FIRST/data/<name>_<date-time>.csv, and a short
 * summary line to logcat (tag "DATA") a few times a second.
 *
 * Get the files on the laptop:   adb pull /sdcard/FIRST/data
 * Watch live over adb:           adb logcat -s DATA
 * Each run makes a new file, so nothing gets overwritten.
 */
public class DataLog {
    public static final String DIR = AppUtil.FIRST_FOLDER + "/data"; // = /sdcard/FIRST/data
    private static final String TAG = "DATA";
    private static final long LOGCAT_EVERY_MS = 250;

    private FileWriter out;
    private final String path;
    private final long startNs = System.nanoTime();
    private long lastLogcatMs = 0;
    private final StringBuilder row = new StringBuilder();
    private int rowsWritten = 0;

    /** @param columns CSV header names, in the same order you'll add values each row. */
    public DataLog(String name, String... columns) {
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        path = DIR + "/" + name + "_" + stamp + ".csv";
        try {
            //noinspection ResultOfMethodCallIgnored
            new File(DIR).mkdirs();
            out = new FileWriter(path);
            out.write("t_s");
            for (String c : columns) out.write("," + c);
            out.write("\n");
            RobotLog.ii(TAG, "logging to " + path);
        } catch (IOException e) {
            out = null;
            RobotLog.ee(TAG, "can't open " + path + ": " + e.getMessage());
        }
    }

    /** Start a row. Then call add() once per column, then end(). */
    public DataLog start() {
        row.setLength(0);
        row.append(String.format(Locale.US, "%.3f", (System.nanoTime() - startNs) / 1e9));
        return this;
    }

    public DataLog add(double v) {
        row.append(',').append(Double.isNaN(v) ? "" : String.format(Locale.US, "%.6g", v));
        return this;
    }

    public DataLog add(boolean v) { row.append(',').append(v ? 1 : 0); return this; }

    public DataLog add(String v) { row.append(',').append(v == null ? "" : v.replace(',', ';')); return this; }

    public void end() {
        if (out != null) {
            try {
                out.write(row.append('\n').toString());
                rowsWritten++;
                if (rowsWritten % 50 == 0) out.flush(); // a crash loses at most ~50 rows
            } catch (IOException e) {
                RobotLog.ee(TAG, "write failed: " + e.getMessage());
                close();
            }
        }
        long now = System.currentTimeMillis();
        if (now - lastLogcatMs >= LOGCAT_EVERY_MS) {
            lastLogcatMs = now;
            RobotLog.ii(TAG, row.toString().trim());
        }
    }

    /** A one-off note in logcat and in the file (as a comment line), e.g. "flywheel ON". */
    public void event(String text) {
        RobotLog.ii(TAG, "EVENT " + text);
        if (out != null) {
            try {
                out.write("# " + String.format(Locale.US, "%.3f", (System.nanoTime() - startNs) / 1e9) + " " + text + "\n");
            } catch (IOException ignored) { }
        }
    }

    public String getPath() { return path; }

    public void close() {
        if (out == null) return;
        try {
            out.flush();
            out.close();
        } catch (IOException ignored) { }
        out = null;
        RobotLog.ii(TAG, "saved " + rowsWritten + " rows to " + path);
    }
}
