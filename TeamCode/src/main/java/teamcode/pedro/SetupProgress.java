package teamcode.pedro;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.Map;
import java.util.TreeMap;

import teamcode.Utility.DataLog;

/**
 * How far the setup is, from the files each step saves on the robot (SetupProcedure). The setup page
 * reads it through FTC Dashboard's settings, so a phone and a laptop show the same thing.
 */
@Config("Setup progress")
public class SetupProgress {
    /** JSON, made by refresh(). Not something to edit. */
    public static String STEPS = "{}";

    private static final Map<String, String> newest = new TreeMap<>(); // step -> verdict

    static { refresh(); }

    /** Did this step's last run go well enough to build on? */
    public static synchronized boolean passed(String step) {
        String v = newest.get(step);
        return "PASS".equals(v) || "CHECK".equals(v);
    }

    /** Call after a step saves. {"2. Odometry": {"v": "CHECK", "when": "20261227_172011", "numbers": true, "todo": "..."}} */
    public static synchronized void refresh() {
        try {
            File[] files = new File(DataLog.DIR).listFiles((dir, n) -> n.startsWith("Setup_") && n.endsWith(".txt"));
            if (files == null) return;
            Map<String, File> fileOf = new TreeMap<>();
            newest.clear();
            Map<String, String> text = new TreeMap<>();
            Arrays.sort(files, (a, b) -> stamp(a).compareTo(stamp(b)));
            for (File f : files) {
                String t = read(f);
                int line = t.indexOf('\n');
                if (line < 1) continue;
                fileOf.put(t.substring(0, line).trim(), f);
                newest.put(t.substring(0, line).trim(), verdict(t));
                text.put(t.substring(0, line).trim(), t);
            }
            long installed = installed();
            StringBuilder s = new StringBuilder("{");
            for (Map.Entry<String, String> e : text.entrySet()) {
                String t = e.getValue();
                File f = fileOf.get(e.getKey());
                // "numbers" = it saved numbers after this code was installed, so the code can't have them yet
                boolean numbers = t.contains("\nnumbers: yes") && f.lastModified() > installed;
                if (s.length() > 1) s.append(',');
                s.append(quote(e.getKey())).append(":{\"v\":\"").append(verdict(t)).append("\",\"when\":\"").append(stamp(f))
                        .append("\",\"numbers\":").append(numbers).append(",\"todo\":").append(quote(todo(t))).append('}');
            }
            STEPS = s.append('}').toString();
        } catch (Exception e) { // never stop the robot for this
            RobotLog.ee("SetupProgress", e, "can't read the saved steps");
        }
    }

    public static String verdict(String t) {
        if (t.contains("\nSTOPPED: ") || t.contains(": FAIL")) return "FAIL";
        if (t.contains("\nfinished: NO")) return "HALF";
        return t.contains(": CHECK") ? "CHECK" : "PASS";
    }

    /** The first thing that isn't right, in the step's own words. */
    public static String todo(String t) {
        for (String line : t.split("\n")) {
            if (line.startsWith("STOPPED: ")) return line.substring(9);
            int i = Math.max(line.indexOf(": FAIL"), line.indexOf(": CHECK"));
            if (i > 0) return line.substring(0, i) + line.substring(i).replaceFirst("^: (FAIL|CHECK)", "");
        }
        return "";
    }

    private static String stamp(File f) { return f.getName().replaceFirst("^.*_(\\d{8}_\\d{6})\\.txt$", "$1"); }

    private static String read(File f) throws java.io.IOException {
        byte[] b = new byte[(int) Math.min(f.length(), 20_000)];
        try (java.io.DataInputStream in = new java.io.DataInputStream(new java.io.FileInputStream(f))) { in.readFully(b); }
        return new String(b, StandardCharsets.UTF_8);
    }

    private static long installed() {
        try {
            android.content.Context c = AppUtil.getDefContext();
            return c.getPackageManager().getPackageInfo(c.getPackageName(), 0).lastUpdateTime;
        } catch (Exception | LinkageError e) { return 0; }
    }

    private static String quote(String s) {
        StringBuilder b = new StringBuilder("\"");
        for (char c : s.toCharArray()) {
            if (c == '"' || c == '\\') b.append('\\').append(c);
            else if (c < ' ') b.append(' ');
            else b.append(c);
        }
        return b.append('"').toString();
    }
}
