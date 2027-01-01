package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.Procedure;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

import teamcode.Utility.DataLog;
import teamcode.pedro.CrashGuard;
import teamcode.pedro.SetupProgress;

/**
 * Our setup procedures. Write steps() instead of run(): if a step stops itself (CrashGuard), the
 * reason is shown on the page.
 *
 * Every step already gets a "ready?" screen from Pedro with its description and a Start button,
 * so don't add a confirmation() in front of one.
 *
 * Use report() and keep(), not result() and code(): what they get is saved on the robot as
 * /sdcard/FIRST/data/Setup_<name>_<date-time>.txt, also when a run stops early. The numbers go into
 * the code from there, so the page doesn't show any code.
 */
public abstract class SetupProcedure extends Procedure {
    private final StringBuilder saved = new StringBuilder(), code = new StringBuilder();

    /**
     * What the page should know about a step: "drives" = the robot drives by itself, so not with the cable in.
     * "optional" = it's not in the way of the next step.
     */
    protected SetupProcedure(String name, String description, String... tags) {
        super(name, tags.length == 0 ? description : description + "\n---\n" + String.join(" ", tags));
    }

    /** Call first in a step that drives farther: not before the robot knows where it's going. */
    protected final void needs(String... steps) throws InterruptedException {
        for (String s : steps) {
            if (!SetupProgress.passed(s)) {
                saved.setLength(0);
                abort("Do \"" + s + "\" first. This one drives far, and the robot has to know where it is.");
            }
        }
    }

    protected abstract void steps() throws InterruptedException;

    @Override
    public final void run() throws InterruptedException {
        saved.setLength(0);
        code.setLength(0);
        boolean finished = false;
        try {
            steps();
            finished = true;
        } catch (CrashGuard.Stopped e) {
            fail(e.getMessage());
        } finally {
            if (saved.length() > 0 || code.length() > 0) save(finished);
        }
    }

    /** Ends the step and says why, on the page and in the saved file. */
    protected final void fail(String why) throws InterruptedException {
        saved.append("STOPPED: ").append(why).append('\n');
        abort(why);
    }

    /** A line on the results page: "PASS", "CHECK: why", "FAIL: why", or just a number. */
    protected final void report(String what, Object value) {
        result(what, value);
        saved.append(what).append(": ").append(value).append('\n');
    }

    /** For the saved file only: numbers that help find out why, but would only be clutter on the page. */
    protected final void note(String line) { saved.append("  ").append(line).append('\n'); }

    /** The numbers as Java, for the saved file only. */
    protected final void keep(String java) { code.append(java).append('\n'); }

    private void save(boolean finished) {
        String when = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        File f = new File(DataLog.DIR, "Setup_" + name.replaceAll("[^A-Za-z0-9]+", "_") + "_" + when + ".txt");
        //noinspection ResultOfMethodCallIgnored
        f.getParentFile().mkdirs();
        try (FileWriter out = new FileWriter(f)) {
            out.write(name + "\nfinished: " + (finished ? "yes" : "NO")
                    + "\nnumbers: " + (code.length() > 0 ? "yes" : "no") + "\n\n" + saved + "\n" + code);
        } catch (IOException e) {
            RobotLog.ee("Setup", "can't save " + f + ": " + e.getMessage());
            result("Saving", "FAIL: couldn't save this on the robot. Take a screenshot of this page");
            return;
        }
        SetupProgress.refresh();
        result("Saved on the robot", code.length() > 0 ? "Plug the laptop in and tell Claude to read the results. It puts the new numbers in the code" : "");
    }

    /**
     * Text for our tuner page: one or two short sentences, then what the (i) button says.
     */
    public static String text(String brief, String more) {
        return brief + "\n---\n" + more;
    }

    static String f1(double v) { return String.format(Locale.US, "%.1f", v); }
    static String f2(double v) { return String.format(Locale.US, "%.2f", v); }
    static String f3(double v) { return String.format(Locale.US, "%.3f", v); }
}
