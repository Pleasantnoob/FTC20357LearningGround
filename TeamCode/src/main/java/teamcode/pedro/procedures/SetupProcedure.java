package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.Procedure;

import java.util.Locale;

import teamcode.pedro.CrashGuard;

/**
 * Our setup procedures. Write steps() instead of run(): if a step stops itself (CrashGuard), the
 * reason is shown on the page.
 *
 * Every step already gets a "ready?" screen from Pedro with its description and a Start button,
 * so don't add a confirmation() in front of one.
 */
public abstract class SetupProcedure extends Procedure {
    protected SetupProcedure(String name, String description) {
        super(name, description);
    }

    protected abstract void steps() throws InterruptedException;

    @Override
    public final void run() throws InterruptedException {
        try {
            steps();
        } catch (CrashGuard.Stopped e) {
            abort(e.getMessage());
        }
    }

    /**
     * Text for our tuner page: one or two short sentences, then what the (i) button says, then
     * which picture to show (the names are in PICS in assets/pedro/index.html).
     */
    public static String text(String brief, String more, String picture) {
        return brief + "\n---\n" + more + "\n---\n" + picture;
    }

    static String f1(double v) { return String.format(Locale.US, "%.1f", v); }
    static String f2(double v) { return String.format(Locale.US, "%.2f", v); }
    static String f3(double v) { return String.format(Locale.US, "%.3f", v); }
}
