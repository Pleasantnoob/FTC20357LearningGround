package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.TuningOpMode;

import teamcode.pedro.Live;

/** One step that runs on the robot. It can always be stopped from the page. */
public abstract class SetupOpMode<T> extends TuningOpMode<T> {
    final String title;
    /** Live numbers for the page. */
    protected final Live live = new Live();

    /** brief = what it does, more = the (i) button, picture = see SetupProcedure.text(). */
    protected SetupOpMode(String name, String brief, String more, String picture) {
        super(name, SetupProcedure.text(brief, more, picture), true);
        this.title = name;
    }

    static double seconds() { return System.nanoTime() / 1e9; }
}
