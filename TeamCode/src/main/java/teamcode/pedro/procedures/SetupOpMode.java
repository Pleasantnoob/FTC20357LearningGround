package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.TuningOpMode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import teamcode.pedro.Live;

/** One step that runs on the robot. It can always be stopped from the page. */
public abstract class SetupOpMode<T> extends TuningOpMode<T> {
    final String title;
    /** Live numbers for the page. */
    protected final Live live = new Live();

    /** brief = what it does, more = the (i) button. */
    protected SetupOpMode(String name, String brief, String more) {
        super(name, SetupProcedure.text(brief, more), true);
        this.title = name;
    }

    /** Call right after waitForStart() in every step that drives: time to step back, or to press Stop. */
    protected final void countdown() { countdown(this, live); }

    static void countdown(LinearOpMode op, Live live) {
        for (int i = 3; i > 0 && !op.isStopRequested(); i--) {
            live.status("Stand clear. It moves in " + i).sendNow();
            op.sleep(1000);
        }
    }

    static double seconds() { return System.nanoTime() / 1e9; }
}
