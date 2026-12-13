package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.TuningOpMode;

/**
 * A setup step that keeps its instructions. The Pedro tuner page only shows a running step's
 * NAME, never its description, so SetupProcedure.step() shows the instructions in an OK box first.
 */
public abstract class SetupOpMode<T> extends TuningOpMode<T> {
    final String title, instructions;

    protected SetupOpMode(String name, String instructions, boolean canStop) {
        super(name, instructions, canStop);
        this.title = name;
        this.instructions = instructions;
    }
}
