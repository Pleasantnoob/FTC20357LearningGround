package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.Procedure;

/** Our setup procedures: step() shows a step's instructions on the page, then runs it. */
public abstract class SetupProcedure extends Procedure {
    protected SetupProcedure(String name, String description) {
        super(name, description);
    }

    protected <T> T step(SetupOpMode<T> op) throws InterruptedException {
        confirmation(op.title, op.instructions + " Press Continue and it starts.");
        return runOpMode(op);
    }
}
