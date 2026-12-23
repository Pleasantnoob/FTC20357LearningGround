package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import teamcode.RobotMap;

/** Spins each drive wheel by itself so you can check it's the right wheel, turning forward. */
public class DriveMotorSetup extends SetupProcedure {
    enum Spun {
        @DisplayName("Forward") FORWARD,
        @DisplayName("Backward") BACKWARD,
        @DisplayName("Wrong wheel / nothing") WRONG
    }

    private static final String[] WHEEL = {"Front left", "Front right", "Back left", "Back right"};
    private static final String[] NAME = {RobotMap.FRONT_LEFT, RobotMap.FRONT_RIGHT, RobotMap.BACK_LEFT, RobotMap.BACK_RIGHT};
    private static final String[] CONST = {"FRONT_LEFT_DIR", "FRONT_RIGHT_DIR", "BACK_LEFT_DIR", "BACK_RIGHT_DIR"};
    private static final DcMotorSimple.Direction[] DIR = {RobotMap.FRONT_LEFT_DIR, RobotMap.FRONT_RIGHT_DIR,
            RobotMap.BACK_LEFT_DIR, RobotMap.BACK_RIGHT_DIR};

    public DriveMotorSetup() {
        super("1. Drive motors", "Is each wheel plugged in right and turning the right way?");
    }

    @Override
    protected void steps() throws InterruptedException {
        double[] amps = runOpMode(new EachWheel());
        Inputs in = inputs("Which way did they turn?", text("Pick what each wheel did.",
                "Forward means it would roll the robot toward the intake side.", "wheels"));
        Inputs.Field<Spun>[] spun = new Inputs.Field[4];
        for (int i = 0; i < 4; i++) spun[i] = in.e(WHEEL[i], Spun.class).withDefault(Spun.FORWARD);
        awaitInputs(in);
        for (int i = 0; i < 4; i++) {
            Spun s = spun[i].get();
            result(WHEEL[i], s == Spun.FORWARD ? "PASS (" + f1(amps[i]) + " A)"
                    : s == Spun.BACKWARD ? "FAIL: set RobotMap." + CONST[i] + " to "
                    + (DIR[i] == DcMotorSimple.Direction.FORWARD ? "REVERSE" : "FORWARD")
                    : "FAIL: check that \"" + NAME[i] + "\" is on the right motor port, and its wire");
        }
    }

    static class EachWheel extends SetupOpMode<double[]> {
        static final double POWER = 0.3, SECONDS = 1.5, GAP = 0.7;

        EachWheel() {
            super("Spin each wheel", "Lift the robot so the wheels are off the floor. Each wheel spins by itself: "
                    + "front left, front right, back left, back right.",
                    "Set it on a box or a book. On the floor it would drag itself sideways. "
                            + "A wheel that uses a lot more amps than the others is rubbing on something.", "wheels");
        }

        @Override
        protected double[] runTuningOpMode() throws InterruptedException {
            DcMotorEx[] m = new DcMotorEx[4];
            for (int i = 0; i < 4; i++) {
                m[i] = hardwareMap.get(DcMotorEx.class, NAME[i]);
                m[i].setDirection(DIR[i]);
            }
            double[] avg = new double[4];
            waitForStart();
            for (int i = 0; i < 4 && !isStopRequested(); i++) {
                double t0 = seconds(), sum = 0;
                int n = 0;
                m[i].setPower(POWER);
                while (!isStopRequested() && seconds() - t0 < SECONDS + GAP) {
                    boolean on = seconds() - t0 < SECONDS;
                    if (!on) m[i].setPower(0);
                    double a = m[i].getCurrent(CurrentUnit.AMPS);
                    if (on && seconds() - t0 > 0.4) { sum += a; n++; }
                    live.status(WHEEL[i] + (on ? " is spinning" : " done")).put("wheel", i)
                            .progress((i + (seconds() - t0) / (SECONDS + GAP)) / 4).put("motor (A)", a).send();
                }
                m[i].setPower(0);
                avg[i] = n > 0 ? sum / n : 0;
            }
            return avg;
        }
    }
}
