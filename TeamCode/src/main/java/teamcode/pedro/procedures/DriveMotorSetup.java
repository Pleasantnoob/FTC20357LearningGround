package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

import teamcode.RobotMap;

/**
 * The robot drives itself a little and checks that it did what it was told. Usually that's one press of
 * Start. Only if it didn't: two questions about what it did, and each wheel by itself with the robot lifted.
 */
public class DriveMotorSetup extends SetupProcedure {
    enum Forward {
        @DisplayName("Forward (intake side first)") AS_TOLD,
        @DisplayName("Backward") OPPOSITE,
        @DisplayName("It turned or went sideways") TWISTED
    }

    enum Left {
        @DisplayName("To its left") AS_TOLD,
        @DisplayName("To its right") OPPOSITE,
        @DisplayName("It turned or barely moved") TWISTED
    }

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
        super("1. Drive motors", "It drives a little by itself and checks every wheel. 15 seconds.", "drives");
    }

    @Override
    protected void steps() throws InterruptedException {
        Drove d = runOpMode(new DriveAround());
        if (!d.cantDrive.isEmpty()) fail(d.cantDrive + ".");
        if (d.stopped) fail("It was stopped before it was done. Run it again.");
        report("Everything plugged in", d.missing.isEmpty() ? "PASS" : "CHECK: " + d.missing);
        report("Battery", d.volts >= 12.3 ? "PASS: " + f1(d.volts) + " V" : "CHECK: " + f1(d.volts) + " V. Charge it, a low battery throws off the later steps");
        note(String.format(Locale.US, "told forward: went %.1f forward, %.1f left, turned %.1f left", d.forward[0], d.forward[1], d.forward[2]));
        note(String.format(Locale.US, "told left: went %.1f forward, %.1f left, turned %.1f left", d.left[0], d.left[1], d.left[2]));
        note(String.format(Locale.US, "told turn left: turned %.1f left", d.turn[2]));
        note(String.format(Locale.US, "amps: front left %.2f, back left %.2f, front right %.2f, back right %.2f", d.amps[0], d.amps[1], d.amps[2], d.amps[3]));

        FloorMoves.Went forward = FloorMoves.Went.AS_TOLD, left = FloorMoves.Went.AS_TOLD;
        boolean clear = FloorMoves.clear(d.forward, d.left, d.turn);
        if (!clear) {
            Inputs in = inputs("What did it do?", text("The odometry and the wheels don't agree, so go by what you saw.",
                    "The intake side is the front. Its left is your left if you sat on it facing the intake."));
            Inputs.Field<Forward> f = in.e("First move (told: forward)", Forward.class).withDefault(Forward.AS_TOLD);
            Inputs.Field<Left> l = in.e("Third move (told: left)", Left.class).withDefault(Left.AS_TOLD);
            awaitInputs(in);
            forward = FloorMoves.Went.valueOf(f.get().name());
            left = FloorMoves.Went.valueOf(l.get().name());
            note("seen: forward " + forward + ", left " + left);
        }
        String wrong = FloorMoves.judge(d.forward, d.left, d.turn, forward, left);
        String amps = FloorMoves.judgeAmps(d.amps);
        report("Wheel effort", amps.isEmpty() ? "PASS" : "CHECK: " + amps);
        if (wrong.isEmpty()) {
            double pull = Math.abs(d.forward[2]);
            report("Drives straight", pull < 8 ? "PASS" : "CHECK: it turned " + Math.round(pull) + " degrees in a short drive. Check for a wheel that rubs or is loose");
            report("Motors", clear ? "PASS" : "PASS. The odometry reads wrong, step 2 fixes that");
            return;
        }
        // one wheel at a time tells a motor that's set backwards from a wheel that's on the wrong corner
        eachWheel(wrong);
    }

    private void eachWheel(String wrong) throws InterruptedException {
        double[] amps = runOpMode(new EachWheel(wrong));
        Inputs in = inputs("Which way did they turn?", text("Pick what each wheel did.",
                "Forward means it would roll the robot toward the intake side."));
        Inputs.Field<Spun>[] spun = new Inputs.Field[4];
        for (int i = 0; i < 4; i++) spun[i] = in.e(WHEEL[i], Spun.class).withDefault(Spun.FORWARD);
        awaitInputs(in);
        boolean motorsFine = true;
        for (int i = 0; i < 4; i++) {
            Spun s = spun[i].get();
            motorsFine &= s == Spun.FORWARD;
            report(WHEEL[i], s == Spun.FORWARD ? "PASS (" + f1(amps[i]) + " A)"
                    : s == Spun.BACKWARD ? "FAIL: it's set backwards. The fix is saved, put the numbers in the code"
                    : "FAIL: check that \"" + NAME[i] + "\" is on the right motor port, and its wire");
            if (s == Spun.BACKWARD) keep("// RobotMap.java\n" + CONST[i] + " = Direction."
                    + (DIR[i] == DcMotorSimple.Direction.FORWARD ? "REVERSE" : "FORWARD") + ";");
        }
        if (motorsFine) fail("The motors are fine, so it's the wheels. " + wrong);
    }

    static class Drove {
        String cantDrive = "", missing = "";
        boolean stopped = true;
        double volts;
        double[] forward = new double[3], left = new double[3], turn = new double[3], amps = new double[4];
    }

    static class DriveAround extends FloorMoves<Drove> {
        DriveAround() {
            super("It drives a little", "Put it on the floor with 3 ft clear all around, unplug the laptop, and stand back. "
                            + "It drives forward, back, left, right, and turns both ways, slowly.",
                    "You don't have to do anything. It ends up about where it started. If it hits something it stops itself, "
                            + "and Stop works at any time.");
        }

        @Override
        protected Drove runTuningOpMode() {
            Drove d = new Drove();
            d.cantDrive = Wiring.cantDrive(hardwareMap);
            if (d.cantDrive.isEmpty()) setUp();
            waitForStart();
            if (!d.cantDrive.isEmpty()) return d;
            d.missing = Wiring.alsoMissing(hardwareMap);
            d.volts = Wiring.volts(hardwareMap);
            countdown();
            d.forward = thereAndBack("Driving forward", "Driving back", 1, 0, 0);
            guard.live().progress(0.35);
            d.left = thereAndBack("Driving left", "Driving right", 0, 1, 0);
            guard.live().progress(0.7);
            d.turn = thereAndBack("Turning left", "Turning right", 0, 0, 1);
            guard.live().progress(1).status("Done").sendNow();
            d.amps = amps();
            d.stopped = isStopRequested();
            return d;
        }
    }

    static class EachWheel extends SetupOpMode<double[]> {
        static final double POWER = 0.3, SECONDS = 1.5, GAP = 0.7;

        EachWheel(String wrong) {
            super("Spin each wheel", wrong + " To find out why, set the robot on a box so the wheels are off the floor. Each wheel spins by itself: "
                    + "front left, front right, back left, back right.",
                    "On the floor it would drag itself sideways. Keep fingers away from the wheels.");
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
            countdown();
            for (int i = 0; i < 4 && !isStopRequested(); i++) {
                double t0 = seconds(), sum = 0;
                int n = 0;
                m[i].setPower(POWER);
                while (!isStopRequested() && seconds() - t0 < SECONDS + GAP) {
                    boolean on = seconds() - t0 < SECONDS;
                    if (!on) m[i].setPower(0);
                    double a = m[i].getCurrent(CurrentUnit.AMPS);
                    if (on && seconds() - t0 > 0.4) { sum += a; n++; }
                    live.status(WHEEL[i] + (on ? " is spinning" : " done"))
                            .progress((i + (seconds() - t0) / (SECONDS + GAP)) / 4).put("motor (A)", a).send();
                }
                m[i].setPower(0);
                avg[i] = n > 0 ? sum / n : 0;
            }
            return avg;
        }
    }
}
