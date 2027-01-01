package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

import teamcode.RobotMap;
import teamcode.Subsystems.Intake;

/**
 * Intake + transfer: directions, then the stall amps that mean "4 pollen, full".
 *   1. Each roller alone. You say which way it went.
 *   2. Both, empty: the normal current.
 *   3. Both, full: the stalled current. The limit goes between the two.
 *   4. Try it: load pollen and it should stop by itself at 4.
 * The new limits are used right away (until the robot restarts), so 4 tests them for real.
 */
public class IntakeSetup extends SetupProcedure {
    enum Went {
        @DisplayName("In / up (right)") CORRECT,
        @DisplayName("Out / down (backwards)") BACKWARDS,
        @DisplayName("Didn't move") STILL
    }

    enum Stopped {
        @DisplayName("Yes, at 4 pollen") YES,
        @DisplayName("Too early") EARLY,
        @DisplayName("Too late or never") LATE
    }

    public IntakeSetup() {
        super("3. Intake + transfer", "Finds the stall current, so it can tell when it's holding 4 pollen.");
    }

    @Override
    protected void steps() throws InterruptedException {
        runOpMode(new EachRoller());
        Inputs in = inputs("Which way did they go?", text("The intake should pull in. The transfer should lift up.",
                "If one went backwards, the results say which direction to flip."));
        Inputs.Field<Went> i = in.e("Intake", Went.class).withDefault(Went.CORRECT);
        Inputs.Field<Went> t = in.e("Transfer", Went.class).withDefault(Went.CORRECT);
        awaitInputs(in);
        report("Intake direction", verdict(i.get(), "INTAKE_DIR", RobotMap.INTAKE_DIR));
        report("Transfer direction", verdict(t.get(), "TRANSFER_DIR", RobotMap.TRANSFER_DIR));
        if (i.get() != Went.CORRECT || t.get() != Went.CORRECT) {
            fail("Intake: " + verdict(i.get(), "INTAKE_DIR", RobotMap.INTAKE_DIR) + ". Transfer: "
                    + verdict(t.get(), "TRANSFER_DIR", RobotMap.TRANSFER_DIR) + ". Then run this again.");
        }

        double[] free = runOpMode(new Both("Run empty", "No pollen in the robot. Both rollers run for 2 seconds.",
                "This is the normal current while collecting. The other half of the answer comes from the next step.", "Running empty"));
        double[] jam = runOpMode(new Both("Run full", "Load 4 pollen and block the top so they can't get out. "
                + "The rollers push against them for 2 seconds.",
                "The motors stall on purpose here, so the current jumps. Two seconds won't hurt them. Keep fingers out.",
                "Pushing against 4 pollen"));

        // free/jam = {intake average, transfer average, intake peak, transfer peak}
        boolean useI = jam[0] > free[2] * 1.3, useT = jam[1] > free[3] * 1.3;
        double limI = (free[2] + jam[0]) / 2, limT = (free[3] + jam[1]) / 2;
        report("Intake current", f1(free[0]) + " A empty, " + f1(jam[0]) + " A full");
        report("Transfer current", f1(free[1]) + " A empty, " + f1(jam[1]) + " A full");
        RobotLog.ii("IntakeSetup", String.format(Locale.US, "free avg %.2f/%.2f peak %.2f/%.2f, full avg %.2f/%.2f, limits %.2f/%.2f",
                free[0], free[1], free[2], free[3], jam[0], jam[1], limI, limT));
        if (!useI && !useT) {
            fail("Full and empty use about the same current (intake " + f1(free[0]) + " to " + f1(jam[0]) + " A, transfer "
                    + f1(free[1]) + " to " + f1(jam[1]) + " A), so it can't tell them apart. Were the pollen really blocked at the top?");
        }
        Intake.WATCH_INTAKE = useI;
        Intake.WATCH_TRANSFER = useT;
        if (useI) Intake.INTAKE_STALL_AMPS = round(limI);
        if (useT) Intake.TRANSFER_STALL_AMPS = round(limT);

        double sec = runOpMode(new TryIt());
        Inputs q = inputs("Did it stop at 4?", text(sec > 0 ? "It called itself full after " + f1(sec) + " s." : "It never called itself full.",
                "Too early: raise Intake.STALL_MS so a pollen squeezing past doesn't count. Too late: run this again."));
        Inputs.Field<Stopped> s = q.e("Stopped", Stopped.class).withDefault(sec > 0 ? Stopped.YES : Stopped.LATE);
        awaitInputs(q);
        report("Stops at 4 pollen", s.get() == Stopped.YES ? "PASS"
                : s.get() == Stopped.EARLY ? "CHECK: too early. Raise STALL_MS to " + Math.round(Intake.STALL_MS * 1.5)
                : "CHECK: too late. Run this again with the pollen packed tighter in \"Run full\"");
        keep("// Subsystems/Intake.java\n"
                + "public static boolean WATCH_INTAKE = " + useI + ";\n"
                + "public static boolean WATCH_TRANSFER = " + useT + ";\n"
                + "public static double INTAKE_STALL_AMPS = " + f1(Intake.INTAKE_STALL_AMPS) + ";\n"
                + "public static double TRANSFER_STALL_AMPS = " + f1(Intake.TRANSFER_STALL_AMPS) + ";\n"
                + "// RobotContainer/Tuned.java, once it stops at 4\n"
                + "public static boolean INTAKE_FULL_STOP = " + (s.get() == Stopped.YES) + ";");
    }

    private static double round(double v) { return Math.round(v * 10) / 10.0; }

    private static String verdict(Went went, String constant, DcMotorSimple.Direction now) {
        switch (went) {
            case CORRECT: return "PASS";
            case BACKWARDS: return "FAIL: set RobotMap." + constant + " to " + (now == DcMotorSimple.Direction.FORWARD
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            default: return "FAIL: didn't move. Check its name in the config, its wire, and that it isn't jammed";
        }
    }

    private static DcMotorEx motor(HardwareMap hw, String name, DcMotorSimple.Direction dir) {
        DcMotorEx m = hw.get(DcMotorEx.class, name);
        m.setDirection(dir);
        return m;
    }

    static class EachRoller extends SetupOpMode<Void> {
        EachRoller() {
            super("Run each roller", "Hands clear, no pollen. The intake runs, then the transfer.",
                    "Half power, a second and a half each. Watch which way each one pulls.");
        }

        @Override
        protected Void runTuningOpMode() {
            DcMotorEx[] m = {motor(hardwareMap, RobotMap.INTAKE, RobotMap.INTAKE_DIR),
                    motor(hardwareMap, RobotMap.TRANSFER, RobotMap.TRANSFER_DIR)};
            String[] name = {"intake", "transfer"};
            waitForStart();
            countdown();
            for (int i = 0; i < 2 && !isStopRequested(); i++) {
                double t0 = seconds();
                m[i].setPower(0.5);
                while (!isStopRequested() && seconds() - t0 < 1.5) {
                    live.status("Running the " + name[i]).progress((i + (seconds() - t0) / 1.5) / 2)
                            .put(name[i] + " (A)", m[i].getCurrent(CurrentUnit.AMPS)).send();
                }
                m[i].setPower(0);
                if (!isStopRequested()) sleep(500);
            }
            return null;
        }
    }

    /** Both rollers at full power, like a match. Returns {averages, peaks} without the start-up spike. */
    static class Both extends SetupOpMode<double[]> {
        static final double SECONDS = 2, SPIKE = 0.4;
        final String doing;

        Both(String name, String brief, String more, String doing) {
            super(name, brief, more);
            this.doing = doing;
        }

        @Override
        protected double[] runTuningOpMode() {
            DcMotorEx intake = motor(hardwareMap, RobotMap.INTAKE, RobotMap.INTAKE_DIR);
            DcMotorEx transfer = motor(hardwareMap, RobotMap.TRANSFER, RobotMap.TRANSFER_DIR);
            waitForStart();
            countdown();
            double sumI = 0, sumT = 0, maxI = 0, maxT = 0, t0 = seconds();
            int n = 0;
            intake.setPower(1);
            transfer.setPower(1);
            while (!isStopRequested() && seconds() - t0 < SECONDS) {
                double i = intake.getCurrent(CurrentUnit.AMPS), t = transfer.getCurrent(CurrentUnit.AMPS);
                if (seconds() - t0 > SPIKE) {
                    sumI += i; sumT += t; n++;
                    maxI = Math.max(maxI, i);
                    maxT = Math.max(maxT, t);
                }
                live.status(doing).progress((seconds() - t0) / SECONDS).put("intake (A)", i).put("transfer (A)", t).send();
            }
            intake.setPower(0);
            transfer.setPower(0);
            n = Math.max(1, n);
            return new double[]{sumI / n, sumT / n, maxI, maxT};
        }
    }

    /** The real Intake class with full detection on. Returns seconds until it said full, or -1. */
    static class TryIt extends SetupOpMode<Double> {
        TryIt() {
            super("Try it", "Empty the robot, keep the top blocked, then feed it pollen one at a time. It should stop itself at 4.",
                    "This is exactly what matches use. The dashed lines are the new limits; it stops when a motor "
                            + "stays over its line for " + Math.round(Intake.STALL_MS) + " ms. Press Stop if it never does.");
        }

        @Override
        protected Double runTuningOpMode() {
            Intake intake = new Intake(hardwareMap);
            intake.setFullStop(true);
            waitForStart();
            countdown();
            double t0 = seconds();
            try {
                while (!isStopRequested() && seconds() - t0 < 60) {
                    intake.collect();
                    intake.update();
                    if (intake.isFull()) {
                        live.status("FULL: it stopped itself").sendNow();
                        return seconds() - t0;
                    }
                    live.status("Feed it pollen")
                            .put("intake (A)", intake.getLastIntakeAmps()).put("transfer (A)", intake.getLastTransferAmps());
                    if (Intake.WATCH_INTAKE) live.put("limit: intake (A)", Intake.INTAKE_STALL_AMPS);
                    if (Intake.WATCH_TRANSFER) live.put("limit: transfer (A)", Intake.TRANSFER_STALL_AMPS);
                    live.send();
                }
            } finally {
                intake.forceStop();
            }
            return -1.0;
        }
    }
}
