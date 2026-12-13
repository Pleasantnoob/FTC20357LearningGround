package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

import teamcode.RobotMap;

/**
 * Step-by-step intake + transfer setup on the Pedro tuner page.
 *   1. Intake alone: runs "+power" (should pull balls IN). You say which way it went.
 *   2. Transfer alone: runs "+power" (should move balls UP toward the shooter).
 *   3. Both together, empty: free-running current (the baseline).
 *   4. Both together, jammed full: peak current -> the stall limits for "intake is full".
 * Directions use RobotMap.INTAKE_DIR / TRANSFER_DIR as they are in the code right now.
 */
public class IntakeSetup extends Procedure {
    enum Went {
        @DisplayName("Pulled IN / moved UP (correct)") CORRECT,
        @DisplayName("Pushed OUT / moved DOWN (backwards)") BACKWARDS,
        @DisplayName("Didn't move") STILL
    }

    public IntakeSetup() {
        super("2. Intake + transfer setup", "Checks intake and transfer directions, then measures current for full detection.");
    }

    @Override
    public void run() throws InterruptedException {
        confirmation("Before you start", "Hands clear of the rollers. No balls in the robot for steps 1 to 3.");

        Inputs pw = inputs("Test power", "Power and time for each test run.");
        Inputs.Field<Double> power = pw.d("Power (0 to 1)").withDefault(0.5);
        Inputs.Field<Double> seconds = pw.d("Seconds").withDefault(1.5);
        awaitInputs(pw);

        // 1. intake
        double[] intake = runOpMode(new MotorRun("Intake alone", "Runs the intake. Watch which way it spins.",
                power.get(), 0, seconds.get()));
        Went intakeWent = ask("Intake", "Which way did the intake go?");
        result("1 intake", verdict(intakeWent, "INTAKE_DIR", RobotMap.INTAKE_DIR));
        result("1 intake current", amps(intake[0]) + " at power " + power.get());

        // 2. transfer
        double[] transfer = runOpMode(new MotorRun("Transfer alone", "Runs the transfer. Watch which way it moves.",
                0, power.get(), seconds.get()));
        Went transferWent = ask("Transfer", "Which way did the transfer go?");
        result("2 transfer", verdict(transferWent, "TRANSFER_DIR", RobotMap.TRANSFER_DIR));
        result("2 transfer current", amps(transfer[1]) + " at power " + power.get());

        if (intakeWent != Went.CORRECT || transferWent != Went.CORRECT) {
            abort("Fix the direction(s) in RobotMap.java (or the wiring if it didn't move), reinstall, run this again.");
        }

        // 3. both, empty, full power (what matches use)
        double[] free = runOpMode(new MotorRun("Both, empty", "Runs both at full power with no balls. "
                + "This is the normal current while collecting.", 1, 1, 2));
        result("3 free-running current", "intake " + amps(free[0]) + ", transfer " + amps(free[1]));

        // 4. both, jammed
        confirmation("Jam test", "Close the gate (or block the top) and load balls until it's FULL (4 balls). "
                + "The next step runs both at full power for 2 s so the rollers push against the balls.");
        double[] jam = runOpMode(new MotorRun("Both, full", "Runs both at full power against a full load.", 1, 1, 2));
        result("4 jammed current", "intake " + amps(jam[0]) + ", transfer " + amps(jam[1]));

        // Stall limit halfway between free-running and jammed (needs a clear gap to work).
        double intakeLimit = (free[0] + jam[0]) / 2, transferLimit = (free[1] + jam[1]) / 2;
        boolean intakeGap = jam[0] > free[0] * 1.5, transferGap = jam[1] > free[1] * 1.5;
        result("full detection", (intakeGap || transferGap)
                ? "Use the limits below (halfway between empty and full)."
                : "No clear jump in current when full. Full detection won't work reliably; leave INTAKE_FULL_STOP off.");
        RobotLog.ii("IntakeSetup", String.format(Locale.US,
                "intake %s %.2fA, transfer %s %.2fA, free %.2f/%.2f, jam %.2f/%.2f",
                intakeWent, intake[0], transferWent, transfer[1], free[0], free[1], jam[0], jam[1]));
        code(Language.JAVA, "// Subsystems/Intake.java\n"
                + "public static boolean WATCH_INTAKE = " + intakeGap + ";\n"
                + "public static boolean WATCH_TRANSFER = " + transferGap + ";\n"
                + "public static double INTAKE_STALL_AMPS = " + f2(intakeLimit) + ";\n"
                + "public static double TRANSFER_STALL_AMPS = " + f2(transferLimit) + ";");
    }

    private Went ask(String title, String question) throws InterruptedException {
        Inputs in = inputs(title, question);
        Inputs.Field<Went> went = in.e("It went", Went.class).withDefault(Went.CORRECT);
        awaitInputs(in);
        return went.get();
    }

    private static String verdict(Went went, String constant, DcMotorSimple.Direction now) {
        switch (went) {
            case CORRECT: return "PASS (" + constant + " = " + now + ")";
            case BACKWARDS: return "FAIL: set RobotMap." + constant + " to " + (now == DcMotorSimple.Direction.FORWARD
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            default: return "FAIL: didn't move. Check the config name, the wire, and that the motor isn't jammed.";
        }
    }

    /**
     * Runs the intake / transfer at the given powers for some seconds (directions from RobotMap).
     * Returns {intake peak amps, transfer peak amps}, ignoring the first 0.3 s (start-up spike).
     */
    static class MotorRun extends TuningOpMode<double[]> {
        final double intakePower, transferPower, seconds;

        MotorRun(String name, String description, double intakePower, double transferPower, double seconds) {
            super(name, description, false);
            this.intakePower = intakePower;
            this.transferPower = transferPower;
            this.seconds = seconds;
        }

        @Override
        protected double[] runTuningOpMode() {
            DcMotorEx intake = hardwareMap.get(DcMotorEx.class, RobotMap.INTAKE);
            DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, RobotMap.TRANSFER);
            intake.setDirection(RobotMap.INTAKE_DIR);
            transfer.setDirection(RobotMap.TRANSFER_DIR);
            waitForStart();
            double peakI = 0, peakT = 0;
            long start = System.nanoTime(), end = start + (long) (seconds * 1e9);
            intake.setPower(intakePower);
            transfer.setPower(transferPower);
            while (!isStopRequested() && System.nanoTime() < end) {
                if (System.nanoTime() - start > 300_000_000L) {
                    double ai = intake.getCurrent(CurrentUnit.AMPS), at = transfer.getCurrent(CurrentUnit.AMPS);
                    peakI = Math.max(peakI, ai);
                    peakT = Math.max(peakT, at);
                    telemetry.addData("intake / transfer amps", "%.2f / %.2f", ai, at);
                    telemetry.update();
                }
            }
            intake.setPower(0);
            transfer.setPower(0);
            return new double[]{peakI, peakT};
        }
    }

    private static String amps(double a) { return String.format(Locale.US, "%.2f A", a); }
    private static String f2(double v) { return String.format(Locale.US, "%.2f", v); }
}
