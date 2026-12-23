package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

import teamcode.Subsystems.Turret;

/**
 * Turret with two Axon MAX MK2 on one gear. Set them up in the Axon programmer first (AXON.md).
 *   1. Gear off, both servos go to the middle of their range (0.5 = 1500 us = 175 of 350 deg).
 *      Put the turret gear on facing straight forward. Now it can turn 175 deg either way, and
 *      never has to go all the way around.
 *   2. Left servo alone, then right alone: same way? -> invertDirection.
 *   3. Both: finds the tiny offset where they fight the least -> rightOffsetPos.
 *   4. Slow sweep to both sides: watch the wires.
 */
public class TurretSetup extends SetupProcedure {
    enum Turn {
        @DisplayName("Left (counterclockwise from above)") CCW,
        @DisplayName("Right (clockwise)") CW,
        @DisplayName("Didn't move") STILL
    }

    enum Side {
        @DisplayName("left of forward") LEFT,
        @DisplayName("right of forward") RIGHT
    }

    enum Sweep {
        @DisplayName("Smooth, wires fine") GOOD,
        @DisplayName("Wires pulled or it hit something") BAD
    }

    /** Small test move, servo units (about 18 deg). */
    static final double STEP = 0.05;

    public TurretSetup() {
        super("5. Turret", "Centers it so forward is the middle of its range, then lines up the two servos.");
    }

    @Override
    protected void steps() throws InterruptedException {
        double center = Turret.centerPos, range = Math.abs(Turret.servoRangeDeg);
        runOpMode(new Hold("Center the servos", "Take the big turret gear off first. Both servos go to the middle and hold. "
                + "Put the gear on with the turret facing straight forward, then press Stop.",
                "Middle is " + Math.round(range / 2) + " of " + Math.round(range) + " degrees. Until this is done, forward sits far to one "
                        + "side and the turret runs out of travel. With the gear off, the servos can't fight each other.",
                true, true, center, center, 0));

        runOpMode(new Hold("Left servo", "Only the left servo moves, a little. Watch which way the turret turns, then press Stop.",
                "The right servo is limp. It goes back and forth so you can look twice.", true, false, center, center + STEP, 0));
        Turn left = ask("Left servo", "First it turned:");
        runOpMode(new Hold("Right servo", "Now only the right servo. It must turn the same way. Then press Stop.",
                "The left servo is limp. If they turn opposite ways, together they'd fight and burn out.",
                false, true, center, center + STEP, 0));
        Turn right = ask("Right servo", "First it turned:");
        if (left == Turn.STILL || right == Turn.STILL) {
            abort("The " + (left == Turn.STILL ? "left" : "right") + " servo didn't move. Check its wire, its name in the config, "
                    + "and that it's in servo mode (not continuous) in the Axon programmer.");
        }
        if (left != right) abort("The two servos turn opposite ways. Turn inversion off on both in the Axon programmer, then run this again.");
        boolean invert = left == Turn.CW;
        double sign = invert ? -1 : 1;
        result("Servos agree", "PASS: both turn " + (invert ? "right" : "left"));

        double offset = runOpMode(new LineUp(center));
        result("Line-up offset", "PASS: " + f3(offset) + " (" + f1(offset * range) + " degrees)");

        runOpMode(new Hold("Look at the center", "Both servos hold the center. Is the turret straight forward? Then press Stop.",
                "Small errors are normal, because gear teeth only fit every few degrees. The next screen trims it.",
                true, true, center, center, offset));
        Inputs in = inputs("Straight forward?", text("How far off is it? 0 if it looks straight.",
                "Up to about 5 degrees is just gear teeth. More than that: move the gear over a tooth and run this again.", "turret"));
        Inputs.Field<Double> off = in.d("Degrees off").withDefault(0.0);
        Inputs.Field<Side> side = in.e("It points", Side.class).withDefault(Side.LEFT);
        awaitInputs(in);
        double fix = Math.min(20, Math.abs(off.get())) * (side.get() == Side.LEFT ? -1 : 1);
        center += sign * fix / range;
        double travel = Math.floor(Math.min(center, 1 - center) * range) - 5;
        result("Center", (Math.abs(center - 0.5) < 0.04 ? "PASS" : "CHECK: move the gear a tooth") + ": " + f3(center)
                + ", so " + Math.round(travel) + " degrees each way");

        runOpMode(new Hold("Slow sweep", "It turns 90 degrees each way. Watch the wires. Press Stop when you've seen both sides.",
                "Press Stop right away if a wire gets tight.", true, true, center - 90 / range, center + 90 / range, offset));
        Inputs sw = inputs("How was the sweep?", text("Did it turn freely both ways?", "Fix the wires before letting it aim by itself.", "turret"));
        Inputs.Field<Sweep> ok = sw.e("Sweep", Sweep.class).withDefault(Sweep.GOOD);
        awaitInputs(sw);
        result("Sweep", ok.get() == Sweep.GOOD ? "PASS" : "FAIL: reroute the wires, then run this again");
        RobotLog.ii("TurretSetup", String.format(Locale.US, "invert %b center %.3f rightOffset %.4f range %.0f", invert, center, offset, range));
        code(Language.JAVA, "// Subsystems/Turret.java\n"
                + "public static double centerPos = " + f3(center) + ";\n"
                + "public static boolean invertDirection = " + invert + ";\n"
                + "public static double rightOffsetPos = " + String.format(Locale.US, "%.4f", offset) + ";\n"
                + "public static double travelLimitDeg = " + Math.round(travel) + ";\n"
                + "// RobotContainer/Tuned.java: forward is the center now, not 0.85\n"
                + "public static double TURRET_LOCK_LEFT_POS = " + f3(center) + ";");
    }

    private Turn ask(String title, String question) throws InterruptedException {
        Inputs in = inputs(title, text("Which way did the turret turn first?", "Looking down at it from above.", "turret"));
        Inputs.Field<Turn> t = in.e(question, Turn.class).withDefault(Turn.CCW);
        awaitInputs(in);
        return t.get();
    }

    private static double hubAmps(HardwareMap hw) {
        double a = 0;
        for (LynxModule hub : hw.getAll(LynxModule.class)) a += hub.getCurrent(CurrentUnit.AMPS);
        return a;
    }

    /** Holds `a`, or glides slowly between `a` and `b`, until stopped. Servos not used stay limp. */
    static class Hold extends SetupOpMode<Void> {
        final boolean left, right;
        final double a, b, offset;

        Hold(String name, String brief, String more, boolean left, boolean right, double a, double b, double offset) {
            super(name, brief, more, "turret");
            this.left = left;
            this.right = right;
            this.a = a;
            this.b = b;
            this.offset = offset;
        }

        @Override
        protected Void runTuningOpMode() {
            Turret turret = new Turret(hardwareMap, false); // limp until we power one
            waitForStart();
            turret.setPowered(left, right);
            double t0 = seconds(), range = Math.abs(Turret.servoRangeDeg);
            double mid = (a + b) / 2, half = (b - a) / 2, period = Math.max(3, Math.abs(b - a) * range / 45 * 2);
            boolean sweep = Math.abs(b - a) > 2 * STEP;
            while (!isStopRequested()) {
                double t = seconds() - t0, pos;
                if (a == b) pos = a;
                else if (sweep) pos = mid + half * Math.sin(2 * Math.PI * t / period);  // starts in the middle
                else pos = a + (b - a) * (t % period < 1 ? 0 : 1);                       // a, then b, repeat
                turret.writeRaw(pos, pos + offset);
                live.status(a == b ? "Holding the center" : sweep ? "Sweeping" : pos == a ? "At the center" : "Moved")
                        .put("servo (deg)", pos * range).put("limit: center (deg)", range / 2)
                        .put("hub (A)", hubAmps(hardwareMap)).send();
                sleep(20);
            }
            turret.setPowered(false, false);
            return null;
        }
    }

    /**
     * Two servos on one gear never line up exactly, so they push against each other and get hot.
     * Tries small offsets on the right one and keeps the one that uses the least current.
     */
    static class LineUp extends SetupOpMode<Double> {
        static final double SPAN = 0.016; // +/- 5.6 deg
        static final int STEPS = 17;
        final double center;

        LineUp(double center) {
            super("Line up the servos", "Both servos hold together while it finds the spot where they fight least. 10 seconds.",
                    "Buzzing on the way is normal. The graph is the current: it should dip to a low point, and that's the answer.", "turret");
            this.center = center;
        }

        @Override
        protected Double runTuningOpMode() {
            Turret turret = new Turret(hardwareMap, false);
            waitForStart();
            turret.setPowered(true, true);
            double[] amps = new double[STEPS];
            turret.writeRaw(center, center);
            sleep(500);
            for (int i = 0; i < STEPS && !isStopRequested(); i++) {
                double off = -SPAN + 2 * SPAN * i / (STEPS - 1), t0 = seconds(), sum = 0;
                int n = 0;
                turret.writeRaw(center, center + off);
                while (!isStopRequested() && seconds() - t0 < 0.55) {
                    double a = hubAmps(hardwareMap);
                    if (seconds() - t0 > 0.25) { sum += a; n++; }
                    live.status("Trying " + f1(off * Math.abs(Turret.servoRangeDeg)) + " degrees").progress((double) i / STEPS)
                            .put("hub (A)", a).put("offset (deg)", off * Math.abs(Turret.servoRangeDeg)).send();
                }
                amps[i] = n > 0 ? sum / n : 1e9;
            }
            turret.setPowered(false, false);
            if (isStopRequested()) return 0.0;
            return bestOffset(amps, SPAN);
        }
    }

    /**
     * The middle of the quiet spot. Current is flat while the gears have slack, so taking the
     * single lowest reading would land on a random edge of it.
     */
    static double bestOffset(double[] amps, double span) {
        double lo = 1e9, hi = -1e9;
        for (double a : amps) { lo = Math.min(lo, a); hi = Math.max(hi, a); }
        if (hi - lo < 0.05) return 0; // no fight at all in this range
        double limit = lo + 0.2 * (hi - lo), sum = 0;
        int n = 0;
        for (int i = 0; i < amps.length; i++) {
            if (amps[i] <= limit) { sum += -span + 2 * span * i / (amps.length - 1); n++; }
        }
        return sum / n;
    }
}
