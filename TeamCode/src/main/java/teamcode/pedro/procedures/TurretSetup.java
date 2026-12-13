package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

import teamcode.Subsystems.Turret;

/**
 * Step-by-step turret setup on the Pedro tuner page. Two Axons drive one turret gear, so a wrong
 * setting makes them fight. Every step moves ONE servo with the other limp, until the last ones.
 *   1. Left servo alone, small move: which way does the turret turn? -> invertDirection.
 *   2. Right servo alone, same move: must turn the SAME way (else a servo is set up wrong).
 *   3. Center: left servo alone holds the middle of its range. The turret should face forward;
 *      re-mesh the gear if not (or trim centerPos).
 *   4. Right servo alone at the same spot: how far off is it? -> rightOffsetPos.
 *   5. Both together at center: hub current should barely rise (they aren't fighting).
 *   6. Optional: move both a quarter of the range and measure the angle -> servoRangeDeg.
 * Uses Turret's own write path (same PWM range, same reverseRight), so what you see is what
 * MainDrive will do.
 */
public class TurretSetup extends Procedure {
    enum Turn {
        @DisplayName("Counterclockwise (turret turned LEFT, seen from above)") CCW,
        @DisplayName("Clockwise (turned RIGHT)") CW,
        @DisplayName("Didn't move") STILL
    }

    enum Side {
        @DisplayName("Points LEFT of forward") LEFT,
        @DisplayName("Points RIGHT of forward") RIGHT
    }

    enum Sound {
        @DisplayName("Quiet") QUIET,
        @DisplayName("Buzzing / straining") BUZZING
    }

    /** Small test move, servo units (about 18 deg on a 355 deg servo). */
    static final double STEP = 0.05;

    public TurretSetup() {
        super("3. Turret setup", "Center the turret, test each servo alone, then both together.");
    }

    @Override
    public void run() throws InterruptedException {
        confirmation("Before you start",
                "Axon programmer on BOTH servos: loss of signal = Release, full range, no inversion, "
                        + "power limit about 66% on hub ports. Turn the turret by hand with the power off: "
                        + "wires must reach both ways without snagging. The turret WILL move in these steps.");

        double center = Turret.centerPos;
        double range = Math.abs(Turret.servoRangeDeg == 0 ? 355 : Turret.servoRangeDeg);

        // 1. left alone: which way does + position turn it?
        runOpMode(new Hold("Left servo alone", "Left servo moves from center to center + " + STEP
                + ". Right servo stays limp. Watch which way the turret turns.", true, false, center, center + STEP, 0));
        Turn left = askTurn("Left servo", "When the left servo's position went UP, the turret turned:");
        // 2. right alone, same move
        runOpMode(new Hold("Right servo alone", "Same move with the RIGHT servo; left stays limp.",
                false, true, center, center + STEP, 0));
        Turn right = askTurn("Right servo", "When the right servo's position went UP, the turret turned:");

        result("1 left servo", left == Turn.STILL ? "FAIL: didn't move (config name, wire, servo power?)" : "turns " + left);
        result("2 right servo", right == Turn.STILL ? "FAIL: didn't move (config name, wire, servo power?)" : "turns " + right);
        if (left == Turn.STILL || right == Turn.STILL) abort("Fix the servo that didn't move, then run this again.");
        if (left != right) {
            abort("The two servos turn opposite ways, so together they'd fight. Both should turn the same way "
                    + "(they drive one gear). Check the Axon programmer (no inversion on either) and that "
                    + "Turret.reverseRight is false, then run this again.");
        }
        // + turret degrees must be counterclockwise (left). Position up = CCW -> no invert.
        boolean invert = left == Turn.CW;
        double sign = invert ? -1 : 1; // servo units per + (CCW) degree
        result("1-2 direction", "PASS: both turn " + left + ". invertDirection = " + invert);

        // 3. center with the left servo alone
        for (int i = 0; i < 8; i++) {
            runOpMode(new Hold("Center (left servo)", "Left servo holds " + f3(center)
                    + ". Right stays limp. The turret should point straight FORWARD.", true, false, center, center, 0));
            Inputs in = inputs("Is it forward?", "How many degrees off forward is the turret? 0 = forward. "
                    + "If it's way off (more than ~20 deg), loosen the turret gear and re-mesh it so it faces forward "
                    + "at this position, then answer 0 and re-run.");
            Inputs.Field<Double> off = in.d("Degrees off").withDefault(0.0);
            Inputs.Field<Side> side = in.e("Which side", Side.class).withDefault(Side.LEFT);
            awaitInputs(in);
            if (Math.abs(off.get()) < 0.5) break;
            // pointing LEFT of forward = needs to turn RIGHT (clockwise, negative degrees)
            double deg = side.get() == Side.LEFT ? -off.get() : off.get();
            center += sign * deg / range;
        }
        result("3 centerPos", f3(center) + (Math.abs(center - 0.5) > 0.06
                ? "  (far from 0.5: re-meshing the gear would give more travel one way)" : ""));

        // 4. right alone at center: how far off is it?
        runOpMode(new Hold("Center (right servo)", "Now the RIGHT servo alone holds " + f3(center)
                + ". Left limp. How far is it from forward?", false, true, center, center, 0));
        Inputs in4 = inputs("Right servo offset", "Degrees off forward with the right servo holding center (0 = forward).");
        Inputs.Field<Double> off4 = in4.d("Degrees off").withDefault(0.0);
        Inputs.Field<Side> side4 = in4.e("Which side", Side.class).withDefault(Side.LEFT);
        awaitInputs(in4);
        double deg4 = side4.get() == Side.LEFT ? -off4.get() : off4.get();
        double rightOffset = sign * deg4 / range;
        result("4 rightOffsetPos", f3(rightOffset));

        // 5. both together
        double[] alone = runOpMode(new Hold("Left alone (current baseline)", "Left servo holds center, for a current baseline.",
                true, false, center, center, 0));
        double[] both = new double[]{0};
        for (int i = 0; i < 6; i++) {
            both = runOpMode(new Hold("Both together", "Both servos hold center (right gets the offset). "
                    + "Listen: they should be quiet.", true, true, center, center, rightOffset));
            Inputs in5 = inputs("Both servos", String.format(Locale.US,
                    "Hub current: left alone %.2f A, both %.2f A. A big jump or buzzing = fighting.", alone[0], both[0]));
            Inputs.Field<Sound> sound = in5.e("Sound", Sound.class).withDefault(Sound.QUIET);
            Inputs.Field<Double> nudge = in5.d("If buzzing: nudge right offset by").withDefault(0.0);
            awaitInputs(in5);
            if (sound.get() == Sound.QUIET) break;
            rightOffset += nudge.get();
        }
        result("5 both together", String.format(Locale.US, "hub current %.2f A (left alone %.2f A)", both[0], alone[0]));

        // 6. range (optional)
        Inputs in6 = inputs("Servo range (optional)", "Both servos move from center to center + 0.25. Measure the "
                + "turret angle with a protractor or phone.");
        Inputs.Field<Boolean> doRange = in6.b("Run the range test").withDefault(false);
        awaitInputs(in6);
        double newRange = range;
        if (doRange.get()) {
            runOpMode(new Hold("Range test", "Both servos move a quarter of their range. Measure the angle turned.",
                    true, true, center, center + 0.25 * (invert ? -1 : 1), rightOffset));
            Inputs in7 = inputs("Measured angle", "Degrees the turret turned.");
            Inputs.Field<Double> measured = in7.d("Degrees").withDefault(range / 4);
            awaitInputs(in7);
            if (measured.get() > 1) newRange = measured.get() / 0.25;
            result("6 servoRangeDeg", f1(newRange));
        }

        RobotLog.ii("TurretSetup", String.format(Locale.US, "invert %b center %.3f rightOffset %.3f range %.1f hub %.2f/%.2f",
                invert, center, rightOffset, newRange, alone[0], both[0]));
        code(Language.JAVA, "// Subsystems/Turret.java\n"
                + "public static double centerPos = " + f3(center) + ";\n"
                + "public static boolean invertDirection = " + invert + ";\n"
                + "public static double rightOffsetPos = " + f3(rightOffset) + ";\n"
                + "public static double servoRangeDeg = " + f1(newRange) + ";\n"
                + "// then set Tuned.TURRET = true once it aims right in MainDrive");
    }

    private Turn askTurn(String title, String question) throws InterruptedException {
        Inputs in = inputs(title, question);
        Inputs.Field<Turn> t = in.e("Turned", Turn.class).withDefault(Turn.CCW);
        awaitInputs(in);
        return t.get();
    }

    /**
     * Powers the chosen servo(s), writes `from`, then `to` after 1 s, and holds until stopped.
     * Returns {average Control Hub current while holding `to`}.
     */
    static class Hold extends TuningOpMode<double[]> {
        final boolean left, right;
        final double from, to, rightOffset;

        Hold(String name, String description, boolean left, boolean right, double from, double to, double rightOffset) {
            super(name, description + " Stop when you've seen it.", true);
            this.left = left;
            this.right = right;
            this.from = from;
            this.to = to;
            this.rightOffset = rightOffset;
        }

        @Override
        protected double[] runTuningOpMode() {
            Turret turret = new Turret(hardwareMap, false); // both limp until we power one
            LynxModule hub = hardwareMap.getAll(LynxModule.class).get(0);
            waitForStart();
            turret.setPowered(left, right);
            turret.writeRaw(from, from + rightOffset);
            long t0 = System.nanoTime();
            boolean moved = false;
            double sum = 0;
            int n = 0;
            while (!isStopRequested()) {
                if (!moved && System.nanoTime() - t0 > 1_000_000_000L) {
                    turret.writeRaw(to, to + rightOffset);
                    moved = true;
                }
                if (moved && System.nanoTime() - t0 > 1_500_000_000L) { // after the move settles
                    sum += hub.getCurrent(CurrentUnit.AMPS);
                    n++;
                }
                telemetry.addData("servos", "%s%s at %.3f", left ? "LEFT " : "", right ? "RIGHT" : "", moved ? to : from);
                telemetry.addData("hub current", "%.2f A", hub.getCurrent(CurrentUnit.AMPS));
                telemetry.update();
                sleep(20);
            }
            turret.setPowered(false, false);
            return new double[]{n > 0 ? sum / n : 0};
        }
    }

    private static String f1(double v) { return String.format(Locale.US, "%.1f", v); }
    private static String f3(double v) { return String.format(Locale.US, "%.3f", v); }
}
