package teamcode.pedro.procedures;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.Locale;
import java.util.function.Function;

/** Drives short paths back and forth and measures how far off it ends each time. */
public class Tests extends SetupProcedure {
    enum Test {
        @DisplayName("Straight line") LINE,
        @DisplayName("Line while turning around") TURN,
        @DisplayName("Curve") CURVE,
        @DisplayName("Hold still (you shove it)") HOLD
    }

    private final Function<HardwareMap, Follower> watched, plain;

    /** watched stops on a hit. plain is for Hold still, where shoving it is the point. */
    public Tests(Function<HardwareMap, Follower> watched, Function<HardwareMap, Follower> plain) {
        super("8. Test drive", "Does it end up where it's told? Drives short paths by itself.", "drives");
        this.watched = watched;
        this.plain = plain;
    }

    @Override
    protected void steps() throws InterruptedException {
        needs("1. Drive motors", "2. Odometry");
        Inputs in = inputs("Pick a test", text("What should it drive?",
                "Start with the straight line. Curve needs the distance both forward and to the left."));
        Inputs.Field<Test> test = in.e("Test", Test.class).withDefault(Test.LINE);
        Inputs.Field<Double> tiles = in.d("Distance (tiles)").withDefault(1.0);
        awaitInputs(in);
        if (test.get() == Test.HOLD) {
            double worst = runOpMode(new Hold(plain));
            report("Pushed off by at most", f1(worst) + " in");
            return;
        }
        double d = Math.max(0.5, Math.min(4, tiles.get())) * 23.6;
        double[] miss = runOpMode(new BackAndForth(watched, test.get(), d));
        if (miss[2] < 1) fail("It was stopped before the first path finished.");
        report("Average miss", f2(miss[0]) + " in");
        report("Worst miss", (miss[1] < 1 ? "PASS: " : "CHECK: ") + f2(miss[1]) + " in (under 1 is good)");
    }

    /** 3 laps. Returns {average miss, worst miss, ends reached}. */
    static class BackAndForth extends SetupOpMode<double[]> {
        static final int ENDS = 6;
        static final double SETTLE_SEC = 0.7, MAX_SEC_PER_PATH = 6;
        final Function<HardwareMap, Follower> make;
        final Test test;
        final double d;

        BackAndForth(Function<HardwareMap, Follower> make, Test test, double d) {
            super("Back and forth, 3 laps", "Clear " + Math.round(d / 12 + 2) + " ft in front of it"
                            + (test == Test.CURVE ? " and to its left" : "") + ". It drives there and back 3 times.",
                    "The ring is where it should stop. A trail that misses the ring by more every lap is drift; "
                            + "one that overshoots and comes back is tuning. If it hits something it stops itself.");
            this.make = make;
            this.test = test;
            this.d = d;
        }

        @Override
        protected double[] runTuningOpMode() {
            Follower follower = make.apply(hardwareMap);
            Pose a = new Pose(0, 0, 0), b;
            Path out, back;
            switch (test) {
                case CURVE:
                    b = new Pose(d, d, 0);
                    out = curve(a, new Pose(d, 0), b).constant(0);
                    back = curve(b, new Pose(d, 0), a).constant(0);
                    break;
                case TURN:
                    b = new Pose(d, 0, Math.PI);
                    out = line(a, b).linear(a, b);
                    back = line(b, a).linear(b, a);
                    break;
                default:
                    b = new Pose(d, 0, 0);
                    out = line(a, b).constant(0);
                    back = line(b, a).constant(0);
            }
            follower.setPose(a);
            double sum = 0, worst = 0;
            int ends = 0;
            waitForStart();
            countdown();
            while (!isStopRequested() && ends < ENDS) {
                Pose goal = ends % 2 == 0 ? b : a;
                follower.follow(ends % 2 == 0 ? out : back);
                double start = seconds(), arrived = Double.NaN;
                while (!isStopRequested() && seconds() - start < MAX_SEC_PER_PATH) {
                    follower.update();
                    if (isStopRequested()) break;
                    if (Double.isNaN(arrived) && follower.atParametricEnd()) arrived = seconds();
                    live.status(Double.isNaN(arrived) ? "Driving" : "Settling").progress((double) ends / ENDS)
                            .goal(goal.x(), goal.y()).put("off by (in)", follower.pose().distance(goal)).send();
                    if (seconds() - arrived > SETTLE_SEC) break; // false while arrived is NaN
                }
                if (isStopRequested()) break;
                double miss = follower.pose().distance(goal);
                RobotLog.ii("TestDrive", String.format(Locale.US, "%s end %d miss %.2f in", test, ends + 1, miss));
                sum += miss;
                worst = Math.max(worst, miss);
                ends++;
            }
            follower.stop();
            return new double[]{ends > 0 ? sum / ends : 0, worst, ends};
        }
    }

    static class Hold extends SetupOpMode<Double> {
        final Function<HardwareMap, Follower> make;

        Hold(Function<HardwareMap, Follower> make) {
            super("Hold still", "It holds its spot. Shove it and it should come back. Press Stop when done.",
                    "The motors push back, so keep fingers away from the wheels.");
            this.make = make;
        }

        @Override
        protected Double runTuningOpMode() {
            Follower follower = make.apply(hardwareMap);
            follower.setPose(Pose.zero());
            waitForStart();
            follower.hold(Pose.zero());
            double worst = 0;
            while (!isStopRequested()) {
                follower.update();
                if (isStopRequested()) break;
                Pose p = follower.pose();
                double off = Math.hypot(p.x(), p.y());
                worst = Math.max(worst, off);
                live.status("Holding. Give it a shove.").pose(p).goal(0, 0).put("off by (in)", off).send();
            }
            follower.stop();
            return worst;
        }
    }
}
