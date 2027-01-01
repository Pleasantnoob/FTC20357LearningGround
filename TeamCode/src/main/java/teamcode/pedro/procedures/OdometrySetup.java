package teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import teamcode.pedro.Constants;

/**
 * Pinpoint setup, all by itself: it drives a little to see which way each pod counts, then spins to find where
 * the pods sit. If something's off it fixes the numbers, and does it again to make sure. Run "1. Drive motors"
 * first: this trusts that the robot goes where the motors tell it.
 *
 * The fixed numbers work until the robot restarts; they're saved for putting in the code.
 */
public class OdometrySetup extends SetupProcedure {
    /** Less than this on a 1 ft move = that pod isn't reading. */
    static final double DEAD_POD_IN = 2, GOOD_CIRCLE_IN = 0.5;
    static final int TRIES = 3;

    /** The numbers in the code, before this step changes any. */
    private static final double X = Constants.localizerConfig.xPodOffset.get(), Y = Constants.localizerConfig.yPodOffset.get();
    private static final EncoderDirection X_DIR = Constants.localizerConfig.xPodDirection.get(), Y_DIR = Constants.localizerConfig.yPodDirection.get();

    public OdometrySetup() {
        super("2. Odometry", "It drives and spins by itself to learn where it is. About 1 minute.", "drives");
    }

    @Override
    protected void steps() throws InterruptedException {
        List<Round> rounds = runOpMode(new DriveAndSpin());
        for (Round r : rounds) note(r.toString());
        // also when it was stopped early or checked again later: what's in use now isn't what's in the code
        boolean changed = Constants.localizerConfig.xPodDirection.get() != X_DIR || Constants.localizerConfig.yPodDirection.get() != Y_DIR
                || Math.abs(Constants.localizerConfig.xPodOffset.get() - X) > 0.001 || Math.abs(Constants.localizerConfig.yPodOffset.get() - Y) > 0.001;
        if (changed) keep("// pedro/Constants.java, localizerConfig\n"
                + "c.xPodOffset.set(" + f3(Constants.localizerConfig.xPodOffset.get()) + ");\n"
                + "c.yPodOffset.set(" + f3(Constants.localizerConfig.yPodOffset.get()) + ");\n"
                + "c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection." + Constants.localizerConfig.xPodDirection.get() + ");\n"
                + "c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection." + Constants.localizerConfig.yPodDirection.get() + ");");
        Round last = rounds.isEmpty() ? null : rounds.get(rounds.size() - 1);
        if (last == null || last.stopped) fail("It was stopped before it was done. Run it again.");
        if (!last.problem.isEmpty()) fail(last.problem);
        report("Forward", "PASS: read " + f1(last.forward[0]) + " in");
        report("Sideways", "PASS: read " + f1(last.left[1]) + " in");
        report("Spinning", last.radius() < GOOD_CIRCLE_IN ? "PASS: " + f2(last.radius()) + " in circle (under 0.5 is good)"
                : "CHECK: " + f2(last.radius()) + " in circle, even after fixing it. Check that both pods are tight and press on the floor");
        report("Fixed", changed ? (Constants.localizerConfig.xPodDirection.get() != X_DIR || Constants.localizerConfig.yPodDirection.get() != Y_DIR
                ? "a pod counted backwards, and the pod positions" : "the pod positions") + ". In use now, and saved for the code" : "nothing needed");
    }

    static EncoderDirection opposite(EncoderDirection d) {
        return d == EncoderDirection.FORWARD ? EncoderDirection.REVERSED : EncoderDirection.FORWARD;
    }

    /** Pinpoint with the config in the code, at (0, 0, 0). */
    static PinpointLocalizer localizer(HardwareMap hw) {
        PinpointLocalizer l = new PinpointLocalizer(hw, Constants.localizerConfig);
        l.setPose(new Pose(0, 0, 0));
        return l;
    }

    /**
     * This loop's pose, or the last one if the read failed. Pressing Stop cuts off the read that's
     * in progress and it comes back as exactly 0, 0, 0 (so does a cable dropout). Loops must also
     * check isStopRequested() right after update(), or a move always ends up as 0.0 in.
     */
    static Pose realPose(PinpointLocalizer l, Pose last) {
        Pose p = l.pose();
        return p.x() == 0 && p.y() == 0 && p.heading() == 0 ? last : p;
    }

    /** One time driving and spinning. */
    static class Round {
        double[] forward = new double[3], left = new double[3], spin = new double[3];
        boolean stopped = true;
        String problem = "";

        double radius() { return Math.hypot(spin[1], spin[2]); }

        /** What can't be fixed with numbers. "" = nothing. */
        String problem() {
            double f = Math.abs(forward[0]), l = Math.abs(left[1]), fAcross = Math.abs(forward[1]), lAcross = Math.abs(left[0]);
            if (f < DEAD_POD_IN && l < DEAD_POD_IN)
                return fAcross > 2 * DEAD_POD_IN && lAcross > 2 * DEAD_POD_IN
                        ? "The two pod cables are swapped on the Pinpoint. Swap them and run this again."
                        : "Neither pod reads. Check both pod cables, and that the pod wheels touch the floor.";
            if (f < DEAD_POD_IN) return "The forward pod doesn't read (X port). Check its cable and that its wheel touches the floor.";
            if (l < DEAD_POD_IN) return "The sideways pod doesn't read (Y port). Check its cable and that its wheel touches the floor.";
            if (Math.abs(spin[0]) < 360) return "It only turned " + f1(Math.abs(spin[0])) + " degrees of the 3 turns. Give it more room, or check for something holding it.";
            if (spin[0] > 0) return "It turned right but the Pinpoint counted left. Run \"1. Drive motors\", and check that the Pinpoint isn't upside down.";
            return "";
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "forward %.1f (across %.1f), left %.1f (across %.1f), spun %.0f, center off by %.2f, %.2f%s",
                    forward[0], forward[1], left[1], left[0], spin[0], spin[1], spin[2], stopped ? ", stopped" : "");
        }
    }

    static class DriveAndSpin extends FloorMoves<List<Round>> {
        DriveAndSpin() {
            super("It drives and spins", "Put it on the floor with 3 ft clear all around, unplug the laptop, and stand back. "
                            + "It drives a little, then spins 3 times.",
                    "A spinning robot shouldn't change position. If the trail draws a circle, the numbers for the pods are off. "
                            + "Then it fixes them and does it all again, up to 3 times. If it hits something it stops itself.");
        }

        @Override
        protected List<Round> runTuningOpMode() {
            List<Round> rounds = new ArrayList<>();
            setUp();
            waitForStart();
            countdown();
            for (int i = 0; i < TRIES && !isStopRequested(); i++) {
                if (i > 0) {
                    setUp(); // gives the Pinpoint the new numbers
                    sleep(700); // its gyro zeroes itself and has to sit still for that
                }
                guard.live().progress((double) i / TRIES);
                Round r = new Round();
                rounds.add(r);
                r.forward = thereAndBack("Driving forward", "Driving back", 1, 0, 0);
                r.left = thereAndBack("Driving left", "Driving right", 0, 1, 0);
                r.spin = spin();
                r.stopped = isStopRequested();
                RobotLog.ii("OdometrySetup", r.toString());
                if (r.stopped) break;
                r.problem = r.problem();
                boolean x = r.forward[0] < 0, y = r.left[1] < 0;
                if (!r.problem.isEmpty() || !x && !y && r.radius() < GOOD_CIRCLE_IN) break;
                if (i < TRIES - 1) fix(r, x, y);
                else if (x || y) r.problem = "A pod still counts backwards after the fix. Run \"1. Drive motors\" first, then this again.";
            }
            guard.live().status("Done").progress(1).sendNow();
            return rounds;
        }

        /**
         * The spin gives the offsets that are right with the directions in use now. Flipping a pod's direction
         * flips everything it measures, so its offset changes sign along with it. (Whether that ends up at the old
         * offset depends on why it's backwards: on 2026-12-27 the pod had been turned around, and only the
         * direction changed.)
         */
        private void fix(Round r, boolean x, boolean y) {
            double newX = Constants.localizerConfig.xPodOffset.get() + r.spin[2], newY = Constants.localizerConfig.yPodOffset.get() + r.spin[1];
            Constants.localizerConfig.xPodOffset.set(x ? -newX : newX);
            Constants.localizerConfig.yPodOffset.set(y ? -newY : newY);
            if (x) Constants.localizerConfig.xPodDirection.set(opposite(Constants.localizerConfig.xPodDirection.get()));
            if (y) Constants.localizerConfig.yPodDirection.set(opposite(Constants.localizerConfig.yPodDirection.get()));
            guard.live().status("Fixed it. Checking again").sendNow();
            sleep(1500);
        }
    }
}
