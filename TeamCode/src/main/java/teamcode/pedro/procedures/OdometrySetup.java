package teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.Locale;

import teamcode.Subsystems.Drivetrain;
import teamcode.Utility.Field;
import teamcode.pedro.Constants;
import teamcode.pedro.CrashGuard;

/**
 * Checks the odometry config that's in the code (pedro/Constants.localizerConfig).
 *   1. Push forward about a tile: x must go up.
 *   2. Push left about a tile: y must go up.
 *   3. Motors drive forward, then left: odometry must agree with the motors.
 *   4. Motors spin clockwise: heading must go down, and gives the pod offsets.
 *   5. Push it anywhere and bring it back: it must know it's back where it started.
 * Pushes don't have to be exact. goBILDA pods have a known wheel size, so 1 and 2 only check
 * which WAY each pod counts, and they end by themselves when you stop pushing.
 */
public class OdometrySetup extends SetupProcedure {
    /** A push that reads less than this means the pod isn't reading at all. */
    private static final double DEAD_POD_IN = 3;

    public OdometrySetup() {
        super("2. Odometry", "Does the robot know how far it moved? About 2 minutes.");
    }

    @Override
    protected void steps() throws InterruptedException {
        // 1 and 2. pushes
        Pose fwd = runOpMode(new PushStep("Push it forward", true));
        checkPush("Push forward", fwd.x(), fwd.y(), "X", "Flip xPodDirection in pedro/Constants.java.");
        Pose left = runOpMode(new PushStep("Push it left", false));
        checkPush("Push left", left.y(), left.x(), "Y",
                "Flip yPodDirection AND the sign of yPodOffset in pedro/Constants.java (both, or the spin breaks).");
        if (fwd.x() < 0 || left.y() < 0) {
            abort("A pod counts backwards. " + (fwd.x() < 0 ? "Flip xPodDirection. " : "")
                    + (left.y() < 0 ? "Flip yPodDirection and the sign of yPodOffset. " : "")
                    + "It's in pedro/Constants.java. Then reinstall and run this again.");
        }

        // 3. motors vs odometry
        Pose[] moved = runOpMode(new DriveStep());
        if (moved[0].x() < 0.5 || moved[1].y() < 0.5) {
            abort("The motors drove it " + (moved[0].x() < 0.5 ? "forward" : "left") + ", but odometry says it went "
                    + f1(moved[0].x() < 0.5 ? moved[0].x() : moved[1].y()) + " in. Run \"1. Drive motors\" first.");
        }
        result("Motors agree", "PASS: forward " + f1(moved[0].x()) + " in, left " + f1(moved[1].y()) + " in");

        // 4. spin
        double[] spin = runOpMode(new SpinStep());
        if (Math.abs(spin[0]) < 360) abort("It only turned " + f1(spin[0]) + " degrees, not enough to use. Run this again.");
        double dx = spin[1], dy = spin[2], radius = Math.hypot(dx, dy);
        result("Turn direction", spin[0] < 0 ? "PASS" : "FAIL: clockwise counted as +. Check how the Pinpoint is mounted.");
        double x = Constants.localizerConfig.xPodOffset.get(), y = Constants.localizerConfig.yPodOffset.get();
        double newX = x + dy, newY = y + dx;
        result("Pod offsets", radius < 0.5 ? "PASS: " + f2(radius) + " in circle (under 0.5 is good)"
                : "CHECK: " + f2(radius) + " in circle. Use the code below, then run this again.");
        RobotLog.ii("OdometrySetup", String.format(Locale.US,
                "fwd %.2f/%.2f left %.2f/%.2f motors %.2f/%.2f turned %.0f circle %.3f offsets %.3f,%.3f -> %.3f,%.3f",
                fwd.x(), fwd.y(), left.x(), left.y(), moved[0].x(), moved[1].y(), spin[0], radius, x, y, newX, newY));
        if (radius >= 0.5) {
            code(Language.JAVA, "// pedro/Constants.java, localizerConfig\n"
                    + "c.xPodOffset.set(" + f3(newX) + ");\n"
                    + "c.yPodOffset.set(" + f3(newY) + ");");
        }

        // 5. out and back
        double[] back = runOpMode(new ReturnStep());
        result("Out and back", back[2] < 24 ? "CHECK: you only pushed it " + f1(back[2]) + " in. Go farther next time."
                : (back[0] < 1.5 && Math.abs(back[1]) < 3 ? "PASS" : "CHECK") + ": off by " + f1(back[0]) + " in and "
                + f1(back[1]) + " degrees after " + f1(back[2] / 12) + " ft");
    }

    private void checkPush(String name, double along, double across, String port, String fix) throws InterruptedException {
        if (Math.abs(along) < DEAD_POD_IN) {
            abort(Math.abs(across) > 3 * DEAD_POD_IN
                    ? "The other pod moved instead. Either it was pushed the wrong way, or the two pod cables are swapped on the Pinpoint."
                    : "The " + port + " pod didn't read (" + f1(along) + " in). Check its cable, that it's in the Pinpoint's "
                    + port + " port, and that its wheel touches the floor.");
        }
        result(name, along > 0 ? "PASS: read " + f1(along) + " in (one tile is " + f1(Field.TILE) + ")" : "FAIL: counted backwards. " + fix);
    }

    // ---------------- steps that run on the robot ----------------

    /** Pinpoint with the config in the code, at (0, 0, 0). */
    static PinpointLocalizer localizer(HardwareMap hw) {
        PinpointLocalizer l = new PinpointLocalizer(hw, Constants.localizerConfig);
        l.setPose(new Pose(0, 0, 0));
        return l;
    }

    /**
     * This loop's pose, or the last one if the read failed. Pressing Stop cuts off the read that's
     * in progress and it comes back as exactly 0, 0, 0 (so does a cable dropout). Loops must also
     * check isStopRequested() right after update(), or a push always ends up as 0.0 in.
     */
    static Pose realPose(PinpointLocalizer l, Pose last) {
        Pose p = l.pose();
        return p.x() == 0 && p.y() == 0 && p.heading() == 0 ? last : p;
    }

    /** Push by hand. Ends by itself once it moved most of a tile and then sat still for a second. */
    static class PushStep extends SetupOpMode<Pose> {
        static final double ENOUGH_IN = 15, STILL_IN = 0.2, STILL_SEC = 1.2;
        final boolean forward;

        PushStep(String name, boolean forward) {
            super(name, "Push the robot " + (forward ? "forward (intake side first)" : "to its own left")
                            + " about one tile, then let go. It finishes by itself.",
                    "It doesn't have to be exact or perfectly straight. This only checks which way the pod counts"
                            + (forward ? "." : ". Its left is your left if you sat on it facing the intake."),
                    forward ? "push-forward" : "push-left");
            this.forward = forward;
        }

        @Override
        protected Pose runTuningOpMode() {
            PinpointLocalizer l = localizer(hardwareMap);
            waitForStart();
            Pose p = l.pose(), still = p;
            double stillSince = seconds(), start = stillSince;
            while (!isStopRequested()) {
                l.update();
                if (isStopRequested()) break;
                p = realPose(l, p);
                double now = seconds(), moved = Math.hypot(p.x(), p.y());
                if (p.distance(still) > STILL_IN) { still = p; stillSince = now; }
                boolean enough = moved > ENOUGH_IN;
                live.status(enough ? "Far enough. Let go." : moved < 0.5 && now - start > 10
                                ? "Nothing yet. If you're pushing it, that pod isn't reading: press Stop." : "Keep pushing")
                        .progress(moved / Field.TILE).pose(p).goal(forward ? Field.TILE : 0, forward ? 0 : Field.TILE).send();
                if (enough && now - stillSince > STILL_SEC) break;
            }
            RobotLog.ii("OdometrySetup", String.format(Locale.US, "%s: x %.2f y %.2f heading %.1f",
                    title, p.x(), p.y(), Math.toDegrees(p.heading())));
            return p;
        }
    }

    /** Drives forward, then left, at low power: returns the two moves. */
    static class DriveStep extends SetupOpMode<Pose[]> {
        static final double POWER = 0.3, SECONDS = 0.6;

        DriveStep() {
            super("It drives a little", "Give it 2 ft of space. It drives forward a bit, then left a bit.",
                    "This checks that the motors and the odometry agree on which way is which. "
                            + "If it hits something it stops itself.", "drive");
        }

        @Override
        protected Pose[] runTuningOpMode() {
            PinpointLocalizer l = localizer(hardwareMap);
            Drivetrain drive = new Drivetrain(hardwareMap);
            CrashGuard guard = CrashGuard.forMotors(drive::stop);
            waitForStart();
            Pose f = move(l, drive, guard, POWER, 0, "Driving forward");
            l.setPose(new Pose(0, 0, 0));
            Pose s = move(l, drive, guard, 0, POWER, "Driving left");
            drive.stop();
            return new Pose[]{f, s};
        }

        private Pose move(PinpointLocalizer l, Drivetrain drive, CrashGuard guard, double forward, double left, String status) {
            guard.live().status(status);
            // Drivetrain takes stick values: vertical NEGATIVE = forward, strafe POSITIVE = right.
            drive.updateDriveMotorPowers(-forward, 0, -left);
            guard.power(forward, left, 0);
            Pose p = l.pose();
            double end = seconds() + SECONDS, settled = end + 0.4;
            boolean on = true;
            while (!isStopRequested() && seconds() < settled) {
                if (on && seconds() >= end) {
                    drive.stop();
                    guard.power(0, 0, 0);
                    on = false;
                }
                l.update();
                if (isStopRequested()) break;
                p = realPose(l, p);
                guard.check(l);
            }
            drive.stop();
            return p;
        }
    }

    /**
     * Spins clockwise in place. Returns {turned deg, dx, dy}: (dx, dy) is how far the tracked
     * center sits from the real center of rotation (robot frame), from a least-squares fit of
     * measured = (R(heading) - I) d over the whole spin.
     *
     * The turn count comes from the Pinpoint, so a dead Pinpoint would spin forever. CrashGuard
     * stops it when the heading isn't changing, and MAX_SEC is the last resort.
     */
    static class SpinStep extends SetupOpMode<double[]> {
        static final double TURNS = 3, POWER = 0.3, MAX_SEC = 18;

        SpinStep() {
            super("It spins 3 times", "Give it 2 ft of space. It spins in place, clockwise.",
                    "A spinning robot shouldn't change position. If the trail draws a circle, the pod offsets are off, "
                            + "and the size of the circle says by how much.", "spin");
        }

        @Override
        protected double[] runTuningOpMode() {
            PinpointLocalizer l = localizer(hardwareMap);
            Drivetrain drive = new Drivetrain(hardwareMap);
            CrashGuard guard = CrashGuard.forMotors(drive::stop);
            waitForStart();
            double sumAx = 0, sumAy = 0, sumW = 0, turned = 0, last = 0, start = seconds();
            drive.updateDriveMotorPowers(0, POWER, 0); // + turn = clockwise
            guard.power(0, 0, -POWER);
            guard.live().status("Spinning");
            while (!isStopRequested() && Math.abs(turned) < TURNS * 2 * Math.PI && seconds() - start < MAX_SEC) {
                l.update();
                if (isStopRequested()) break;
                Pose p = l.pose();
                double h = p.heading();
                turned += Math.atan2(Math.sin(h - last), Math.cos(h - last));
                last = h;
                double c = Math.cos(h), s = Math.sin(h);
                sumAx += (c - 1) * p.x() + s * p.y();
                sumAy += -s * p.x() + (c - 1) * p.y();
                sumW += 2 - 2 * c;
                guard.live().progress(Math.abs(turned) / (TURNS * 2 * Math.PI)).put("turned (deg)", Math.toDegrees(turned));
                guard.check(l);
            }
            drive.stop();
            return sumW > 1e-6
                    ? new double[]{Math.toDegrees(turned), sumAx / sumW, sumAy / sumW}
                    : new double[]{Math.toDegrees(turned), 0, 0};
        }
    }

    /** Push it around and bring it back. Returns {inches off, degrees off, inches travelled}. */
    static class ReturnStep extends SetupOpMode<double[]> {
        ReturnStep() {
            super("Out and back", "Put the robot in a corner or against tape and press Start. Push it all around, "
                            + "bring it back to the same spot, then press Stop.",
                    "Nothing to measure. The robot should think it's back at the ring. "
                            + "Whatever is left over is drift. Turn it and go sideways too; that's where drift shows up.", "return");
        }

        @Override
        protected double[] runTuningOpMode() {
            PinpointLocalizer l = localizer(hardwareMap);
            waitForStart();
            Pose p = l.pose();
            double travelled = 0;
            while (!isStopRequested()) {
                l.update();
                if (isStopRequested()) break;
                Pose now = realPose(l, p);
                travelled += now.distance(p);
                p = now;
                double off = Math.hypot(p.x(), p.y());
                live.status(travelled < 24 ? "Push it around" : "Bring it back to where it started, then press Stop")
                        .pose(p).goal(0, 0).put("off by (in)", off).put("travelled (ft)", travelled / 12).send();
            }
            double h = Math.toDegrees(Math.atan2(Math.sin(p.heading()), Math.cos(p.heading())));
            double off = Math.hypot(p.x(), p.y());
            RobotLog.ii("OdometrySetup", String.format(Locale.US, "return: off %.2f in %.1f deg after %.0f in", off, h, travelled));
            return new double[]{off, h, travelled};
        }
    }
}
