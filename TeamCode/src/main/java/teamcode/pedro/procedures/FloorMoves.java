package teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.Arrays;
import java.util.Locale;

import teamcode.Subsystems.Drivetrain;
import teamcode.pedro.Constants;
import teamcode.pedro.CrashGuard;

/**
 * The robot drives itself a little, at low power: forward and back, left and right, and a turn each way.
 * Every move is undone by the next, so it ends about where it started, and every move has a time limit.
 * Nobody has to push it. judge() works out from the numbers what's wrong.
 */
abstract class FloorMoves<T> extends SetupOpMode<T> {
    static final double POWER = 0.3, SECONDS = 0.8, SETTLE = 0.5, TURNS = 3, MAX_SPIN_SEC = 18;

    PinpointLocalizer odometry;
    Drivetrain drive;
    CrashGuard guard;
    private final double[] ampSum = new double[4];
    private int ampLoops = 0;

    FloorMoves(String name, String brief, String more) { super(name, brief, more); }

    void setUp() {
        odometry = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        drive = new Drivetrain(hardwareMap);
        guard = CrashGuard.forMotors(drive::stop).hitsOnly(); // with a dead pod "isn't moving" would be wrong
    }

    /** One move. forward / left / turn: -1, 0 or 1, turn + = left. Returns {forward in, left in, turned left deg}. */
    double[] move(String status, double forward, double left, double turn) {
        odometry.setPose(new Pose(0, 0, 0));
        guard.live().status(status);
        // Drivetrain takes stick values: vertical NEGATIVE = forward, strafe and turn POSITIVE = right.
        drive.updateDriveMotorPowers(-forward * POWER, -turn * POWER, -left * POWER);
        guard.power(forward * POWER, left * POWER, turn * POWER);
        Pose p = new Pose(0, 0, 0);
        double start = seconds(), turned = 0;
        boolean on = true;
        while (!isStopRequested() && seconds() - start < SECONDS + SETTLE) {
            double t = seconds() - start;
            if (on && t >= SECONDS) {
                drive.stop();
                guard.power(0, 0, 0);
                on = false;
            }
            odometry.update();
            if (isStopRequested()) break;
            Pose now = OdometrySetup.realPose(odometry, p);
            turned += turnBetween(p.heading(), now.heading());
            p = now;
            if (on) drive.measure();
            if (on && t > 0.35) {
                for (int i = 0; i < 4; i++) ampSum[i] += drive.getAmps(i);
                ampLoops++;
            }
            guard.check(odometry);
        }
        drive.stop();
        RobotLog.ii("FloorMoves", String.format(Locale.US, "%s: forward %.1f left %.1f turned %.1f", status, p.x(), p.y(), Math.toDegrees(turned)));
        return new double[]{p.x(), p.y(), Math.toDegrees(turned)};
    }

    /** There and back, which cancels out anything that always pulls the same way. Returns half the difference. */
    double[] thereAndBack(String there, String back, double forward, double left, double turn) {
        double[] a = move(there, forward, left, turn), b = move(back, -forward, -left, -turn);
        return new double[]{(a[0] - b[0]) / 2, (a[1] - b[1]) / 2, (a[2] - b[2]) / 2};
    }

    /** Average amps of lf, lb, rf, rb over all moves so far. */
    double[] amps() {
        double[] a = new double[4];
        for (int i = 0; i < 4; i++) a[i] = ampLoops == 0 ? 0 : ampSum[i] / ampLoops;
        return a;
    }

    /**
     * Spins clockwise in place. Returns {turned deg, dx, dy}: (dx, dy) is how far the tracked center
     * sits from the real center of rotation (robot frame), from a least-squares fit of
     * measured = (R(heading) - I) d over the whole spin.
     *
     * The turn count comes from the Pinpoint, so a dead Pinpoint would spin forever. It gives up if it
     * hasn't turned at all after 1.5 s, and MAX_SPIN_SEC is the last resort.
     */
    double[] spin() {
        odometry.setPose(new Pose(0, 0, 0));
        double sumAx = 0, sumAy = 0, sumW = 0, turned = 0, last = 0, start = seconds();
        drive.updateDriveMotorPowers(0, POWER, 0);
        guard.power(0, 0, -POWER);
        guard.live().status("Spinning");
        Pose p = new Pose(0, 0, 0);
        while (!isStopRequested() && Math.abs(turned) < TURNS * 2 * Math.PI && seconds() - start < MAX_SPIN_SEC) {
            if (seconds() - start > 1.5 && Math.abs(turned) < 0.2) break;
            odometry.update();
            if (isStopRequested()) break;
            p = OdometrySetup.realPose(odometry, p);
            double h = p.heading(), c = Math.cos(h), s = Math.sin(h);
            turned += turnBetween(last, h);
            last = h;
            sumAx += (c - 1) * p.x() + s * p.y();
            sumAy += -s * p.x() + (c - 1) * p.y();
            sumW += 2 - 2 * c;
            guard.live().put("turned (deg)", Math.toDegrees(turned));
            guard.check(odometry);
        }
        drive.stop();
        guard.power(0, 0, 0);
        return sumW > 1e-6 ? new double[]{Math.toDegrees(turned), sumAx / sumW, sumAy / sumW} : new double[]{Math.toDegrees(turned), 0, 0};
    }

    private static double turnBetween(double a, double b) { return Math.atan2(Math.sin(b - a), Math.cos(b - a)); }

    // ---------------- what the numbers mean ----------------

    /** What the person saw when it was told to drive left. Only asked if the numbers don't settle it. */
    enum Went { AS_TOLD, OPPOSITE, TWISTED }

    /** True if the robot clearly did what it was told, so nobody has to be asked. */
    static boolean clear(double[] forward, double[] left, double[] turn) {
        return forward[0] > 4 && left[1] > 0.45 * forward[0] && turn[2] > 15;
    }

    /**
     * What's wrong with how it drives, or "" if nothing. forward / left / turn come from thereAndBack().
     *
     * A mecanum wheel pushes sideways as well as along. On an X drive the four sideways pushes and the four
     * turning pushes cancel while driving straight; if one wheel doesn't do its part, what's left over points
     * at that wheel. (2026-12-27: wheels on the wrong corners cost us a day.)
     */
    static String judge(double[] forward, double[] left, double[] turn, Went wentForward, Went wentLeft) {
        final String rollers = " Look at the robot from above: the rollers on the four wheels should make an X.";
        if (wentForward == Went.OPPOSITE) return "It drives backwards.";
        if (wentLeft == Went.OPPOSITE) return "Left and right are swapped. All four mecanum wheels are probably on the wrong side: "
                + "swap front left with front right, and back left with back right." + rollers;
        double lateral = forward[1] * (wentLeft == Went.AS_TOLD && left[1] < -1 ? -1 : 1); // that pod counts backwards
        double f = Math.max(Math.abs(forward[0]), 4), twist = forward[2];
        if (Math.abs(twist) > 8 && Math.abs(lateral) > 0.2 * f) {
            String wheel = (twist > 0) == (lateral > 0) ? (twist > 0 ? "front left" : "front right") : (twist > 0 ? "back left" : "back right");
            return "The " + wheel + " wheel isn't doing its part. It's slipping, or it's the wrong mecanum wheel for that corner." + rollers;
        }
        if (Math.abs(twist) > 20 || wentForward == Went.TWISTED)
            return "It turns " + (twist > 0 ? "left" : "right") + " when it should go straight. Something's wrong with the wheels on its "
                    + (twist > 0 ? "left" : "right") + " side." + rollers;
        if (wentLeft == Went.TWISTED) return Math.abs(left[2]) < 10 ? "It barely moves sideways. The wheels are slipping or on the wrong corners." + rollers
                : "It turns when it should slide sideways. The two " + (left[2] < 0 ? "front" : "back") + " wheels are probably swapped with each other." + rollers;
        if (Math.abs(turn[2]) < 15) return "It barely turns in place. The wheels are slipping or on the wrong corners." + rollers;
        return "";
    }

    /** Compares the wheels' amps. "" = they all work about equally hard. */
    static String judgeAmps(double[] a) {
        final String[] name = {"front left", "back left", "front right", "back right"};
        double[] s = a.clone();
        Arrays.sort(s);
        double middle = (s[1] + s[2]) / 2;
        for (int i = 0; i < 4; i++) {
            if (a[i] > middle * 1.8 && a[i] - middle > 0.4) return "The " + name[i] + " wheel works harder than the others. Check if it rubs on something";
            if (a[i] < middle * 0.5 && middle - a[i] > 0.4) return "The " + name[i] + " wheel does less than the others. Check that it touches the floor and isn't loose";
        }
        return "";
    }
}
