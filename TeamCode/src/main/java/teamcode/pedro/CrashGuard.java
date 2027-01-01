package teamcode.pedro;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.Locale;
import java.util.Map;

/**
 * Stops the robot in any tuner step that drives itself, the moment it hits something
 * (CrashDetector has the rules). Tuner page only: bumping things in a match is normal.
 *
 * It wraps the localizer and drivetrain a step is given, so Pedro's own steps get it without
 * changing them. The same wrapper sends their speed, power and position to the page.
 */
@Config("Crash stop")
public class CrashGuard {
    public static boolean ENABLED = true;
    /** Slowing down harder than this many g counts as a hit. Wheels alone can't pass about 1. */
    public static double MAX_DECEL_G = 1.3;
    /** Motors pushing this long without the robot moving counts as stuck. */
    public static double STUCK_SEC = 0.5;

    /** Ends the step. An InterruptedException because that's how a step normally gets ended. */
    public static class Stopped extends InterruptedException {
        Stopped(String why) { super(why); }
    }

    private static CrashGuard current = new CrashGuard();

    private final CrashDetector detector = new CrashDetector();
    private final Live live = new Live();
    private Runnable stopMotors = () -> {};
    private boolean watchStuck = true;
    private double forward, strafe, turn;

    /** Pinpoint with the config in the code, watched. Make this before drivetrain(). */
    public static Localizer localizer(HardwareMap hw) {
        current = new CrashGuard();
        return current.new WatchedLocalizer(new PinpointLocalizer(hw, Constants.localizerConfig));
    }

    /** Mecanum with the config in the code, watched by the same guard as the last localizer(). */
    public static Drivetrain drivetrain(HardwareMap hw) {
        return current.new WatchedDrivetrain(new Mecanum(hw, Constants.drivetrainConfig));
    }

    /** For steps that run the motors themselves: what to call when it trips. */
    public static CrashGuard forMotors(Runnable stopMotors) {
        CrashGuard g = new CrashGuard();
        g.stopMotors = stopMotors;
        return g;
    }

    /** Only stop for a hit, not for "isn't moving". For steps that have to work with a dead pod. */
    public CrashGuard hitsOnly() { watchStuck = false; return this; }

    /** What the drive is being told to do, -1..1 each. */
    public void power(double forward, double strafe, double turn) {
        this.forward = forward;
        this.strafe = strafe;
        this.turn = turn;
        detector.power(forward, strafe, turn);
    }

    public Live live() { return live; }

    /** Every loop, after the localizer updates. Stops the motors and ends the step on a hit. */
    public void check(Localizer l) {
        Velocity v = l.velocity();
        Vector2D own = l.twist().toVector2D(); // the robot's own forward / left
        double speed = Math.hypot(v.vx, v.vy);
        detector.maxDecelG = MAX_DECEL_G;
        detector.stuckSec = watchStuck ? STUCK_SEC : 1e9;
        String hit = detector.update(System.nanoTime() / 1e9, own.x(), own.y(), Math.toDegrees(v.omega));
        live.pose(l.pose()).put("speed (in/s)", speed).put("turn rate (deg/s)", Math.toDegrees(v.omega))
                .put("forward (power)", forward).put("left (power)", strafe).put("turn (power)", turn)
                .put("slowing (g)", detector.decelG()).put("limit: crash (g)", MAX_DECEL_G);
        if (hit != null && ENABLED) {
            stopMotors.run();
            String why = String.format(Locale.US, "%s, so it stopped itself. Speed %.0f in/s, slowing %.1f g.",
                    hit, speed, detector.decelG());
            RobotLog.ii("CrashGuard", why);
            live.status("STOPPED: " + hit).sendNow();
            CrashGuard.<RuntimeException>end(new Stopped(why
                    + (hit.startsWith("The motors") ? " Something is blocking it, or the Pinpoint isn't reading (check its cable)."
                    : " Move it clear and run this again.")));
        }
        live.send();
    }

    /** Throws a checked exception through code that doesn't declare it (Pedro's localizer.update()). */
    @SuppressWarnings("unchecked")
    private static <E extends Throwable> void end(Throwable t) throws E { throw (E) t; }

    private class WatchedLocalizer implements Localizer {
        private final Localizer in;
        WatchedLocalizer(Localizer in) { this.in = in; }

        @Override public void update() {
            in.update();
            check(in);
        }
        @Override public void setPose(Pose p) { in.setPose(p); }
        @Override public void setX(double x) { in.setX(x); }
        @Override public void setY(double y) { in.setY(y); }
        @Override public void setHeading(double h) { in.setHeading(h); }
        @Override public Pose pose() { return in.pose(); }
        @Override public Twist twist() { return in.twist(); }
        @Override public Velocity velocity() { return in.velocity(); }
        @Override public MotionState state() { return in.state(); }
        @Override public void reset() { in.reset(); }
        @Override public Map<String, Object> debug() { return in.debug(); }
    }

    private class WatchedDrivetrain implements Drivetrain {
        private final Drivetrain in;
        WatchedDrivetrain(Drivetrain in) {
            this.in = in;
            stopMotors = in::stop;
        }

        @Override public void drive(DrivePowers p, boolean b) {
            power(p.forward(), p.strafe(), p.turn());
            in.drive(p, b);
        }
        @Override public double maxScaling(DrivePowers a, DrivePowers b) { return in.maxScaling(a, b); }
        @Override public void stop() { power(0, 0, 0); in.stop(); }
        @Override public void stop(boolean brake) { power(0, 0, 0); in.stop(brake); }
        @Override public Map<String, Object> debug() { return in.debug(); }
        @Override public double interpolateAcceleration(double a, double b, double c) { return in.interpolateAcceleration(a, b, c); }
        @Override public double interpolateVelocity(double a, double b, double c) { return in.interpolateVelocity(a, b, c); }
    }
}
