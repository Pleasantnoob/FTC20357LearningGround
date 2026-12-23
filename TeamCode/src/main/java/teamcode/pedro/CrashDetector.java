package teamcode.pedro;

import java.util.ArrayDeque;
import java.util.Iterator;

/**
 * Decides if the robot just hit something, from its speed and the drive power. Plain math, no
 * robot classes, so it can be tested on a laptop.
 *
 * Three ways to trip:
 *   1. HARD STOP: slowed down harder than tires can manage. Grip limits braking to about 1 g, so
 *      anything sharper was an object.
 *   2. SUDDEN DROP: the power didn't change but the speed the motors are pushing for halved (a slow
 *      bump). Braking doesn't count: there the motors push against the motion.
 *   3. NOT MOVING: the motors are pushing and the robot isn't moving. Also catches an unplugged
 *      Pinpoint, which would otherwise keep a "drive until x = ..." step going forever.
 */
public class CrashDetector {
    public static final double G = 386.1; // in/s^2

    public double maxDecelG = 1.3;
    /** A hard stop has to lose at least this much speed, so sensor noise can't trip it. */
    public double minDrop = 10;
    public double stuckPower = 0.25, stuckSec = 0.5, stuckSpeed = 2, stuckDegPerSec = 8;

    private static final double WINDOW = 0.05, STEADY = 0.15;

    private static class Sample {
        final double t, speed, push, f, s;
        Sample(double t, double speed, double push, double f, double s) {
            this.t = t; this.speed = speed; this.push = push; this.f = f; this.s = s;
        }
    }

    private final ArrayDeque<Sample> past = new ArrayDeque<>();
    private double f, s, turn;
    private double stuckSince = Double.NaN;
    private int hardLoops = 0;
    private double decelG = 0, peakG = 0;

    public void power(double forward, double strafe, double turn) {
        this.f = forward;
        this.s = strafe;
        this.turn = turn;
    }

    /** Deceleration right now / the most seen, in g. */
    public double decelG() { return decelG; }
    public double peakG() { return peakG; }

    /**
     * Call every loop. Speeds are the robot's own forward / left in in/s, omega in deg/s,
     * time in seconds.
     * Returns what happened, or null if all is well.
     */
    public String update(double time, double vForward, double vLeft, double omegaDeg) {
        double speed = Math.hypot(vForward, vLeft), power = Math.hypot(f, s);
        // speed in the direction the motors push; negative while braking
        double push = power < 1e-6 ? 0 : (vForward * f + vLeft * s) / power;
        // a failed Pinpoint read comes back as exactly 0; don't mistake it for a wall
        Sample last = past.peekLast();
        boolean failedRead = speed == 0 && omegaDeg == 0 && last != null && last.speed > 5;

        if (!failedRead) {
            past.addLast(new Sample(time, speed, push, f, s));
            while (time - past.peekFirst().t > 0.25) past.removeFirst();

            // 1. hard stop: compare with the newest sample at least WINDOW old
            Sample before = null;
            for (Sample p : past) if (time - p.t >= WINDOW) before = p;
            decelG = before == null ? 0 : Math.max(0, (before.speed - speed) / (time - before.t) / G);
            peakG = Math.max(peakG, decelG);
            boolean hard = before != null && decelG > maxDecelG && before.speed - speed > minDrop;
            hardLoops = hard ? hardLoops + 1 : 0;
            if (hardLoops >= 2) return "The robot hit something";

            // 2. same power as before, half the speed
            if (power >= stuckPower) {
                double top = 0;
                boolean steady = time - past.peekFirst().t >= STEADY;
                for (Iterator<Sample> it = past.descendingIterator(); it.hasNext(); ) {
                    Sample p = it.next();
                    if (Math.hypot(p.f - f, p.s - s) > 0.05) { steady = false; break; }
                    top = Math.max(top, p.push);
                }
                if (steady && top > 8 && push < top / 2) return "The robot hit something";
            }
        }

        // 3. pushing but not moving
        boolean driving = power >= stuckPower, turning = Math.abs(turn) >= stuckPower;
        boolean still = speed < stuckSpeed && Math.abs(omegaDeg) < stuckDegPerSec;
        if ((driving || turning) && still) {
            if (Double.isNaN(stuckSince)) stuckSince = time;
            if (time - stuckSince > stuckSec) return "The motors are pushing but the robot isn't moving";
        } else {
            stuckSince = Double.NaN;
        }
        return null;
    }
}
