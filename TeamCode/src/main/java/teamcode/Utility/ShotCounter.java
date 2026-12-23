package teamcode.Utility;

import com.acmerobotics.dashboard.config.Config;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

import teamcode.Subsystems.Shooter;

/**
 * Counts pollen going through the flywheel, using only its speed and power.
 *
 * From the power we know how fast the wheel should be speeding up. When it does worse than that,
 * a pollen took the difference: about 300 rpm each. Looking at what's missing, not at the dip
 * itself, still works while the volley boost is hiding the dips.
 *
 * Checked on the 2026-12-18 logs: found all 8 real shots at 2000 / 3000 / 4000 rpm and counted
 * nothing in the rest of the five logs. Not checked yet on 4 pollen in half a second.
 */
@Config
public class ShotCounter {
    /** Speed one pollen takes out of the wheel (rpm). Measured 280 to 360. */
    public static double RPM_PER_SHOT = 300;
    /** Count one once this much of it is missing. Lower counts noise, higher misses shots. */
    public static double COUNT_AT = 0.7;
    /** How long the wheel takes to follow a power change (s, from the spin-ups). */
    public static double WHEEL_TIME_SEC = 1.36;

    private static final double WINDOW_SEC = 0.15, QUIET_RPM = 60;

    private final ArrayDeque<double[]> recent = new ArrayDeque<>();
    private final List<Double> times = new ArrayList<>();
    private double lastT = Double.NaN, expected, base;

    /** Forget everything. Call when the wheel is at speed, before feeding. */
    public void reset() {
        recent.clear();
        times.clear();
        lastT = Double.NaN;
    }

    /**
     * Every loop while shooting. rawRpm = unsmoothed speed, power and volts = what the motor got
     * since the last call. Returns how many have gone through.
     */
    public int update(double tSec, double rawRpm, double power, double volts) {
        if (Double.isNaN(lastT)) {
            expected = rawRpm;
        } else {
            double dt = Math.min(tSec - lastT, 0.1);
            double heading = (power * volts / Shooter.NOMINAL_VOLTAGE - Shooter.kS) / Shooter.kV;
            expected += (heading - rawRpm) / WHEEL_TIME_SEC * dt;
        }
        double missing = expected - rawRpm;
        if (Double.isNaN(lastT)) base = missing;
        lastT = tSec;

        recent.addLast(new double[]{tSec, missing});
        while (recent.peekFirst()[0] < tSec - WINDOW_SEC) recent.removeFirst();
        double lo = missing, hi = missing;
        for (double[] r : recent) { lo = Math.min(lo, r[1]); hi = Math.max(hi, r[1]); }
        // nothing going on: the slow drift is just our power numbers being slightly off
        if (missing < base) base = missing;
        else if (hi - lo < QUIET_RPM) base = (lo + hi) / 2;

        if (missing - base > RPM_PER_SHOT * COUNT_AT) {
            times.add(tSec);
            base += RPM_PER_SHOT;
        }
        return times.size();
    }

    public int count() { return times.size(); }
    /** When each one was counted, in the same clock as update(). */
    public List<Double> times() { return times; }
}
