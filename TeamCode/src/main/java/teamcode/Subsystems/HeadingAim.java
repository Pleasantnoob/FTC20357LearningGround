package teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.Range;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.Utility.Field;

/**
 * Aiming for the fixed shooter (no turret): turn the whole robot to face our CELL.
 * Call update() every loop with the Pinpoint pose. While the driver holds aim, MainDrive
 * uses getTurnPower() instead of the right stick. Autos use getAimHeading() with Pedro's hold.
 *
 * Target: our alliance's CELL on the half of the field the robot is on (same rule the turret
 * used). The cell positions are the ones in Turret (redHighX etc.).
 */
@Config
@Configurable // also editable in Panels (Configurables widget)
public class HeadingAim {
    /** Which way the shooter points on the robot. 0 = straight out the front. */
    public static double SHOOTER_ANGLE_DEG = 0;

    // Turn controller. PLACEHOLDERS - tune in MainDrive holding LB (FTC Dashboard -> HeadingAim).
    /** Turn power per degree of error. Raise until it turns quickly; lower if it overshoots. */
    public static double KP = 0.02;
    /** Brakes the turn as it gets close (power per deg/s). Raise if it overshoots or wobbles. */
    public static double KD = 0.002;
    /** Minimum power to get the robot turning at all; added while outside TOLERANCE_DEG. */
    public static double KS = 0.05;
    public static double MAX_TURN = 0.7;

    /** Within this many degrees (and turning slower than SETTLE_DEG_PER_SEC) counts as locked on. */
    public static double TOLERANCE_DEG = 2;
    public static double SETTLE_DEG_PER_SEC = 30;

    /** Each dpad left/right press moves the aim this much. */
    public static double TRIM_STEP_DEG = 1;
    /** The robot must cross this far past the field center line before the target switches. */
    public static double SIDE_HYSTERESIS_IN = 3;

    private final PoseStorage poseStorage = new PoseStorage();
    private double targetX, targetY;
    private boolean onHighSide, sideKnown;
    private Boolean sideOverride = null;
    private double trimDeg = 0;

    private double aimHeadingRad, errorDeg, turnRateDegPerSec, distance;
    private double lastHeading = Double.NaN;
    private long lastNs;

    /** Call every loop. heading in radians, CCW positive (Pedro pose). */
    public void update(double x, double y, double headingRad) {
        pickTarget(y);
        aimHeadingRad = Math.atan2(targetY - y, targetX - x)
                - Math.toRadians(SHOOTER_ANGLE_DEG) + Math.toRadians(trimDeg);
        errorDeg = Math.toDegrees(wrap(aimHeadingRad - headingRad));
        distance = Math.hypot(targetX - x, targetY - y);

        long now = System.nanoTime();
        if (!Double.isNaN(lastHeading)) {
            double dt = (now - lastNs) / 1e9;
            if (dt > 1e-4) {
                double rate = Math.toDegrees(wrap(headingRad - lastHeading)) / dt;
                turnRateDegPerSec = 0.5 * turnRateDegPerSec + 0.5 * rate; // light smoothing
            }
        }
        lastHeading = headingRad;
        lastNs = now;
    }

    /**
     * Value for the drive's turn input (same sign as the right stick: + turns clockwise).
     * Only meaningful after update() this loop.
     */
    public double getTurnPower() {
        double ccw = KP * errorDeg - KD * turnRateDegPerSec;
        if (Math.abs(errorDeg) > TOLERANCE_DEG) ccw += Math.signum(errorDeg) * KS;
        return -Range.clip(ccw, -MAX_TURN, MAX_TURN);
    }

    public boolean isOnTarget() {
        return Math.abs(errorDeg) < TOLERANCE_DEG && Math.abs(turnRateDegPerSec) < SETTLE_DEG_PER_SEC;
    }

    /** Heading (radians) the robot should face to shoot from where it is now. */
    public double getAimHeading() { return aimHeadingRad; }
    public double getErrorDeg() { return errorDeg; }
    public double getTurnRateDegPerSec() { return turnRateDegPerSec; }
    /** Inches from the robot center to the target CELL (for the shot RPM / hood). */
    public double getDistanceToTarget() { return distance; }
    public double getTargetX() { return targetX; }
    public double getTargetY() { return targetY; }
    public boolean isOnHighSide() { return onHighSide; }
    public boolean isSideFromVision() { return sideOverride != null; }

    public void nudgeTrim(int direction) { trimDeg += direction * TRIM_STEP_DEG; }
    public void resetTrim() { trimDeg = 0; }
    public double getTrimDeg() { return trimDeg; }

    /** From the Limelight: true = high-y CELL is up, false = low-y, null = don't know (use field side). */
    public void setSideOverride(Boolean highY) { sideOverride = highY; }

    private void pickTarget(double y) {
        if (sideOverride != null) {
            onHighSide = sideOverride;
            sideKnown = true;
        } else if (!sideKnown) {
            onHighSide = y >= Field.CENTER;
            sideKnown = true;
        } else if (onHighSide && y < Field.CENTER - SIDE_HYSTERESIS_IN) {
            onHighSide = false;
        } else if (!onHighSide && y > Field.CENTER + SIDE_HYSTERESIS_IN) {
            onHighSide = true;
        }
        // No alliance set counts as RED, same as the turret did.
        if (poseStorage.getAlliance() == PoseStorage.Alliance.BLUE) {
            targetX = onHighSide ? Turret.blueHighX : Turret.blueLowX;
            targetY = onHighSide ? Turret.blueHighY : Turret.blueLowY;
        } else {
            targetX = onHighSide ? Turret.redHighX : Turret.redLowX;
            targetY = onHighSide ? Turret.redHighY : Turret.redLowY;
        }
    }

    private static double wrap(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }
}
