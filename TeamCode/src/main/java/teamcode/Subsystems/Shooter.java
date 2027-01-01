package teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import teamcode.RobotMap;
import teamcode.Utility.ShotCounter;
import teamcode.Utility.Parts;

/**
 * Flywheel (one 6000 rpm motor, 1:1, 72 mm wheel, shoots from under the wheel).
 * Pick a speed with setBaseTargetRPM(), then call calculateShooterPID() every loop.
 *
 *   power = (kS + kV * target) * NOMINAL_VOLTAGE / battery + kP * (target - rpm)
 *
 * kS is the power to beat friction, kV the power per rpm. Together they guess the power needed
 * before anything goes wrong; kP cleans up the rest. While feeding, BOOST is added on top so 4
 * pollen in a row don't drag the wheel down.
 */
@Config
public class Shooter {
    // Fitted 2026-12-18 with the under shooter: 7 speeds from 870 to 4470 rpm, all within 0.008 of
    // the line. The wheel takes 1.4 s to follow a power change, so don't fit from short holds.
    public static double kV = 0.000169;
    public static double kS = 0.106;
    public static double kP = 0.0015;

    /**
     * Extra power while feeding. It only applies while the wheel is below target + BOOST_OVER_RPM,
     * so it can't run away between pollen. From a simulation built on the 2026-12-18 shots, not
     * tuned on the robot: setup page 4, "Shoot 4". 0 = off.
     */
    public static double BOOST = 0.40;
    public static double BOOST_OVER_RPM = 20;

    /** "At speed" is this close. The hub reads speed in 43 rpm steps, so don't go below about 50. */
    public static double READY_RPM = 60;

    /**
     * The encoder counts the opposite way to the power. If rpm ever reads negative while the wheel
     * spins the shooting way, set this to false.
     */
    public static boolean ENCODER_REVERSED = true;

    /** Keeps the speed the same as the battery drains. kS and kV are "power at NOMINAL_VOLTAGE". */
    public static boolean VOLTAGE_COMP = true;
    public static double NOMINAL_VOLTAGE = 12.5;
    public static double VOLTAGE_READ_MS = 200;
    /** Smooths the 43 rpm steps. Bigger = smoother but slower to see a shot. 0 = raw. */
    public static double RPM_FILTER_MS = 40;

    /**
     * If the wheel has had power this long and still reads almost nothing, the encoder cable is out.
     * Then it runs on kS + kV alone and counts as ready after BLIND_READY_SEC, so we can still shoot.
     */
    public static double SENSOR_LOST_SEC = 1, BLIND_READY_SEC = 2.5;

    private static final double TICKS_PER_REV = 28; // on the motor shaft, 1:1 to the wheel

    private final DcMotorEx motor;
    private final VoltageSensor battery;
    /** Pollen fired since feeding started. */
    public final ShotCounter shots = new ShotCounter();

    private int targetRpm = 0;
    private boolean enabled = true, feeding = false, sensorLost = false;
    private double lastPower = 0, lastRpm = 0, rawRpm = 0, filteredRpm = 0;
    private long lastFilterNs = 0, spinStartNs = 0, noReadingSinceNs = 0;
    private double batteryVolts = 12.5;
    private long lastVoltageReadMs = 0;

    public Shooter(HardwareMap hardwareMap) {
        motor = Parts.get(hardwareMap, DcMotorEx.class, RobotMap.SHOOTER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(RobotMap.SHOOTER_DIR);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
    }

    // ---------------- Use ----------------

    /** Speed to hold. 0 = off (it coasts down). */
    public void setBaseTargetRPM(int rpm) {
        if (targetRpm == 0 && rpm != 0) {
            spinStartNs = System.nanoTime();
            noReadingSinceNs = 0;
            sensorLost = false;
        }
        targetRpm = Math.max(0, rpm);
    }

    public int getTargetRPM() { return targetRpm; }

    /** True while pollen is being pushed in: turns on the boost and the shot counter. */
    public void setFeeding(boolean on) {
        if (on && !feeding) shots.reset();
        feeding = on;
    }

    public boolean isFeeding() { return feeding; }

    /** At speed (or, with a dead encoder, has had long enough to get there). */
    public boolean isReady() {
        if (targetRpm == 0) return false;
        if (sensorLost) return (System.nanoTime() - spinStartNs) / 1e9 > BLIND_READY_SEC;
        return Math.abs(targetRpm - lastRpm) < READY_RPM;
    }

    /** True when the encoder stopped reading and it's running on guessed power. */
    public boolean isSensorLost() { return sensorLost; }

    /** Runs the wheel. Every loop, once. */
    public void calculateShooterPID() {
        if (targetRpm == 0) {
            lastRpm = 0;
            setShooterMotorPowers(0);
            return;
        }
        lastRpm = getRPM();
        double volts = getBatteryVoltage();
        long now = System.nanoTime();
        if (feeding && !sensorLost) shots.update(now / 1e9, rawRpm, lastPower, volts);

        // below 100 rpm with power on = no signal (or counting backwards, which would run away too)
        if (rawRpm > 100 || lastPower < 0.2) {
            noReadingSinceNs = now;
            if (rawRpm > 100) sensorLost = false;
        } else if (noReadingSinceNs == 0) {
            noReadingSinceNs = now;
        } else if ((now - noReadingSinceNs) / 1e9 > SENSOR_LOST_SEC) {
            sensorLost = true;
        }

        double power = kV * targetRpm + kS;
        if (VOLTAGE_COMP) power *= NOMINAL_VOLTAGE / volts;
        if (!sensorLost) {
            power += kP * (targetRpm - lastRpm);
            if (feeding && lastRpm < targetRpm + BOOST_OVER_RPM) power += BOOST;
        }
        // never below 0: braking the wheel slams the motor. It coasts down instead.
        setShooterMotorPowers(Range.clip(power, 0, 1));
    }

    /** false = the wheel always gets 0 power (RobotContainer/Tuned). */
    public void setEnabled(boolean on) { enabled = on; if (!on) emergencyShooterStop(); }

    public void setShooterMotorPowers(double power) {
        double clipped = enabled ? Range.clip(power, -1, 1) : 0;
        if (clipped == lastPower) return; // each write is a hub call
        lastPower = clipped;
        motor.setPower(clipped);
    }

    public void emergencyShooterStop() {
        targetRpm = 0;
        feeding = false;
        lastPower = 0;
        motor.setPower(0);
    }

    // ---------------- Readings ----------------

    public double getLastPower() { return lastPower; }

    /** Speed from the last calculateShooterPID(). No hub call. */
    public double getLastRPM() { return lastRpm; }

    /** Unsmoothed speed from the last getRPM(). No hub call. */
    public double getLastRawRPM() { return rawRpm; }

    /** Unsmoothed speed, in 43 rpm steps. Asking twice in one loop costs a whole extra hub read. */
    public double getRawRPM() {
        double ticks = motor.getVelocity();
        return (ENCODER_REVERSED ? -ticks : ticks) / TICKS_PER_REV * 60;
    }

    /** Smoothed speed. Reads the motor, so once per loop. */
    public double getRPM() {
        rawRpm = getRawRPM();
        long now = System.nanoTime();
        double dtMs = lastFilterNs == 0 ? 1e9 : (now - lastFilterNs) / 1e6;
        lastFilterNs = now;
        if (RPM_FILTER_MS <= 0 || dtMs > 500) filteredRpm = rawRpm; // nothing recent to smooth with
        else filteredRpm += (rawRpm - filteredRpm) * dtMs / (RPM_FILTER_MS + dtMs);
        return filteredRpm;
    }

    /** Battery voltage, re-read every VOLTAGE_READ_MS (each read is a hub call). */
    public double getBatteryVoltage() {
        long now = System.currentTimeMillis();
        if (battery != null && now - lastVoltageReadMs >= VOLTAGE_READ_MS) {
            double v = battery.getVoltage();
            if (v > 6) batteryVolts = v; // ignore bad / brownout readings
            lastVoltageReadMs = now;
        }
        return batteryVolts;
    }
}
