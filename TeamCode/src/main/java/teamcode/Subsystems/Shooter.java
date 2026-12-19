package teamcode.Subsystems;

import teamcode.RobotMap;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

/**
 * Flywheel (one 6000 rpm motor, config name "shooter_motor").
 * Set a target with setBaseTargetRPM(), then call calculateShooterPID() every loop.
 * Control is feedforward (kS + kV * target, scaled for battery voltage) plus a P term.
 * Gains are live-tunable in FTC Dashboard under "Shooter".
 */
@Config
@Configurable // also editable in Panels (Configurables widget)
public class Shooter {
    //PID Tuning Values

        // power = (kS + kV * targetRPM) * (NOMINAL_VOLTAGE / battery) + kP * (targetRPM - rpm)
        //   kS = power to overcome friction, kV = power per RPM. Together they guess the power
        //   needed BEFORE any error appears; kP only cleans up what's left (mostly shot recovery).
        // kS / kV for the under shooter (2026-12-18, ShooterTuner auto-fit with 6 s steps, no balls):
        // power = 0.106 + 0.000169 * rpm at nominal voltage, 7 points 870-4470 rpm, all within 0.008
        // of the line. With it the wheel held 3000 rpm at 3001 avg. (The old over-the-top shooter
        // was 0.21 + 0.000151.) The wheel takes ~1.3 s to settle after a power change, so don't fit
        // from short holds. kP raised from 0.0005 earlier: in
        // a 4-ball volley the wheel sagged ~300 rpm while power only reached 0.92. Retune kP with
        // real shots once the transfer is back.
        public static double kV = 0.000169;
        public static double kS = 0.106;
        public static double kP = 0.0015;
        /**
         * The encoder counts the opposite way to the power: positive power read negative RPM,
         * so kP pushed harder and harder (probably the motor's power wires are swapped at a
         * connector). This flips the reading. If the RPM ever reads negative while the
         * wheel spins the shooting way, set it back to false.
         */
        public static boolean ENCODER_REVERSED = true;

        /** Scales the feedforward by NOMINAL_VOLTAGE / battery so the RPM doesn't sag as the battery drains. */
        public static boolean VOLTAGE_COMP = true;
        /** Tune kS / kV with VOLTAGE_COMP on; they're then "power at this voltage". */
        public static double NOMINAL_VOLTAGE = 12.5;
        public static double VOLTAGE_READ_MS = 200;
        /**
         * Smooths the RPM reading. The hub reports velocity in steps of 20 counts/s, and with
         * only 28 counts per rev that's 43 rpm per step, so the raw reading jumps between levels
         * (428 / 471 / 514 ...) and kP turned every jump into a power kick. Bigger = smoother but
         * slower to see a shot. 0 = raw.
         */
        public static double RPM_FILTER_MS = 40;

    //Objects
        //put tuning constants in class parameters when I make the PIDController class
        private DcMotorEx shooterMotor;
        public int baseTargetRPM = 0;
        private double lastPower = 0;
        private final VoltageSensor batterySensor;
        private double batteryVolts = 12.5;
        private long lastVoltageReadMs = 0;

    public Shooter(HardwareMap hardwareMap) {
            shooterMotor = hardwareMap.get(DcMotorEx.class, RobotMap.SHOOTER);

            shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            // REVERSE: on FORWARD the flywheel spun backwards and RPM read negative (checked 2026-12-10)
            shooterMotor.setDirection(RobotMap.SHOOTER_DIR);

            shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            shooterMotor.setPower(0);

            batterySensor = hardwareMap.voltageSensor.iterator().hasNext()
                    ? hardwareMap.voltageSensor.iterator().next() : null;
    }

        /** Battery voltage, re-read every VOLTAGE_READ_MS (each read is a hub call, so not every loop). */
        public double getBatteryVoltage(){
            long now = System.currentTimeMillis();
            if (batterySensor != null && now - lastVoltageReadMs >= VOLTAGE_READ_MS) {
                double v = batterySensor.getVoltage();
                if (v > 6) batteryVolts = v; // ignore bad / brownout readings
                lastVoltageReadMs = now;
            }
            return batteryVolts;
        }

        public void autoRPM(int autoRPM){
            //add autoRPM calculator as argument
            setBaseTargetRPM(autoRPM);
        }




        public double getTicksPerSec(){
            //Check if this is the right Vel
            double v = shooterMotor.getVelocity();
            return ENCODER_REVERSED ? -v : v;
        }

        // false = flywheel always gets 0 power (see RobotContainer/Tuned)
        private boolean enabled = true;
        public void setEnabled(boolean on) { enabled = on; if (!on) emergencyShooterStop(); }
        public boolean isEnabled() { return enabled; }

        public void setShooterMotorPowers(double power){
            double clipped = enabled ? Range.clip(power, -1, 1) : 0;
            if (clipped == lastPower) {
                return;
            }
            lastPower = clipped;
            shooterMotor.setPower(clipped);
        }

        public void emergencyShooterStop(){
            baseTargetRPM = 0;
            lastPower = 0;
            shooterMotor.setPower(0);
        }

        private double lastRpm = 0;
        /** RPM measured by the last calculateShooterPID() call. For telemetry, so it doesn't read the motor again. */
        public double getLastRPM() { return lastRpm; }

        public double getLastPower(){
            return lastPower;
        }

        /** Unsmoothed RPM straight from the hub (43 rpm steps). */
        public double getRawRPM(){
            // goBILDA 6000 RPM motor on the flywheel. 28 counts per motor revolution.
            // The 435 RPM motor (384.5 counts) is the turret, not this shooter.
            double gearRatio = 1;
            double ticksPerRev = 28;

            double TICKS_PER_FLYWHEEL_REVOLUTION = ticksPerRev * gearRatio;
            return (getTicksPerSec()/ TICKS_PER_FLYWHEEL_REVOLUTION) * 60;
        }

        private double filteredRpm = 0;
        private long lastFilterNs = 0;
        /** Smoothed RPM (see RPM_FILTER_MS). Reads the motor, so call it once per loop. */
        public double getRPM(){
            double raw = getRawRPM();
            long now = System.nanoTime();
            double dtMs = lastFilterNs == 0 ? 1e9 : (now - lastFilterNs) / 1e6;
            lastFilterNs = now;
            if (RPM_FILTER_MS <= 0 || dtMs > 500) filteredRpm = raw; // first read or long gap: no history to smooth
            else filteredRpm += (raw - filteredRpm) * dtMs / (RPM_FILTER_MS + dtMs);
            return filteredRpm;
        }

        public void calculateShooterPID(){
            if (baseTargetRPM == 0) {
                lastRpm = 0;
                setShooterMotorPowers(0);
                return;
            }

            double feedForward = (kV * baseTargetRPM) + kS;
            if (VOLTAGE_COMP) {
                feedForward *= NOMINAL_VOLTAGE / getBatteryVoltage();
            }
            lastRpm = getRPM();
            double error = baseTargetRPM - lastRpm;
            double feedBack = error * kP;
            double targetPower = feedForward + feedBack;

            // never below 0: negative power drives the wheel backwards to slow it down, which
            // slams the motor (seen when the target dropped 4000 -> 3000). It coasts down instead.
            setShooterMotorPowers(Range.clip(targetPower, 0, 1));
        }

    // --------------
    // Basic Shooting
    // --------------

    public void setBaseTargetRPM(int targRPMBase){
        baseTargetRPM = targRPMBase;
    }

    public int getTargetRPM(){
        return baseTargetRPM;
    }
}
