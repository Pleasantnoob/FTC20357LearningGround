package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.Inputs;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.Locale;

import teamcode.RobotContainer.Tuned;
import teamcode.Subsystems.Intake;
import teamcode.Subsystems.Shooter;
import teamcode.Subsystems.Turret;

/**
 * Flywheel: is the speed sensor right, how much power each speed needs (kS, kV), does it hold a
 * speed, and how fast it recovers when pollen goes through. ShooterTuner on FTC Dashboard does the
 * same by hand, with every number adjustable.
 */
public class FlywheelSetup extends SetupProcedure {
    static final int READY_RPM = 50, SHOT_DROP_RPM = 150;

    public FlywheelSetup() {
        super("4. Flywheel", "Gets it to hold the right speed. About 2 minutes.");
    }

    @Override
    protected void steps() throws InterruptedException {
        double rpm = runOpMode(new SpinCheck());
        if (Math.abs(rpm) < 200) abort("It read " + Math.round(rpm) + " rpm. If the wheel was spinning, its encoder cable is loose. "
                + "If it wasn't, check the motor wire and the name \"" + teamcode.RobotMap.SHOOTER + "\" in the config.");
        if (rpm < 0) abort("The speed reads backwards. Set Shooter.ENCODER_REVERSED to " + !Shooter.ENCODER_REVERSED + ", reinstall, run this again.");
        result("Speed sensor", "PASS: " + Math.round(rpm) + " rpm at 30% power");

        double[] fit = runOpMode(new PowerSteps());
        if (fit[2] < 4) abort("It was stopped before there were enough speeds to use (" + (int) fit[2] + " of 7).");
        Shooter.kS = Math.round(fit[0] * 1e4) / 1e4;
        Shooter.kV = Math.round(fit[1] * 1e7) / 1e7;
        result("Power fit", (fit[3] < 0.02 ? "PASS" : "CHECK") + ": all speeds within " + f1(fit[3] * 100) + "% power of the line");

        Inputs in = inputs("Test speed", text("What speed should it hold?", "Use one you really shoot at.", "flywheel"));
        Inputs.Field<Integer> target = in.i("Speed (rpm)").withDefault(3000);
        awaitInputs(in);
        int t = Math.max(500, Math.min(5000, target.get()));
        double[] hold = runOpMode(new HoldSpeed(t));
        result("Gets up to speed", hold[0] < 0 ? "FAIL: never settled within " + READY_RPM + " rpm" : "PASS: in " + f1(hold[0]) + " s");
        result("Holds speed", (Math.abs(hold[1]) < 30 && hold[2] < 60 ? "PASS" : "CHECK") + ": average "
                + Math.round(t + hold[1]) + " rpm, wobbles " + Math.round(hold[2]) + " rpm");

        double[] shots = runOpMode(new Shots(t));
        result("Pollen through it", shots[0] < 1 ? "none this time"
                : (int) shots[0] + " shots, dips " + Math.round(shots[1]) + " rpm, back in " + f2(shots[2]) + " s");
        RobotLog.ii("FlywheelSetup", String.format(Locale.US, "kS %.4f kV %.7f err %.4f hold %d: %.2fs %.0f %.0f shots %.0f dip %.0f rec %.2f",
                Shooter.kS, Shooter.kV, fit[3], t, hold[0], hold[1], hold[2], shots[0], shots[1], shots[2]));
        code(Language.JAVA, "// Subsystems/Shooter.java\n"
                + "public static double kV = " + String.format(Locale.US, "%.7f", Shooter.kV) + ";\n"
                + "public static double kS = " + String.format(Locale.US, "%.4f", Shooter.kS) + ";");
    }

    static class SpinCheck extends SetupOpMode<Double> {
        SpinCheck() {
            super("Spin it up", "Keep clear of the flywheel, nothing loaded. It spins at 30% for 3 seconds.",
                    "Checks that the speed sensor reads, and reads the right way.", "flywheel");
        }

        @Override
        protected Double runTuningOpMode() {
            Shooter s = new Shooter(hardwareMap);
            waitForStart();
            double t0 = seconds(), rpm = 0;
            s.setShooterMotorPowers(0.3);
            while (!isStopRequested() && seconds() - t0 < 3) {
                rpm = s.getRPM();
                live.status("Spinning at 30%").progress((seconds() - t0) / 3).put("speed (rpm)", rpm).put("power (%)", 30).send();
            }
            s.emergencyShooterStop();
            return rpm;
        }
    }

    /** Holds 7 powers and fits power = kS + kV * rpm. Returns {kS, kV, points, worst error (power)}. */
    static class PowerSteps extends SetupOpMode<double[]> {
        static final int STEPS = 7;
        static final double LOW = 0.25, HIGH = 0.85;
        // The wheel takes ~1.3 s to settle (time constant): 6 s gets within ~5 rpm, 2 s read 200 low.
        static final double HOLD_SEC = 6, AVERAGE_SEC = 1;

        PowerSteps() {
            super("7 speeds", "Nothing loaded. It goes from slow to fast in 7 steps, 42 seconds.",
                    "At each step it notes how much power that speed took. Those points should make a straight line, "
                            + "and the line tells the robot how much power any speed needs.", "flywheel");
        }

        @Override
        protected double[] runTuningOpMode() {
            Shooter s = new Shooter(hardwareMap);
            double[] power = new double[STEPS], rpm = new double[STEPS];
            int n = 0;
            waitForStart();
            for (int i = 0; i < STEPS && !isStopRequested(); i++) {
                double p = LOW + (HIGH - LOW) * i / (STEPS - 1), t0 = seconds(), sum = 0, sumV = 0;
                int k = 0;
                s.setShooterMotorPowers(p);
                while (!isStopRequested() && seconds() - t0 < HOLD_SEC) {
                    double r = s.getRPM(), t = seconds() - t0;
                    if (t > HOLD_SEC - AVERAGE_SEC) { sum += r; sumV += s.getBatteryVoltage(); k++; }
                    live.status("Speed " + (i + 1) + " of " + STEPS).progress((i + t / HOLD_SEC) / STEPS)
                            .put("speed (rpm)", r).put("power (%)", p * 100).put("battery (V)", s.getBatteryVoltage()).send();
                    if (t > 3 && r < 200) { // sensor dropped out: don't keep raising the power blind
                        s.emergencyShooterStop();
                        return new double[]{0, 0, n, 1};
                    }
                }
                if (isStopRequested() || k == 0) break;
                rpm[n] = sum / k;
                // the controller scales by NOMINAL / battery, so fit the power at nominal voltage
                power[n] = Shooter.VOLTAGE_COMP ? p * (sumV / k) / Shooter.NOMINAL_VOLTAGE : p;
                n++;
            }
            s.emergencyShooterStop();
            double sx = 0, sy = 0, sxx = 0, sxy = 0;
            for (int i = 0; i < n; i++) { sx += rpm[i]; sy += power[i]; sxx += rpm[i] * rpm[i]; sxy += rpm[i] * power[i]; }
            double det = n * sxx - sx * sx;
            if (n < 2 || det == 0) return new double[]{0, 0, n, 1};
            double kV = (n * sxy - sx * sy) / det, kS = (sy - kV * sx) / n, worst = 0;
            for (int i = 0; i < n; i++) worst = Math.max(worst, Math.abs(kS + kV * rpm[i] - power[i]));
            return new double[]{kS, kV, n, worst};
        }
    }

    /** Returns {seconds to settle or -1, average error, wobble (max - min) once settled}. */
    static class HoldSpeed extends SetupOpMode<double[]> {
        final int target;

        HoldSpeed(int target) {
            super("Hold " + target + " rpm", "Nothing loaded. It should climb to the dashed line and stay there.",
                    "Past the line and back is overshoot. Never reaching it means too little power (kV). "
                            + "Bouncing around it means kP is too high.", "flywheel");
            this.target = target;
        }

        @Override
        protected double[] runTuningOpMode() {
            Shooter s = new Shooter(hardwareMap);
            waitForStart();
            double t0 = seconds(), ready = -1, sum = 0, lo = 1e9, hi = -1e9;
            int n = 0;
            while (!isStopRequested() && seconds() - t0 < 8) {
                s.setBaseTargetRPM(target);
                s.calculateShooterPID();
                double rpm = s.getLastRPM(), t = seconds() - t0;
                if (Math.abs(target - rpm) > READY_RPM && t < 5) ready = -1;
                else if (ready < 0 && Math.abs(target - rpm) <= READY_RPM) ready = t;
                if (t > 5) { sum += rpm - target; n++; lo = Math.min(lo, rpm); hi = Math.max(hi, rpm); }
                live.status(ready < 0 ? "Speeding up" : "At speed").progress(t / 8).put("speed (rpm)", rpm)
                        .put("limit: target (rpm)", target).put("power (%)", s.getLastPower() * 100).send();
            }
            s.emergencyShooterStop();
            return new double[]{ready, n > 0 ? sum / n : 0, n > 0 ? hi - lo : 0};
        }
    }

    /** Real shots. Returns {shots, average dip rpm, average recovery s}. */
    static class Shots extends SetupOpMode<double[]> {
        final int target;

        Shots(int target) {
            super("Shoot pollen", "It shoots! Point it somewhere safe and load pollen. The rollers feed once it's at speed. "
                            + "Press Stop when it's empty.",
                    "Each pollen slows the wheel a little. The dip and how long it takes to recover say how fast you can shoot. "
                            + "No pollen? Press Start, then Stop, to skip.", "flywheel");
            this.target = target;
        }

        @Override
        protected double[] runTuningOpMode() {
            Shooter s = new Shooter(hardwareMap);
            Intake intake = new Intake(hardwareMap);
            ServoImplEx turret = null;
            waitForStart();
            if (!Tuned.HAS_TURRET) { // hold the turret straight, like MainDrive
                turret = (ServoImplEx) hardwareMap.get(Servo.class, Turret.LEFT_SERVO_NAME);
                turret.setPwmRange(new PwmControl.PwmRange(Turret.pwmLowUs, Turret.pwmHighUs));
                turret.setPosition(Tuned.TURRET_LOCK_LEFT_POS);
            }
            boolean fed = false, inShot = false;
            double shotStart = 0, low = 0, dips = 0, recs = 0, t0 = seconds();
            int shots = 0;
            try {
                while (!isStopRequested() && seconds() - t0 < 60) {
                    s.setBaseTargetRPM(target);
                    s.calculateShooterPID();
                    double rpm = s.getLastRPM(), err = target - rpm;
                    if (!fed && Math.abs(err) <= READY_RPM) fed = true;
                    if (fed) intake.feed();
                    if (fed && !inShot && err > SHOT_DROP_RPM) { inShot = true; shotStart = seconds(); low = rpm; }
                    if (inShot) {
                        low = Math.min(low, rpm);
                        if (Math.abs(err) <= READY_RPM) {
                            inShot = false;
                            shots++;
                            dips += target - low;
                            recs += seconds() - shotStart;
                        }
                    }
                    live.status(!fed ? "Speeding up" : inShot ? "Shot! Recovering" : "At speed, feeding")
                            .put("shots", shots).put("speed (rpm)", rpm).put("limit: target (rpm)", target)
                            .put("power (%)", s.getLastPower() * 100).send();
                }
            } finally {
                intake.forceStop();
                s.emergencyShooterStop();
                if (turret != null) turret.setPwmDisable();
            }
            return new double[]{shots, shots > 0 ? dips / shots : 0, shots > 0 ? recs / shots : 0};
        }
    }
}
