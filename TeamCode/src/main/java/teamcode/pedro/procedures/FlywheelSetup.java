package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.RobotLog;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import teamcode.RobotContainer.Tuned;
import teamcode.Subsystems.Intake;
import teamcode.Subsystems.Shooter;
import teamcode.Subsystems.Turret;
import teamcode.Utility.DataLog;

/**
 * Flywheel: is the speed sensor right, how much power each speed needs (kS, kV), does it hold a
 * speed, and what 4 pollen in a row do to it. ShooterTuner on FTC Dashboard does the
 * same by hand, with every number adjustable.
 */
public class FlywheelSetup extends SetupProcedure {
    static final int READY_RPM = 50;

    public FlywheelSetup() {
        super("4. Flywheel", "Gets it to hold the right speed. About 2 minutes.");
    }

    @Override
    protected void steps() throws InterruptedException {
        double rpm = runOpMode(new SpinCheck());
        if (Math.abs(rpm) < 200) fail("It read " + Math.round(rpm) + " rpm. If the wheel was spinning, its encoder cable is loose. "
                + "If it wasn't, check the motor wire and the name \"" + teamcode.RobotMap.SHOOTER + "\" in the config.");
        if (rpm < 0) fail("The speed reads backwards. Set Shooter.ENCODER_REVERSED to " + !Shooter.ENCODER_REVERSED + ", reinstall, run this again.");
        report("Speed sensor", "PASS: " + Math.round(rpm) + " rpm at 30% power");

        double[] fit = runOpMode(new PowerSteps());
        if (fit[2] < 4) fail("It was stopped before there were enough speeds to use (" + (int) fit[2] + " of 7).");
        Shooter.kS = Math.round(fit[0] * 1e4) / 1e4;
        Shooter.kV = Math.round(fit[1] * 1e7) / 1e7;
        report("Power fit", (fit[3] < 0.02 ? "PASS" : "CHECK") + ": all speeds within " + f1(fit[3] * 100) + "% power of the line");

        Inputs in = inputs("Test speed", text("What speed should it hold?", "Use one you really shoot at."));
        Inputs.Field<Integer> target = in.i("Speed (rpm)").withDefault(3000);
        awaitInputs(in);
        int t = Math.max(500, Math.min(5000, target.get()));
        double[] hold = runOpMode(new HoldSpeed(t));
        report("Gets up to speed", hold[0] < 0 ? "FAIL: never settled within " + READY_RPM + " rpm" : "PASS: in " + f1(hold[0]) + " s");
        report("Holds speed", (Math.abs(hold[1]) < 30 && hold[2] < 60 ? "PASS" : "CHECK") + ": average "
                + Math.round(t + hold[1]) + " rpm, wobbles " + Math.round(hold[2]) + " rpm");

        volleys(t);
        RobotLog.ii("FlywheelSetup", String.format(Locale.US, "kS %.4f kV %.7f err %.4f hold %d: %.2fs %.0f %.0f",
                Shooter.kS, Shooter.kV, fit[3], t, hold[0], hold[1], hold[2]));
        keep("// Subsystems/Shooter.java\n"
                + "public static double kV = " + String.format(Locale.US, "%.7f", Shooter.kV) + ";\n"
                + "public static double kS = " + String.format(Locale.US, "%.4f", Shooter.kS) + ";\n"
                + "public static double BOOST = " + f2(Shooter.BOOST) + ";");
    }

    static class SpinCheck extends SetupOpMode<Double> {
        SpinCheck() {
            super("Spin it up", "Keep clear of the flywheel, nothing loaded. It spins at 30% for 3 seconds.",
                    "Checks that the speed sensor reads, and reads the right way.");
        }

        @Override
        protected Double runTuningOpMode() {
            Shooter s = new Shooter(hardwareMap);
            waitForStart();
            countdown();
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
                            + "and the line tells the robot how much power any speed needs.");
        }

        @Override
        protected double[] runTuningOpMode() {
            Shooter s = new Shooter(hardwareMap);
            double[] power = new double[STEPS], rpm = new double[STEPS];
            int n = 0;
            waitForStart();
            countdown();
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
                            + "Bouncing around it means kP is too high.");
            this.target = target;
        }

        @Override
        protected double[] runTuningOpMode() {
            Shooter s = new Shooter(hardwareMap);
            waitForStart();
            countdown();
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

    enum Next {
        @DisplayName("Shoot 4 more") AGAIN,
        @DisplayName("Done") DONE
    }

    /** Shoot 4, say how many went in, change a number, repeat. Every volley is a line in volleys.csv. */
    private void volleys(int rpm) throws InterruptedException {
        double boost = Shooter.BOOST * 100, best = 1e9, bestDrop = 0;
        int volleys = 0, in = 0, shot = 0, bestRpm = rpm;
        double bestBoost = boost;
        while (true) {
            Shooter.BOOST = boost / 100;
            Volley v = runOpMode(new Shoot4(rpm));
            if (v.at.isEmpty()) {
                if (volleys == 0) report("Shoot 4", "skipped, nothing counted");
                break;
            }
            volleys++;
            Inputs q = inputs("How many went in?", text(v.words(), "Each volley is saved with its speeds, times and your answer, so keep going: "
                    + "about 5 at each setting is enough to see which is best."));
            Inputs.Field<Integer> went = q.i("Went in").withDefault(0);
            Inputs.Field<Next> next = q.e("Then", Next.class).withDefault(Next.AGAIN);
            Inputs.Field<Integer> speed = q.i("Speed (rpm)").withDefault(rpm);
            Inputs.Field<Double> push = q.d("Boost (%)").withDefault(boost);
            awaitInputs(q);
            v.save(rpm, boost, went.get());
            in += went.get();
            shot += v.at.size();
            if (v.at.size() == 4 && v.seconds() < best) { best = v.seconds(); bestDrop = v.drop(rpm); bestRpm = rpm; bestBoost = boost; }
            if (next.get() == Next.DONE) break;
            rpm = Math.max(500, Math.min(5000, speed.get()));
            boost = Math.max(0, Math.min(100, push.get()));
        }
        if (volleys == 0) return;
        report("Volleys", volleys + " shot, " + in + " of " + shot + " went in");
        if (best < 1e8) report("Fastest 4", f2(best) + " s at " + bestRpm + " rpm with " + Math.round(bestBoost)
                + "% boost, slowest pollen " + Math.round(bestDrop) + " rpm under");
    }

    /** What one volley did: when each pollen went through and how fast the wheel was just before it. */
    static class Volley {
        final List<Double> at = new ArrayList<>(), speed = new ArrayList<>();
        double volts;

        double seconds() { return at.get(at.size() - 1) - at.get(0); }

        double drop(int target) {
            double low = target;
            for (double r : speed) low = Math.min(low, r);
            return target - low;
        }

        String words() {
            StringBuilder s = new StringBuilder("Counted " + at.size() + " in " + f2(seconds()) + " s. Wheel speed at each: ");
            for (int i = 0; i < speed.size(); i++) s.append(i == 0 ? "" : ", ").append(Math.round(speed.get(i)));
            return s.append(" rpm.").toString();
        }

        void save(int rpm, double boost, int wentIn) {
            File f = new File(DataLog.DIR, "volleys.csv");
            boolean isNew = !f.exists();
            try (FileWriter w = new FileWriter(f, true)) {
                if (isNew) w.write("target_rpm,boost_pct,battery_v,counted,went_in,t1,t2,t3,t4,rpm1,rpm2,rpm3,rpm4\n");
                w.write(String.format(Locale.US, "%d,%.0f,%.2f,%d,%d", rpm, boost, volts, at.size(), wentIn));
                for (int i = 0; i < 4; i++) w.write(i < at.size() ? String.format(Locale.US, ",%.3f", at.get(i) - at.get(0)) : ",");
                for (int i = 0; i < 4; i++) w.write(i < speed.size() ? String.format(Locale.US, ",%.0f", speed.get(i)) : ",");
                w.write("\n");
            } catch (IOException e) {
                RobotLog.ee("FlywheelSetup", "can't save volleys.csv: " + e.getMessage());
            }
        }
    }

    /** Spins up, feeds 4 with the boost on, like a match. */
    static class Shoot4 extends SetupOpMode<Volley> {
        final int target;

        Shoot4(int target) {
            super("Shoot 4", "It shoots! Aim it at the hive from where you'd really shoot, load 4 pollen, press Start.",
                    "It spins up to " + target + " rpm, then both rollers feed with " + Math.round(Shooter.BOOST * 100) + "% extra power. "
                            + "The speed line should stay near the dashed one. No pollen? Press Start, then Stop, to skip.");
            this.target = target;
        }

        @Override
        protected Volley runTuningOpMode() {
            Shooter s = new Shooter(hardwareMap);
            Intake intake = new Intake(hardwareMap);
            Volley v = new Volley();
            ServoImplEx turret = null;
            waitForStart();
            countdown();
            if (!Tuned.HAS_TURRET) { // hold the turret straight, like MainDrive
                turret = (ServoImplEx) hardwareMap.get(Servo.class, Turret.LEFT_SERVO_NAME);
                turret.setPwmRange(new PwmControl.PwmRange(Turret.pwmLowUs, Turret.pwmHighUs));
                turret.setPosition(Tuned.TURRET_LOCK_LEFT_POS);
            }
            DataLog log = new DataLog("Volley", "rpm", "raw_rpm", "target_rpm", "power", "battery_v", "feeding", "shots");
            double t0 = seconds(), readySince = -1, fedAt = -1, before = 0;
            try {
                while (!isStopRequested()) {
                    s.setBaseTargetRPM(target);
                    s.calculateShooterPID();
                    double t = seconds();
                    if (fedAt < 0) {
                        if (!s.isReady()) readySince = -1;
                        else if (readySince < 0) readySince = t;
                        if (readySince > 0 && t - readySince > 0.4) { // steady, not just passing through
                            fedAt = t;
                            v.volts = s.getBatteryVoltage();
                            s.setFeeding(true);
                        } else if (t - t0 > 8) break;
                    } else {
                        intake.feed();
                        while (v.at.size() < s.shots.count()) {
                            v.at.add(s.shots.times().get(v.at.size()));
                            v.speed.add(before);
                        }
                        double lastOne = v.at.isEmpty() ? fedAt : v.at.get(v.at.size() - 1);
                        if (v.at.size() >= 4 && t - lastOne > 0.4 || t - fedAt > 6) break;
                    }
                    log.start().add(s.getLastRPM()).add(s.getLastRawRPM()).add(target).add(s.getLastPower())
                            .add(s.getBatteryVoltage()).add(fedAt > 0).add(v.at.size()).end();
                    live.status(fedAt < 0 ? "Speeding up" : "Feeding").put("shots", v.at.size()).put("speed (rpm)", s.getLastRPM())
                            .put("limit: target (rpm)", target).put("power (%)", s.getLastPower() * 100).send();
                    before = s.getLastRPM();
                }
            } finally {
                intake.forceStop();
                s.emergencyShooterStop();
                if (turret != null) turret.setPwmDisable();
                log.close();
            }
            while (v.at.size() > 4) { v.at.remove(4); v.speed.remove(4); }
            return v;
        }
    }
}
