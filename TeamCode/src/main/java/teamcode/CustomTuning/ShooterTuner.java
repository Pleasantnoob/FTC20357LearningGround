package teamcode.CustomTuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import teamcode.RobotContainer.Tuned;
import teamcode.Subsystems.Intake;
import teamcode.Subsystems.Microsystems.TurretGate;
import teamcode.Subsystems.Microsystems.TurretHood;
import teamcode.Subsystems.Shooter;
import teamcode.Subsystems.Turret;
import teamcode.Utility.DataLog;

/**
 * Shooter only. Open FTC Dashboard (http://192.168.43.1:8080/dash), settings group
 * "0 Shooter tuner". The drive, flower mech and Limelight aren't touched.
 * Everything works from the dashboard alone, no Driver Station or controller needed: pick
 * ShooterTuner in the dashboard's OpMode list, INIT, START, then use the switches
 * (FLYWHEEL_ON, RUN_FIT, FEED, EJECT). Changes take effect when you press Enter / save.
 *
 * Gamepad 1 (optional, same things):
 *   A            flywheel on / off (same as FLYWHEEL_ON)
 *   B            auto-fit kS and kV (about 45 s; B again stops it)
 *   dpad up/down target rpm +/- RPM_STEP
 *   right trigger feed balls into the shooter (intake + transfer)
 *   right bumper rollers out
 *
 * Graph "rpm" and "target rpm" together, and "flywheel power" on its own graph.
 * After each shot "last dip rpm" (how far it sagged) and "last recovery ms" (time back to
 * within READY_RPM of target) update. Every run is saved to /sdcard/FIRST/data/ShooterTuner_*.csv.
 *
 * Tuning:
 *   1. Direction: RAW_POWER = 0.3. The wheel must spin the shooting way and "rpm" must read
 *      positive. Then RAW_POWER back to 0.
 *   2. kS / kV: press B with no balls. It runs the wheel at FIT_STEPS powers from FIT_MIN_POWER
 *      to FIT_MAX_POWER, measures the speed at each, fits power = kS + kV * rpm and puts the
 *      result in KS / KV. Don't hand-tune them: with the flywheel ON, kP pushes it to the target
 *      whatever kS is, so changing kS alone looks like it does nothing.
 *   3. kP: flywheel on, feed balls. Raise KP until "last recovery ms" stops improving or rpm
 *      bounces around target, then back off a bit.
 *   4. Copy KS / KV / KP into Shooter.java (dashboard edits are lost on restart).
 */
@TeleOp(name = "ShooterTuner", group = "Tuning")
public class ShooterTuner extends LinearOpMode {

    @Config("0 Shooter tuner")
    public static class S {
        public static boolean FLYWHEEL_ON = false;
        /** Turn on to run the kS / kV auto-fit (no balls). Turns itself off when done; turn off to stop. */
        public static boolean RUN_FIT = false;
        /** Rollers feed balls into the shooter while on. */
        public static boolean FEED = false;
        /** Rollers run out while on. */
        public static boolean EJECT = false;
        public static int TARGET_RPM = 3000;
        public static int RPM_STEP = 100;
        public static double KS = Shooter.kS;
        public static double KV = Shooter.kV;
        public static double KP = Shooter.kP;
        /** Scales the feedforward for battery voltage (leave on; kS / kV were fitted with it on). */
        public static boolean VOLTAGE_COMP = Shooter.VOLTAGE_COMP;
        /** Above 0: no PID, this power goes straight to the motor. */
        public static double RAW_POWER = 0;

        /** Roller power while feeding (right trigger). */
        public static double FEED_POWER = 1.0;
        /** Off = gate servo limp. On = held at GATE_POS (gate isn't tuned yet; find open here). */
        public static boolean GATE_ON = false;
        public static double GATE_POS = TurretGate.openGatePos;
        /** Off = hood servo limp. */
        public static boolean HOOD_ON = false;
        public static double HOOD_POS = TurretHood.defaultPos;
        /** Hold the turret pointing straight forward (left Axon only, like MainDrive). */
        public static boolean LOCK_TURRET = true;

        /** Auto-fit (gamepad B): powers tried, and how long each is held. */
        public static double FIT_MIN_POWER = 0.25;
        public static double FIT_MAX_POWER = 0.85;
        public static int FIT_STEPS = 7;
        /** The wheel takes ~1.3 s to settle (time constant), so 6 s gets within ~5 rpm; 2 s read 200 rpm low. */
        public static double FIT_HOLD_S = 6.0;
        /** Only the last this-many seconds of each hold are averaged (the rest is spin-up). */
        public static double FIT_AVERAGE_S = 1.0;

        /** Within this many rpm of target counts as "ready". */
        public static int READY_RPM = 50;
        /** A drop this far below target while ready counts as a shot. */
        public static int SHOT_DROP_RPM = 150;
    }

    @Override
    public void runOpMode() {
        // bulk reads: rpm is read a few times per loop, this makes those one hub call
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        Shooter shooter = new Shooter(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        intake.setFullStop(false);
        TurretGate gate = new TurretGate(hardwareMap);
        TurretHood hood = new TurretHood(hardwareMap);
        ServoImplEx axonL = (ServoImplEx) hardwareMap.get(Servo.class, Turret.LEFT_SERVO_NAME);
        ServoImplEx axonR = (ServoImplEx) hardwareMap.get(Servo.class, Turret.RIGHT_SERVO_NAME);
        axonL.setPwmRange(new PwmControl.PwmRange(Turret.pwmLowUs, Turret.pwmHighUs));
        axonL.setPwmDisable();
        axonR.setPwmDisable();

        FtcDashboard dashboard = FtcDashboard.getInstance();
        DataLog log = new DataLog("ShooterTuner",
                "loop_ms", "battery_v", "flywheel_on", "raw_power", "target_rpm", "rpm", "power",
                "kS", "kV", "kP", "feeding", "gate_pos", "hood_pos", "dip_rpm", "recovery_ms", "raw_rpm", "fit_step");

        boolean lastA = false, lastB = false, lastUp = false, lastDown = false, lastOn = false, lastFeed = false;
        // auto-fit: step = -1 when not fitting
        int fitStep = -1;
        long fitStepStartNs = 0;
        double fitSum = 0, fitSumV = 0;
        int fitN = 0;
        double[] fitPower = new double[0], fitRpm = new double[0];
        String fitResult = "not run (press B)";
        boolean turretLocked = false;
        // shot tracking
        boolean ready = false, inShot = false;
        long shotStartNs = 0;
        double shotMin = 0, lastDip = 0, lastRecoveryMs = 0;
        int shots = 0;
        long lastNs = System.nanoTime();

        telemetry.addLine("ShooterTuner ready. Settings: FTC Dashboard, group \"0 Shooter tuner\".");
        telemetry.addLine("A = flywheel on/off, dpad up/down = rpm, RT = feed, RB = out.");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                // ---------- gamepad ----------
                if (gamepad1.a && !lastA) S.FLYWHEEL_ON = !S.FLYWHEEL_ON;
                if (gamepad1.dpad_up && !lastUp) S.TARGET_RPM += S.RPM_STEP;
                if (gamepad1.dpad_down && !lastDown) S.TARGET_RPM = Math.max(0, S.TARGET_RPM - S.RPM_STEP);
                if (gamepad1.b && !lastB) S.RUN_FIT = !S.RUN_FIT;
                if (gamepad1.a && fitStep >= 0) S.RUN_FIT = false;
                if (S.RUN_FIT != (fitStep >= 0)) {
                    if (S.RUN_FIT) {
                        int n = Math.max(2, S.FIT_STEPS);
                        fitPower = new double[n]; fitRpm = new double[n];
                        fitStep = 0; fitStepStartNs = System.nanoTime(); fitSum = 0; fitSumV = 0; fitN = 0;
                        S.FLYWHEEL_ON = false; S.RAW_POWER = 0;
                        fitResult = "running...";
                        log.event("fit start");
                        dashboard.updateConfig(); // show FLYWHEEL_ON off
                    } else {
                        fitStep = -1; fitResult = "stopped";
                        log.event("fit stopped");
                    }
                }
                lastA = gamepad1.a; lastB = gamepad1.b; lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;

                // ---------- flywheel ----------
                Shooter.kS = S.KS;
                Shooter.kV = S.KV;
                Shooter.kP = S.KP;
                Shooter.VOLTAGE_COMP = S.VOLTAGE_COMP;
                double rpm;
                if (fitStep >= 0) {
                    int n = fitPower.length;
                    double power = S.FIT_MIN_POWER + (S.FIT_MAX_POWER - S.FIT_MIN_POWER) * fitStep / (n - 1);
                    shooter.setBaseTargetRPM(0);
                    shooter.setShooterMotorPowers(power);
                    rpm = shooter.getRPM();
                    double heldS = (System.nanoTime() - fitStepStartNs) / 1e9;
                    if (heldS >= S.FIT_HOLD_S - S.FIT_AVERAGE_S) {
                        fitSum += rpm; fitSumV += shooter.getBatteryVoltage(); fitN++;
                    }
                    if (heldS >= S.FIT_HOLD_S) {
                        double v = fitSumV / Math.max(1, fitN);
                        // the controller scales feedforward by NOMINAL / battery, so fit the power
                        // it would have to ask for at nominal voltage
                        fitPower[fitStep] = S.VOLTAGE_COMP ? power * v / Shooter.NOMINAL_VOLTAGE : power;
                        fitRpm[fitStep] = fitSum / Math.max(1, fitN);
                        log.event(String.format("fit power %.3f rpm %.0f battery %.2f", power, fitRpm[fitStep], v));
                        fitStep++; fitStepStartNs = System.nanoTime(); fitSum = 0; fitSumV = 0; fitN = 0;
                        if (fitStep >= n) {
                            fitStep = -1;
                            S.RUN_FIT = false;
                            fitResult = fitLine(fitPower, fitRpm);
                            dashboard.updateConfig(); // show the new KS / KV and RUN_FIT off
                            log.event("fit result " + fitResult);
                            shooter.setShooterMotorPowers(0);
                        }
                    }
                } else if (S.RAW_POWER > 0) {
                    shooter.setBaseTargetRPM(0);
                    shooter.setShooterMotorPowers(S.RAW_POWER);
                    rpm = shooter.getRPM();
                } else {
                    shooter.setBaseTargetRPM(S.FLYWHEEL_ON ? S.TARGET_RPM : 0);
                    shooter.calculateShooterPID();
                    rpm = S.FLYWHEEL_ON ? shooter.getLastRPM() : shooter.getRPM();
                }
                int target = shooter.getTargetRPM();
                double error = target - rpm;

                // ---------- shot dip / recovery ----------
                if (target > 0 && S.RAW_POWER <= 0 && fitStep < 0) {
                    if (!inShot) {
                        if (Math.abs(error) <= S.READY_RPM) ready = true;
                        if (ready && error > S.SHOT_DROP_RPM) {
                            inShot = true; shotStartNs = System.nanoTime(); shotMin = rpm;
                        }
                    } else {
                        shotMin = Math.min(shotMin, rpm);
                        if (Math.abs(error) <= S.READY_RPM) {
                            inShot = false; shots++;
                            lastDip = target - shotMin;
                            lastRecoveryMs = (System.nanoTime() - shotStartNs) / 1e6;
                            log.event(String.format("shot %d dip %.0f recovery %.0f ms", shots, lastDip, lastRecoveryMs));
                        }
                    }
                } else {
                    ready = false; inShot = false;
                }

                // ---------- feed ----------
                intake.setPowerScale(S.FEED_POWER, S.FEED_POWER);
                boolean feeding = (gamepad1.right_trigger > 0.1 || S.FEED) && fitStep < 0;
                shooter.setFeeding(feeding); // same power boost as in a match (Shooter.BOOST, 0 = none)
                if (gamepad1.right_bumper || S.EJECT) intake.eject();
                else if (feeding) intake.feed();
                else intake.stop();

                // ---------- gate, hood, turret ----------
                if (S.GATE_ON) gate.setRaw(S.GATE_POS);
                if (S.HOOD_ON) hood.setRaw(S.HOOD_POS);
                if (S.LOCK_TURRET && !turretLocked) { axonL.setPosition(Tuned.TURRET_LOCK_LEFT_POS); turretLocked = true; }
                if (!S.LOCK_TURRET && turretLocked) { axonL.setPwmDisable(); turretLocked = false; }

                // ---------- log ----------
                long nowNs = System.nanoTime();
                double loopMs = (nowNs - lastNs) / 1e6;
                lastNs = nowNs;
                if (S.FLYWHEEL_ON != lastOn) log.event("flywheel " + (S.FLYWHEEL_ON ? "ON " + S.TARGET_RPM : "off"));
                if (feeding != lastFeed) log.event(feeding ? "feed" : "feed stop");
                lastOn = S.FLYWHEEL_ON; lastFeed = feeding;
                double battery = shooter.getBatteryVoltage();
                log.start().add(loopMs).add(battery).add(S.FLYWHEEL_ON).add(S.RAW_POWER).add(target).add(rpm)
                        .add(shooter.getLastPower()).add(S.KS).add(S.KV).add(S.KP).add(feeding)
                        .add(S.GATE_ON ? S.GATE_POS : -1).add(S.HOOD_ON ? S.HOOD_POS : -1)
                        .add(lastDip).add(lastRecoveryMs).add(shooter.getLastRawRPM()).add(fitStep).end();

                // ---------- dashboard ----------
                TelemetryPacket p = new TelemetryPacket();
                p.put("rpm", rpm);
                p.put("target rpm", target);
                p.put("error rpm", error);
                p.put("flywheel power", shooter.getLastPower());
                p.put("battery V", battery);
                p.put("last dip rpm", lastDip);
                p.put("last recovery ms", lastRecoveryMs);
                p.put("shots", shots);
                p.put("raw rpm (unsmoothed)", shooter.getLastRawRPM());
                p.put("fit", fitStep >= 0 ? "step " + (fitStep + 1) + " of " + fitPower.length : fitResult);
                dashboard.sendTelemetryPacket(p);

                if (fitStep >= 0 || !fitResult.startsWith("not run"))
                    telemetry.addData("kS/kV fit", fitStep >= 0 ? "step " + (fitStep + 1) + " of " + fitPower.length : fitResult);
                if (shooter.getLastPower() > 0.15 && rpm < -100)
                    telemetry.addLine("!! rpm reads NEGATIVE while powered: flip Shooter.ENCODER_REVERSED");
                telemetry.addData("flywheel", S.RAW_POWER > 0 ? "RAW POWER " + S.RAW_POWER : S.FLYWHEEL_ON ? "ON" : "off");
                telemetry.addData("rpm / target", "%.0f / %d", rpm, target);
                telemetry.addData("power", "%.2f   battery %.1f V", shooter.getLastPower(), battery);
                telemetry.addData("last shot", "dip %.0f rpm, back in %.0f ms (%d shots)", lastDip, lastRecoveryMs, shots);
                telemetry.addData("gate / hood", "%s / %s", S.GATE_ON ? String.format("%.2f", S.GATE_POS) : "limp",
                        S.HOOD_ON ? String.format("%.2f", S.HOOD_POS) : "limp");
                telemetry.update();
            }
        } finally {
            log.close();
            intake.forceStop();
            shooter.emergencyShooterStop();
            axonL.setPwmDisable();
            axonR.setPwmDisable();
        }
    }

    /** Least-squares power = kS + kV * rpm over the steps that actually spun; puts it in KS / KV. */
    private static String fitLine(double[] power, double[] rpm) {
        double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = 0; i < power.length; i++) {
            if (rpm[i] < 300) continue; // didn't really spin: friction, not the line
            n++; sx += rpm[i]; sy += power[i]; sxx += rpm[i] * rpm[i]; sxy += rpm[i] * power[i];
        }
        if (n < 2) return "failed: the wheel didn't spin (or rpm reads negative)";
        double kV = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        double kS = (sy - kV * sx) / n;
        S.KS = Math.round(kS * 1e4) / 1e4;
        S.KV = Math.round(kV * 1e7) / 1e7;
        return String.format("kS %.4f  kV %.7f  (%d steps)", S.KS, S.KV, (int) n);
    }
}
