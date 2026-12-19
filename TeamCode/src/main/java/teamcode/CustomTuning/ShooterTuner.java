package teamcode.CustomTuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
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
 *
 * Gamepad 1:
 *   A            flywheel on / off (same as FLYWHEEL_ON)
 *   dpad up/down target rpm +/- RPM_STEP
 *   right trigger feed balls into the shooter (intake + transfer)
 *   right bumper rollers out
 *
 * Graph "rpm" and "target rpm" together, and "flywheel power" on its own graph.
 * After each shot "last dip rpm" (how far it sagged) and "last recovery ms" (time back to
 * within READY_RPM of target) update. Every run is saved to /sdcard/FIRST/data/ShooterTuner_*.csv.
 *
 * Tuning (kS / kV / kP start at the values in Shooter.java, fitted 2026-12-12):
 *   1. Flywheel on, no balls. "rpm" should settle on "target rpm" with power under ~0.9.
 *      Sits below target: raise KV a little. Above: lower it. Try 2000, 3000, 4000 rpm.
 *   2. Feed balls. Raise KP until "last recovery ms" stops improving or rpm starts bouncing
 *      around target, then back off a bit.
 *   3. Copy KS / KV / KP into Shooter.java (dashboard edits are lost on restart).
 * RAW_POWER above 0 skips all of that and sends straight power (checks the wheel spins freely).
 */
@TeleOp(name = "ShooterTuner", group = "Tuning")
public class ShooterTuner extends LinearOpMode {

    @Config("0 Shooter tuner")
    public static class S {
        public static boolean FLYWHEEL_ON = false;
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

        /** Within this many rpm of target counts as "ready". */
        public static int READY_RPM = 50;
        /** A drop this far below target while ready counts as a shot. */
        public static int SHOT_DROP_RPM = 150;
    }

    @Override
    public void runOpMode() {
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
                "kS", "kV", "kP", "feeding", "gate_pos", "hood_pos", "dip_rpm", "recovery_ms");

        boolean lastA = false, lastUp = false, lastDown = false, lastOn = false, lastFeed = false;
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
                lastA = gamepad1.a; lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;

                // ---------- flywheel ----------
                Shooter.kS = S.KS;
                Shooter.kV = S.KV;
                Shooter.kP = S.KP;
                Shooter.VOLTAGE_COMP = S.VOLTAGE_COMP;
                double rpm;
                if (S.RAW_POWER > 0) {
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
                if (target > 0 && S.RAW_POWER <= 0) {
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
                boolean feeding = gamepad1.right_trigger > 0.1;
                if (gamepad1.right_bumper) intake.eject();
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
                        .add(lastDip).add(lastRecoveryMs).end();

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
                dashboard.sendTelemetryPacket(p);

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
}
