package teamcode.CustomTuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import teamcode.RobotContainer.Robot;
import teamcode.Subsystems.Shooter;
import teamcode.Utility.DataLog;

/**
 * Simple tuner. Open FTC Dashboard (http://192.168.43.1:8080/dash). The settings are in three
 * groups at the top of the list: "1 Flywheel", "2 Hood + gate", "3 Flower mech". Nothing moves
 * until you turn it on there.
 *
 * Gamepad 1: right trigger = intake in, right bumper = intake out (full power). Sticks drive.
 * Every run is saved to /sdcard/FIRST/data/TuningStation_<date-time>.csv for Claude to read.
 */
@TeleOp(name = "TuningStation", group = "Tuning")
public class TuningStation extends LinearOpMode {
    /**
     * Graph "rpm" against "target rpm".
     * First: RAW_POWER = 0.3. "rpm" should be positive and around 1500. If it's much lower,
     * something is rubbing or the encoder is wrong; fix that before tuning.
     * Then RAW_POWER = 0 and FLYWHEEL_ON = true:
     *   1. KV = 0, KP = 0. Raise KS by 0.01 until the wheel just turns (about 0.05-0.1).
     *   2. TARGET_RPM = 2240. Raise KV until rpm sits on target (about 0.00015-0.0002).
     *   3. Raise KP until it recovers fast after a shot without bouncing (about 0.0005-0.002).
     * Power tops out at 1, so KS above 1 does nothing. Copy the final numbers into Shooter.java.
     */
    @Config("1 Flywheel")
    public static class Flywheel {
        public static boolean FLYWHEEL_ON = false;
        public static int TARGET_RPM = 1000;
        public static double KS = Shooter.kS;
        public static double KV = Shooter.kV;
        public static double KP = Shooter.kP;
        /** Above 0: skip the PID and send this power straight to the motor (checks the wheel spins freely). */
        public static double RAW_POWER = 0;
    }

    /**
     * Hood: HOOD_ON, slide HOOD_POS. Find the lowest and highest positions that don't hit
     * anything -> TurretHood.minPos / maxPos, and a good middle shot -> defaultPos.
     * Gate: GATE_ON, slide GATE_POS. Closed (holds balls) -> TurretGate.closeGatePos,
     * open (balls pass freely) -> openGatePos.
     * Turned-off servos are limp.
     */
    @Config("2 Hood + gate")
    public static class HoodGate {
        public static boolean HOOD_ON = false;
        public static double HOOD_POS = 0.5;
        public static boolean GATE_ON = false;
        public static double GATE_POS = 0.0;
    }

    /**
     * The flower ramp's two servos. Find each one's stowed and deployed numbers on its own
     * (LEFT_ONLY / RIGHT_ONLY), then check BOTH together doesn't buzz. Copy them into MatchLoader.
     */
    @Config("3 Flower mech")
    public static class Flower {
        public enum Mode { OFF, LEFT_ONLY, RIGHT_ONLY, BOTH }
        public static Mode MODE = Mode.OFF;
        public static double LEFT_POS = 0.5;   // starts mid-travel so turning a servo on doesn't slam an end
        public static double RIGHT_POS = 0.5;
        /** How much one dpad up/down press moves the servo(s) that are on. */
        public static double NUDGE = 0.01;
    }

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, false);
        robot.matchLoader.setPowered(false, false);
        robot.intake.setPowerScale(1, 1);
        FtcDashboard dashboard = FtcDashboard.getInstance();
        DataLog log = new DataLog("TuningStation",
                "loop_ms", "battery_v",
                "flywheel_on", "raw_power", "target_rpm", "rpm", "flywheel_power", "kS", "kV", "kP",
                "intake_btn", "intake_amps", "transfer_amps",
                "hood_on", "hood_pos", "gate_on", "gate_pos",
                "flower_mode", "flower_left", "flower_right");
        Flower.Mode flowerApplied = null;
        boolean lastDpadUp = false, lastDpadDown = false;
        String lastIntake = "";
        boolean lastFlywheel = false;
        long lastNs = System.nanoTime();

        telemetry.addLine("Ready. Settings are in FTC Dashboard: 1 Flywheel, 2 Hood + gate, 3 Flower mech.");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                // ---------- flywheel ----------
                Shooter.kS = Flywheel.KS;
                Shooter.kV = Flywheel.KV;
                Shooter.kP = Flywheel.KP;
                double rpm;
                if (Flywheel.RAW_POWER > 0) {
                    robot.shooter.setBaseTargetRPM(0);
                    robot.shooter.setShooterMotorPowers(Flywheel.RAW_POWER);
                    rpm = robot.shooter.getRPM();
                } else {
                    robot.shooter.setBaseTargetRPM(Flywheel.FLYWHEEL_ON ? Flywheel.TARGET_RPM : 0);
                    robot.shooter.calculateShooterPID();
                    rpm = robot.shooter.getLastRPM();
                }

                // ---------- intake ----------
                String intake;
                if (gamepad1.right_bumper) { robot.intake.eject(); intake = "out"; }
                else if (gamepad1.right_trigger > 0.1) { robot.intake.collect(); intake = "in"; }
                else { robot.intake.stop(); intake = "off"; }

                // ---------- hood + gate ----------
                if (HoodGate.HOOD_ON) robot.turretHood.setRaw(HoodGate.HOOD_POS);
                if (HoodGate.GATE_ON) robot.turretGate.setRaw(HoodGate.GATE_POS);

                // ---------- flower mech ----------
                Flower.Mode fMode = Flower.MODE == null ? Flower.Mode.OFF : Flower.MODE;
                if (fMode != flowerApplied) {
                    robot.matchLoader.setPowered(fMode == Flower.Mode.LEFT_ONLY || fMode == Flower.Mode.BOTH,
                            fMode == Flower.Mode.RIGHT_ONLY || fMode == Flower.Mode.BOTH);
                    flowerApplied = fMode;
                    log.event("flower " + fMode);
                }
                // gamepad 1 dpad up/down nudges whichever flower servo(s) are on
                int nudge = (gamepad1.dpad_up && !lastDpadUp ? 1 : 0) - (gamepad1.dpad_down && !lastDpadDown ? 1 : 0);
                lastDpadUp = gamepad1.dpad_up;
                lastDpadDown = gamepad1.dpad_down;
                if (nudge != 0) {
                    if (fMode == Flower.Mode.LEFT_ONLY || fMode == Flower.Mode.BOTH)
                        Flower.LEFT_POS = Math.max(0, Math.min(1, Flower.LEFT_POS + nudge * Flower.NUDGE));
                    if (fMode == Flower.Mode.RIGHT_ONLY || fMode == Flower.Mode.BOTH)
                        Flower.RIGHT_POS = Math.max(0, Math.min(1, Flower.RIGHT_POS + nudge * Flower.NUDGE));
                }
                if (fMode != Flower.Mode.OFF) robot.matchLoader.writeRaw(Flower.LEFT_POS, Flower.RIGHT_POS);

                // ---------- drive ----------
                robot.drivetrain.updateDriveMotorPowers(gamepad1.left_stick_y, gamepad1.right_stick_x, gamepad1.left_stick_x);

                // ---------- log (for Claude; not shown on the dashboard) ----------
                long nowNs = System.nanoTime();
                double loopMs = (nowNs - lastNs) / 1e6;
                lastNs = nowNs;
                boolean intakeRunning = !intake.equals("off");
                if (!intake.equals(lastIntake)) log.event("intake " + intake);
                if (Flywheel.FLYWHEEL_ON != lastFlywheel) log.event("flywheel " + (Flywheel.FLYWHEEL_ON ? "ON " + Flywheel.TARGET_RPM : "off"));
                lastIntake = intake;
                lastFlywheel = Flywheel.FLYWHEEL_ON;
                log.start()
                        .add(loopMs).add(robot.shooter.getBatteryVoltage())
                        .add(Flywheel.FLYWHEEL_ON).add(Flywheel.RAW_POWER).add(robot.shooter.getTargetRPM()).add(rpm)
                        .add(robot.shooter.getLastPower()).add(Flywheel.KS).add(Flywheel.KV).add(Flywheel.KP)
                        .add(intake)
                        .add(intakeRunning ? robot.intake.readIntakeAmps() : 0)
                        .add(intakeRunning ? robot.intake.readTransferAmps() : 0)
                        .add(HoodGate.HOOD_ON).add(HoodGate.HOOD_POS).add(HoodGate.GATE_ON).add(HoodGate.GATE_POS)
                        .add(fMode.name()).add(Flower.LEFT_POS).add(Flower.RIGHT_POS)
                        .end();

                // ---------- dashboard graph ----------
                TelemetryPacket packet = new TelemetryPacket();
                packet.put("rpm", rpm);
                packet.put("target rpm", robot.shooter.getTargetRPM());
                packet.put("flywheel power", robot.shooter.getLastPower());
                dashboard.sendTelemetryPacket(packet);

                // ---------- driver station ----------
                telemetry.addData("flywheel", Flywheel.RAW_POWER > 0 ? "RAW POWER " + Flywheel.RAW_POWER
                        : Flywheel.FLYWHEEL_ON ? "ON" : "off");
                telemetry.addData("rpm / target", "%.0f / %d", rpm, robot.shooter.getTargetRPM());
                telemetry.addData("flywheel power", "%.2f", robot.shooter.getLastPower());
                telemetry.addData("hood", HoodGate.HOOD_ON ? String.format("%.3f", HoodGate.HOOD_POS) : "off");
                telemetry.addData("gate", HoodGate.GATE_ON ? String.format("%.3f", HoodGate.GATE_POS) : "off");
                telemetry.addData("flower mech", "%s   left %.2f   right %.2f   (dpad up/down)",
                        fMode, Flower.LEFT_POS, Flower.RIGHT_POS);
                telemetry.addData("intake", intake);
                telemetry.update();
            }
        } finally {
            log.close();
            robot.stop();
        }
    }
}
