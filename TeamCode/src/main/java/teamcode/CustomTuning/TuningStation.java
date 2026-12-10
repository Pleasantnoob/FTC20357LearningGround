package teamcode.CustomTuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import teamcode.RobotContainer.Robot;
import teamcode.Subsystems.Shooter;
import teamcode.Subsystems.Turret;

/**
 * Simple tuner: flywheel PID, intake / transfer speed, turret servos. Everything is in
 * FTC Dashboard (http://192.168.43.1:8080/dash), group "TuningStation". Nothing moves until
 * you turn it on.
 *
 * FLYWHEEL (graph "rpm" vs "target rpm")
 *   FLYWHEEL_ON = true, TARGET_RPM = 1000 first: "rpm" must read POSITIVE.
 *   1. KV = 0, KP = 0. Raise KS by 0.01 until the wheel just starts turning (about 0.05-0.1).
 *   2. TARGET_RPM ~2240. Raise KV until "rpm" sits near "target rpm" (about 0.00015-0.0002).
 *   3. Raise KP until it recovers fast after a shot without bouncing (about 0.0005-0.002).
 *   KS / KV / KP are powers (0-1 range). Anything that makes "flywheel power" hit 1 is too much.
 *   Copy the final numbers into Shooter.java (kS, kV, kP).
 *
 * INTAKE: gamepad 1 right trigger = collect, right bumper = eject, at INTAKE_POWER / TRANSFER_POWER.
 *
 * TURRET (TURRET_MODE)
 *   OFF ........ both servos limp
 *   LEFT_ONLY .. left servo at TURRET_POS, right limp      RIGHT_ONLY .. the other way round
 *   BOTH ....... left at TURRET_POS, right at TURRET_POS + TURRET_RIGHT_OFFSET
 *   ANGLE ...... both servos through the angle math, at TURRET_DEG (+ = left)
 *   1. LEFT_ONLY: find the position that points straight forward -> Turret.centerPos.
 *   2. RIGHT_ONLY at the same number: same spot? If it turns the other way, Turret.reverseRight is wrong.
 *   3. BOTH: nudge TURRET_RIGHT_OFFSET until the servos stop buzzing -> Turret.rightOffsetPos.
 *   4. ANGLE: check 0 is forward and +90 is left.
 *
 * Sticks on gamepad 1 drive the robot. For hood / gate / match loader / shot table, see
 * FullTuningStation (hidden).
 */
@Config
@TeleOp(name = "TuningStation", group = "Tuning")
public class TuningStation extends LinearOpMode {

    // ---- Flywheel ----
    public static boolean FLYWHEEL_ON = false;
    public static int TARGET_RPM = 1000;
    public static double KS = Shooter.kS;
    public static double KV = Shooter.kV;
    public static double KP = Shooter.kP;

    // ---- Intake / transfer (0 to 1) ----
    public static double INTAKE_POWER = 0.25;
    public static double TRANSFER_POWER = 0.25;

    // ---- Turret ----
    public enum TurretMode { OFF, LEFT_ONLY, RIGHT_ONLY, BOTH, ANGLE }
    public static TurretMode TURRET_MODE = TurretMode.OFF;
    public static double TURRET_POS = 0.5;
    public static double TURRET_RIGHT_OFFSET = Turret.rightOffsetPos;
    public static double TURRET_DEG = 0;

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, false); // false = turret servos limp at init
        robot.matchLoader.setPowered(false, false);  // not tuned here, keep limp
        FtcDashboard dashboard = FtcDashboard.getInstance();
        TurretMode appliedMode = null;

        telemetry.addLine("TuningStation ready. Open FTC Dashboard, group TuningStation.");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                // ---------- flywheel ----------
                Shooter.kS = KS;
                Shooter.kV = KV;
                Shooter.kP = KP;
                robot.shooter.setBaseTargetRPM(FLYWHEEL_ON ? TARGET_RPM : 0);
                robot.shooter.calculateShooterPID();

                // ---------- intake ----------
                robot.intake.setPowerScale(INTAKE_POWER, TRANSFER_POWER);
                if (gamepad1.right_bumper) robot.intake.eject();
                else if (gamepad1.right_trigger > 0.1) robot.intake.collect();
                else robot.intake.stop();

                // ---------- turret ----------
                TurretMode mode = TURRET_MODE == null ? TurretMode.OFF : TURRET_MODE;
                if (mode != appliedMode) {
                    boolean left = mode != TurretMode.OFF && mode != TurretMode.RIGHT_ONLY;
                    boolean right = mode != TurretMode.OFF && mode != TurretMode.LEFT_ONLY;
                    robot.turret.setPowered(left, right);
                    appliedMode = mode;
                }
                Turret.rightOffsetPos = TURRET_RIGHT_OFFSET;
                switch (mode) {
                    case LEFT_ONLY:
                    case RIGHT_ONLY:
                        robot.turret.writeRaw(TURRET_POS, TURRET_POS); // the limp one is skipped
                        break;
                    case BOTH:
                        robot.turret.writeRaw(TURRET_POS, TURRET_POS + TURRET_RIGHT_OFFSET);
                        break;
                    case ANGLE:
                        robot.turret.setAngleDegrees(TURRET_DEG);
                        break;
                    default:
                        break;
                }

                // ---------- drive ----------
                robot.drivetrain.updateDriveMotorPowers(gamepad1.left_stick_y, gamepad1.right_stick_x, gamepad1.left_stick_x);

                // ---------- graphs ----------
                double rpm = robot.shooter.getLastRPM();
                TelemetryPacket packet = new TelemetryPacket();
                packet.put("rpm", rpm);
                packet.put("target rpm", robot.shooter.getTargetRPM());
                packet.put("flywheel power", robot.shooter.getLastPower());
                packet.put("battery V", robot.shooter.getBatteryVoltage());
                if (robot.turret.hasEncoder()) packet.put("turret encoder deg", robot.turret.getActualDeg());
                dashboard.sendTelemetryPacket(packet);

                telemetry.addData("flywheel", FLYWHEEL_ON ? "ON" : "off");
                telemetry.addData("rpm / target", "%.0f / %d", rpm, robot.shooter.getTargetRPM());
                telemetry.addData("flywheel power", "%.2f", robot.shooter.getLastPower());
                telemetry.addData("intake / transfer power", "%.2f / %.2f", INTAKE_POWER, TRANSFER_POWER);
                telemetry.addData("turret", mode);
                telemetry.update();
            }
        } finally {
            robot.stop();
        }
    }
}
