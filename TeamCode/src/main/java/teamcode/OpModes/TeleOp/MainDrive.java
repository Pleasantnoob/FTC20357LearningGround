package teamcode.OpModes.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.RobotContainer.DriveProcesses;
import teamcode.RobotContainer.Robot;
import teamcode.RobotContainer.Tuned;
import teamcode.Subsystems.Drivetrain;
import teamcode.Subsystems.Vision;
import teamcode.Utility.DashboardField;
import teamcode.Utility.HeadingCheck;
import teamcode.Utility.LoopStats;
import teamcode.Utility.MatchLog;
import teamcode.Utility.Parts;
import teamcode.Utility.PinpointGuard;
import teamcode.Utility.TagMemory;
import teamcode.pedro.Constants;

/**
 * Match TeleOp. Controls are listed at the top of RobotContainer/DriveProcesses.java.
 *
 * Each loop:
 *   1. Pedro updates the robot's field position (from the Pinpoint).
 *   2. HeadingAim works out the heading that faces our CELL.
 *   3. DriveProcesses runs the shooter, intake, gate, hood and flower mech.
 *   4. The sticks drive the robot (open loop, not through Pedro). Holding LB swaps the
 *      right stick for the aim turn, so the robot turns itself to face the CELL.
 *   5. Telemetry goes to the Driver Station; graphs + field drawing go to FTC Dashboard.
 *
 * Starting position comes from PoseStorage (whatever auto ended at). If auto didn't run, it's
 * the default start spot below. To fix the position any time, put the robot in our park/flower
 * corner (RED/BLUE_CORNER) and press Back.
 */
@Config
@TeleOp
public class MainDrive extends LinearOpMode {
    /**
     * Start in field-centric drive (gamepad 1 Y switches). Off until the robot drives straight
     * robot-centric and Drivetrain.RED/BLUE_DRIVER_HEADING_DEG are checked on the field.
     */
    public static boolean FIELD_CENTRIC = true;
    /** Log the Pinpoint pose and status every loop to a CSV (HeadingCheck). Costs loop time; on only to hunt drift. */
    public static boolean HEADING_CHECK = false;
    /**
     * Heading hold: when the right stick is let go (and not aiming), keep the heading the robot had
     * then, so it drives straight instead of veering. HOLD_KP = turn power per degree off.
     * HOLD_KD = turn power per degree/second: it pushes back as soon as the robot starts to twist, and
     * keeps it from swinging past. Hard starts and stops twist this robot 5 to 20 deg (2026-12-27).
     * HOLD_AFTER_SEC = keep straightening this long after the left stick is let go.
     */
    public static boolean HEADING_HOLD = true;
    public static double HOLD_KP = 0.02, HOLD_KD = 0.004, HOLD_MAX = 0.5, HOLD_AFTER_SEC = 0.5, HOLD_SETTLE_SEC = 0.25, STICK_DEADBAND = 0.05;

    // Default start spot when no auto ran: the "Park by Gardens" auto start. Heading 0 (red) /
    // 180 (blue) = intake facing the hives, the same orientation as the Park autos.
    public static double RED_RESET_X = 7.75, RED_RESET_Y = 85.75, RED_RESET_HEADING_DEG = 0;
    public static double BLUE_RESET_X = 133.75, BLUE_RESET_Y = 55.75, BLUE_RESET_HEADING_DEG = 180;
    // Back button: put the robot in our corner by the park zone and our FLOWER (the "Park by
    // Flowers" auto start), intake facing the hives, then press Back to reset the position there.
    public static double RED_CORNER_X = 6.75, RED_CORNER_Y = 126.75, RED_CORNER_HEADING_DEG = 0;
    public static double BLUE_CORNER_X = 134.75, BLUE_CORNER_Y = 14.75, BLUE_CORNER_HEADING_DEG = 180;

    private final PoseStorage poseStorage = new PoseStorage();
    private Robot robot;

    @Override
    public void runOpMode() {
        long initStartNs = System.nanoTime();
        robot = new Robot(hardwareMap);
        HeadingCheck headingCheck = null;
        MatchLog log = null;
        try {
            DriveProcesses driveProcesses = new DriveProcesses(robot, gamepad1);

            boolean restarted = poseStorage.isFromTeleOp();
            // PoseStorage starts at 0, 0, 0. If any value is different, auto (or an earlier OpMode) saved a pose.
            boolean poseChanged = poseStorage.getPosX() != 0
                    || poseStorage.getPosY() != 0
                    || poseStorage.getRobotHeading() != 0;
            boolean isBlue = poseStorage.getAlliance() == PoseStorage.Alliance.BLUE;

            Pose driveStartPose;
            if (poseChanged) {
                // use the pose auto ended at
                driveStartPose = new Pose(
                        poseStorage.getPosX(),
                        poseStorage.getPosY(),
                        poseStorage.getRobotHeading());
            } else if (isBlue) {
                // nothing passed from auto: default to the blue reset spot
                driveStartPose = new Pose(BLUE_RESET_X, BLUE_RESET_Y, Math.toRadians(BLUE_RESET_HEADING_DEG));
            } else {
                // nothing passed from auto: default to the red reset spot
                driveStartPose = new Pose(RED_RESET_X, RED_RESET_Y, Math.toRadians(RED_RESET_HEADING_DEG));
            }

            Follower driveFollower = Constants.create(hardwareMap);
            driveFollower.setPose(driveStartPose);
            TagMemory.forget();

            // No auto ran (or the robot controller restarted): default to RED. X / B change it during init.
            if (poseStorage.getAlliance() == null || poseStorage.getAlliance() == PoseStorage.Alliance.NONE) {
                poseStorage.setAlliance(PoseStorage.Alliance.RED);
            }
            boolean lastBack = false;
            double holdHeading = Double.NaN;
            ElapsedTime turnTimer = new ElapsedTime();
            ElapsedTime moveTimer = new ElapsedTime(); // since the left stick was last pushed
            boolean fieldCentric = FIELD_CENTRIC, lastY = false;

            // Driver Station gets plain telemetry. The dashboard gets one packet per loop with
            // graphs + field, so the field view doesn't flicker.
            FtcDashboard dashboard = FtcDashboard.getInstance();

            // Limelight: aim at our CELL that's up (Vision.AIM_AT_UP_CELL, off until checked on the field)
            boolean useVision = (Vision.AIM_AT_UP_CELL || Vision.FIX_DRIFT) && robot.vision.start();
            TagMemory tagMemory = new TagMemory();

            // How long setup took (hardware + Pedro + Pinpoint). Shown during INIT.
            double initMs = (System.nanoTime() - initStartNs) / 1e6;

            // Alliance can only change before START, so a stray press mid-match can't flip the aim.
            PoseStorage.Alliance shownAlliance = poseStorage.getAlliance();
            while (opModeInInit()) {
                if (gamepad1.x) poseStorage.setAlliance(PoseStorage.Alliance.BLUE);
                if (gamepad1.b) poseStorage.setAlliance(PoseStorage.Alliance.RED);

                // No pose from auto (or Y: ignore it): the start spot follows the alliance picked here.
                boolean ignore = poseChanged && gamepad1.y;
                if (ignore) poseChanged = false;
                if (ignore || !poseChanged && poseStorage.getAlliance() != shownAlliance) {
                    driveStartPose = poseStorage.getAlliance() == PoseStorage.Alliance.BLUE
                            ? new Pose(BLUE_RESET_X, BLUE_RESET_Y, Math.toRadians(BLUE_RESET_HEADING_DEG))
                            : new Pose(RED_RESET_X, RED_RESET_Y, Math.toRadians(RED_RESET_HEADING_DEG));
                    driveFollower.setPose(driveStartPose);
                }
                shownAlliance = poseStorage.getAlliance();

                // Track position during init too: push the robot by hand and watch it move on the
                // dashboard field to check the Pinpoint before driving.
                driveFollower.update();
                Pose initPose = driveFollower.pose();
                robot.aim.update(initPose.x(), initPose.y(), initPose.heading());
                TelemetryPacket initPacket = DashboardField.newPacket();
                DashboardField.draw(initPacket.fieldOverlay(), initPose.x(), initPose.y(), initPose.heading(), robot.aim);
                initPacket.put("x", initPose.x());
                initPacket.put("y", initPose.y());
                initPacket.put("heading deg", Math.toDegrees(initPose.heading()));
                dashboard.sendTelemetryPacket(initPacket);

                telemetry.addData("ALLIANCE", "%s   (X = blue, B = red)", poseStorage.getAlliance());
                if (!Parts.missing().isEmpty()) telemetry.addData("NOT CONNECTED", "%s. It drives without them", Parts.missing());
                double volts = robot.shooter.getBatteryVoltage();
                telemetry.addData("battery", "%.1f V%s", volts, volts < 12.3 ? "   LOW, swap it" : "");
                MatchLog.initToggle(gamepad1, telemetry);
                telemetry.addData("setup took", "%.0f ms", initMs);
                telemetry.addData("start position", "%.1f, %.1f, %.0f deg  (%s)", driveStartPose.x(), driveStartPose.y(),
                        Math.toDegrees(driveStartPose.heading()), !poseChanged ? "default spot"
                                : (restarted ? "where TeleOp stopped" : "from auto") + ", Y = default spot instead");
                telemetry.addData("position now", "%.1f, %.1f, %.1f deg", initPose.x(), initPose.y(),
                        Math.toDegrees(initPose.heading()));
                telemetry.addData("sticks", directions(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x));
                telemetry.addData("robot thinks it's facing", facing(initPose.heading()));
                telemetry.addData("gp1", controllerLine(gamepad1));
                telemetry.update();
                sleep(20);
            }

            robot.start(); // turret lock: nothing moves before START
            robot.matchLoader.stow(); // hold the flower ramp up from the start
            poseStorage.clearPose(); // used up; the loop saves its own from here
            lastY = gamepad1.y;
            if (HEADING_CHECK) headingCheck = new HeadingCheck(hardwareMap);
            PinpointGuard pinpoint = PinpointGuard.of(driveFollower);
            LoopStats loop = new LoopStats();
            log = MatchLog.start("TeleOp", poseStorage.getAlliance());
            lastBack = gamepad1.back;
            while (opModeIsActive()) {
                loop.tick();

                // reset position: robot sitting in our park/flower corner, intake facing the hives
                if (gamepad1.back && !lastBack) {
                    holdHeading = Double.NaN;
                    TagMemory.forget(); // what it remembered was from the old position
                    log.event("position reset (Back)");
                    boolean blue = poseStorage.getAlliance() == PoseStorage.Alliance.BLUE;
                    driveFollower.setPose(blue
                            ? new Pose(BLUE_CORNER_X, BLUE_CORNER_Y, Math.toRadians(BLUE_CORNER_HEADING_DEG))
                            : new Pose(RED_CORNER_X, RED_CORNER_Y, Math.toRadians(RED_CORNER_HEADING_DEG)));
                }
                lastBack = gamepad1.back;

                // where are we on the field
                driveFollower.update();
                Pose pose = driveFollower.pose();
                boolean lost = pinpoint.isLost(); // no position: plain robot-centric sticks, no aim, no hold
                if (!lost && !isStopRequested()) poseStorage.saveFromTeleOp(pose.x(), pose.y(), pose.heading());
                if (headingCheck != null) headingCheck.update(pose.x(), pose.y(), pose.heading());

                // aim: which CELL, which heading to face it
                if (useVision) {
                    robot.vision.update();
                    if (Vision.AIM_AT_UP_CELL) {
                        robot.aim.setSideOverride(robot.vision.isRaisedCellOnHighY(poseStorage.getAlliance()));
                    }
                    if (Vision.FIX_DRIFT) {
                        Velocity v = driveFollower.velocity();
                        double[] fix = robot.vision.driftFix(tagMemory, pose, Math.hypot(v.vx, v.vy), Math.toDegrees(v.omega));
                        if (fix != null) driveFollower.setPose(new Pose(pose.x() + fix[0], pose.y() + fix[1], pose.heading()));
                    }
                }
                robot.aim.update(pose.x(), pose.y(), pose.heading());

                // shooter / intake / gate / hood / flower mech
                driveProcesses.update(lost);

                // flywheel PID: drives the flywheel toward the target RPM DriveProcesses just set
                robot.shooter.calculateShooterPID();
                robot.lights.show(robot.intake.isFull(), robot.shooter.getTargetRPM() > 0, robot.shooter.isReady());

                // drive: holding aim replaces the right stick with the aim turn
                double vertical = gamepad1.left_stick_y;
                double strafe = gamepad1.left_stick_x;
                double turn;
                if (Math.abs(vertical) > STICK_DEADBAND || Math.abs(strafe) > STICK_DEADBAND) moveTimer.reset();
                if (driveProcesses.isAiming() && !lost) {
                    turn = robot.aim.getTurnPower();
                    holdHeading = Double.NaN;
                } else if (Math.abs(gamepad1.right_stick_x) > STICK_DEADBAND) {
                    turn = gamepad1.right_stick_x;
                    holdHeading = Double.NaN;
                    turnTimer.reset();
                } else if (!HEADING_HOLD || lost || turnTimer.seconds() < HOLD_SETTLE_SEC) {
                    turn = 0; // let the robot stop turning before locking the heading
                    holdHeading = Double.NaN;
                } else {
                    if (Double.isNaN(holdHeading)) holdHeading = pose.heading();
                    double errDeg = Math.toDegrees(Math.atan2(Math.sin(holdHeading - pose.heading()),
                            Math.cos(holdHeading - pose.heading())));
                    // + turn = clockwise, + error = needs counterclockwise, + omega = turning counterclockwise
                    double left = HOLD_KP * errDeg - HOLD_KD * Math.toDegrees(driveFollower.velocity().omega);
                    turn = moveTimer.seconds() < HOLD_AFTER_SEC ? -Math.max(-HOLD_MAX, Math.min(HOLD_MAX, left)) : 0;
                }
                if (gamepad1.y && !lastY) fieldCentric = !fieldCentric;
                lastY = gamepad1.y;
                if (fieldCentric && !lost) {
                    robot.drivetrain.fieldDriveUpdate(vertical, turn, strafe, pose.heading(), poseStorage.getAlliance());
                } else {
                    robot.drivetrain.updateDriveMotorPowers(vertical, turn, strafe);
                }

                log.record(robot, driveFollower, gamepad1);

                // Telemetry + dashboard are slow to build and send, so only every LoopStats.REPORT_MS.
                // Everything above still runs every loop.
                if (!loop.every(LoopStats.REPORT_MS)) continue;

                // FTC Dashboard: field view + graphs (one packet per report so the field doesn't flicker)
                TelemetryPacket packet = DashboardField.newPacket();
                DashboardField.draw(packet.fieldOverlay(), pose.x(), pose.y(), pose.heading(), robot.aim);
                packet.put("rpm", robot.shooter.getLastRPM());
                packet.put("target rpm", robot.shooter.getTargetRPM());
                packet.put("flywheel power", robot.shooter.getLastPower());
                packet.put("battery V", robot.shooter.getBatteryVoltage());
                packet.put("aim error deg", robot.aim.getErrorDeg());
                packet.put("aim turn rate deg/s", robot.aim.getTurnRateDegPerSec());
                packet.put("aim on target", robot.aim.isOnTarget());
                packet.put("distance to target", robot.aim.getDistanceToTarget());
                packet.put("hood pos", robot.turretHood.getTargetPos());
                packet.put("x", pose.x());
                packet.put("y", pose.y());
                packet.put("heading deg", Math.toDegrees(pose.heading()));
                double[] motion = robot.drivetrain.getMotion();
                packet.put("stick forward", -gamepad1.left_stick_y);
                packet.put("stick right", gamepad1.left_stick_x);
                packet.put("stick turn right", gamepad1.right_stick_x);
                packet.put("robot forward", motion[0]);
                packet.put("robot right", motion[1]);
                packet.put("robot turn right", motion[2]);
                // "(A)" puts them on one graph on the setup page ("Just watch the robot")
                packet.put("left front (A)", robot.drivetrain.getAmps(0));
                packet.put("left back (A)", robot.drivetrain.getAmps(1));
                packet.put("right front (A)", robot.drivetrain.getAmps(2));
                packet.put("right back (A)", robot.drivetrain.getAmps(3));
                packet.put("loop ms", loop.lastMs());
                packet.put("loop ms avg", loop.avgMs());
                packet.put("loop ms max", loop.maxMs());
                dashboard.sendTelemetryPacket(packet);

                // anything not tuned yet is switched off (RobotContainer/Tuned)
                telemetry.addData("NOT TUNED (off)", "%s%s%s%s",
                        Tuned.HOOD ? "" : "hood ", Tuned.GATE ? "" : "gate ",
                        Tuned.MATCH_LOADER ? "" : "flower ", Tuned.FLYWHEEL ? "" : "flywheel");
                telemetry.addData("loop", loop.summary());
                telemetry.addData("alliance", poseStorage.getAlliance());
                telemetry.addData("drive", fieldCentric && !lost ? "FIELD-centric (Y)" : "robot-centric (Y)");
                telemetry.addData("sticks", directions(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x));
                telemetry.addData("robot goes", directions(motion[0], motion[1], motion[2]));
                telemetry.addData("robot thinks it's facing", lost ? "unknown" : facing(pose.heading()));
                telemetry.addData("position", "%.1f, %.1f, %.1f deg",
                        pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                telemetry.addData("aim", "%s  error %.1f deg  trim %.0f",
                        lost ? "NO POSITION" : driveProcesses.isAiming() ? (robot.aim.isOnTarget() ? "LOCKED" : "turning") : "off",
                        robot.aim.getErrorDeg(), robot.aim.getTrimDeg());
                telemetry.addData("target CELL", "%s, %s-y half (%s), aim %.0f deg, %.0f in away",
                        poseStorage.getAlliance(), robot.aim.isOnHighSide() ? "high" : "low",
                        robot.aim.isSideFromVision() ? "limelight" : "field side",
                        Math.toDegrees(robot.aim.getAimHeading()), robot.aim.getDistanceToTarget());
                if (useVision) telemetry.addData("limelight", robot.vision.status());
                if (Vision.FIX_DRIFT) telemetry.addData("tag drift fix", "%d fixes, last %.1f in, %d tags known",
                        tagMemory.fixes(), tagMemory.lastOffIn(), TagMemory.remembered());
                if (lost) telemetry.addData("PINPOINT NOT READING", "no aim, robot-centric sticks. Check its cable");
                else if (pinpoint.getBadReads() > 0) telemetry.addData("pinpoint", "%d bad reads covered. If the heading "
                        + "drifts: corner + Back", pinpoint.getBadReads());
                telemetry.addData("shot speed", "%d rpm (dpad up/down = +/-50)", driveProcesses.getShotRpm());
                if (robot.shooter.isFeeding()) telemetry.addData("shots this volley", robot.shooter.shots.count());
                if (robot.shooter.isSensorLost()) telemetry.addData("FLYWHEEL SPEED NOT READING",
                        "check the encoder cable. Shooting on guessed power");
                telemetry.addData("rpm / target", "%.0f / %d", robot.shooter.getLastRPM(), robot.shooter.getTargetRPM());
                telemetry.addData("hood pos", robot.turretHood.getTargetPos());
                telemetry.addData("flower mech", robot.matchLoader.isDeployed() ? "DEPLOYED" : "stowed");
                telemetry.addData("wheel power lf/lb/rf/rb", "%.2f %.2f %.2f %.2f",
                        robot.drivetrain.getLFMotorPower(), robot.drivetrain.getLBMotorPower(),
                        robot.drivetrain.getRFMotorPower(), robot.drivetrain.getRBMotorPower());
                telemetry.addData("wheel amps lf/lb/rf/rb", "%.1f %.1f %.1f %.1f", robot.drivetrain.getAmps(0),
                        robot.drivetrain.getAmps(1), robot.drivetrain.getAmps(2), robot.drivetrain.getAmps(3));
                telemetry.addData("gp1", controllerLine(gamepad1));
                telemetry.update();
            }
        } finally {
            robot.stop();
            if (headingCheck != null) headingCheck.close();
            if (log != null) log.close();
        }
    }

    /** "forward 0.58, turn left 0.20". On the robot, "forward" is out the front, whichever way it faces. */
    private static String directions(double forward, double right, double turnRight) {
        String s = word(forward, "forward", "back") + word(right, "right", "left") + word(turnRight, "turn right", "turn left");
        return s.isEmpty() ? "none" : s.substring(2);
    }

    private static String word(double v, String plus, String minus) {
        return Math.abs(v) < STICK_DEADBAND ? "" : String.format(Locale.US, ", %s %.2f", v > 0 ? plus : minus, Math.abs(v));
    }

    /** Field-centric turns the sticks by this much, so if it's wrong the robot drives the wrong way. */
    private String facing(double headingRad) {
        double off = Drivetrain.turnedFromDriver(headingRad, poseStorage.getAlliance());
        return Math.abs(off) < 10 ? "away from you" : String.format(Locale.US, "%.0f deg %s of away from you", Math.abs(off), off > 0 ? "left" : "right");
    }

    private String controllerLine(Gamepad pad) {
        String typeName = pad.type == null ? "UNKNOWN" : pad.type.name();
        if (typeName.equals("UNKNOWN") || typeName.equals("LOGITECH_DUAL_ACTION")) {
            return typeName + " MODE LIGHT MUST BE X";
        }
        return typeName;
    }
}
