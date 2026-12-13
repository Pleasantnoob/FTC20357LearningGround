package teamcode.OpModes.Auto.FixedShooter.Base;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import teamcode.ComplexMath.ShotRegression;
import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.RobotContainer.Robot;
import teamcode.RobotContainer.SubsystemCommands;
import teamcode.Subsystems.HeadingAim;
import teamcode.Utility.DashboardField;
import teamcode.pedro.Constants;

/**
 * Simple safe auto: drive to a shoot spot (arriving already facing our CELL), shoot the
 * preloads, then park. Subclasses only give the alliance and the poses.
 * Mechanisms not marked tuned in Tuned.java do nothing, so it's safe to run early.
 */
@Config
public abstract class ShootParkAuto extends LinearOpMode {
    /** Longest wait for the flywheel to reach speed before firing anyway. */
    public static double READY_TIMEOUT_MS = 2000;
    /** How long the gate stays open for the preloads. */
    public static double VOLLEY_MS = 1500;
    public static double RPM_TOLERANCE = 60; // wider than one 43 rpm encoder step

    protected abstract PoseStorage.Alliance alliance();
    protected abstract Pose startPose();
    /** Where to shoot from. The heading here is ignored: the robot faces our CELL. */
    protected abstract Pose shootSpot();
    protected abstract Pose park();
    /** Optional curve control point for the park path (null = straight line). */
    protected Pose parkControl() { return null; }

    private Follower follower;
    private Robot robot;
    private SubsystemCommands commands;
    private boolean spinning = false;

    /** Heading (radians) that faces our CELL from (x, y). */
    private static double aimFrom(double x, double y) {
        HeadingAim a = new HeadingAim();
        a.update(x, y, 0);
        return a.getAimHeading();
    }

    private boolean atSpeed() {
        int target = robot.shooter.getTargetRPM();
        return target > 0 && Math.abs(target - robot.shooter.getRPM()) < RPM_TOLERANCE;
    }

    private Command autoRoutine() {
        Pose s = shootSpot();
        Pose shoot = new Pose(s.x(), s.y(), aimFrom(s.x(), s.y()));
        boolean shootFromStart = Math.hypot(s.x() - startPose().x(), s.y() - startPose().y()) < 1;
        Path toShoot = shootFromStart ? null : Paths.line(startPose(), shoot).linear(startPose(), shoot);
        Pose parkPose = park();
        Path toPark = parkControl() == null
                ? Paths.line(shoot, parkPose).linear(shoot, parkPose)
                : Paths.curve(shoot, parkControl(), parkPose).linear(shoot, parkPose);

        return sequential(
                instant(() -> spinning = true),
                toShoot == null ? instant(() -> { }) : follow(follower, toShoot),
                commands.faceTarget(follower),
                race(waitUntil(this::atSpeed), waitMs(READY_TIMEOUT_MS)),
                instant(() -> { robot.turretGate.moveGateToOpenPos(); robot.intake.feed(); }),
                waitMs(VOLLEY_MS),
                instant(() -> {
                    robot.turretGate.moveGateToClosePos();
                    robot.intake.stop();
                    spinning = false;
                }),
                follow(follower, toPark)
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap);
        commands = new SubsystemCommands(hardwareMap, robot);
        try {
            PoseStorage poseStorage = new PoseStorage();
            poseStorage.setAlliance(alliance()); // before autoRoutine(): the aim uses it
            follower.setPose(startPose());
            Scheduler.schedule(autoRoutine());

            telemetry.addLine(alliance() + " shoot + park ready");
            telemetry.update();
            waitForStart();
            robot.start(); // turret lock: nothing moves before START

            while (opModeIsActive()) {
                follower.update();
                Pose pose = follower.pose();
                double x = pose.x(), y = pose.y(), h = pose.heading();
                poseStorage.savePoseToStorage(x, y, h);

                robot.aim.update(x, y, h);
                double d = robot.aim.getDistanceToTarget();
                robot.shooter.setBaseTargetRPM(spinning ? (int) Math.round(ShotRegression.rpmFor(d)) : 0);
                robot.shooter.calculateShooterPID();
                robot.turretHood.setBase(ShotRegression.hoodFor(d));
                robot.turretHood.hold();
                Scheduler.execute();
                DashboardField.send(x, y, h, robot.aim);

                telemetry.addData("pose", "%.1f, %.1f, %.0f deg", x, y, Math.toDegrees(h));
                telemetry.addData("aim error", "%.1f deg", robot.aim.getErrorDeg());
                telemetry.addData("rpm / target", "%.0f / %d", robot.shooter.getLastRPM(), robot.shooter.getTargetRPM());
                telemetry.update();
            }
        } finally {
            robot.stop();
        }
    }
}
