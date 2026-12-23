package teamcode.OpModes.Auto.Park;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.RobotContainer.Robot;
import teamcode.Utility.DashboardField;
import teamcode.Utility.Field;
import teamcode.Utility.LoopStats;
import teamcode.Utility.MatchLog;
import teamcode.Utility.PinpointGuard;
import teamcode.pedro.Constants;

/**
 * Short Pedro park: one straight line from the start spot to the park spot, holding the start
 * heading the whole way. The end pose is saved for TeleOp.
 *
 * Poses are written for RED (from the visualizer .pp files). Blue versions return true from
 * isBlue() and get the same path rotated 180 deg about the field center
 * (x -> 141.5 - x, y -> 141.5 - y, heading + 180), like the other autos.
 *
 * The robot doesn't move in INIT: the path starts at START (Ivy starts a command as soon as it's
 * scheduled, so it isn't scheduled before then). At the end of the path the motors stop instead
 * of holding the spot, and they also stop after MAX_DRIVE_SEC.
 */
@Config
public abstract class PathParkAuto extends LinearOpMode {
    /** Safety: stop driving after this long even if the path hasn't finished. */
    public static double MAX_DRIVE_SEC = 4.0;

    /** Red start pose: x, y in inches, heading in degrees. */
    protected abstract double[] redStart();
    /** Red park spot: x, y in inches (heading stays the start heading). */
    protected abstract double[] redPark();
    protected abstract boolean isBlue();

    private Pose pose(double x, double y, double headingDeg) {
        if (isBlue()) return new Pose(Field.rotX(x), Field.rotY(y), Math.toRadians(headingDeg + 180));
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        Robot robot = new Robot(hardwareMap); // turret locks at START
        MatchLog log = null;
        try {
            Follower follower = Constants.create(hardwareMap);
            PoseStorage poseStorage = new PoseStorage();
            poseStorage.setAlliance(isBlue() ? PoseStorage.Alliance.BLUE : PoseStorage.Alliance.RED);

            double[] s = redStart();
            double[] p = redPark();
            Pose start = pose(s[0], s[1], s[2]);
            Pose park = pose(p[0], p[1], s[2]);
            follower.setPose(start);
            follower.holdEnd.set(false); // stop at the park spot instead of holding it

            while (opModeInInit()) {
                follower.update();
                Pose now = follower.pose();
                robot.aim.update(now.x(), now.y(), now.heading());
                DashboardField.send(now.x(), now.y(), now.heading(), robot.aim);
                telemetry.addData(getClass().getSimpleName(), "start %.1f, %.1f, %.0f deg -> park %.1f, %.1f",
                        start.x(), start.y(), Math.toDegrees(start.heading()), park.x(), park.y());
                MatchLog.initToggle(gamepad1, telemetry);
                telemetry.addData("position now", "%.1f, %.1f, %.0f deg", now.x(), now.y(), Math.toDegrees(now.heading()));
                telemetry.update();
                sleep(20);
            }

            if (!opModeIsActive()) return;
            robot.start(); // turret lock: nothing moves before START
            log = MatchLog.start(getClass().getSimpleName(), poseStorage.getAlliance());
            log.event("step drive");
            LoopStats loops = new LoopStats();
            Scheduler.schedule(follow(follower, Paths.line(start, park).constant(start)));
            ElapsedTime timer = new ElapsedTime();
            boolean driving = true;

            while (opModeIsActive()) {
                boolean lost = PinpointGuard.of(follower).isLost();
                if (driving && (timer.seconds() > MAX_DRIVE_SEC || follower.idle() || lost)) {
                    Scheduler.reset();
                    follower.stop();
                    driving = false;
                    log.event(lost ? "step STOPPED: Pinpoint not reading" : "step stopped");
                }
                follower.update();
                if (driving) Scheduler.execute();
                robot.lights.teamColors(timer.seconds());
                Pose now = follower.pose();
                poseStorage.savePoseToStorage(now.x(), now.y(), now.heading());
                robot.aim.update(now.x(), now.y(), now.heading());
                log.record(robot, follower, gamepad1);
                if (!loops.every(LoopStats.REPORT_MS)) continue; // telemetry is slow to build
                DashboardField.send(now.x(), now.y(), now.heading(), robot.aim);
                telemetry.addData("position", "%.1f, %.1f, %.0f deg (saved for TeleOp)",
                        now.x(), now.y(), Math.toDegrees(now.heading()));
                telemetry.addData("drive", driving ? "following path" : "stopped (path done or time limit)");
                telemetry.update();
            }
        } finally {
            robot.stop();
            if (log != null) log.close();
        }
    }
}
