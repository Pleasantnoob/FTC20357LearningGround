package teamcode.OpModes.Auto;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.OpModes.TeleOp.MainDrive;
import teamcode.RobotContainer.Robot;
import teamcode.Utility.DashboardField;
import teamcode.Utility.LoopStats;
import teamcode.Utility.MatchLog;
import teamcode.pedro.Constants;

/**
 * Timed park: drives open loop (no paths, so Pedro's path tuning doesn't matter). Waits
 * START_DELAY_SEC, drives at the set powers for DRIVE_SEC, then stops.
 *
 * Position: the Pinpoint is still read the whole time (through Pedro's follower, which only
 * tracks position here). The robot starts at MainDrive's reset spot for the alliance picked in
 * init (X = blue, B = red), and the end position is saved to PoseStorage, so MainDrive starts
 * from where this auto ended. Place the robot on that reset spot before init.
 *
 * Tune in FTC Dashboard under "TimedParkAuto" (or edit the numbers here):
 *   FORWARD_POWER  + = forward, - = backward (0..1)
 *   STRAFE_POWER   + = right,   - = left     (0..1)
 *   DRIVE_SEC      how long to drive
 * From that spot the loading zone is on the robot's left (both alliances), so it slides left.
 * Straight ahead is the hive frame. Not tried on the robot: check how far it goes.
 */
@Config
@Autonomous(name = "Timed Park", group = "Timed")
public class TimedParkAuto extends LinearOpMode {
    public static double START_DELAY_SEC = 0;
    public static double FORWARD_POWER = 0;
    public static double STRAFE_POWER = -0.4;
    public static double DRIVE_SEC = 0.8;

    private final PoseStorage poseStorage = new PoseStorage();
    private final LoopStats loops = new LoopStats(), draws = new LoopStats();
    private MatchLog log;

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap); // turret locks at START
        try {
            Follower follower = Constants.create(hardwareMap);
            poseStorage.setAlliance(PoseStorage.Alliance.RED);
            follower.setPose(startPose());

            PoseStorage.Alliance shown = PoseStorage.Alliance.RED;
            while (opModeInInit()) {
                if (gamepad1.x) poseStorage.setAlliance(PoseStorage.Alliance.BLUE);
                if (gamepad1.b) poseStorage.setAlliance(PoseStorage.Alliance.RED);
                if (poseStorage.getAlliance() != shown) {
                    follower.setPose(startPose());
                    shown = poseStorage.getAlliance();
                }
                track(follower, robot);
                Pose s = startPose();
                telemetry.addData("ALLIANCE", "%s   (X = blue, B = red)", poseStorage.getAlliance());
                MatchLog.initToggle(gamepad1, telemetry);
                telemetry.addData("start spot", "%.1f, %.1f, %.0f deg (MainDrive reset spot)",
                        s.x(), s.y(), Math.toDegrees(s.heading()));
                telemetry.addData("plan", "wait %.1f s, then forward %.2f / strafe %.2f for %.1f s",
                        START_DELAY_SEC, FORWARD_POWER, STRAFE_POWER, DRIVE_SEC);
                telemetry.update();
                sleep(20);
            }

            robot.start(); // turret lock: nothing moves before START
            log = MatchLog.start("TimedPark", poseStorage.getAlliance());
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && timer.seconds() < START_DELAY_SEC) {
                track(follower, robot);
            }

            timer.reset();
            log.event("step drive");
            while (opModeIsActive() && timer.seconds() < DRIVE_SEC) {
                // Drivetrain takes stick values: vertical is negative for forward, strafe positive for right.
                robot.drivetrain.updateDriveMotorPowers(-FORWARD_POWER, 0, STRAFE_POWER);
                track(follower, robot);
                telemetry.addData("driving", "%.1f / %.1f s", timer.seconds(), DRIVE_SEC);
                if (loops.every(LoopStats.REPORT_MS)) telemetry.update(); // slow to build
            }
            robot.drivetrain.updateDriveMotorPowers(0, 0, 0);
            log.event("step stopped");

            while (opModeIsActive()) {
                Pose p = track(follower, robot);
                if (!loops.every(LoopStats.REPORT_MS)) continue;
                telemetry.addData("Parked at", "%.1f, %.1f, %.1f deg (saved for TeleOp)",
                        p.x(), p.y(), Math.toDegrees(p.heading()));
                telemetry.update();
            }
        } finally {
            robot.stop();
            if (log != null) log.close();
        }
    }

    /** Reads the Pinpoint, saves the pose for TeleOp and draws it on the dashboard field. */
    private Pose track(Follower follower, Robot robot) {
        follower.update();
        Pose p = follower.pose();
        poseStorage.savePoseToStorage(p.x(), p.y(), p.heading());
        robot.aim.update(p.x(), p.y(), p.heading());
        if (log != null) log.record(robot, follower, gamepad1);
        if (draws.every(LoopStats.REPORT_MS)) DashboardField.send(p.x(), p.y(), p.heading(), robot.aim);
        return p;
    }

    private Pose startPose() {
        return poseStorage.getAlliance() == PoseStorage.Alliance.BLUE
                ? new Pose(MainDrive.BLUE_RESET_X, MainDrive.BLUE_RESET_Y, Math.toRadians(MainDrive.BLUE_RESET_HEADING_DEG))
                : new Pose(MainDrive.RED_RESET_X, MainDrive.RED_RESET_Y, Math.toRadians(MainDrive.RED_RESET_HEADING_DEG));
    }
}
