package teamcode.OpModes.Auto.Garden;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.RobotContainer.Robot;
import teamcode.RobotMap;
import teamcode.Utility.DashboardField;
import teamcode.Utility.DataLog;
import teamcode.Utility.Field;
import teamcode.Utility.LoopStats;
import teamcode.Utility.PinpointGuard;
import teamcode.pedro.Constants;

/**
 * Garden side auto, up to 4 volleys of 4:
 *   1. preload              2. garden pollen          (both into the CELL that starts up)
 *   3. flower on our wall   4. flower on the far wall (both into the other CELL, after the tip)
 * then parks in our loading zone. Red starts against the audience wall, blue against the far wall,
 * shooter facing the hives. In INIT, dpad up / down picks how many volleys (VOLLEYS).
 *
 * It keeps an eye on the clock: a trip that wouldn't leave time to park is skipped.
 *
 * Poses are written for RED; blue is the same path rotated 180 deg. Timing and spacing were checked
 * with tools/sim (the real code, a pretend robot). NOT RUN ON THE ROBOT YET. Guesses to check there:
 * where it shoots from, SHOT_RPM, and FLOWER_REACH_IN / FLOWER_SEC for the flower pickup.
 */
@Config
public abstract class GardenAuto extends LinearOpMode {
    /** Volleys to try, 1 to 4. Use 2 until the flower pickup works. */
    public static int VOLLEYS = 4;
    /** Every shot is from the same distance, so one speed does them all. */
    public static int SHOT_RPM = 3350;
    /** Center of the robot to the CELL opening, along the floor (in). */
    public static double SHOT_DISTANCE_IN = 30;

    /** Give up waiting for the wheel or the aim after this and shoot anyway. */
    public static double SPIN_UP_MAX_SEC = 2.0, AIM_MAX_SEC = 0.7;
    /** A volley ends when 4 have been counted, or after this. The best real 4 took 1.85 s. */
    public static double VOLLEY_MAX_SEC = 2.0;
    /** Keep feeding this long after the 4th, so it's really gone. */
    public static double VOLLEY_TAIL_SEC = 0.15;

    /** How far the front of the intake stops from the wall at a flower (in). */
    public static double FLOWER_REACH_IN = 4;
    public static double FLOWER_SEC = 1.0;

    /** Stop everything and be parked by this time. */
    public static double AUTO_SEC = 30;
    /** Time each step needs from the shooting spot, from tools/sim plus some spare. */
    public static double PARK_NEEDS_SEC = 2.5, FLOWER_TRIP_NEEDS_SEC = 7.0;
    /** A path that isn't done by then is stuck on something: move on. */
    public static double PATH_MAX_SEC = 5;

    protected abstract boolean isBlue();

    private Robot robot;
    private Follower follower;
    private DataLog log;
    private String doing = "";
    private final PoseStorage poseStorage = new PoseStorage();
    private final ElapsedTime clock = new ElapsedTime();
    private final LoopStats loops = new LoopStats();
    private Pose at = Pose.zero();

    // ---------------- Where things are (red) ----------------

    static final double WALL_GAP = 0.4;
    static final double START_X = 54;

    /** Spot that is SHOT_DISTANCE_IN from the red CELL opening on that side, facing it. */
    static Pose shootFrom(boolean farCell, double degreesOffCenter) {
        double cellX = Field.RED_HIVE_X, cellY = farCell ? Field.HIGH_CELL_Y : Field.LOW_CELL_Y;
        double a = Math.toRadians((farCell ? 90 : -90) - (farCell ? -degreesOffCenter : degreesOffCenter));
        double x = cellX + SHOT_DISTANCE_IN * Math.cos(a), y = cellY + SHOT_DISTANCE_IN * Math.sin(a);
        return new Pose(x, y, Math.atan2(cellY - y, cellX - x));
    }

    private static Pose deg(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    // ---------------- The routine ----------------

    private void routine() {
        int volleys = Math.max(1, Math.min(4, VOLLEYS));
        Pose start = deg(START_X, RobotMap.BACK_IN + WALL_GAP, 90);
        Pose low1 = shootFrom(false, 0), low2 = shootFrom(false, 28), high = shootFrom(true, 28);

        // 1. preload
        robot.shooter.setBaseTargetRPM(SHOT_RPM);
        drive("to shoot", line(start, low1));
        shoot("preload");

        // 2. sweep the garden along the audience wall
        Pose last = low1;
        if (volleys >= 2) {
            double y = RobotMap.HALF_WIDTH_IN + WALL_GAP;
            Pose in = deg(38, y + 3, 180), end = deg(RobotMap.FRONT_IN + 1.5, y, 180);
            drive("to garden", line(low1, in));
            robot.intake.frontOnly();
            drive("garden", line(in, end));
            drive("back to shoot", line(end, low2));
            shoot("garden");
            last = low2;
        }

        // 3. flower on our wall. From here on we shoot at the other CELL, which is up after the tip.
        double reach = RobotMap.FRONT_IN + FLOWER_REACH_IN;
        if (volleys >= 3 && timeFor(FLOWER_TRIP_NEEDS_SEC)) {
            Pose flower = deg(reach, Field.FLOWER_RED_WALL_Y, 180);
            robot.matchLoader.deploy();
            drive("to flower 1", curve(last, deg(34, Field.FLOWER_RED_WALL_Y, 180), flower));
            pickFlower();
            drive("around to shoot", curve(flower, deg(27, 88, 0), high));
            shoot("flower 1");
            last = high;
        }

        // 4. flower on the far wall, right behind this shooting spot
        if (volleys >= 4 && last == high && timeFor(FLOWER_TRIP_NEEDS_SEC)) {
            Pose flower = deg(Field.FLOWER_FAR_X, Field.SIZE - reach, 90);
            robot.matchLoader.deploy();
            drive("to flower 2", line(high, flower));
            pickFlower();
            drive("back to shoot", line(flower, high));
            shoot("flower 2");
        }

        robot.shooter.setBaseTargetRPM(0);
        robot.matchLoader.stow();
        Pose park = deg(RobotMap.FRONT_IN + 3, (Field.RED_LOADING_Y_MIN + Field.RED_LOADING_Y_MAX) / 2, 180);
        drive("park", last == high ? line(high, park) : curve(last, deg(24, 60, 0), park));
    }

    /** False after Stop, or when the Pinpoint quits: then we don't know where we are, so nothing drives. */
    private boolean going() { return opModeIsActive() && !PinpointGuard.of(follower).isLost(); }

    private boolean timeFor(double sec) { return clock.seconds() + sec + PARK_NEEDS_SEC < AUTO_SEC; }

    // ---------------- Steps ----------------

    /** Red to blue: rotate 180 deg about the field center. */
    private Pose ours(Pose red) {
        return isBlue() ? new Pose(Field.rotX(red.x()), Field.rotY(red.y()), red.heading() + Math.PI) : red;
    }

    private Path line(Pose a, Pose b) { return Paths.line(ours(a), ours(b)).linear(ours(a), ours(b)); }

    private Path curve(Pose a, Pose control, Pose b) {
        return Paths.curve(ours(a), ours(control), ours(b)).linear(ours(a), ours(b));
    }

    /** Follows a path to its end (it then holds that spot). */
    private void drive(String name, Path path) {
        if (!going()) return;
        doing = name;
        ElapsedTime t = new ElapsedTime();
        follower.follow(path);
        do tick(); while (going() && follower.isBusy() && t.seconds() < PATH_MAX_SEC);
    }

    /** Waits until it faces the CELL and the wheel is at speed, then feeds until 4 have gone. */
    private void shoot(String name) {
        if (!going()) return;
        doing = "shoot " + name;
        robot.matchLoader.stow();
        robot.intake.stop();
        ElapsedTime t = new ElapsedTime();
        while (going() && (!robot.aim.isOnTarget() && t.seconds() < AIM_MAX_SEC
                || !robot.shooter.isReady() && t.seconds() < SPIN_UP_MAX_SEC)) tick();
        t.reset();
        robot.shooter.setFeeding(true);
        robot.turretGate.moveGateToOpenPos();
        while (going() && robot.shooter.shots.count() < 4 && t.seconds() < VOLLEY_MAX_SEC) {
            robot.intake.feed();
            tick();
        }
        t.reset();
        while (going() && t.seconds() < VOLLEY_TAIL_SEC) tick();
        robot.shooter.setFeeding(false);
        robot.turretGate.moveGateToClosePos();
        robot.intake.stop();
    }

    private void pickFlower() {
        doing = "flower pickup";
        robot.intake.frontOnly();
        ElapsedTime t = new ElapsedTime();
        while (going() && t.seconds() < FLOWER_SEC) tick();
    }

    /** Everything that has to happen every loop, whatever step it's on. */
    private void tick() {
        follower.update();
        if (isStopRequested()) return; // the read after Stop is 0, 0, 0
        at = follower.pose();
        poseStorage.savePoseToStorage(at.x(), at.y(), at.heading());
        robot.aim.update(at.x(), at.y(), at.heading());
        robot.shooter.calculateShooterPID();
        robot.lights.teamColors(clock.seconds());
        log.start().add(at.x()).add(at.y()).add(Math.toDegrees(at.heading())).add(doing)
                .add(robot.shooter.getLastRPM()).add(robot.shooter.shots.count()).end();
        if (!loops.every(LoopStats.REPORT_MS)) return; // telemetry is slow to build
        DashboardField.send(at.x(), at.y(), at.heading(), robot.aim);
        telemetry.addData("step", "%s  (%.1f s)", doing, clock.seconds());
        telemetry.addData("position", "%.1f, %.1f, %.0f deg", at.x(), at.y(), Math.toDegrees(at.heading()));
        telemetry.addData("flywheel", "%.0f / %d rpm", robot.shooter.getLastRPM(), robot.shooter.getTargetRPM());
        telemetry.update();
    }

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap); // turret locks at START
        try {
            follower = Constants.create(hardwareMap);
            poseStorage.setAlliance(isBlue() ? PoseStorage.Alliance.BLUE : PoseStorage.Alliance.RED);
            follower.setPose(ours(deg(START_X, RobotMap.BACK_IN + WALL_GAP, 90)));
            boolean up = false, down = false;
            while (opModeInInit()) {
                if (gamepad1.dpad_up && !up) VOLLEYS = Math.min(4, VOLLEYS + 1);
                if (gamepad1.dpad_down && !down) VOLLEYS = Math.max(1, VOLLEYS - 1);
                up = gamepad1.dpad_up;
                down = gamepad1.dpad_down;
                follower.update();
                at = follower.pose();
                robot.aim.update(at.x(), at.y(), at.heading());
                DashboardField.send(at.x(), at.y(), at.heading(), robot.aim);
                telemetry.addData(isBlue() ? "BLUE garden" : "RED garden", "%d volleys (dpad up / down)", VOLLEYS);
                telemetry.addData("position now", "%.1f, %.1f, %.0f deg", at.x(), at.y(), Math.toDegrees(at.heading()));
                telemetry.update();
                sleep(20);
            }
            if (!opModeIsActive()) return;

            log = new DataLog(getClass().getSimpleName(), "x", "y", "heading_deg", "step", "rpm", "shots");
            clock.reset();
            robot.start(); // turret lock: nothing moves before START
            routine();
            follower.stop();
            robot.intake.stop();
            doing = PinpointGuard.of(follower).isLost() ? "STOPPED: Pinpoint not reading" : "done";
            while (opModeIsActive()) tick();
        } finally {
            if (log != null) log.close();
            robot.stop();
        }
    }
}
