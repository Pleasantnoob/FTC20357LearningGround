package teamcode.RobotContainer;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Gamepad;

import teamcode.ComplexMath.ShotRegression;

/**
 * ONE CONTROLLER (gamepad 1) - everything for a match
 *   Left stick ........ drive / strafe        Right stick X ... turn
 *   Left bumper ....... AIM (hold): the robot turns to face our CELL and the flywheel spins up.
 *                       You can still drive with the left stick. Rumbles once when locked on.
 *   Left trigger ...... SHOOT (hold): spins up, then both rollers feed once it's at speed and keep
 *                       feeding until you let go. With LB held too it also waits to be on the angle
 *                       (AIM_MAX_SEC at most). LT alone never waits for the aim.
 *   Right trigger ..... COLLECT (hold): front roller only (RT_RUNS_BOTH = true for both)
 *   B (hold) .......... back (transfer) roller only
 *   Right bumper ...... eject, both rollers out. Wins over everything else.
 *                       (with Tuned.INTAKE_FULL_STOP on, collecting stops by itself at 4 balls and
 *                        the controller rumbles; shooting or ejecting clears it)
 *   A ................. flower mech (match loader) deploy / stow
 *   Y ................. field-centric <-> robot-centric drive
 *   Dpad up / down .... shot speed +50 / -50 rpm. Starts at DEFAULT_RPM; once ShotRegression has
 *                       numbers it's added on top of the speed for this distance.
 *   Left stick press .. reset aim trim, hood and shot speed
 *   Back / Share ...... reset robot position (robot in our park/flower corner, intake to the hives)
 *   Before START only:  X = BLUE alliance, B = RED alliance
 *
 * Aiming, field-centric and the position reset are handled in MainDrive; this class runs the
 * shooter, gate, intake, hood and flower mech.
 */
@Config
public class DriveProcesses {
    /** Shot speed until ShotRegression is filled in. */
    public static int DEFAULT_RPM = 3350;
    /** false = right trigger runs only the front roller, so pollen isn't pushed at the flywheel (no gate yet). */
    public static boolean RT_RUNS_BOTH = false;

    /** LB + LT: once the wheel is ready, wait this long at most for the aim, then shoot anyway. */
    public static double AIM_MAX_SEC = 0.7;

    private static final int RPM_STEP = 50, MIN_RPM = 1000, MAX_RPM = 5000;
    private static final double TRIGGER_THRESHOLD = 0.1;

    private final Gamepad gamepad1;
    private final Robot robot;

    private int trimRpm = 0;
    private boolean feeding = false; // the volley started; keep going while the trigger is held
    private long readySinceNs = 0;   // trigger held and wheel ready since then, waiting for the aim
    private boolean wasFull = false, wasLocked = false;

    // previous button states for press (edge) detection
    private boolean pA, pDU, pDD, pLS;

    public DriveProcesses(Robot robot, Gamepad gamepad1) {
        this.gamepad1 = gamepad1;
        this.robot = robot;
    }

    /** Speed the next shot uses from this distance, with the dpad trim. */
    public int getShotRpm() {
        double base = ShotRegression.hasData()
                ? ShotRegression.rpmFor(robot.aim.getDistanceToTarget()) : DEFAULT_RPM;
        return clampRpm(base + trimRpm);
    }

    /** True while the driver holds the aim button. MainDrive then turns with the aim instead of the stick. */
    public boolean isAiming() { return gamepad1.left_bumper; }

    /**
     * Every loop, after robot.aim.update() and before robot.shooter.calculateShooterPID().
     * @param lost no position, so there is no aim to wait for
     */
    public void update(boolean lost) {
        buttons();

        robot.turretHood.setBase(ShotRegression.hoodFor(robot.aim.getDistanceToTarget())); // NaN = hood default
        robot.turretHood.hold();

        boolean aiming = isAiming();
        boolean locked = aiming && robot.aim.isOnTarget();
        if (locked && !wasLocked) gamepad1.rumble(200); // on the angle, go ahead and shoot
        wasLocked = locked;

        boolean eject = gamepad1.right_bumper;
        boolean shoot = gamepad1.left_trigger > TRIGGER_THRESHOLD && !eject;
        boolean collect = gamepad1.right_trigger > TRIGGER_THRESHOLD;

        // spin up while aiming so it's ready when the trigger is pulled
        robot.shooter.setBaseTargetRPM(shoot || aiming ? getShotRpm() : 0);
        // Once a volley starts, keep feeding while the trigger is held: every ball dips the speed,
        // and stopping on every dip jams the next one.
        boolean ready = shoot && robot.shooter.isReady();
        if (!ready) readySinceNs = 0;
        else if (readySinceNs == 0) readySinceNs = System.nanoTime();
        boolean aimed = !aiming || locked || lost || (System.nanoTime() - readySinceNs) / 1e9 > AIM_MAX_SEC;
        feeding = shoot && (feeding || ready && aimed);
        robot.shooter.setFeeding(feeding);

        if (feeding) robot.turretGate.moveGateToOpenPos();
        else robot.turretGate.moveGateToClosePos();

        if (eject) {
            robot.intake.eject();
        } else if (feeding) {
            robot.intake.feed();
        } else if (collect && RT_RUNS_BOTH) {
            robot.intake.collect();
        } else if (collect) {
            robot.intake.frontOnly();
        } else if (gamepad1.b) {
            robot.intake.backOnly();
        } else {
            robot.intake.stop();
        }

        robot.intake.update();
        boolean full = robot.intake.isFull();
        if (full && !wasFull) gamepad1.rumble(300); // driver knows to stop collecting
        wasFull = full;
    }

    private void buttons() {
        if (gamepad1.a && !pA) robot.matchLoader.toggle();
        if (gamepad1.dpad_up && !pDU && getShotRpm() < MAX_RPM) trimRpm += RPM_STEP;
        if (gamepad1.dpad_down && !pDD && getShotRpm() > MIN_RPM) trimRpm -= RPM_STEP;
        if (gamepad1.left_stick_button && !pLS) {
            robot.aim.resetTrim();
            robot.turretHood.resetToDefault();
            trimRpm = 0;
        }
        pA = gamepad1.a;
        pDU = gamepad1.dpad_up;
        pDD = gamepad1.dpad_down;
        pLS = gamepad1.left_stick_button;
    }

    private static int clampRpm(double rpm) {
        return (int) Math.max(MIN_RPM, Math.min(MAX_RPM, Math.round(rpm)));
    }
}
