package teamcode.RobotContainer;

import com.qualcomm.robotcore.hardware.Gamepad;

import teamcode.ComplexMath.ShotRegression;

/**
 * ONE CONTROLLER (gamepad 1) - everything for a match
 *   Left stick ........ drive / strafe        Right stick X ... turn
 *   Left bumper ....... AIM (hold): the robot turns to face our CELL and the flywheel spins up.
 *                       You can still drive with the left stick. Rumbles once when locked on.
 *   Left trigger ...... SHOOT (hold): spins up, opens the gate and feeds once the RPM is ready
 *   Right trigger ..... collect               Right bumper .... eject
 *                       (with Tuned.INTAKE_FULL_STOP on, collect stops by itself at 4 balls and
 *                        the controller rumbles; shooting or ejecting clears it)
 *   A ................. flower mech (match loader) deploy / stow
 *   Y ................. field-centric <-> robot-centric drive
 *   Dpad left / right . aim trim -/+ 1 deg    Dpad up / down .. hood up / down
 *   Left stick press .. reset aim trim + hood
 *   Back / Share ...... reset robot position (park it at the reset spot first)
 *   Before START only:  X = BLUE alliance, B = RED alliance
 *
 * Aiming, field-centric and the position reset are handled in MainDrive; this class runs the
 * shooter, gate, intake, hood and flower mech.
 */
public class DriveProcesses {
    /** Used until the ShotRegression RPM equation is filled in. */
    private static final int TARGET_RPM = 2240;
    // The hub's flywheel speed only moves in 43 rpm steps (28-count encoder), so this needs to be
    // wider than one step or "ready" flickers.
    private static final double RPM_TOLERANCE = 60;
    private static final double TRIGGER_THRESHOLD = 0.1;

    private final Gamepad gamepad1;
    private final Robot robot;

    private boolean volleyLatched = false;
    private boolean wasFull = false;
    private boolean wasLocked = false;

    // previous button states for press (edge) detection
    private boolean pA, pDL, pDR, pDU, pDD, pLS;

    public DriveProcesses(Robot robot, Gamepad gamepad1) {
        this.gamepad1 = gamepad1;
        this.robot = robot;
    }

    /** True while the driver holds the aim button. MainDrive then turns with the aim instead of the stick. */
    public boolean isAiming() { return gamepad1.left_bumper; }

    /** robot.aim.update() must already have run this loop. */
    public void update() {
        buttons();

        // Distance -> RPM + hood from the regression (falls back to TARGET_RPM / hood default).
        double distance = robot.aim.getDistanceToTarget();
        int shotRpm = ShotRegression.hasData()
                ? (int) Math.round(ShotRegression.rpmFor(distance))
                : TARGET_RPM;
        robot.turretHood.setBase(ShotRegression.hoodFor(distance)); // NaN = hood default
        robot.turretHood.hold();

        boolean aiming = isAiming();
        boolean locked = aiming && robot.aim.isOnTarget();
        if (locked && !wasLocked) gamepad1.rumble(200); // on the angle, go ahead and shoot
        wasLocked = locked;

        boolean shoot = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        boolean eject = gamepad1.right_bumper;
        boolean collect = gamepad1.right_trigger > TRIGGER_THRESHOLD;

        if (shoot) {
            robot.shooter.setBaseTargetRPM(shotRpm);
            boolean ready = Math.abs(shotRpm - robot.shooter.getRPM()) < RPM_TOLERANCE;
            // Once a volley starts, stay open while the trigger is held. Each ball dips
            // the RPM, and re-closing the gate on every dip jams the next ball.
            if (ready) volleyLatched = true;
            if (volleyLatched) {
                robot.turretGate.moveGateToOpenPos();
                robot.intake.feed();
            } else {
                robot.turretGate.moveGateToClosePos();
                robot.intake.stop();
            }
        } else {
            volleyLatched = false;
            // spin up while aiming so it's ready when the trigger is pulled
            robot.shooter.setBaseTargetRPM(aiming ? shotRpm : 0);
            robot.turretGate.moveGateToClosePos();
            if (eject) {
                robot.intake.eject();
            } else if (collect) {
                robot.intake.collect();
            } else {
                robot.intake.stop();
            }
        }

        robot.intake.update();
        boolean full = robot.intake.isFull();
        if (full && !wasFull) gamepad1.rumble(300); // driver knows to stop collecting
        wasFull = full;

        robot.shooter.calculateShooterPID();
    }

    private void buttons() {
        if (pressed(gamepad1.a, pA)) robot.matchLoader.toggle();
        if (pressed(gamepad1.dpad_left, pDL)) robot.aim.nudgeTrim(+1);   // + = aim further left
        if (pressed(gamepad1.dpad_right, pDR)) robot.aim.nudgeTrim(-1);
        if (pressed(gamepad1.dpad_up, pDU)) robot.turretHood.nudge(+1);
        if (pressed(gamepad1.dpad_down, pDD)) robot.turretHood.nudge(-1);
        if (pressed(gamepad1.left_stick_button, pLS)) {
            robot.aim.resetTrim();
            robot.turretHood.resetToDefault();
        }
        pA = gamepad1.a;
        pDL = gamepad1.dpad_left;
        pDR = gamepad1.dpad_right;
        pDU = gamepad1.dpad_up;
        pDD = gamepad1.dpad_down;
        pLS = gamepad1.left_stick_button;
    }

    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }
}
