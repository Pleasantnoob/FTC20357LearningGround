package teamcode.RobotContainer;

import com.qualcomm.robotcore.hardware.Gamepad;

import teamcode.ComplexMath.ShotRegression;

/**
 * ONE CONTROLLER (gamepad 1) - everything for a match
 *   Left stick ........ drive / strafe        Right stick X ... turn
 *   Left bumper ....... AIM (hold): the robot turns to face our CELL and the flywheel spins up.
 *                       You can still drive with the left stick. Rumbles once when locked on.
 *   Left trigger ...... SHOOT (hold): spins up and opens the gate once the RPM is ready.
 *                       It does NOT feed by itself: hold B (back roller) to feed balls in.
 *   Right trigger ..... just the FRONT intake roller     B (hold) .......... just the BACK (transfer) roller
 *                       (TEMPORARY: RT's FULL intake, both rollers, is commented out below)
 *   Right bumper ...... eject
 *                       (with Tuned.INTAKE_FULL_STOP on, collect stops by itself at 4 balls and
 *                        the controller rumbles; shooting or ejecting clears it)
 *   A ................. flower mech (match loader) deploy / stow
 *   Y ................. field-centric <-> robot-centric drive
 *   Dpad up ........... corner shot speed (CORNER_RPM, 3300)
 *   Dpad down ......... normal shot speed (NORMAL_RPM, 3000)
 *   Left stick press .. reset aim trim + hood
 *   Back / Share ...... reset robot position (robot in our park/flower corner, intake to the hives)
 *   Before START only:  X = BLUE alliance, B = RED alliance
 *
 * Aiming, field-centric and the position reset are handled in MainDrive; this class runs the
 * shooter, gate, intake, hood and flower mech.
 */
public class DriveProcesses {
    /** Shot speeds used until the ShotRegression RPM equation is filled in. Dpad up / down picks one. */
    private static final int NORMAL_RPM = 3000;
    private static final int CORNER_RPM = 3300;
    private int targetRpm = NORMAL_RPM;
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
    private boolean pA, pDU, pDD, pLS;

    public DriveProcesses(Robot robot, Gamepad gamepad1) {
        this.gamepad1 = gamepad1;
        this.robot = robot;
    }

    /** True while the corner shot speed (dpad up) is picked. */
    public boolean isCornerSpeed() { return targetRpm == CORNER_RPM; }

    /** True while the driver holds the aim button. MainDrive then turns with the aim instead of the stick. */
    public boolean isAiming() { return gamepad1.left_bumper; }

    /** robot.aim.update() must already have run this loop. */
    public void update() {
        buttons();

        // Distance -> RPM + hood from the regression (falls back to the dpad-picked speed / hood default).
        double distance = robot.aim.getDistanceToTarget();
        int shotRpm = ShotRegression.hasData()
                ? (int) Math.round(ShotRegression.rpmFor(distance))
                : targetRpm;
        robot.turretHood.setBase(ShotRegression.hoodFor(distance)); // NaN = hood default
        robot.turretHood.hold();

        boolean aiming = isAiming();
        boolean locked = aiming && robot.aim.isOnTarget();
        if (locked && !wasLocked) gamepad1.rumble(200); // on the angle, go ahead and shoot
        wasLocked = locked;

        boolean shoot = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        boolean eject = gamepad1.right_bumper;
        // TEMPORARY: RT full intake is off. Uncomment this and the "else if (collect)" block below to bring it back.
        // boolean collect = gamepad1.right_trigger > TRIGGER_THRESHOLD;
        boolean frontOnly = gamepad1.right_trigger > TRIGGER_THRESHOLD; // RT
        boolean backOnly = gamepad1.b;   // B = right face button

        if (shoot) {
            robot.shooter.setBaseTargetRPM(shotRpm);
            boolean ready = Math.abs(shotRpm - robot.shooter.getRPM()) < RPM_TOLERANCE;
            // Once a volley starts, stay open while the trigger is held. Each ball dips
            // the RPM, and re-closing the gate on every dip jams the next ball.
            if (ready) volleyLatched = true;
            if (volleyLatched) {
                robot.turretGate.moveGateToOpenPos();
            } else {
                robot.turretGate.moveGateToClosePos();
            }
        } else {
            volleyLatched = false;
            // spin up while aiming so it's ready when the trigger is pulled
            robot.shooter.setBaseTargetRPM(aiming ? shotRpm : 0);
            robot.turretGate.moveGateToClosePos();
        }

        // Intake only runs when the driver asks; shooting doesn't feed by itself.
        // Gate open: the right trigger feeds the shooter. Gate closed: it collects.
        if (eject) {
            robot.intake.eject();
        // TEMPORARY: RT full intake commented out (see "collect" above).
        // } else if (collect) {
        //     if (volleyLatched) robot.intake.feed();
        //     else robot.intake.collect();
        } else if (frontOnly) {
            robot.intake.justFrontIntake(); // front roller in, back roller off
            robot.intake.zeroTransfer();
        } else if (backOnly) {
            robot.intake.justTransIntake(); // back (transfer) roller in, front roller off
            robot.intake.zeroIntake();
        } else {
            robot.intake.stop();
        }

        robot.intake.update();
        boolean full = robot.intake.isFull();
        if (full && !wasFull) gamepad1.rumble(300); // driver knows to stop collecting
        wasFull = full;
        // The flywheel PID runs in MainDrive (robot.shooter.calculateShooterPID()), not here.
    }

    private void buttons() {
        if (pressed(gamepad1.a, pA)) robot.matchLoader.toggle();
        if (pressed(gamepad1.dpad_up, pDU)) targetRpm = CORNER_RPM;
        if (pressed(gamepad1.dpad_down, pDD)) targetRpm = NORMAL_RPM;
        if (pressed(gamepad1.left_stick_button, pLS)) {
            robot.aim.resetTrim();
            robot.turretHood.resetToDefault();
        }
        pA = gamepad1.a;
        pDU = gamepad1.dpad_up;
        pDD = gamepad1.dpad_down;
        pLS = gamepad1.left_stick_button;
    }

    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }
}
