package teamcode.RobotContainer;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/**
 * "Has this been tuned yet?" switches. While a switch is false, that mechanism does nothing in
 * MainDrive and the autos: its servos get no signal (limp) and the flywheel stays at 0 power.
 * That way a placeholder value can't slam a servo into a hard stop or make the two turret
 * servos fight.
 *
 * TuningStation ignores these and uses its own on/off switches, so you can still tune.
 *
 * Flip a switch to true ONLY after the real values for that mechanism are in the code.
 * Read once when the OpMode inits, so changing them in FTC Dashboard needs a re-init.
 */
@Config
@Configurable // also editable in Panels (Configurables widget)
public class Tuned {
    /**
     * false = this meet's fixed shooter: the turret is never built or updated (robot.turret is
     * null) and the whole robot turns to aim (HeadingAim). The turret code stays for later.
     */
    public static final boolean HAS_TURRET = false;
    /**
     * With no turret, the left turret Axon holds this to keep the turret pointing straight
     * forward (found in TuningStation "4 Axon pair", 2026-12-11). The right Axon stays limp.
     */
    public static double TURRET_LOCK_LEFT_POS = 0.85;
    /** Turret.centerPos, servoRangeDeg, reverseRight, invertDirection, rightOffsetPos. */
    public static boolean TURRET = false;
    /** TurretHood minPos / maxPos / defaultPos. */
    public static boolean HOOD = false;
    /** TurretGate closeGatePos / openGatePos. */
    public static boolean GATE = false;
    /** MatchLoader stowed / deployed positions (tuned 2026-12-11). */
    public static boolean MATCH_LOADER = true;
    /** Shooter kS / kV / kP (fitted on the robot 2026-12-12). */
    public static boolean FLYWHEEL = true;
    /**
     * Stop the intake when it's full (motor current stall). Intake.INTAKE_STALL_AMPS /
     * TRANSFER_STALL_AMPS / STALL_MS are placeholders. Unlike the others this one is safe to turn
     * on for testing: the worst case is the intake stopping early or not stopping.
     */
    public static boolean INTAKE_FULL_STOP = false;
}
