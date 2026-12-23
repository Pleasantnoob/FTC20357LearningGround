package teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

/**
 * Every hardware name and every direction, in one place. If you change a wire, a motor
 * direction or a config name, change it HERE and nowhere else.
 *
 * Names must match the Driver Station robot config exactly (case matters).
 *
 * DIRECTIONS WE USE EVERYWHERE (see ROBOT.md "Directions"):
 *   Robot frame: +x = robot FORWARD (the intake side), +y = robot LEFT, +heading = counterclockwise
 *                seen from above. "Left" is the robot's own left, as if you sat on it facing forward.
 *   Field frame: the Pedro visualizer frame. Audience at the bottom, red alliance wall on the left.
 *                (0, 0) = red garden corner, +x = toward the blue alliance wall, +y = away from the
 *                audience, heading 0 = facing +x. Field numbers live in Utility/Field.java.
 *   Motor "+power": the direction listed in the comment next to each motor below.
 */
public final class RobotMap {
    private RobotMap() {}

    // ---------------- Drive (Control Hub) ----------------
    // +power on every drive motor = that wheel rolls the robot FORWARD.
    // Pedro (pedro/Constants.java) and TeleOp (Subsystems/Drivetrain.java) both read these, so
    // they can't disagree. Checked 2026-12-10; recheck on the setup page (1. Drive motors).
    public static final String FRONT_LEFT = "lf_motor";
    public static final String BACK_LEFT = "lb_motor";
    public static final String FRONT_RIGHT = "rf_motor";
    public static final String BACK_RIGHT = "rb_motor";
    public static final Direction FRONT_LEFT_DIR = Direction.REVERSE;
    public static final Direction BACK_LEFT_DIR = Direction.REVERSE;
    public static final Direction FRONT_RIGHT_DIR = Direction.FORWARD;
    public static final Direction BACK_RIGHT_DIR = Direction.FORWARD;

    // ---------------- Odometry ----------------
    // goBILDA Pinpoint, I2C. Pod directions and offsets are in pedro/Constants.java
    // (they come from the odometry setup steps on the Pedro tuner page).
    public static final String PINPOINT = "pinpoint";

    // ---------------- Intake / transfer ----------------
    // +power = pulls balls IN (intake) / moves balls UP toward the shooter (transfer).
    public static final String INTAKE = "intake_motor";
    public static final String TRANSFER = "transfer_motor";
    public static final Direction INTAKE_DIR = Direction.REVERSE;
    public static final Direction TRANSFER_DIR = Direction.REVERSE;

    // ---------------- Shooter ----------------
    // +power = flywheel spins the way that shoots a ball OUT. Its encoder reads backwards
    // (Shooter.ENCODER_REVERSED), so RPM is flipped in code to read + while shooting.
    // FORWARD since 2026-12-18: the shooter was rebuilt to shoot from UNDER the wheel, so the
    // wheel turns the other way (it was REVERSE for the over-the-top shooter). setDirection
    // flips the encoder too, so ENCODER_REVERSED stays true.
    public static final String SHOOTER = "shooter_motor";
    public static final Direction SHOOTER_DIR = Direction.FORWARD;

    // ---------------- Turret (two Axon MAX, 1:1 on one center gear) ----------------
    // Both servos drive the same gear, so both turn the same way (no reversing; reversing one
    // makes them fight). Center / range / direction values are in Subsystems/Turret.java.
    public static final String TURRET_LEFT = "left_turret_servo";
    public static final String TURRET_RIGHT = "right_turret_servo";
    /** Axon analog feedback wire (Analog Input). */
    public static final String TURRET_ENCODER = "turretEncoder";

    // ---------------- Servos ----------------
    public static final String HOOD = "hood_servo";
    public static final String GATE = "gate_servo";
    public static final String LOADER_LEFT = "left_matchLoader_servo";
    public static final String LOADER_RIGHT = "right_matchLoader_servo";

    // ---------------- Lights (goBILDA RGB indicators, optional) ----------------
    /** Add these as plain Servo. Not in the config = the code skips them. */
    public static final String LIGHT_FULL = "full_light";
    public static final String LIGHT_READY = "ready_light";

    // ---------------- Camera ----------------
    /** Limelight 3A on USB. */
    public static final String LIMELIGHT = "limelight";

    // ---------------- Size (inches from the center of rotation, which is Pedro's "robot position") ----------------
    // 14 x 14 base plus the intake sticking out the front. The visualizer files use the same numbers.
    public static final double FRONT_IN = 12.1, BACK_IN = 7, HALF_WIDTH_IN = 7;
}
