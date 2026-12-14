package teamcode.Subsystems.Microsystems;

import teamcode.RobotMap;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

/**
 * Match loader: the deployable flower intake ramp, moved by two goBILDA torque servos
 * (one on each side). Both move on every deploy / stow.
 *
 * The two servos are linked through the ramp, so if one is set wrong they push against
 * each other. Each servo has its own stowed / deployed numbers, found one at a time in
 * TuningStation ("3 Flower mech").
 */
@Config
@Configurable // also editable in Panels (Configurables widget)
public class MatchLoader {
    public static String LEFT_SERVO_NAME = RobotMap.LOADER_LEFT;
    public static String RIGHT_SERVO_NAME = RobotMap.LOADER_RIGHT;

    // Tuned on the robot 2026-12-11 in TuningStation (with reverseRight = true)
    public static double leftStowedPos = 0.58;
    public static double leftDeployedPos = 0.82;
    public static double rightStowedPos = 0.05;
    public static double rightDeployedPos = 0.3;
    /** The servos face each other across the ramp, so the right one spins the other way. */
    public static boolean reverseRight = true;

    private final Servo left;
    private final Servo right;
    private boolean deployed = false;
    private Boolean lastCommand = null; // null = nothing sent yet
    private boolean leftPowered = true, rightPowered = true;

    // false = never written, servos stay limp (see RobotContainer/Tuned)
    private boolean enabled = true;
    public void setEnabled(boolean on) { enabled = on; }
    public boolean isEnabled() { return enabled; }

    public MatchLoader(HardwareMap hardwareMap) {
        left = hardwareMap.get(Servo.class, LEFT_SERVO_NAME);
        right = hardwareMap.get(Servo.class, RIGHT_SERVO_NAME);
        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(reverseRight ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        // nothing is written here, so both stay limp until the first deploy/stow
    }

    public void deploy() { deployed = true; command(true); }
    public void stow() { deployed = false; command(false); }
    public void toggle() { if (deployed) stow(); else deploy(); }
    public boolean isDeployed() { return deployed; }

    // old names, still used by SubsystemCommands
    public void lowerMatchLoader() { deploy(); }
    public void raiseMatchLoader() { stow(); }

    private void command(boolean down) {
        if (!enabled || Boolean.valueOf(down).equals(lastCommand)) return;
        if (leftPowered) left.setPosition(down ? leftDeployedPos : leftStowedPos);
        if (rightPowered) right.setPosition(down ? rightDeployedPos : rightStowedPos);
        lastCommand = down;
    }

    // ---------------- Tuning only ----------------

    /** Turn each servo's signal on/off. With no signal a servo goes limp, so the other can move the ramp alone. */
    public void setPowered(boolean leftOn, boolean rightOn) {
        leftPowered = leftOn;
        rightPowered = rightOn;
        setPwm(left, leftOn);
        setPwm(right, rightOn);
        lastCommand = null; // so the next command is always sent
    }

    /** Raw positions straight to the servos. Unpowered ones are skipped (setPosition would wake them up). */
    public void writeRaw(double leftPos, double rightPos) {
        if (leftPowered) left.setPosition(Range.clip(leftPos, 0, 1));
        if (rightPowered) right.setPosition(Range.clip(rightPos, 0, 1));
        lastCommand = null;
    }

    private static void setPwm(Servo servo, boolean on) {
        // Only turn the signal OFF here. Turning it on is left to the next setPosition(), which
        // sends the position and then enables the port. Enabling first gets refused by the hub
        // (SERVO_NOT_CONFIG_BEFORE_ENABLED) and the SDK then wrongly thinks the port is on.
        if (!on && servo instanceof ServoImplEx) ((ServoImplEx) servo).setPwmDisable();
    }
}
