package teamcode.Subsystems.Microsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import teamcode.RobotMap;

/**
 * Two goBILDA RGB indicator lights (3118-0808-0002). Each plugs into a servo port and is added to
 * the config as a plain Servo. The servo position picks the color.
 *
 *   FULL light:  green = holding 4 pollen, off = room for more. Needs Tuned.INTAKE_FULL_STOP.
 *   READY light: orange = flywheel speeding up, green = at speed, off = flywheel off.
 *   Auto:        both fade through the team's purples.
 *
 * Not in the config = nothing happens, so the code is ready before the lights are.
 *
 * These lights can't make our hot pink. They only do the colors of a rainbow, red to violet, plus
 * white; pink isn't in a rainbow. VIOLET is the closest to the logo.
 */
@Config
public class Lights {
    // From goBILDA's color chart. Leave the servo's PWM range alone, these assume the default.
    public static double OFF = 0, RED = 0.277, ORANGE = 0.333, YELLOW = 0.388, GREEN = 0.5,
            BLUE = 0.611, INDIGO = 0.666, VIOLET = 0.722, WHITE = 1;
    /** Seconds for one fade in auto. */
    public static double FADE_SEC = 1.2;

    private final Servo full, ready;
    private double lastFull = Double.NaN, lastReady = Double.NaN;

    public Lights(HardwareMap hw) {
        full = hw.tryGet(Servo.class, RobotMap.LIGHT_FULL);
        ready = hw.tryGet(Servo.class, RobotMap.LIGHT_READY);
    }

    /** TeleOp, every loop. */
    public void show(boolean holding4, boolean flywheelOn, boolean atSpeed) {
        set(holding4 ? GREEN : OFF, !flywheelOn ? OFF : atSpeed ? GREEN : ORANGE);
    }

    /** Auto, every loop: indigo to violet and back, the two lights opposite each other. */
    public void teamColors(double seconds) {
        double k = 0.5 - 0.5 * Math.cos(2 * Math.PI * seconds / FADE_SEC);
        k = Math.round(k * 12) / 12.0; // a few steps, so it isn't a hub call every loop
        set(INDIGO + (VIOLET - INDIGO) * k, VIOLET + (INDIGO - VIOLET) * k);
    }

    public void off() { set(OFF, OFF); }

    // Each write is a hub call, so only when the color changes.
    private void set(double f, double r) {
        if (full != null && f != lastFull) full.setPosition(f);
        if (ready != null && r != lastReady) ready.setPosition(r);
        lastFull = f;
        lastReady = r;
    }
}
