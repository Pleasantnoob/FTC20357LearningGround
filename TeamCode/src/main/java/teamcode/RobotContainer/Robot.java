package teamcode.RobotContainer;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import teamcode.Subsystems.Intake;
import teamcode.Subsystems.Microsystems.Lights;
import teamcode.Subsystems.Microsystems.MatchLoader;
import teamcode.Subsystems.Microsystems.TurretGate;
import teamcode.Subsystems.Microsystems.TurretHood;
import teamcode.Subsystems.Shooter;
import teamcode.Subsystems.Turret;
import teamcode.Subsystems.Drivetrain;
import teamcode.Subsystems.HeadingAim;
import teamcode.Subsystems.Vision;

/**
 * Builds every subsystem in one place so OpModes can just do "new Robot(hardwareMap)"
 * and use robot.turret, robot.shooter, etc. If any config name is wrong, init crashes here.
 */
public class Robot {
    public Drivetrain drivetrain;
    public Vision vision;
    public Intake intake;
    public Shooter shooter;
    /** null while Tuned.HAS_TURRET is false (fixed shooter). */
    public Turret turret;
    /** Turns the whole robot to face our CELL (fixed shooter). */
    public HeadingAim aim = new HeadingAim();
    public TurretGate turretGate;
    public MatchLoader matchLoader;

    public TurretHood turretHood;
    /** Does nothing until the lights are in the config. */
    public Lights lights;

    // One controller (gamepad 1) does everything. See DriveProcesses for the button list.

    /**
     * Match / auto robot. Anything not marked tuned in Tuned stays switched off: its servos
     * stay limp and the flywheel stays at 0.
     */
    public Robot(HardwareMap hardwareMap) {
        this(hardwareMap, Tuned.TURRET);
        turretGate.setEnabled(Tuned.GATE);
        matchLoader.setEnabled(Tuned.MATCH_LOADER);
        turretHood.setEnabled(Tuned.HOOD);
        shooter.setEnabled(Tuned.FLYWHEEL);
        intake.setFullStop(Tuned.INTAKE_FULL_STOP);
        this.hardwareMap = hardwareMap;
    }

    private HardwareMap hardwareMap;

    /**
     * Call once right after START. Nothing moves before this: the turret lock is the only
     * servo the constructor used to set, and a robot must not move during INIT.
     */
    public void start() {
        if (!Tuned.HAS_TURRET && hardwareMap != null) lockTurretStraight(hardwareMap);
    }

    /**
     * Fixed shooter: the turret is still on the robot, so hold it pointing straight forward
     * with the left Axon only. The right one gets no signal and stays limp, so the two can't
     * fight. Same PWM range as TuningStation's "4 Axon pair", so the number means the same.
     */
    private static void lockTurretStraight(HardwareMap hardwareMap) {
        Servo found = hardwareMap.tryGet(Servo.class, Turret.LEFT_SERVO_NAME);
        if (!(found instanceof ServoImplEx)) return; // not plugged in: drive without it
        ServoImplEx left = (ServoImplEx) found;
        left.setPwmRange(new PwmControl.PwmRange(Turret.pwmLowUs, Turret.pwmHighUs));
        left.setPosition(Tuned.TURRET_LOCK_LEFT_POS);
    }

    /**
     * Everything enabled except the turret servos' signal (TuningStation decides what runs).
     * @param turretHoldsCenter false = turret servos stay limp at init; nothing writes to them
     *                          until setPowered() turns them on.
     */
    public Robot(HardwareMap hardwareMap, boolean turretHoldsCenter) {
        // Bulk reads: one hub call returns every encoder, velocity and analog value at once,
        // instead of one call per read. AUTO refreshes by itself the second time a value is
        // read, so nothing has to clear the cache each loop.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drivetrain = new Drivetrain(hardwareMap);
        vision = new Vision(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = Tuned.HAS_TURRET ? new Turret(hardwareMap, turretHoldsCenter) : null;

        turretGate = new TurretGate(hardwareMap);
        matchLoader = new MatchLoader(hardwareMap);
        turretHood = new TurretHood(hardwareMap);
        lights = new Lights(hardwareMap);
    }

    /** Kills drive, intake and flywheel. Every OpMode calls this in its finally block. */
    public void stop() {
        drivetrain.stop();
        intake.forceStop();
        shooter.emergencyShooterStop();
        vision.stop();
        lights.off();
    }
}
