package teamcode.RobotContainer;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import teamcode.Subsystems.Intake;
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



    //public Follower follower;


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

        /*
        Eventually create discrete Subsystems and Microsystems 'hub' classes to keep the objects more organized. I
        am not doing that for meet 2 because it will take time I don't have.
        */

        turretGate = new TurretGate(hardwareMap);
        matchLoader = new MatchLoader(hardwareMap);
        turretHood = new TurretHood(hardwareMap);

    }

    /** Kills drive, intake and flywheel. Every OpMode calls this in its finally block. */
    public void stop() {
        drivetrain.stop();
        intake.forceStop();
        shooter.emergencyShooterStop();
        vision.stop();
    }

    //figure out a way to either make the follower public in this file or make follower public in
    // the op mode files and allow the advanced shoot formula methods to access the robot position








    //public void initRobotFollower(HardwareMap hardwareMap, Pose startPos){
    //    follower = Constants.create(hardwareMap);
    //    follower.setPose(startPos);
    //}


}
