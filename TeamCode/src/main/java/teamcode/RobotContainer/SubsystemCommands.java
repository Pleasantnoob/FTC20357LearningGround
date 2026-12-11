package teamcode.RobotContainer;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import teamcode.ComplexMath.ShotRegression;

/**
 * Ivy commands for the autos. Each method wraps a subsystem action so it can be dropped
 * into sequential()/parallel() groups next to path following.
 *   instant(...)  runs once and finishes.
 *   infinite(...) runs every loop until whatever group it's in ends it (use inside deadline()).
 */
@Config
public class SubsystemCommands {
    Robot robot;

    public SubsystemCommands(HardwareMap hardwareMap, Robot robot){
        this.robot = robot;
    }

    public Command activateMatchLoader(){
        return instant(() -> robot.matchLoader.lowerMatchLoader());
    }

    public Command restMatchLoader(){
        return instant(() -> robot.matchLoader.raiseMatchLoader());
    }

    public Command openGate(){
        return instant(() -> robot.turretGate.moveGateToOpenPos());
    }

    /** Longest the auto waits to finish turning toward the CELL before shooting anyway. */
    public static double FACE_TIMEOUT_MS = 1000;

    /**
     * Fixed shooter: turn in place to face our CELL (Pedro holds this spot at the aim heading),
     * done once locked on or after FACE_TIMEOUT_MS. robot.aim.update() must run every loop.
     */
    public Command faceTarget(Follower follower){
        return sequential(
                instant(() -> {
                    Pose here = follower.pose();
                    follower.hold(new Pose(here.x(), here.y(), robot.aim.getAimHeading()));
                }),
                race(waitUntil(() -> robot.aim.isOnTarget()), waitMs(FACE_TIMEOUT_MS))
        );
    }

    public Command closeGate(){
        return instant(() -> robot.turretGate.moveGateToClosePos());
    }

    public Command updateShooterRPM(){
        // add the autoRPM algorithm in the setBaseTargetRPM algorithm
        // Distance -> RPM + hood from the ShotRegression equations (2240 + hood default until filled in).
        // Needs robot.aim.update(...) running every loop so the distance is current.
        return infinite(() -> {
            double d = robot.aim.getDistanceToTarget();
            robot.shooter.setBaseTargetRPM((int) Math.round(ShotRegression.rpmFor(d)));
            robot.turretHood.setBase(ShotRegression.hoodFor(d));
            robot.turretHood.hold();
        });
    }
    public Command zeroShooterRPM(){
        return instant(() -> robot.shooter.setBaseTargetRPM(0));
    }

    /** Runs the flywheel controller every loop. Keep this in parallel for the whole auto. */
    public Command updateShooterPID(){
        return infinite(() -> robot.shooter.calculateShooterPID());
    }

    public Command fullIntakeCommand(){
        return instant(() -> robot.intake.fullIntake());
    }
    /** Stops both the intake and the transfer. */
    public Command zeroIntakeCommand(){
        return instant(() -> robot.intake.stop());
    }

    /** Runs intake + transfer to push balls into the flywheel. Use while the gate is open. */
    public Command feedCommand(){
        return instant(() -> robot.intake.feed());
    }
}
