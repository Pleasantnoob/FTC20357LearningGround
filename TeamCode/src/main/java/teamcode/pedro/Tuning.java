package teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import teamcode.pedro.procedures.CameraSetup;
import teamcode.pedro.procedures.DriveMotorSetup;
import teamcode.pedro.procedures.FlywheelSetup;
import teamcode.pedro.procedures.ForesightTuner;
import teamcode.pedro.procedures.IntakeSetup;
import teamcode.pedro.procedures.OdometrySetup;
import teamcode.pedro.procedures.Tests;
import teamcode.pedro.procedures.TurretSetup;

/**
 * What's on the tuner page (192.168.43.1:10158), in the order to do them. Every step that drives
 * by itself goes through CrashGuard, so it stops when it hits something.
 */
public class Tuning {
    @Tuner
    public static Procedure driveMotors() { return new DriveMotorSetup(); }

    @Tuner
    public static Procedure odometry() { return new OdometrySetup(); }

    @Tuner
    public static Procedure intake() { return new IntakeSetup(); }

    @Tuner
    public static Procedure flywheel() { return new FlywheelSetup(); }

    @Tuner
    public static Procedure turret() { return new TurretSetup(); }

    @Tuner
    public static Procedure camera() { return new CameraSetup(); }

    @Tuner
    public static Procedure pathFollowing() {
        return new ForesightTuner(CrashGuard::localizer, CrashGuard::drivetrain);
    }

    @Tuner
    public static Procedure testDrive() {
        return new Tests(
                hw -> new Follower(CrashGuard.localizer(hw), CrashGuard.drivetrain(hw), new Foresight(Constants.foresightConfig)),
                Constants::create);
    }
}
