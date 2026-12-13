package teamcode.OpModes.Auto.FixedShooter.Base;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import teamcode.ComplexMath.Storage.PoseStorage;

/** Far Blue: shoot the preloads, then park. See ShootParkAuto. Poses are Pedro field inches / degrees. */
@Autonomous(name = "Far Blue: shoot + park", group = "Blue")
public class FarBlueBaseAuto extends ShootParkAuto {
    private static final PoseFactory P = PoseFactory.degrees();

    @Override protected PoseStorage.Alliance alliance() { return PoseStorage.Alliance.BLUE; }
    @Override protected Pose startPose() { return P.of(133.5, 107.5, 180); }
    @Override protected Pose shootSpot() { return P.of(85.5, 107.5, 180); }
    @Override protected Pose park() { return P.of(127, 43.5, 180); }
    @Override protected Pose parkControl() { return P.of(130.5, 112.5, 180); }
}
