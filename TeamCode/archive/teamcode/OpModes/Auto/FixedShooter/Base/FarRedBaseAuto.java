package teamcode.OpModes.Auto.FixedShooter.Base;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import teamcode.ComplexMath.Storage.PoseStorage;

/** Far Red: shoot the preloads, then park. See ShootParkAuto. Poses are Pedro field inches / degrees. */
@Autonomous(name = "Far Red: shoot + park", group = "Red")
public class FarRedBaseAuto extends ShootParkAuto {
    private static final PoseFactory P = PoseFactory.degrees();

    @Override protected PoseStorage.Alliance alliance() { return PoseStorage.Alliance.RED; }
    @Override protected Pose startPose() { return P.of(34.5, 131.5, 270); }
    @Override protected Pose shootSpot() { return P.of(34.5, 111.5, 270); }
    @Override protected Pose park() { return P.of(11.5, 111.5, 270); }
}
