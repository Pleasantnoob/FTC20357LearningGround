package teamcode.OpModes.Auto.FixedShooter.Base;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import teamcode.ComplexMath.Storage.PoseStorage;

/** Near Red: shoot the preloads, then park. See ShootParkAuto. Poses are Pedro field inches / degrees. */
@Autonomous(name = "Near Red: shoot + park", group = "Red")
public class NearRedBaseAuto extends ShootParkAuto {
    private static final PoseFactory P = PoseFactory.degrees();

    @Override protected PoseStorage.Alliance alliance() { return PoseStorage.Alliance.RED; }
    @Override protected Pose startPose() { return P.of(8.5, 33.5, 0); }
    @Override protected Pose shootSpot() { return P.of(21.5, 11.5, 0); }
    @Override protected Pose park() { return P.of(13.5, 101.5, 0); }
}
