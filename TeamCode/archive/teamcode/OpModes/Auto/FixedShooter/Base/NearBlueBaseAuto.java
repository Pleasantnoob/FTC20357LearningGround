package teamcode.OpModes.Auto.FixedShooter.Base;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import teamcode.ComplexMath.Storage.PoseStorage;

/** Near Blue: shoot the preloads from the start spot (no shoot spot was drawn), then park. See ShootParkAuto. Poses are Pedro field inches / degrees. */
@Autonomous(name = "Near Blue: shoot + park", group = "Blue")
public class NearBlueBaseAuto extends ShootParkAuto {
    private static final PoseFactory P = PoseFactory.degrees();

    @Override protected PoseStorage.Alliance alliance() { return PoseStorage.Alliance.BLUE; }
    @Override protected Pose startPose() { return P.of(126.5, 6.5, 90); }
    @Override protected Pose shootSpot() { return startPose(); } // PLACEHOLDER: shoots from the start
    @Override protected Pose park() { return P.of(130.5, 21.5, 90); }
}
