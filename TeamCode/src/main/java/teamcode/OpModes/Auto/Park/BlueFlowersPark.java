package teamcode.OpModes.Auto.Park;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Blue Park by Flowers. Starts at heading 0 (intake facing the hives). Path from pathparkbyflowersisdered.pp (red poses; blue is rotated 180 deg in PathParkAuto). */
@Autonomous(name = "Blue Park by Flowers", group = "Park")
public class BlueFlowersPark extends PathParkAuto {
    @Override protected double[] redStart() { return new double[]{6.75, 126.75, 0}; }
    @Override protected double[] redPark() { return new double[]{13.75, 118.75}; }
    @Override protected boolean isBlue() { return true; }
}
