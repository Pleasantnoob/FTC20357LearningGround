package teamcode.OpModes.Auto.Park;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Blue Park by Gardens. Starts at heading 0 (intake facing the hives). Path from pathparkbygardensisdered.pp (red poses; blue is rotated 180 deg in PathParkAuto). */
@Autonomous(name = "Blue Park by Gardens", group = "Park")
public class BlueGardensPark extends PathParkAuto {
    @Override protected double[] redStart() { return new double[]{7.75, 85.75, 0}; }
    @Override protected double[] redPark() { return new double[]{8.75, 92.75}; }
    @Override protected boolean isBlue() { return true; }
}
