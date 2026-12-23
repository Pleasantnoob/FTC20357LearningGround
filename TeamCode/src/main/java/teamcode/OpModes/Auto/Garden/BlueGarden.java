package teamcode.OpModes.Auto.Garden;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Blue: preload, garden, two flowers, park. See GardenAuto. */
@Autonomous(name = "Blue Garden", group = "Garden", preselectTeleOp = "MainDrive")
public class BlueGarden extends GardenAuto {
    @Override protected boolean isBlue() { return true; }
}
