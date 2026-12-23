package teamcode.OpModes.Auto.Garden;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Red: preload, garden, two flowers, park. See GardenAuto. */
@Autonomous(name = "Red Garden", group = "Garden", preselectTeleOp = "MainDrive")
public class RedGarden extends GardenAuto {
    @Override protected boolean isBlue() { return false; }
}
