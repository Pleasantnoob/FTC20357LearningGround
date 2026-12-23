package teamcode.ComplexMath.Storage;

/**
 * Carries the robot's position and alliance from auto into TeleOp.
 * Everything is static, so every "new PoseStorage()" shares the same values, and they
 * survive between OpModes as long as the robot controller app isn't restarted.
 * Auto saves here every loop; TeleOp reads it at init to know where the robot is.
 */
public class PoseStorage {
    // volatile saves across threads, static keeps it constant across all classes
    private static volatile double PosX = 0;
    private static volatile double PosY = 0;
    private static volatile double robotHeading = 0;

    public enum Alliance {RED, BLUE, NONE}
    private static volatile Alliance alliance = Alliance.NONE;

    /**
     * Saves where the robot is. Exactly 0, 0, 0 is ignored: that's what the Pinpoint reads when a
     * read fails or Stop was pressed, and saving it would throw away where auto ended.
     */
    public void savePoseToStorage(double updatedX, double updatedY, double updatedHeading){
        if (updatedX == 0 && updatedY == 0 && updatedHeading == 0) return;
        PosX = updatedX;
        PosY = updatedY;
        robotHeading = updatedHeading;
    }

    /** Forget the pose, so the next TeleOp uses its default start spot. */
    public void clearPose(){
        PosX = 0;
        PosY = 0;
        robotHeading = 0;
    }

    public double getPosX(){
        return PosX;
    }

    public double getPosY(){
        return PosY;
    }

    public double getRobotHeading(){
        return robotHeading;
    }

    public void setAlliance(Alliance newAlliance){
        alliance = newAlliance;
    }
    public Alliance getAlliance(){
        return alliance;
    }
}
