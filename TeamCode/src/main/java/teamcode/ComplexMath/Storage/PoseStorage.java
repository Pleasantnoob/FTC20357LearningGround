package teamcode.ComplexMath.Storage;

/**
 * Carries the robot's position and alliance from auto into TeleOp.
 * Everything is static, so every "new PoseStorage()" shares the same values, and they
 * survive between OpModes as long as the robot controller app isn't restarted.
 * Auto saves here every loop; TeleOp reads it at init to know where the robot is.
 * TeleOp saves too, so stopping and restarting it mid-match keeps the position. That one only counts
 * for TELEOP_KEEP_SEC, so the next practice run doesn't start from where the last one ended.
 */
public class PoseStorage {
    // volatile saves across threads, static keeps it constant across all classes
    public static final double TELEOP_KEEP_SEC = 30;
    private static volatile long teleOpSavedNs = 0; // 0 = the pose is from auto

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
        teleOpSavedNs = 0;
    }

    public void saveFromTeleOp(double x, double y, double heading) {
        savePoseToStorage(x, y, heading);
        teleOpSavedNs = System.nanoTime();
    }

    /** Is this pose from a TeleOp that just stopped? Forgets it if that was too long ago. Call before reading the pose. */
    public boolean isFromTeleOp() {
        if (teleOpSavedNs == 0) return false;
        if ((System.nanoTime() - teleOpSavedNs) / 1e9 < TELEOP_KEEP_SEC) return true;
        clearPose();
        return false;
    }

    /** Forget the pose, so the next TeleOp uses its default start spot. */
    public void clearPose(){
        PosX = 0;
        PosY = 0;
        robotHeading = 0;
        teleOpSavedNs = 0;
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
