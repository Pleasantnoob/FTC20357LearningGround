package teamcode.Utility;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.RobotLog;

/**
 * Catches the Pinpoint restarting mid-match and puts the position back.
 *
 * The Pinpoint is powered from the Control Hub's I2C port. When the hub drops out for a moment
 * (log: "Control Hub temporarily stopped responding"), the Pinpoint restarts and its position
 * and heading go back to 0, 0, 0. On blue that turns the heading from 180 to 0, so field-centric
 * and the aim point the opposite way. Nothing on the field can really be at (0, 0) (that's a
 * corner), so a sudden jump to near (0, 0) means a restart: put the last good pose back.
 *
 * After a restart the Pinpoint's gyro may have calibrated while the robot was moving, so the
 * heading can drift afterwards. If it does, put the robot in the corner and press Back.
 */
public class PinpointGuard {
    /** A jump bigger than this in one loop (inches) to near the origin counts as a restart. */
    public static double JUMP_IN = 6;
    public static double ORIGIN_IN = 3;

    private Pose lastGood;
    private int restarts = 0;

    /**
     * Call right after follower.update(). Returns the pose to use this loop (the restored one
     * after a restart).
     */
    public Pose check(Follower follower) {
        Pose p = follower.pose();
        if (lastGood != null
                && Math.abs(p.x()) < ORIGIN_IN && Math.abs(p.y()) < ORIGIN_IN
                && Math.hypot(p.x() - lastGood.x(), p.y() - lastGood.y()) > JUMP_IN) {
            restarts++;
            RobotLog.ww("PinpointGuard", String.format(java.util.Locale.US,
                    "Pinpoint restarted (read %.1f, %.1f, %.0f deg). Restored %.1f, %.1f, %.0f deg. Restarts: %d",
                    p.x(), p.y(), Math.toDegrees(p.heading()),
                    lastGood.x(), lastGood.y(), Math.toDegrees(lastGood.heading()), restarts));
            follower.setPose(lastGood);
            return lastGood;
        }
        lastGood = p;
        return p;
    }

    public int getRestarts() { return restarts; }
}
