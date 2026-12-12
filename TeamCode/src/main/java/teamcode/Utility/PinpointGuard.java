package teamcode.Utility;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.RobotLog;

/**
 * Covers Pinpoint read failures mid-match.
 *
 * The Pinpoint's I2C link sometimes fails (log: I2C_TIMEOUT_SDA_STUCK = cable / connector). A
 * failed read comes back as exactly 0, 0, 0. The Pinpoint itself keeps tracking, so for a
 * blank read we just use the last good pose for that loop and leave the Pinpoint alone. If it
 * keeps reading the origin for RESET_LOOPS loops in a row, it really restarted (power dropped),
 * and the last good pose is written back to it.
 *
 * Nothing on the field can really be at (0, 0) (that's a corner), so a sudden jump to near the
 * origin is always one of these.
 */
public class PinpointGuard {
    /** A jump bigger than this (inches) to near the origin counts as a bad read. */
    public static double JUMP_IN = 6;
    public static double ORIGIN_IN = 3;
    /** This many bad loops in a row = the Pinpoint restarted; write the last good pose back. */
    public static int RESET_LOOPS = 5;

    private Pose lastGood;
    private int badInARow = 0, badReads = 0, restarts = 0;

    /** Call right after follower.update(). Returns the pose to use this loop. */
    public Pose check(Follower follower) {
        Pose p = follower.pose();
        boolean bad = lastGood != null
                && Math.abs(p.x()) < ORIGIN_IN && Math.abs(p.y()) < ORIGIN_IN
                && Math.hypot(p.x() - lastGood.x(), p.y() - lastGood.y()) > JUMP_IN;
        if (!bad) {
            badInARow = 0;
            lastGood = p;
            return p;
        }
        badInARow++;
        badReads++;
        if (badInARow == RESET_LOOPS) {
            restarts++;
            RobotLog.ww("PinpointGuard", String.format(java.util.Locale.US,
                    "Pinpoint restarted (%d loops at the origin). Restored %.1f, %.1f, %.0f deg. Restarts: %d",
                    badInARow, lastGood.x(), lastGood.y(), Math.toDegrees(lastGood.heading()), restarts));
            follower.setPose(lastGood);
        } else if (badInARow == 1) {
            RobotLog.ww("PinpointGuard", String.format(java.util.Locale.US,
                    "Pinpoint read failed (read %.1f, %.1f). Using %.1f, %.1f, %.0f deg. Bad reads: %d",
                    p.x(), p.y(), lastGood.x(), lastGood.y(), Math.toDegrees(lastGood.heading()), badReads));
        }
        return lastGood;
    }

    /** Failed reads + restarts so far (for telemetry). */
    public int getRestarts() { return badReads; }
    public int getRealRestarts() { return restarts; }
}
