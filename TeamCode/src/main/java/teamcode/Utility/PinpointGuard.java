package teamcode.Utility;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.Locale;

/**
 * Sits between the Pinpoint and Pedro and hides failed reads. Constants.create() puts it in, so
 * autos and TeleOp both get it.
 *
 * The Pinpoint's I2C link sometimes fails (log: I2C_TIMEOUT_SDA_STUCK = cable / connector). Two
 * things can come back, and both count as a bad read:
 *   The SDK noticed: it repeats the last position and sets the status to FAULT_BAD_READ. The pose
 *     looks fine but is frozen, so without checking the status an auto with the cable out keeps
 *     driving (found with tools/sim, 2026-12-23).
 *   Exactly 0, 0, 0: it restarted (power dropped). Pedro takes that as "we're at the corner" and ends
 *     the path. Nothing can really be there. After RESET_LOOPS of these the last good pose is put back.
 * LOST_SEC of nothing but bad reads = isLost(): stop driving by position.
 */
public class PinpointGuard implements Localizer {
    /** A jump bigger than this (inches) to near the origin counts as a bad read. */
    public static double JUMP_IN = 6;
    public static double ORIGIN_IN = 3;
    public static int RESET_LOOPS = 5;
    public static double LOST_SEC = 0.3;

    private final Localizer pinpoint;
    private final GoBildaPinpointDriver device;
    private MotionState good;
    private int badInARow = 0, zerosInARow = 0, badReads = 0;
    private long badSinceNs;

    public PinpointGuard(Localizer pinpoint, GoBildaPinpointDriver device) {
        this.pinpoint = pinpoint;
        this.device = device;
        good = pinpoint.state();
    }

    /** The guard inside a follower made by Constants.create(). */
    public static PinpointGuard of(Follower follower) { return (PinpointGuard) follower.localizer; }

    @Override
    public void update() {
        pinpoint.update();
        MotionState now = pinpoint.state();
        boolean noAnswer = device.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ; // no hub call
        if (!noAnswer && !isBad(now.pose())) {
            badInARow = zerosInARow = 0;
            good = now;
            return;
        }
        badReads++;
        if (++badInARow == 1) {
            badSinceNs = System.nanoTime();
            RobotLog.ww("PinpointGuard", "Bad read number " + badReads + ". Using " + text(good.pose()));
        }
        if (!noAnswer && ++zerosInARow % RESET_LOOPS == 0) {
            if (zerosInARow == RESET_LOOPS) RobotLog.ww("PinpointGuard", "Pinpoint restarted. Putting back " + text(good.pose()));
            pinpoint.setPose(good.pose());
        }
    }

    private boolean isBad(Pose p) {
        if (Double.isNaN(p.x()) || Double.isNaN(p.y()) || Double.isNaN(p.heading())) return true;
        return good != null && Math.abs(p.x()) < ORIGIN_IN && Math.abs(p.y()) < ORIGIN_IN
                && Math.hypot(p.x() - good.pose().x(), p.y() - good.pose().y()) > JUMP_IN;
    }

    /** True while it has read nothing real for LOST_SEC. The pose is frozen, so don't drive by it. */
    public boolean isLost() { return badInARow > 0 && (System.nanoTime() - badSinceNs) / 1e9 > LOST_SEC; }

    public int getBadReads() { return badReads; }

    @Override public MotionState state() { return good; }

    @Override
    public void setPose(Pose pose) {
        pinpoint.setPose(pose);
        good = MotionState.ofVelocity(pose, com.pedropathing.math.Velocity.zero());
        badInARow = zerosInARow = 0;
    }

    @Override public void reset() { pinpoint.reset(); good = pinpoint.state(); badInARow = zerosInARow = 0; }

    private static String text(Pose p) {
        return String.format(Locale.US, "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
