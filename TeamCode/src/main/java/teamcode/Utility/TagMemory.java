package teamcode.Utility;

import java.util.HashMap;
import java.util.Map;

/**
 * Fixes odometry drift with AprilTags, without needing to know where the tags are on the field.
 *
 * The first time the robot gets a steady look at a tag, it remembers where that tag is according
 * to odometry (which is still fresh). When it sees the same tag later and odometry disagrees, the
 * tag didn't move, so the robot's position is what's wrong, and the difference is the drift.
 *
 * HIVE tags do move: they swing with the see-saw. The same tag at a different height is
 * remembered as a different tag, so a tipped hive never causes a wrong fix.
 *
 * Only x and y are fixed. The Pinpoint's heading is better than what one tag gives.
 * Plain Java, so it can be tested on a laptop. Static memory: what auto saw helps TeleOp.
 */
public class TagMemory {
    /** Only look while the robot is slower than this; a moving camera sees where it WAS. */
    public static double MAX_SPEED_IN = 6, MAX_TURN_DEG = 15;
    /** Ignore tags farther than this (inches): a degree of heading error is an inch at 57 in. */
    public static double MAX_RANGE_IN = 70;
    /** Looks averaged into one answer, and how much they may disagree (inches). */
    public static int LOOKS = 10;
    public static double MAX_SPREAD_IN = 1.0;
    /** Smaller than this isn't worth fixing; bigger than MAX_FIX is a mistake, not drift. */
    public static double MIN_FIX_IN = 0.75, MAX_FIX_IN = 12;
    /** Same tag, but this much higher or lower = the hive tipped. */
    public static double SAME_HEIGHT_IN = 3;

    private static class Tag { double x, y, z; }
    private static final Map<String, Tag> known = new HashMap<>();

    /** Forget every tag. Call it whenever the robot's position is set by hand or by an auto. */
    public static void forget() { known.clear(); }
    public static int remembered() { return known.size(); }

    private int id = -1, n = 0;
    private double sx, sy, sz, minX, maxX, minY, maxY;
    private double lastOff = 0;
    private int fixes = 0, refused = 0;

    /** How far off odometry was at the last look at a remembered tag, inches. */
    public double lastOffIn() { return lastOff; }
    public int fixes() { return fixes; }
    public int refused() { return refused; }

    /**
     * One look at one tag. Robot pose in inches / radians, tag in the robot frame (forward, left,
     * up). Returns {dx, dy} to add to the robot's position, or null.
     */
    public double[] look(int tagId, double x, double y, double h, double speed, double turnDeg,
                         double forward, double left, double up) {
        if (speed > MAX_SPEED_IN || Math.abs(turnDeg) > MAX_TURN_DEG || Math.hypot(forward, left) > MAX_RANGE_IN) {
            n = 0;
            return null;
        }
        double c = Math.cos(h), s = Math.sin(h);
        double tx = x + forward * c - left * s, ty = y + forward * s + left * c;
        if (tagId != id || n == 0) {
            id = tagId;
            n = 0;
            sx = sy = sz = 0;
            minX = maxX = tx;
            minY = maxY = ty;
        }
        sx += tx; sy += ty; sz += up; n++;
        minX = Math.min(minX, tx); maxX = Math.max(maxX, tx);
        minY = Math.min(minY, ty); maxY = Math.max(maxY, ty);
        if (Math.max(maxX - minX, maxY - minY) > MAX_SPREAD_IN) { n = 0; return null; }
        if (n < LOOKS) return null;
        double ax = sx / n, ay = sy / n, az = sz / n;
        n = 0;

        String key = null;
        for (int i = 0; i < 6 && known.containsKey(id + "/" + i); i++) {
            if (Math.abs(known.get(id + "/" + i).z - az) < SAME_HEIGHT_IN) key = id + "/" + i;
        }
        if (key == null) {
            Tag t = new Tag();
            t.x = ax; t.y = ay; t.z = az;
            int i = 0;
            while (known.containsKey(id + "/" + i)) i++;
            known.put(id + "/" + i, t);
            return null;
        }
        Tag t = known.get(key);
        double dx = t.x - ax, dy = t.y - ay;
        lastOff = Math.hypot(dx, dy);
        if (lastOff < MIN_FIX_IN) return null;
        if (lastOff > MAX_FIX_IN) { refused++; return null; }
        fixes++;
        return new double[]{dx, dy};
    }
}
