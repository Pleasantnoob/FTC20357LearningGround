package teamcode.pedro;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Live numbers for the tuner page (and FTC Dashboard, which gets the same packets).
 *
 * The page turns these into tiles, graphs and the movement trail by NAME, so nothing on the page
 * changes when a step adds a number:
 *   "intake (A)"          a number with its unit. Numbers with the same unit share one graph.
 *   "limit: ... (A)"      drawn as a dashed line on that unit's graph.
 *   pose(...)             draws the movement trail.
 *   status("...")         the big line saying what's happening right now.
 *   progress(0..1)        the progress bar.
 */
public final class Live {
    private static final long SEND_NS = 50_000_000L; // 20 a second is plenty for a graph
    private final Map<String, Object> values = new LinkedHashMap<>();
    private long lastSend = 0;

    public Live put(String name, double value) {
        values.put(name, Double.isNaN(value) || Double.isInfinite(value) ? 0 : Math.round(value * 1000) / 1000.0);
        return this;
    }

    public Live status(String text) { values.put("status", text); return this; }

    public Live progress(double fraction) { return put("progress", Math.max(0, Math.min(1, fraction))); }

    public Live pose(Pose p) {
        return put("pose x (in)", p.x()).put("pose y (in)", p.y()).put("pose heading (deg)", Math.toDegrees(p.heading()));
    }

    /** Where the robot should end up; a ring on the trail. */
    public Live goal(double x, double y) { return put("goal x", x).put("goal y", y); }

    /** Sends at most 20 times a second. Call it every loop. */
    public void send() {
        long now = System.nanoTime();
        if (now - lastSend < SEND_NS) return;
        sendNow();
    }

    /** Sends right away (for a last message before a step ends). */
    public void sendNow() {
        lastSend = System.nanoTime();
        TelemetryPacket p = new TelemetryPacket(false);
        for (Map.Entry<String, Object> e : values.entrySet()) p.put(e.getKey(), e.getValue());
        FtcDashboard dash = FtcDashboard.getInstance();
        if (dash != null) dash.sendTelemetryPacket(p);
    }
}
