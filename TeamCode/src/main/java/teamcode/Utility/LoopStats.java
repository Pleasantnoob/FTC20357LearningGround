package teamcode.Utility;

/**
 * Loop timing, so we measure loop speed instead of guessing.
 *
 *   LoopStats loop = new LoopStats();
 *   while (opModeIsActive()) {
 *       loop.tick();
 *       ...
 *       if (loop.every(LoopStats.REPORT_MS)) { telemetry / dashboard; }
 *   }
 *
 * Telemetry and dashboard packets are slow (they build strings and send over Wi-Fi), so OpModes
 * send them every REPORT_MS instead of every loop. The robot still runs every loop.
 */
public class LoopStats {
    /** How often to send telemetry / dashboard. 50 ms = 20 times a second, plenty for people. */
    public static long REPORT_MS = 50;

    private long lastNs = -1, lastReportNs = -1, windowStartNs = -1;
    private double lastMs, maxMs, windowMaxMs, sumMs;
    private int count, windowCount;
    private double avgMs;

    /** Call once at the top of every loop. */
    public void tick() {
        long now = System.nanoTime();
        if (lastNs > 0) {
            lastMs = (now - lastNs) / 1e6;
            windowMaxMs = Math.max(windowMaxMs, lastMs);
            sumMs += lastMs;
            windowCount++;
        }
        lastNs = now;
        if (windowStartNs < 0) windowStartNs = now;
        // average and worst over the last second
        if (now - windowStartNs >= 1_000_000_000L && windowCount > 0) {
            avgMs = sumMs / windowCount;
            maxMs = windowMaxMs;
            sumMs = 0;
            windowMaxMs = 0;
            windowCount = 0;
            windowStartNs = now;
        }
        count++;
    }

    /** True once every periodMs (and on the first call). */
    public boolean every(long periodMs) {
        long now = System.nanoTime();
        if (lastReportNs < 0 || now - lastReportNs >= periodMs * 1_000_000L) {
            lastReportNs = now;
            return true;
        }
        return false;
    }

    public double lastMs() { return lastMs; }
    /** Average loop over the last full second. */
    public double avgMs() { return avgMs; }
    /** Slowest loop in the last full second. */
    public double maxMs() { return maxMs; }

    /** e.g. "12.3 ms avg, 30.1 max (81 Hz)" */
    public String summary() {
        return String.format(java.util.Locale.US, "%.1f ms avg, %.1f max (%.0f Hz)",
                avgMs, maxMs, avgMs > 0 ? 1000 / avgMs : 0);
    }
}
