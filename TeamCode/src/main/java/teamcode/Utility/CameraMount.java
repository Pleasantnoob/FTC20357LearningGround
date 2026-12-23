package teamcode.Utility;

import java.util.ArrayList;
import java.util.List;

/**
 * Where the camera sits on the robot, and the math that finds it. Plain Java, so it can be tested
 * on a laptop.
 *
 * Robot frame: forward / left from the center of rotation, up from the floor (inches).
 * Pitch + = tilted up, yaw + = turned left, roll + = clockwise as the camera sees it (degrees).
 * Camera frame (Limelight): x right, y down, z out of the lens.
 *
 * solve(): the robot is pushed around in front of one tag that doesn't move. Odometry says where
 * the robot was, the camera says where the tag was from there. Only one mount makes all of those
 * agree that the tag stayed still, so nothing has to be measured except the tag's height.
 */
public class CameraMount {
    public double forward, left, up, yaw, pitch, roll;

    public CameraMount(double forward, double left, double up, double yaw, double pitch, double roll) {
        this.forward = forward;
        this.left = left;
        this.up = up;
        this.yaw = yaw;
        this.pitch = pitch;
        this.roll = roll;
    }

    /** A tag position in the camera frame -> robot frame {forward, left, up}. */
    public double[] toRobot(double x, double y, double z) {
        double[] v = rotate(Math.toRadians(yaw), Math.toRadians(pitch), Math.toRadians(roll), x, y, z);
        return new double[]{v[0] + forward, v[1] + left, v[2] + up};
    }

    private static double[] rotate(double yaw, double pitch, double roll, double x, double y, double z) {
        double f = z, l = -x, u = -y;
        double cr = Math.cos(roll), sr = Math.sin(roll);
        double l1 = l * cr - u * sr, u1 = l * sr + u * cr;
        double cp = Math.cos(pitch), sp = Math.sin(pitch);
        double f2 = f * cp - u1 * sp, u2 = f * sp + u1 * cp;
        double cy = Math.cos(yaw), sy = Math.sin(yaw);
        return new double[]{f2 * cy - l1 * sy, f2 * sy + l1 * cy, u2};
    }

    /** One look at the tag: robot pose (inches, radians) and the tag in the camera frame (inches). */
    public static class Look {
        final double x, y, h, cx, cy, cz;
        public Look(double x, double y, double h, double cx, double cy, double cz) {
            this.x = x; this.y = y; this.h = h; this.cx = cx; this.cy = cy; this.cz = cz;
        }
    }

    /** The answer, and how well it fits (inches; under about 0.7 is good). */
    public static class Fit {
        public CameraMount mount;
        public double errorIn;
        public int used;
    }

    /** How ready a set of looks is, 0..1: it needs enough of them, turned and moved enough. */
    public static double coverage(List<Look> looks) {
        if (looks.isEmpty()) return 0;
        return Math.min(looks.size() / 40.0, Math.min(turnedDeg(looks) / 50, moved(looks) / 15));
    }

    /** Degrees between the most-left and most-right look (assumes under 180, the tag has to stay in view). */
    public static double turnedDeg(List<Look> looks) {
        double lo = 0, hi = 0;
        for (Look k : looks) {
            double d = Math.atan2(Math.sin(k.h - looks.get(0).h), Math.cos(k.h - looks.get(0).h));
            lo = Math.min(lo, d);
            hi = Math.max(hi, d);
        }
        return Math.toDegrees(hi - lo);
    }

    /** Farthest any look was from the first one, inches. */
    public static double moved(List<Look> looks) {
        double m = 0;
        for (Look k : looks) m = Math.max(m, Math.hypot(k.x - looks.get(0).x, k.y - looks.get(0).y));
        return m;
    }

    /** Needs about 40 looks with 50 degrees of turning. tagHeight = tag center off the floor. */
    public static Fit solve(List<Look> looks, double tagHeight) {
        double[] best = null;
        double bestErr = Double.MAX_VALUE;
        List<Look> use = new ArrayList<>(looks);
        for (int start = 0; start < 4; start++) { // the camera could face any side
            double[] p = fit(use, new double[]{start * Math.PI / 2, 0, 0, 0, 0, 0, 0, 0});
            double e = rms(use, p);
            if (e < bestErr) { bestErr = e; best = p; }
        }
        // one more pass without the looks that don't fit (a blurry frame)
        List<Look> good = new ArrayList<>();
        for (Look k : use) if (norm(residual(k, best)) < Math.max(1, 2.5 * bestErr)) good.add(k);
        if (good.size() >= 12) {
            use = good;
            best = fit(use, best);
        }
        Fit f = new Fit();
        if (Math.cos(best[1]) < 0) { // same rotation, written with the pitch under 90
            best[0] += Math.PI;
            best[1] = Math.PI - best[1];
            best[2] += Math.PI;
        }
        f.mount = new CameraMount(best[3], best[4], best[7] + tagHeight, deg(best[0]), deg(best[1]), deg(best[2]));
        f.errorIn = rms(use, best);
        f.used = use.size();
        return f;
    }

    private static double deg(double rad) { return Math.toDegrees(Math.atan2(Math.sin(rad), Math.cos(rad))); }
    private static double norm(double[] v) { return Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

    // p = yaw, pitch, roll, forward, left, tag x, tag y, (camera height - tag height)
    private static double[] residual(Look k, double[] p) {
        double[] r = rotate(p[0], p[1], p[2], k.cx, k.cy, k.cz);
        double f = r[0] + p[3], l = r[1] + p[4], c = Math.cos(k.h), s = Math.sin(k.h);
        return new double[]{k.x + f * c - l * s - p[5], k.y + f * s + l * c - p[6], r[2] + p[7]};
    }

    private static double rms(List<Look> looks, double[] p) {
        double sum = 0;
        for (Look k : looks) { double n = norm(residual(k, p)); sum += n * n; }
        return Math.sqrt(sum / looks.size());
    }

    /** Levenberg-Marquardt least squares. */
    private static double[] fit(List<Look> looks, double[] start) {
        int n = start.length;
        double[] p = start.clone();
        double damp = 1e-2, err = rms(looks, p);
        for (int iter = 0; iter < 80; iter++) {
            double[][] a = new double[n][n + 1];
            for (Look k : looks) {
                double[] r = residual(k, p);
                double[][] j = new double[n][];
                for (int i = 0; i < n; i++) {
                    double[] q = p.clone();
                    q[i] += 1e-5;
                    double[] rq = residual(k, q);
                    j[i] = new double[]{(rq[0] - r[0]) / 1e-5, (rq[1] - r[1]) / 1e-5, (rq[2] - r[2]) / 1e-5};
                }
                for (int i = 0; i < n; i++) {
                    for (int m = 0; m < n; m++) a[i][m] += j[i][0] * j[m][0] + j[i][1] * j[m][1] + j[i][2] * j[m][2];
                    a[i][n] -= j[i][0] * r[0] + j[i][1] * r[1] + j[i][2] * r[2];
                }
            }
            for (int i = 0; i < n; i++) a[i][i] *= 1 + damp;
            for (int i = 0; i < n; i++) a[i][i] += 1e-9;
            double[] d = linear(a);
            double[] next = p.clone();
            for (int i = 0; i < n; i++) next[i] += d[i];
            double e = rms(looks, next);
            if (e < err) {
                boolean done = err - e < 1e-7;
                p = next;
                err = e;
                damp = Math.max(1e-9, damp / 5);
                if (done) break;
            } else {
                damp *= 8;
                if (damp > 1e9) break;
            }
        }
        return p;
    }

    /** Gaussian elimination on [A | b]. */
    private static double[] linear(double[][] a) {
        int n = a.length;
        for (int c = 0; c < n; c++) {
            int best = c;
            for (int r = c + 1; r < n; r++) if (Math.abs(a[r][c]) > Math.abs(a[best][c])) best = r;
            double[] t = a[c]; a[c] = a[best]; a[best] = t;
            if (Math.abs(a[c][c]) < 1e-15) continue;
            for (int r = 0; r < n; r++) {
                if (r == c) continue;
                double m = a[r][c] / a[c][c];
                for (int k = c; k <= n; k++) a[r][k] -= m * a[c][k];
            }
        }
        double[] x = new double[n];
        for (int i = 0; i < n; i++) x[i] = Math.abs(a[i][i]) < 1e-15 ? 0 : a[i][n] / a[i][i];
        return x;
    }
}
