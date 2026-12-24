package sim;

import java.lang.reflect.Constructor;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Random;

import teamcode.Subsystems.Vision;
import teamcode.Utility.CameraMount;
import teamcode.Utility.Field;

/**
 * Checks the camera math against a pretend hive: can setup page 6 find a camera mounted somewhere
 * random, and does Vision know which cell is up from anywhere around the hive?
 * Red hive, audience side up. Readings get noise like a real picture's (about a third of a pixel).
 */
public class CameraCheck {
    static final double[] TAG_X = {-6.5, -2.75, 2.75, 6.5};
    static final double PIXELS = 320 / Math.tan(Math.toRadians(54.5 / 2)), UP_OUT = 14.5, DOWN_OUT = 12.9;
    static final Random R = new Random(1);

    /** What the camera reads for every tag in view: {id, x, y, z}. */
    static List<double[]> picture(CameraMount m, double x, double y, double h) {
        List<double[]> out = new ArrayList<>();
        for (int cell = 0; cell < 2; cell++) {
            boolean up = cell == 0;
            for (int i = 0; i < 4; i++) {
                double tx = Field.RED_HIVE_X + TAG_X[i], ty = Field.CENTER + (up ? -UP_OUT : DOWN_OUT);
                double tz = up ? Field.UP_TAG_HEIGHT : Field.DOWN_TAG_HEIGHT;
                double dx = tx - x, dy = ty - y;
                // both cells' tags lean 30 degrees toward the audience side
                double[] zero = m.toRobot(0, 0, 0), rx = m.toRobot(1, 0, 0), ry = m.toRobot(0, 1, 0), rz = m.toRobot(0, 0, 1);
                double[] r = {dx * Math.cos(h) + dy * Math.sin(h) - zero[0], -dx * Math.sin(h) + dy * Math.cos(h) - zero[1], tz - zero[2]};
                double cx = 0, cy = 0, cz = 0;
                for (int k = 0; k < 3; k++) { cx += r[k] * (rx[k] - zero[k]); cy += r[k] * (ry[k] - zero[k]); cz += r[k] * (rz[k] - zero[k]); }
                double dist = Math.sqrt(cx * cx + cy * cy + cz * cz);
                double camY = y + zero[0] * Math.sin(h) + zero[1] * Math.cos(h);
                double facing = ((camY - ty) * -0.5 + (zero[2] - tz) * -Math.cos(Math.toRadians(30))) / dist;
                if (cz < 5 || facing < 0.5 || Math.abs(cx / cz) > 0.94 * Math.tan(Math.toRadians(27.25)) || Math.abs(cy / cz) > 0.94 * Math.tan(Math.toRadians(21))) continue;
                double z = cz * (1 + R.nextGaussian() * 0.3 * cz / (3.25 * PIXELS));
                out.add(new double[]{(up ? 34 : 30) + i, (cx / cz + R.nextGaussian() * 0.3 / PIXELS) * z, (cy / cz + R.nextGaussian() * 0.3 / PIXELS) * z, z});
            }
        }
        return out;
    }

    static double u(double lo, double hi) { return lo + R.nextDouble() * (hi - lo); }

    public static void main(String[] a) throws Exception {
        Vision v = new Vision(null);
        Constructor<?> tag = Vision.Tag.class.getDeclaredConstructors()[0];
        Method up = Vision.class.getDeclaredMethod("upInFrame", EnumMap.class, Vision.Cell.class, Vision.Cell.class);
        tag.setAccessible(true);
        up.setAccessible(true);
        double worstIn = 0, worstDeg = 0;
        int right = 0, wrong = 0, both = 0, onlyDown = 0, caught = 0, tries = 30;
        long slowest = 0;
        for (int n = 0; n < tries; n++) {
            CameraMount real = new CameraMount(u(-4, 9), u(-3, 3), u(7, 13), u(-4, 4), u(37, 47), u(-3, 3));
            for (int down = 0; down < 2; down++) {
                List<CameraMount.Look> looks = new ArrayList<>();
                for (int i = 0; i < 3000 && CameraMount.coverage(looks) < 1; i++) {
                    double x = Field.RED_HIVE_X + u(-22, 22), y = Field.CENTER - UP_OUT - u(36, 64);
                    double h = Math.atan2(Field.CENTER - UP_OUT - y, Field.RED_HIVE_X - x) + Math.toRadians(u(-14, 14));
                    // odometry starts wherever the robot was, so it's shifted and turned against the field
                    double c = Math.cos(0.7), s = Math.sin(0.7);
                    double ox = x * c - y * s + R.nextGaussian() * 0.1, oy = x * s + y * c + R.nextGaussian() * 0.1;
                    for (double[] t : picture(real, x, y, h)) {
                        if ((t[0] < 34) == (down == 1)) looks.add(new CameraMount.Look((int) t[0], ox, oy, h + 0.7, t[1], t[2], t[3]));
                    }
                }
                if (looks.isEmpty()) continue;
                long t0 = System.nanoTime();
                CameraMount.Fit f = CameraMount.solve(looks, Field.UP_TAG_HEIGHT);
                slowest = Math.max(slowest, System.nanoTime() - t0);
                if (down == 1) { onlyDown++; if (f.mount.up > 20) caught++; continue; }
                CameraMount m = f.mount;
                worstIn = Math.max(worstIn, Math.max(Math.hypot(m.forward - real.forward, m.left - real.left), Math.abs(m.up - real.up)));
                worstDeg = Math.max(worstDeg, Math.max(Math.abs(m.yaw - real.yaw), Math.max(Math.abs(m.pitch - real.pitch), Math.abs(m.roll - real.roll))));
                Vision.setMount(m);
            }
            for (int i = 0; i < 400; i++) {
                double x = Field.RED_HIVE_X + u(-45, 45), y = Field.CENTER - u(38, 70);
                double h = Math.atan2(Field.LOW_CELL_Y - y, Field.RED_HIVE_X - x) + Math.toRadians(u(-25, 25));
                v.getTags().clear();
                EnumMap<Vision.Cell, Boolean> seen = new EnumMap<>(Vision.Cell.class);
                for (double[] t : picture(real, x, y, h)) {
                    v.getTags().add((Vision.Tag) tag.newInstance((int) t[0], t[1], t[2], t[3]));
                    seen.put(Vision.Cell.forTag((int) t[0]), true);
                }
                if (seen.isEmpty()) continue;
                if (seen.size() == 2) both++;
                if (up.invoke(v, seen, Vision.Cell.RED_FAR, Vision.Cell.RED_AUDIENCE) == Vision.Cell.RED_AUDIENCE) right++; else wrong++;
            }
        }
        System.out.printf("Camera mount from hive tags, %d random mounts: worst miss %.2f in, %.2f deg (slowest solve %d ms)%n", tries, worstIn, worstDeg, slowest / 1_000_000);
        System.out.printf("Stood at the tipped-down cell's tags: caught %d of %d%n", caught, onlyDown);
        System.out.printf("Which cell is up: right %d, wrong %d (saw both cells %d times)%n", right, wrong, both);
        System.out.println(worstIn < 1.5 && worstDeg < 1.5 && wrong == 0 && caught == onlyDown ? "Camera: ok" : "Camera: WRONG");
        System.exit(0);
    }
}
