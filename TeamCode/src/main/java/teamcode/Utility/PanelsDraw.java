package teamcode.Utility;

import com.bylazar.field.CanvasRotation;
import com.bylazar.field.FieldManager;
import com.bylazar.field.FieldPresetParams;
import com.bylazar.field.PanelsField;
import com.bylazar.panels.Panels;
import com.bylazar.telemetry.PanelsTelemetry;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.util.HashMap;
import java.util.Map;
import java.util.UUID;

import teamcode.ComplexMath.Storage.PoseStorage;

/**
 * Draws on the Panels field (192.168.43.1:8001), next to FTC Dashboard. DashboardField calls
 * this, so everything drawn for FTC Dashboard shows up in Panels too.
 *
 * Panels' field picture (BioBuzz, built in) is 144 in wide, ours is 141.5, so every position
 * is scaled by 144 / 141.5 to land on the picture's walls. Their own Pedro preset skips this
 * and is off by up to 1.25 in at the walls.
 *
 * The view follows DashboardField.VIEW: DRIVER = our drivers' view (red wall at the bottom for
 * red, the picture turned 180 deg for blue), PEDRO = the Pedro visualizer's layout.
 * tools/preview draws with the same scale and preset; there (2026-12-13) the picture's hives and
 * cells line up with Utility/Field.java (red hive lower, x 58). NOT yet checked on the robot.
 *
 * The robot is drawn as our CAD render (14 in wide, ~19 in long with the intake). Panels can't
 * rotate pictures, so there's one copy every 5 deg in assets/team/robot/, made by
 * tools/robot-sprites/make_sprites.py. They load on a background thread the first time someone
 * watches; until then (or if they're missing) the robot is a circle.
 */
public final class PanelsDraw {
    private PanelsDraw() {}

    /** Off = skip Panels drawing entirely. */
    public static boolean ENABLED = true;

    /**
     * Only does any work while a browser has the Panels page open. With nobody watching (a
     * match), every call here returns right away, so Panels costs our loop nothing. Panels' own
     * servers run on their own threads either way; to stop those too, run "Enable/Disable
     * Panels" from the Driver Station (it remembers the setting across restarts).
     */
    private static boolean watching() {
        if (!ENABLED) return false;
        try {
            return Panels.INSTANCE.getClientsCount() > 0;
        } catch (RuntimeException | LinkageError e) {
            return false;
        }
    }

    private static final double K = 144.0 / Field.SIZE;
    private static final double LINE_IN = 0.8;

    private static FieldManager field() { return PanelsField.INSTANCE.getField(); }

    /** Our field (0-141.5, Pedro frame) onto the picture. */
    private static FieldPresetParams preset() {
        CanvasRotation rot;
        if (DashboardField.VIEW == DashboardField.View.PEDRO) rot = CanvasRotation.DEG_90;
        else rot = new PoseStorage().getAlliance() == PoseStorage.Alliance.BLUE ? CanvasRotation.DEG_180 : CanvasRotation.DEG_0;
        return new FieldPresetParams("BioBuzz 141.5", -72.0, -72.0, rot, false, true, false);
    }

    // ---- robot picture ----
    private static final String SPRITE_DIR = "team/robot/";
    private static volatile UUID[] sprites;     // index = heading / step
    private static volatile boolean spritesStarted;
    private static int spriteStepDeg = 5;
    private static double spriteSizeIn = 29;

    /** Loads the turned robot pictures once, off the loop thread. */
    private static void loadSprites() {
        if (spritesStarted) return;
        spritesStarted = true;
        Thread t = new Thread(() -> {
            try {
                android.content.res.AssetManager assets = AppUtil.getInstance().getApplication().getAssets();
                for (String line : new String(read(assets.open(SPRITE_DIR + "sprites.txt")), "UTF-8").split("\n")) {
                    String[] kv = line.trim().split("=");
                    if (kv.length != 2) continue;
                    if (kv[0].equals("step_deg")) spriteStepDeg = Integer.parseInt(kv[1]);
                    if (kv[0].equals("size_in")) spriteSizeIn = Double.parseDouble(kv[1]);
                }
                int n = 360 / spriteStepDeg;
                UUID[] ids = new UUID[n];
                Map<UUID, String> add = new HashMap<>();
                for (int i = 0; i < n; i++) {
                    byte[] png = read(assets.open(SPRITE_DIR + String.format(java.util.Locale.US, "robot_%03d.png", i * spriteStepDeg)));
                    ids[i] = UUID.randomUUID();
                    add.put(ids[i], android.util.Base64.encodeToString(png, android.util.Base64.NO_WRAP));
                }
                // All at once: Panels resends every picture each time one is added.
                FieldManager f = field();
                f.getImages().putAll(add);
                f.getSendImages().invoke(f.getImages());
                sprites = ids;
            } catch (Exception | LinkageError e) {
                // no pictures: keep drawing the circle
            }
        }, "PanelsRobotSprites");
        t.setDaemon(true);
        t.start();
    }

    private static byte[] read(InputStream in) throws java.io.IOException {
        try (InputStream s = in; ByteArrayOutputStream out = new ByteArrayOutputStream()) {
            byte[] buf = new byte[8192];
            int r;
            while ((r = s.read(buf)) > 0) out.write(buf, 0, r);
            return out.toByteArray();
        }
    }

    public static void robot(double x, double y, double headingRad) {
        if (!watching()) return;
        try {
            FieldManager f = field();
            loadSprites();
            UUID[] pics = sprites;
            if (pics != null) {
                double deg = Math.toDegrees(headingRad) % 360;
                if (deg < 0) deg += 360;
                int i = (int) Math.round(deg / spriteStepDeg) % pics.length;
                double half = spriteSizeIn / 2;
                f.moveCursor((x - half) * K, (y - half) * K);
                f.img(spriteSizeIn * K, spriteSizeIn * K, pics[i]);
                return;
            }
            double r = DashboardField.ROBOT_RADIUS_IN;
            f.setStyle("transparent", "#3F51B5", LINE_IN);
            f.moveCursor(x * K, y * K);
            f.circle(r * K);
            f.line((x + Math.cos(headingRad) * r) * K, (y + Math.sin(headingRad) * r) * K);
        } catch (RuntimeException ignored) {
            // Panels not up yet: never let the dashboard stop the robot
        }
    }

    /** Hollow ring, e.g. where the robot should end up. */
    public static void ring(double x, double y, double radius, String color) {
        if (!watching()) return;
        try {
            FieldManager f = field();
            f.setStyle("transparent", color, LINE_IN);
            f.moveCursor(x * K, y * K);
            f.circle(radius * K);
        } catch (RuntimeException ignored) {
        }
    }

    /** Filled dot, e.g. the target. */
    public static void dot(double x, double y, double radius, String color) {
        if (!watching()) return;
        try {
            FieldManager f = field();
            f.setStyle(color, color, 0.0);
            f.moveCursor(x * K, y * K);
            f.circle(radius * K);
        } catch (RuntimeException ignored) {
        }
    }

    public static void data(String key, Object value) {
        if (!watching()) return;
        try {
            PanelsTelemetry.INSTANCE.getTelemetry().addData(key, value);
        } catch (RuntimeException ignored) {
        }
    }

    /** Send what was drawn since the last send. Call once per loop, after drawing. */
    public static void send() {
        if (!watching()) return;
        try {
            FieldManager f = field();
            f.setOffsets(preset());
            f.update();
            PanelsTelemetry.INSTANCE.getTelemetry().update();
        } catch (RuntimeException ignored) {
        }
    }
}
