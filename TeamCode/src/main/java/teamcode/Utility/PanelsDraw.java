package teamcode.Utility;

import com.bylazar.field.CanvasRotation;
import com.bylazar.field.FieldManager;
import com.bylazar.field.FieldPresetParams;
import com.bylazar.field.PanelsField;
import com.bylazar.panels.Panels;
import com.bylazar.telemetry.PanelsTelemetry;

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

    public static void robot(double x, double y, double headingRad) {
        if (!watching()) return;
        try {
            FieldManager f = field();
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
