package teamcode.Utility;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.Subsystems.HeadingAim;
import teamcode.Subsystems.Turret;

/**
 * Draws the robot, turret aim and targets on the FTC Dashboard field view.
 * Pedro coordinates (0-141.5, corner origin, see Field) are shifted to the dashboard's center origin.
 * The dashboard draws its own +x pointing up the screen and +y pointing left.
 * VIEW = DRIVER (default): the field as our drivers see it from their wall. Away from the drivers
 * is up, the drivers' right is right. Red drivers face +x and blue face -x, so the picture turns
 * with the alliance picked in INIT.
 * VIEW = PEDRO: the Pedro visualizer's layout ((0, 0) bottom-left, +x right, +y up), using ROTATION_DEG.
 */
@Config
@Configurable // also editable in Panels (Configurables widget)
public class DashboardField {
    public enum View { DRIVER, PEDRO }
    public static View VIEW = View.DRIVER;
    /** Only for VIEW = PEDRO. 270 = Pedro visualizer layout. */
    public static double ROTATION_DEG = 270;
    public static boolean MIRROR_X = false;
    public static double ROBOT_RADIUS_IN = 9;

    private DashboardField() {}

    /**
     * A dashboard packet with our BioBuzz field instead of the dashboard's built-in field picture
     * (this dashboard version only has the DECODE one). false = no built-in picture or grid.
     */
    public static TelemetryPacket newPacket() {
        TelemetryPacket packet = new TelemetryPacket(false);
        drawBackground(packet.fieldOverlay());
        return packet;
    }

    /** Field border, tile seams (6 x 6 tiles) and the two HIVEs with their CELLs. */
    private static void drawBackground(Canvas c) {
        c.setStroke("#555555").setStrokeWidth(1);
        double tile = Field.SIZE / 6;
        for (int i = 1; i < 6; i++) {
            double[] a = p(i * tile, 0), b = p(i * tile, Field.SIZE);
            c.strokeLine(a[0], a[1], b[0], b[1]);
            a = p(0, i * tile);
            b = p(Field.SIZE, i * tile);
            c.strokeLine(a[0], a[1], b[0], b[1]);
        }
        drawBorder(c);
        drawHive(c, Turret.redLowX, Turret.redLowY, Turret.redHighY, "#ff4444");
        drawHive(c, Turret.blueLowX, Turret.blueLowY, Turret.blueHighY, "#4488ff");
    }

    private static void drawHive(Canvas c, double x, double lowY, double highY, String color) {
        double[] a = p(x, lowY), b = p(x, highY);
        c.setStroke(color).setStrokeWidth(2);
        c.strokeLine(a[0], a[1], b[0], b[1]);
        c.setStrokeWidth(1);
        c.strokeCircle(a[0], a[1], 3);
        c.strokeCircle(b[0], b[1], 3);
    }

    /** One-liner for autos (fixed shooter): draws the field plus a few graphs and sends them. */
    public static void send(double x, double y, double headingRad, HeadingAim aim) {
        TelemetryPacket packet = newPacket();
        draw(packet.fieldOverlay(), x, y, headingRad, aim);
        packet.put("x", x);
        packet.put("y", y);
        packet.put("heading deg", Math.toDegrees(headingRad));
        packet.put("aim error deg", aim.getErrorDeg());
        packet.put("distance to target", aim.getDistanceToTarget());
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    /**
     * Fixed shooter: just the field border, the robot (circle + line out the front) and the CELL
     * it's aiming at (a dot in our alliance color, green when the robot is locked on).
     */
    public static void draw(Canvas c, double x, double y, double headingRad, HeadingAim aim) {
        boolean blueTarget = aim.getTargetX() == Turret.blueHighX || aim.getTargetX() == Turret.blueLowX;
        PanelsDraw.dot(aim.getTargetX(), aim.getTargetY(), 3, aim.isOnTarget() ? "#00C853" : (blueTarget ? "#4488ff" : "#ff4444"));
        PanelsDraw.robot(x, y, headingRad);
        PanelsDraw.send();
        drawBorder(c);
        drawRobot(c, x, y, headingRad);
        double[] t = p(aim.getTargetX(), aim.getTargetY());
        boolean blue = aim.getTargetX() == Turret.blueHighX || aim.getTargetX() == Turret.blueLowX;
        String color = aim.isOnTarget() ? "#00C853" : (blue ? "#4488ff" : "#ff4444");
        c.setStroke(color).setFill(color).setStrokeWidth(1);
        c.fillCircle(t[0], t[1], 3);
    }

    /**
     * Setup checks: the robot where odometry thinks it is, plus a green ring where it really
     * should be. If the two line up on the dashboard, odometry knows where it is on the field.
     */
    public static void sendCheck(double x, double y, double headingRad, double expectX, double expectY) {
        PanelsDraw.ring(expectX, expectY, 3, "#00C853");
        PanelsDraw.robot(x, y, headingRad);
        PanelsDraw.data("off by in", String.format(java.util.Locale.US, "%.1f", Math.hypot(x - expectX, y - expectY)));
        PanelsDraw.send();
        TelemetryPacket packet = newPacket();
        Canvas c = packet.fieldOverlay();
        double[] e = p(expectX, expectY);
        c.setStroke("#00C853").setStrokeWidth(2);
        c.strokeCircle(e[0], e[1], 3);
        drawRobot(c, x, y, headingRad);
        packet.put("x", x);
        packet.put("y", y);
        packet.put("heading deg", Math.toDegrees(headingRad));
        packet.put("off by in", Math.hypot(x - expectX, y - expectY));
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    private static void drawBorder(Canvas c) {
        c.setStroke("#888888").setStrokeWidth(1);
        double[] a = p(0, 0), b = p(Field.SIZE, 0), d = p(Field.SIZE, Field.SIZE), e = p(0, Field.SIZE);
        c.strokePolygon(new double[]{a[0], b[0], d[0], e[0]}, new double[]{a[1], b[1], d[1], e[1]});
    }

    private static void drawRobot(Canvas c, double x, double y, double headingRad) {
        double[] r = p(x, y);
        c.setStroke("#3F51B5").setStrokeWidth(2);
        c.strokeCircle(r[0], r[1], ROBOT_RADIUS_IN);
        double[] hEnd = p(x + Math.cos(headingRad) * ROBOT_RADIUS_IN, y + Math.sin(headingRad) * ROBOT_RADIUS_IN);
        c.strokeLine(r[0], r[1], hEnd[0], hEnd[1]);
    }

    /** One-liner for autos (turret robot): draws the field plus a few graphs and sends them. */
    public static void send(double x, double y, double headingRad, Turret turret) {
        TelemetryPacket packet = newPacket();
        draw(packet.fieldOverlay(), x, y, headingRad, turret);
        packet.put("x", x);
        packet.put("y", y);
        packet.put("heading deg", Math.toDegrees(headingRad));
        packet.put("turret cmd deg", turret.getTurretHeading());
        packet.put("turret actual deg", turret.getActualDeg());
        packet.put("distance to target", turret.getDistanceToTarget());
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    public static void draw(Canvas c, double x, double y, double headingRad, Turret turret) {
        PanelsDraw.robot(x, y, headingRad);
        PanelsDraw.send();
        // field border
        c.setStroke("#888888").setStrokeWidth(1);
        double[] a = p(0, 0), b = p(Field.SIZE, 0), d = p(Field.SIZE, Field.SIZE), e = p(0, Field.SIZE);
        c.strokePolygon(new double[]{a[0], b[0], d[0], e[0]}, new double[]{a[1], b[1], d[1], e[1]});

        // all four targets, the active one filled
        drawTarget(c, Turret.redHighX, Turret.redHighY, "#ff4444", turret);
        drawTarget(c, Turret.redLowX, Turret.redLowY, "#ff4444", turret);
        drawTarget(c, Turret.blueHighX, Turret.blueHighY, "#4488ff", turret);
        drawTarget(c, Turret.blueLowX, Turret.blueLowY, "#4488ff", turret);

        // virtual goal (shoot on the move): purple X where the turret is really aiming
        if (turret.isShootOnTheMove()) {
            double[] v = p(turret.getVirtualTargetX(), turret.getVirtualTargetY());
            c.setStroke("#AA00FF").setStrokeWidth(2);
            c.strokeLine(v[0] - 2.5, v[1] - 2.5, v[0] + 2.5, v[1] + 2.5);
            c.strokeLine(v[0] - 2.5, v[1] + 2.5, v[0] + 2.5, v[1] - 2.5);
        }

        // robot body + heading
        double[] r = p(x, y);
        c.setStroke("#3F51B5").setStrokeWidth(2);
        c.strokeCircle(r[0], r[1], ROBOT_RADIUS_IN);
        double[] hEnd = p(x + Math.cos(headingRad) * ROBOT_RADIUS_IN, y + Math.sin(headingRad) * ROBOT_RADIUS_IN);
        c.strokeLine(r[0], r[1], hEnd[0], hEnd[1]);

        // turret pivot
        double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
        double px = x + cos * Turret.pivotForwardIn - sin * Turret.pivotLeftIn;
        double py = y + sin * Turret.pivotForwardIn + cos * Turret.pivotLeftIn;
        double[] pv = p(px, py);
        double len = Math.max(12, turret.getDistanceToTarget());

        // thin green = commanded aim, thick = where the turret actually is (green on target, orange not yet)
        double cmd = headingRad + Math.toRadians(turret.getTurretHeading());
        double act = headingRad + Math.toRadians(turret.getActualDeg());
        double[] cEnd = p(px + Math.cos(cmd) * len, py + Math.sin(cmd) * len);
        double[] aEnd = p(px + Math.cos(act) * len, py + Math.sin(act) * len);
        c.setStroke("#00C853").setStrokeWidth(1);
        c.strokeLine(pv[0], pv[1], cEnd[0], cEnd[1]);
        c.setStroke(turret.isOnTarget() ? "#00C853" : "#FF9100").setStrokeWidth(2);
        c.strokeLine(pv[0], pv[1], aEnd[0], aEnd[1]);
    }

    private static void drawTarget(Canvas c, double tx, double ty, String color, Turret turret) {
        double[] t = p(tx, ty);
        boolean active = Math.abs(tx - turret.getTurretTargetX()) < 1e-6
                && Math.abs(ty - turret.getTurretTargetY()) < 1e-6;
        c.setStroke(color).setFill(color).setStrokeWidth(1);
        if (active) c.fillCircle(t[0], t[1], 3);
        else c.strokeCircle(t[0], t[1], 3);
    }

    /** Pedro field inches -> dashboard canvas inches. */
    private static double[] p(double x, double y) {
        double dx = x - Field.CENTER, dy = y - Field.CENTER;
        if (MIRROR_X) dx = -dx;
        double deg = VIEW == View.PEDRO ? ROTATION_DEG
                : (new PoseStorage().getAlliance() == PoseStorage.Alliance.BLUE ? 180 : 0);
        double rot = Math.toRadians(deg);
        double cr = Math.cos(rot), sr = Math.sin(rot);
        return new double[]{dx * cr - dy * sr, dx * sr + dy * cr};
    }
}
