package teamcode.Utility;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import teamcode.Subsystems.HeadingAim;
import teamcode.Subsystems.Turret;

/**
 * Draws the robot, turret aim and targets on the FTC Dashboard field view.
 * Pedro coordinates (0-141.5, corner origin, see Field) are shifted to the dashboard's center origin.
 * If the drawing is rotated relative to the real field, change ROTATION_DEG (0/90/180/270)
 * or MIRROR_X in the dashboard.
 */
@Config
public class DashboardField {

    public static double ROTATION_DEG = 0;
    public static boolean MIRROR_X = false;
    public static double ROBOT_RADIUS_IN = 9;

    private DashboardField() {}

    /** One-liner for autos (fixed shooter): draws the field plus a few graphs and sends them. */
    public static void send(double x, double y, double headingRad, HeadingAim aim) {
        TelemetryPacket packet = new TelemetryPacket();
        draw(packet.fieldOverlay(), x, y, headingRad, aim);
        packet.put("x", x);
        packet.put("y", y);
        packet.put("heading deg", Math.toDegrees(headingRad));
        packet.put("aim error deg", aim.getErrorDeg());
        packet.put("distance to target", aim.getDistanceToTarget());
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    /**
     * Fixed shooter: robot, the four CELLs (ours filled), a thin line to the target and a thick
     * line where the shooter points (green when locked on, orange when not).
     */
    public static void draw(Canvas c, double x, double y, double headingRad, HeadingAim aim) {
        drawBorder(c);
        drawTarget(c, Turret.redHighX, Turret.redHighY, "#ff4444", aim.getTargetX(), aim.getTargetY());
        drawTarget(c, Turret.redLowX, Turret.redLowY, "#ff4444", aim.getTargetX(), aim.getTargetY());
        drawTarget(c, Turret.blueHighX, Turret.blueHighY, "#4488ff", aim.getTargetX(), aim.getTargetY());
        drawTarget(c, Turret.blueLowX, Turret.blueLowY, "#4488ff", aim.getTargetX(), aim.getTargetY());
        drawRobot(c, x, y, headingRad);

        double[] r = p(x, y);
        double len = Math.max(12, aim.getDistanceToTarget());
        double shot = headingRad + Math.toRadians(HeadingAim.SHOOTER_ANGLE_DEG);
        double[] t = p(aim.getTargetX(), aim.getTargetY());
        double[] sEnd = p(x + Math.cos(shot) * len, y + Math.sin(shot) * len);
        c.setStroke("#00C853").setStrokeWidth(1);
        c.strokeLine(r[0], r[1], t[0], t[1]);
        c.setStroke(aim.isOnTarget() ? "#00C853" : "#FF9100").setStrokeWidth(2);
        c.strokeLine(r[0], r[1], sEnd[0], sEnd[1]);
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

    private static void drawTarget(Canvas c, double tx, double ty, String color, double activeX, double activeY) {
        double[] t = p(tx, ty);
        boolean active = Math.abs(tx - activeX) < 1e-6 && Math.abs(ty - activeY) < 1e-6;
        c.setStroke(color).setFill(color).setStrokeWidth(1);
        if (active) c.fillCircle(t[0], t[1], 3);
        else c.strokeCircle(t[0], t[1], 3);
    }

    /** One-liner for autos (turret robot): draws the field plus a few graphs and sends them. */
    public static void send(double x, double y, double headingRad, Turret turret) {
        TelemetryPacket packet = new TelemetryPacket();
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
        double rot = Math.toRadians(ROTATION_DEG);
        double cr = Math.cos(rot), sr = Math.sin(rot);
        return new double[]{dx * cr - dy * sr, dx * sr + dy * cr};
    }
}
