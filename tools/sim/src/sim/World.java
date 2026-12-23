package sim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.ServoConfigurationType;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;
import java.util.Random;

import teamcode.RobotMap;
import teamcode.pedro.Constants;

/**
 * A pretend robot: fake motors, servos and Pinpoint that the real robot code drives.
 *
 * Measured on the robot (2026-12-12): top speeds, coasting. Braking matches Pedro's brake numbers
 * (about 0.7 g). Guessed: how hard it speeds up, how fast it turns, how fast pollen feeds.
 * The flywheel model is fitted to the 2026-12-18 logs.
 */
public class World {
    static final double GRIP_FWD = 270, GRIP_LEFT = 212;      // in/s^2, from Pedro's quadratic brake numbers
    static double SPEED_UP_SEC = Double.parseDouble(System.getProperty("speedup", "0.25"));
    static final double BRAKE_SEC = 0.085; // from Pedro's linear brake number
    static final double TURN_MAX = Math.toRadians(330), TURN_SEC = 0.2;
    static final double LOOP_MS = 14;

    public final Map<String, double[]> motor = new HashMap<>(); // name -> {power, amps}
    public final Map<String, Double> servo = new HashMap<>();
    public final Random random = new Random(Long.getLong("seed", 1));
    public double x, y, h, vf, vl, w, rpm, volts = 12.6;
    public int balls = 4, fired = 0;
    public double gap = 0.3;
    /** Faults to try: "pinpoint0" = one bad read a second, "encoder" = flywheel encoder unplugged, "pinpointDead". */
    public String fault = System.getProperty("fault", "");
    public HardwareMap map;
    public Runnable onStep = () -> { };
    public double seconds;

    private double nextBall = -1, contact = 0;
    private long last = System.nanoTime(), wake = last;
    private int reads = 0;

    /** -Dset.teamcode.Subsystems.Shooter.BOOST=0 changes any public static number before a run. */
    private static void settings() {
        for (String k : System.getProperties().stringPropertyNames()) {
            if (!k.startsWith("set.")) continue;
            try {
                int dot = k.lastIndexOf('.');
                Field f = Class.forName(k.substring(4, dot)).getField(k.substring(dot + 1));
                double v = Double.parseDouble(System.getProperty(k));
                if (f.getType() == int.class) f.setInt(null, (int) v); else f.setDouble(null, v);
            } catch (ReflectiveOperationException e) { throw new RuntimeException(k, e); }
        }
    }

    public World() {
        settings();
        map = new HardwareMap(null, null);
        for (String n : new String[]{RobotMap.FRONT_LEFT, RobotMap.FRONT_RIGHT, RobotMap.BACK_LEFT, RobotMap.BACK_RIGHT,
                RobotMap.INTAKE, RobotMap.TRANSFER, RobotMap.SHOOTER}) {
            double[] state = new double[2];
            motor.put(n, state);
            DcMotorEx m = fake(DcMotorEx.class, (name, a) -> {
                switch (name) {
                    case "setPower": state[0] = Math.max(-1, Math.min(1, check((Double) a[0], n))); return null;
                    case "getPower": return state[0];
                    case "getVelocity": return n.equals(RobotMap.SHOOTER) ? encoder() : 0.0;
                    case "getCurrent": return 1 + 2 * Math.abs(state[0]);
                    default: return null;
                }
            });
            map.put(n, m);
            map.dcMotor.put(n, m);
        }
        ServoControllerEx controller = fake(ServoControllerEx.class, (name, a) -> null);
        int port = 0;
        for (String n : new String[]{RobotMap.TURRET_LEFT, RobotMap.TURRET_RIGHT, RobotMap.GATE, RobotMap.HOOD,
                RobotMap.LOADER_LEFT, RobotMap.LOADER_RIGHT}) {
            ServoImplEx s = new ServoImplEx(controller, port++, new ServoConfigurationType()) {
                @Override public void setPosition(double p) { servo.put(n, check(p, n)); }
                @Override public void setPwmRange(com.qualcomm.robotcore.hardware.PwmControl.PwmRange r) { }
                @Override public void setPwmDisable() { servo.remove(n); }
                @Override public void setPwmEnable() { }
            };
            map.put(n, s);
        }
        VoltageSensor battery = fake(VoltageSensor.class, (name, a) -> name.equals("getVoltage") ? volts : null);
        map.voltageSensor.put("hub", battery);
        map.put(RobotMap.PINPOINT, new Pinpoint());
    }

    static double check(double v, String who) {
        if (Double.isNaN(v) || Double.isInfinite(v)) throw new IllegalStateException(who + " was sent " + v);
        return v;
    }

    double power(String n) { return motor.get(n)[0]; }

    private double encoder() {
        if (fault.equals("encoder")) return 0;
        double ticks = Math.round(rpm / 60 * 28 / 20) * 20.0; // the hub reads in steps of 20 ticks/s
        return teamcode.Subsystems.Shooter.ENCODER_REVERSED ? -ticks : ticks;
    }

    /** Moves the world up to now. Called on every Pinpoint read, which also sets the loop time. */
    void step() {
        wake = Math.max(wake + (long) (LOOP_MS * 1e6), System.nanoTime());
        while (System.nanoTime() < wake) Thread.onSpinWait();
        long now = System.nanoTime();
        double left = Math.min((now - last) / 1e9, 0.2);
        last = now;
        seconds += left;
        while (left > 1e-9) { double dt = Math.min(0.002, left); physics(dt); left -= dt; }
        onStep.run();
    }

    private void physics(double dt) {
        double fl = power(RobotMap.FRONT_LEFT), fr = power(RobotMap.FRONT_RIGHT), bl = power(RobotMap.BACK_LEFT), br = power(RobotMap.BACK_RIGHT);
        double f = (fl + fr + bl + br) / 4, l = (-fl + fr + bl - br) / 4, r = (-fl + fr - bl + br) / 4;
        boolean off = Math.abs(fl) + Math.abs(fr) + Math.abs(bl) + Math.abs(br) < 1e-6;
        vf = drive(vf, f, Constants.foresightConfig.maxAchievableForwardVelocity.get(), GRIP_FWD, Constants.foresightConfig.naturalForwardDeceleration.get(), off, dt);
        vl = drive(vl, l, Constants.foresightConfig.maxAchievableStrafeVelocity.get(), GRIP_LEFT, Constants.foresightConfig.naturalStrafeDeceleration.get(), off, dt);
        w += ((Math.abs(r) < 0.03 ? 0 : r * TURN_MAX) - w) * dt / TURN_SEC;
        x += (vf * Math.cos(h) - vl * Math.sin(h)) * dt;
        y += (vf * Math.sin(h) + vl * Math.cos(h)) * dt;
        h += w * dt;

        double p = power(RobotMap.SHOOTER) * volts / 12.5;
        rpm += (Math.max(0, p - 0.106) / 0.000169 - rpm) * dt / 1.36;
        // pollen: the transfer pushes them in one after another
        if (power(RobotMap.TRANSFER) > 0.3 && balls > 0) {
            if (nextBall < 0) nextBall = 0.08;
            nextBall -= dt;
            if (nextBall <= 0) { balls--; fired++; contact = 0.07; nextBall = gap * (0.7 + 0.6 * random.nextDouble()); }
        } else nextBall = -1;
        if (contact > 0) { rpm = Math.max(0, rpm - 320 * dt / 0.07); contact -= dt; }
    }

    private static double drive(double v, double p, double top, double grip, double coast, boolean off, double dt) {
        if (off) return Math.signum(v) * Math.max(0, Math.abs(v) - coast * dt);
        double want = Math.abs(p) < 0.03 ? 0 : p * top;
        boolean braking = want * v <= 0 || Math.abs(want) < Math.abs(v);
        double a = Math.max(-grip, Math.min(grip, (want - v) / (braking ? BRAKE_SEC : SPEED_UP_SEC)));
        return v + a * dt;
    }

    private class Pinpoint extends GoBildaPinpointDriver {
        double ox, oy, oh, rx, ry, rh;
        Pinpoint() { super(fake(I2cDeviceSynchSimple.class, (n, a) -> n.equals("read") && a.length == 2 ? new byte[(Integer) a[1]] : null), true); }
        @Override protected boolean doInitialize() { return true; }
        @Override public void update() {
            step();
            reads++;
            boolean blank = fault.equals("pinpoint0") && reads % 70 == 0 || fault.equals("pinpointDead") && seconds > 3;
            rx = blank ? 0 : x; ry = blank ? 0 : y; rh = blank ? 0 : h;
        }
        @Override public void setPosition(Pose2D p) { if (fault.equals("pinpointDead") && seconds > 3) return; x = p.getX(DistanceUnit.INCH); y = p.getY(DistanceUnit.INCH); h = p.getHeading(AngleUnit.RADIANS); }
        @Override public double getPosX(DistanceUnit u) { return rx; }
        @Override public double getPosY(DistanceUnit u) { return ry; }
        @Override public double getHeading(AngleUnit u) { return u.normalize(rh); }
        @Override public double getVelX(DistanceUnit u) { return vf * Math.cos(h) - vl * Math.sin(h); }
        @Override public double getVelY(DistanceUnit u) { return vf * Math.sin(h) + vl * Math.cos(h); }
        @Override public double getHeadingVelocity(UnnormalizedAngleUnit u) { return w; }
        @Override public void resetPosAndIMU() { }
        @Override public void recalibrateIMU() { }
        @Override public void setOffsets(double a, double b, DistanceUnit u) { }
        @Override public void setEncoderResolution(GoBildaOdometryPods p) { }
        @Override public void setEncoderResolution(double d, DistanceUnit u) { }
        @Override public void setEncoderDirections(EncoderDirection a, EncoderDirection b) { }
    }

    interface Answer { Object to(String method, Object[] args); }

    @SuppressWarnings("unchecked")
    static <T> T fake(Class<T> type, Answer answer) {
        return (T) Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, (self, m, a) -> {
            if (m.getName().equals("equals")) return self == a[0];
            if (m.getName().equals("hashCode")) return System.identityHashCode(self);
            if (m.getName().equals("toString")) return "fake " + type.getSimpleName();
            Object v = answer.to(m.getName(), a);
            if (v != null) return v;
            Class<?> r = m.getReturnType();
            if (r == boolean.class) return false;
            if (r == double.class) return 0.0;
            if (r == float.class) return 0f;
            if (r == long.class) return 0L;
            if (r == int.class) return 0;
            if (Telemetry.class.isAssignableFrom(type) && r.isInterface() && r != Object.class) return fake((Class<Object>) r, (n, b) -> null);
            return null;
        });
    }

    // ---------------- Running an OpMode ----------------

    /** What an OpMode last put on the Driver Station. */
    public final Map<String, String> screen = new HashMap<>();

    public Thread start(LinearOpMode op, Throwable[] crash) {
        op.hardwareMap = map;
        if (op.gamepad1 == null) op.gamepad1 = new Gamepad();
        if (op.gamepad2 == null) op.gamepad2 = new Gamepad();
        op.telemetry = fake(Telemetry.class, (n, a) -> {
            if (n.equals("addData") && a.length == 3 && a[2] instanceof Object[]) screen.put((String) a[0], String.format((String) a[1], (Object[]) a[2]));
            else if (n.equals("addData")) screen.put((String) a[0], String.valueOf(a[1]));
            return null;
        });
        Thread t = new Thread(() -> {
            try { op.runOpMode(); } catch (Throwable e) { crash[0] = e; }
        }, "opmode");
        t.start();
        return t;
    }

    public static void press(LinearOpMode op, String which) {
        try {
            Class<?> c = op.getClass();
            while (!c.getSimpleName().equals("OpModeInternal")) c = c.getSuperclass();
            Field f = c.getDeclaredField(which);
            f.setAccessible(true);
            f.set(op, true);
            for (Class<?> k = op.getClass(); k != null; k = k.getSuperclass()) {
                if (!k.getSimpleName().equals("LinearOpMode")) continue;
                Field n = k.getDeclaredField("runningNotifier");
                n.setAccessible(true);
                Object lock = n.get(op);
                synchronized (lock) { lock.notifyAll(); }
            }
        } catch (ReflectiveOperationException e) { throw new RuntimeException(e); }
    }

    public static Object field(Object o, String name) {
        for (Class<?> c = o.getClass(); c != null; c = c.getSuperclass()) {
            try { Field f = c.getDeclaredField(name); f.setAccessible(true); return f.get(o); }
            catch (NoSuchFieldException ignored) { }
            catch (IllegalAccessException e) { throw new RuntimeException(e); }
        }
        throw new RuntimeException("no field " + name);
    }
}
