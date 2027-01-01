package sim;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;
import java.util.Random;

import teamcode.RobotMap;
import teamcode.pedro.Constants;

/**
 * How the pretend robot moves. Hubs passes it what the real robot code sends to the hubs.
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

    public final Map<String, double[]> motor = new java.util.concurrent.ConcurrentHashMap<>(); // name -> {power}
    public final Map<String, Double> servo = new java.util.concurrent.ConcurrentHashMap<>();
    public final Random random = new Random(Long.getLong("seed", 1));
    public double x, y, h, vf, vl, w, rpm, volts = 12.6;
    public int balls = 4, fired = 0;
    public double gap = 0.3;
    /** Faults to try: "pinpoint0" = one bad read a second, "encoder" = flywheel encoder unplugged, "pinpointDead",
     *  "expansionHub" = the Expansion Hub stops answering. The last two happen 3 s after START.
     *  "noExpansion" = it was never there. */
    public String fault = System.getProperty("fault", "");
    public HardwareMap map;
    Hubs hubs;
    public Runnable onStep = () -> { };
    public double seconds;
    private double startedAt = Double.MAX_VALUE;

    /** Press START. */
    void go(LinearOpMode op) { startedAt = seconds; press(op, "isStarted"); }

    boolean faulty(String which) { return fault.equals(which) && seconds > startedAt + 3; }

    private double nextBall = -1, contact = 0;
    private long last = System.nanoTime();

    /** -Dset.teamcode.Subsystems.Shooter.BOOST=0 changes any public static number (or true/false) before a run. */
    private static void settings() {
        for (String k : System.getProperties().stringPropertyNames()) {
            if (!k.startsWith("set.")) continue;
            try {
                int dot = k.lastIndexOf('.');
                Field f = Class.forName(k.substring(4, dot)).getField(k.substring(dot + 1));
                if (f.getType() == boolean.class) { f.setBoolean(null, Boolean.getBoolean(k)); continue; }
                double v = Double.parseDouble(System.getProperty(k));
                if (f.getType() == int.class) f.setInt(null, (int) v); else f.setDouble(null, v);
            } catch (ReflectiveOperationException e) { throw new RuntimeException(k, e); }
        }
    }

    public World() {
        settings();
        map = new HardwareMap(null, null);
        for (String n : new String[]{RobotMap.FRONT_LEFT, RobotMap.FRONT_RIGHT, RobotMap.BACK_LEFT, RobotMap.BACK_RIGHT,
                RobotMap.INTAKE, RobotMap.TRANSFER, RobotMap.SHOOTER}) motor.put(n, new double[1]);
        try {
            hubs = new Hubs(this);
            hubs.fill(map);
        } catch (Exception e) { throw new RuntimeException(e); }
    }

    /** Wheel faults: config name -> -1 (wheel for the wrong corner) or 0 (slipping). Each pod: 1 right, -1 backwards, 0 dead. */
    public final Map<String, Double> wheel = new HashMap<>();
    public double podX = 1, podY = 1;
    /** Where the pods really are, and what the Pinpoint thinks: where it is, its speed. */
    public double TRUE_X = Constants.localizerConfig.xPodOffset.get(), TRUE_Y = Constants.localizerConfig.yPodOffset.get();
    double mx, my, mf, ml;
    private double hand(String n) { return wheel.getOrDefault(n, 1.0); }
    /** True when the pods are as the code expects, so the Pinpoint knows exactly where it is. */
    boolean podsRight() {
        return podX == 1 && podY == 1 && TRUE_X == Constants.localizerConfig.xPodOffset.get() && TRUE_Y == Constants.localizerConfig.yPodOffset.get();
    }

    double power(String n) { return motor.get(n)[0]; }

    double encoder() {
        if (fault.equals("encoder")) return 0;
        double ticks = Math.round(rpm / 60 * 28 / 20) * 20.0; // the hub reads in steps of 20 ticks/s
        return teamcode.Subsystems.Shooter.ENCODER_REVERSED ? -ticks : ticks;
    }

    /** Moves the world up to now. Called on every hub command. */
    void advance() {
        long now = System.nanoTime();
        double left = Math.min((now - last) / 1e9, 0.2);
        last = now;
        seconds += left;
        if (hubs != null && fault.equals("expansionHub") && seconds > startedAt + 5.5) hubs.failsafe();
        while (left > 1e-9) { double dt = Math.min(0.002, left); physics(dt); left -= dt; }
    }

    double velX() { return vf * Math.cos(h) - vl * Math.sin(h); }
    double velY() { return vf * Math.sin(h) + vl * Math.cos(h); }

    private void physics(double dt) {
        double fl = power(RobotMap.FRONT_LEFT), fr = power(RobotMap.FRONT_RIGHT), bl = power(RobotMap.BACK_LEFT), br = power(RobotMap.BACK_RIGHT);
        // does it push sideways the way its corner should (1), the other way (-1: wrong mecanum wheel), or not at all (0: slipping)?
        double a = hand(RobotMap.FRONT_LEFT), b = hand(RobotMap.FRONT_RIGHT), c = hand(RobotMap.BACK_LEFT), d = hand(RobotMap.BACK_RIGHT);
        double f = (fl * a * a + fr * b * b + bl * c * c + br * d * d) / 4, l = (-fl * a + fr * b + bl * c - br * d) / 4;
        double r = (-fl * Math.max(0, a) + fr * Math.max(0, b) - bl * Math.max(0, c) + br * Math.max(0, d)) / 4; // a wrong one pushes straight at the center
        boolean off = Math.abs(fl) + Math.abs(fr) + Math.abs(bl) + Math.abs(br) < 1e-6;
        vf = drive(vf, f, Constants.foresightConfig.maxAchievableForwardVelocity.get(), GRIP_FWD, Constants.foresightConfig.naturalForwardDeceleration.get(), off, dt);
        vl = drive(vl, l, Constants.foresightConfig.maxAchievableStrafeVelocity.get(), GRIP_LEFT, Constants.foresightConfig.naturalStrafeDeceleration.get(), off, dt);
        w += ((Math.abs(r) < 0.03 ? 0 : r * TURN_MAX) - w) * dt / TURN_SEC;
        x += (vf * Math.cos(h) - vl * Math.sin(h)) * dt;
        y += (vf * Math.sin(h) + vl * Math.cos(h)) * dt;
        // what the Pinpoint makes of it
        mf = podX * (vf - w * TRUE_X) + w * Constants.localizerConfig.xPodOffset.get();
        ml = podY * (vl + w * TRUE_Y) - w * Constants.localizerConfig.yPodOffset.get();
        mx += (mf * Math.cos(h) - ml * Math.sin(h)) * dt;
        my += (mf * Math.sin(h) + ml * Math.cos(h)) * dt;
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

    interface Answer { Object to(String method, Object[] args) throws Exception; }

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
