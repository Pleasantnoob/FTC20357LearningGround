package teamcode.Utility;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedOutputStream;
import java.io.DataOutputStream;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;

import teamcode.RobotContainer.Robot;

/**
 * Records every loop of a match (position, sticks, wheels, flywheel, aim, battery) so it can be
 * replayed on the laptop:   python tools/matchlog/matchlog.py
 *
 * TURN IT OFF: ON = false here, FTC Dashboard "MatchLog", or Back during INIT. Off = no file, no
 * thread, nothing done in the loop.
 *
 * It can't hold the robot up: the loop only copies numbers into memory that's already set aside,
 * and a low-priority thread writes them to /sdcard/FIRST/data. If that thread falls behind, rows
 * are dropped, never waited for. The only thing it asks the hubs for
 * is wheel amps and speed (Drivetrain.MEASURE_WHEELS turns that off). It times itself, and the last line of
 * every log says what it cost. About 3 MB a match.
 */
@Config
public class MatchLog {
    public static boolean ON = true;

    /** One number per column, every loop. Keep in the same order as record(). */
    private static final String COLUMNS = "t,x,y,heading,vx,vy,turn_rate,stick_x,stick_y,stick_turn,lt,rt,buttons,"
            + "lf,lb,rf,rb,aim_error,aim_heading,distance,rpm_target,rpm,rpm_power,shots,battery,intake,transfer,flags,"
            + "lf_amps,lb_amps,rf_amps,rb_amps,lf_speed,lb_speed,rf_speed,rb_speed";
    private static final int WIDTH = COLUMNS.split(",").length;
    /** Bits of "flags". */
    private static final int LOST = 1, FEEDING = 2, READY = 4, ON_TARGET = 8, FLOWER_DOWN = 16, NO_RPM = 32;

    private static final int ROWS = 512;              // several seconds of loops
    private static final int WRITE_MS = 250, SAVE_MS = 5000;
    private static final double MAX_SEC = 600;        // forgot to press Stop
    private static final long MIN_FREE = 300_000_000; // leave the hub this much space

    private final float[] rows = new float[ROWS * WIDTH];
    private volatile int written = 0, saved = 0;      // rows put in by the loop, rows taken out by the writer
    private int at;                                   // next spot in rows, loop thread only
    private final Queue<String> events = new ConcurrentLinkedQueue<>();
    private final long startNs = System.nanoTime();
    private volatile boolean running;
    private Thread writer;
    private FileOutputStream file;
    private DataOutputStream out;

    private int count = 0, dropped = 0;
    private long costNs = 0, worstNs = 0;

    /** Call right after START. Always gives back a log; when ON is false it does nothing. */
    public static MatchLog start(String name, Object alliance) { return new MatchLog(name, String.valueOf(alliance)); }

    private MatchLog(String name, String alliance) {
        if (!ON) return;
        try {
            File dir = new File(DataLog.DIR);
            //noinspection ResultOfMethodCallIgnored
            dir.mkdirs();
            if (dir.getUsableSpace() < MIN_FREE) throw new IOException("hub storage is nearly full");
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            // the hub's clock restarts at the same time every power-up when it's offline: never write over an old log
            File f = new File(dir, "Match_" + name + "_" + stamp + ".mlog");
            for (int i = 2; f.exists(); i++) f = new File(dir, "Match_" + name + "_" + stamp + "_" + i + ".mlog");
            file = new FileOutputStream(f);
            out = new DataOutputStream(new BufferedOutputStream(file, 1 << 16));
            out.write(("MATCHLOG 1," + name + "," + alliance + "," + stamp + "\n" + COLUMNS + "\n").getBytes("UTF-8"));
        } catch (IOException e) {
            RobotLog.ee("MatchLog", "no log this run: " + e.getMessage());
            out = null;
            return;
        }
        running = true;
        writer = new Thread(this::write, "MatchLog");
        writer.setDaemon(true);
        writer.setPriority(Thread.MIN_PRIORITY);
        writer.start();
    }

    /** Call in the INIT loop: Back turns the log on or off, and the Driver Station shows which. */
    public static void initToggle(Gamepad pad, Telemetry telemetry) {
        if (pad.back && !lastBack) ON = !ON;
        lastBack = pad.back;
        telemetry.addData("match log", ON ? "ON   (Back = off)" : "off   (Back = on)");
    }
    private static boolean lastBack = false;

    /** Once per loop, after everything has been updated. */
    public void record(Robot robot, Follower follower, Gamepad pad) {
        if (!running) return;
        robot.drivetrain.measure();
        long now = System.nanoTime();
        if (written - saved >= ROWS) { dropped++; return; }
        Pose p = follower.pose();
        Velocity v = follower.velocity();
        put((now - startNs) / 1e9);
        put(p.x()); put(p.y()); put(Math.toDegrees(p.heading()));
        put(v.vx); put(v.vy); put(Math.toDegrees(v.omega));
        put(pad.left_stick_x); put(pad.left_stick_y); put(pad.right_stick_x);
        put(pad.left_trigger); put(pad.right_trigger); put(buttons(pad));
        // Never motor.getPower(): it can ask the hub, which costs more than the rest of the log together.
        if (!robot.drivetrain.drivenByUs() && follower.drivetrain instanceof Mecanum) {
            double[] w = ((Mecanum) follower.drivetrain).wheelPowers; // left front, right front, left back, right back
            put(w[0]); put(w[2]); put(w[1]); put(w[3]);
        } else {
            put(robot.drivetrain.getLFMotorPower()); put(robot.drivetrain.getLBMotorPower());
            put(robot.drivetrain.getRFMotorPower()); put(robot.drivetrain.getRBMotorPower());
        }
        put(robot.aim.getErrorDeg()); put(Math.toDegrees(robot.aim.getAimHeading())); put(robot.aim.getDistanceToTarget());
        put(robot.shooter.getTargetRPM()); put(robot.shooter.getLastRPM()); put(robot.shooter.getLastPower());
        put(robot.shooter.shots.count()); put(robot.shooter.getBatteryVoltage());
        put(robot.intake.getIntakePower()); put(robot.intake.getTransferPower());
        put((PinpointGuard.of(follower).isLost() ? LOST : 0) | (robot.shooter.isFeeding() ? FEEDING : 0)
                | (robot.shooter.isReady() ? READY : 0) | (robot.aim.isOnTarget() ? ON_TARGET : 0)
                | (robot.matchLoader.isDeployed() ? FLOWER_DOWN : 0) | (robot.shooter.isSensorLost() ? NO_RPM : 0));
        for (int i = 0; i < 4; i++) put(robot.drivetrain.getAmps(i));
        for (int i = 0; i < 4; i++) put(robot.drivetrain.getSpeed(i));
        if (at == rows.length) at = 0;
        written++; // the writer may read the row from here on
        count++;
        long took = System.nanoTime() - now;
        costNs += took;
        worstNs = Math.max(worstNs, took);
    }

    private void put(double v) { rows[at++] = (float) v; }

    private static int buttons(Gamepad g) {
        return (g.a ? 1 : 0) | (g.b ? 2 : 0) | (g.x ? 4 : 0) | (g.y ? 8 : 0) | (g.left_bumper ? 16 : 0) | (g.right_bumper ? 32 : 0)
                | (g.dpad_up ? 64 : 0) | (g.dpad_down ? 128 : 0) | (g.dpad_left ? 256 : 0) | (g.dpad_right ? 512 : 0)
                | (g.back ? 1024 : 0) | (g.start ? 2048 : 0) | (g.left_stick_button ? 4096 : 0) | (g.right_stick_button ? 8192 : 0);
    }

    /** Something worth marking on the replay: a new auto step, a position reset. */
    public void event(String what) {
        if (running) events.add((System.nanoTime() - startNs) / 1e9f + "," + what);
    }

    /** Average cost per loop so far, in microseconds. */
    public double averageUs() { return count == 0 ? 0 : costNs / 1e3 / count; }

    /** Call last, after the motors are stopped. */
    public void close() {
        if (!running) return;
        event(String.format(Locale.US, "log cost %.0f us a loop, worst %.0f us, %d loops, %d dropped", averageUs(), worstNs / 1e3, count, dropped));
        running = false;
        writer.interrupt();
        try { writer.join(500); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
    }

    // ---------------- Writer thread ----------------

    private void write() {
        long lastSync = System.nanoTime();
        try {
            boolean last;
            do {
                last = !running || (System.nanoTime() - startNs) / 1e9 > MAX_SEC;
                for (int end = written; saved != end; saved++) {
                    out.writeByte(0);
                    int from = (saved % ROWS) * WIDTH;
                    for (int i = from; i < from + WIDTH; i++) out.writeFloat(rows[i]);
                }
                for (String e = events.poll(); e != null; e = events.poll()) { out.writeByte(1); out.writeUTF(e); }
                out.flush();
                if (last || System.nanoTime() - lastSync > SAVE_MS * 1_000_000L) {
                    file.getFD().sync(); // really on the storage, so switching the robot off can't lose it
                    lastSync = System.nanoTime();
                }
                if (!last) try { Thread.sleep(WRITE_MS); } catch (InterruptedException ignored) { /* close() wants us to finish */ }
            } while (!last);
        } catch (IOException e) {
            RobotLog.ee("MatchLog", "stopped: " + e.getMessage());
        } finally {
            running = false;
            try { out.close(); } catch (IOException ignored) { /* nothing left to do */ }
        }
    }
}
