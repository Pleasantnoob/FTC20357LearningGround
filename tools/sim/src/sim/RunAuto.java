package sim;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import teamcode.ComplexMath.Storage.PoseStorage;

/** Runs one real auto for 30 s on the pretend robot. Args: class name, output .csv */
public class RunAuto {
    public static void main(String[] a) throws Exception {
        World world = new World();
        LinearOpMode op = (LinearOpMode) Class.forName(a[0]).getDeclaredConstructor().newInstance();
        world.gap = Double.parseDouble(System.getProperty("gap", "0.3"));
        List<String> rows = new ArrayList<>();
        double[] began = {-1};
        String[] was = {""};
        boolean named = op instanceof teamcode.OpModes.Auto.Garden.GardenAuto; // the park autos have no step names
        world.onStep = () -> {
            if (began[0] < 0) return;
            String doing = named ? String.valueOf(World.field(op, "doing")) : world.seconds - began[0] < 8 ? "drive" : "done";
            if (!doing.equals(was[0])) {
                // pretend the pickups work: 4 more pollen after the garden and after each flower
                if (was[0].equals("garden") || was[0].equals("flower pickup")) world.balls = 4;
                was[0] = doing;
            }
            rows.add(String.format(Locale.US, "%.3f,%.2f,%.2f,%.4f,%s,%.0f,%d,%d", world.seconds - began[0], world.x, world.y, world.h, doing, world.rpm, world.balls, world.fired));
        };
        Throwable[] crash = new Throwable[1];
        Thread t = world.start(op, crash);
        Thread.sleep(700);
        began[0] = world.seconds;
        world.go(op);
        long end = System.nanoTime() + 30_000_000_000L;
        while (System.nanoTime() < end && t.isAlive()) {
            Thread.sleep(20);
            if ((was[0].equals("done") || was[0].startsWith("STOPPED"))) end = Math.min(end, System.nanoTime() + 700_000_000L); // no need to watch it sit there
        }
        World.press(op, "stopRequested");
        t.join(2000);
        try (PrintWriter w = new PrintWriter(a[1])) {
            w.println("t,x,y,h,doing,rpm,balls,fired");
            rows.forEach(w::println);
        }
        if (t.isAlive()) crash[0] = new Exception("didn't stop");
        else if (world.motor.values().stream().anyMatch(m -> m[0] != 0)) crash[0] = new Exception("a motor was still on after Stop");
        PoseStorage p = new PoseStorage();
        System.out.printf(Locale.US, "%s: %s, fired %d, ended %.1f %.1f %.0f deg, TeleOp gets %.1f %.1f %s%n", op.getClass().getSimpleName(),
                crash[0] == null ? "ok" : "CRASHED", world.fired, world.x, world.y, Math.toDegrees(world.h), p.getPosX(), p.getPosY(), p.getAlliance());
        if (crash[0] != null) crash[0].printStackTrace(System.out);
        System.exit(crash[0] == null ? 0 : 1);
    }
}
