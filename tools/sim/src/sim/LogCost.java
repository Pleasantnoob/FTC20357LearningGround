package sim;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.Arrays;
import java.util.Locale;

import teamcode.RobotContainer.Robot;
import teamcode.Utility.DataLog;
import teamcode.Utility.MatchLog;
import teamcode.pedro.Constants;

/** How long the loop is held up by the match log (on and off) and by the old CSV log. Laptop time and hub guess. */
public class LogCost {
    public static void main(String[] a) throws Exception {
        World world = new World();
        robot = new Robot(world.map);
        Follower f = Constants.create(world.map);
        f.update();
        Gamepad pad = new Gamepad();
        MatchLog.ON = true;
        MatchLog log = MatchLog.start("Cost", "RED");
        DataLog csv = new DataLog("Cost", "x", "y", "heading_deg", "step", "rpm", "shots");
        MatchLog.ON = false;
        MatchLog off = MatchLog.start("Off", "RED");
        time("match log", () -> log.record(robot, f, pad));
        time("match log off", () -> off.record(robot, f, pad));
        time("old CSV log (6 columns)", () -> csv.start().add(f.pose().x()).add(f.pose().y()).add(Math.toDegrees(f.pose().heading())).add("garden").add(3350.123).add(2).end());
        log.close();
        System.exit(0);
    }

    private static Robot robot;

    private static void time(String what, Runnable loop) throws InterruptedException {
        double[] us = new double[4000];
        for (int i = 0; i < us.length; i++) {
            // the robot's loop has just asked for these, so the hub trips aren't the log's
            robot.shooter.getBatteryVoltage();
            robot.drivetrain.getLFMotorPower(); robot.drivetrain.getLBMotorPower(); robot.drivetrain.getRFMotorPower(); robot.drivetrain.getRBMotorPower();
            long t = System.nanoTime();
            loop.run();
            us[i] = (System.nanoTime() - t) / 1e3;
            if (i % 2 == 0) Thread.sleep(1); // about as often as a real loop, so nothing piles up
        }
        double[] warm = Arrays.copyOfRange(us, 1000, us.length); // the first ones include Java warming up
        Arrays.sort(warm);
        double avg = Arrays.stream(warm).average().orElse(0);
        System.out.printf(Locale.US, "%-24s usually %6.2f us a loop, average %6.2f, 99%% under %6.2f, worst %7.1f   on a Control Hub about %.3f ms%n",
                what, warm[warm.length / 2], avg, warm[(int) (warm.length * .99)], warm[warm.length - 1], avg * 10 / 1000);
    }
}
