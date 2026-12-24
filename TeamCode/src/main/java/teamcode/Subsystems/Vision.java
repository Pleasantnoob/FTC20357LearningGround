package teamcode.Subsystems;

import teamcode.RobotMap;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.TreeSet;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.Utility.CameraMount;
import teamcode.Utility.Field;
import teamcode.Utility.TagMemory;

/**
 * Limelight 3A (config name "limelight"): finds which CELL of each HIVE is up from the AprilTags.
 *
 * The tags are on the BOTTOM of each CELL. In front of an UP cell the camera sees its tags, and up
 * close also the tags of the DOWN cell behind it. So seeing a cell doesn't prove it's up: the height
 * of its tags does (50.5 in up, 34.7 in down). That needs the camera mount from setup page 6.
 *
 * Mount the camera tilted 42 degrees up, lens 8 to 12 in off the floor, level, facing the same way
 * as the shooter (python tools/camera_angle.py).
 *
 * Tag IDs (manual): 30-33 red far from audience, 34-37 red audience side,
 *                   38-41 blue audience side, 42-45 blue far from audience.
 *
 * Limelight web page settings (web UI at http://172.29.0.1:5801 with the Limelight plugged into the hub):
 * pipeline PIPELINE = AprilTag (fiducial), family 36h11, tag size 82.55 mm (3.25 in).
 *
 * Use:
 *   robot.vision.start()                    init: false if there's no Limelight in the config
 *   robot.vision.update()                   every loop
 *   robot.vision.isRaisedCellOnHighY(all.)  true / false / null (don't know yet)
 * Nothing talks to the Limelight until start(), so OpModes that don't use it pay nothing.
 */
@Config
public class Vision {
    /** The four CELLS and their tag IDs. */
    public enum Cell {
        RED_FAR(PoseStorage.Alliance.RED, 30),
        RED_AUDIENCE(PoseStorage.Alliance.RED, 34),
        BLUE_AUDIENCE(PoseStorage.Alliance.BLUE, 38),
        BLUE_FAR(PoseStorage.Alliance.BLUE, 42);

        public final PoseStorage.Alliance alliance;
        public final int firstTagId;

        Cell(PoseStorage.Alliance alliance, int firstTagId) {
            this.alliance = alliance;
            this.firstTagId = firstTagId;
        }

        public boolean isFarSide() { return this == RED_FAR || this == BLUE_FAR; }

        /** The CELL a tag ID belongs to, or null if it isn't a CELL tag. */
        public static Cell forTag(int id) {
            for (Cell c : values()) {
                if (id >= c.firstTagId && id < c.firstTagId + 4) return c;
            }
            return null;
        }
    }

    // ---------------- Limelight ----------------
    public static String LIMELIGHT_NAME = RobotMap.LIMELIGHT;
    /** Pipeline slot set up as AprilTag 36h11 in the Limelight web UI. */
    public static int PIPELINE = 0;
    public static int POLL_RATE_HZ = 100;

    /**
     * When true, MainDrive starts the Limelight and the turret aims at our CELL that is up
     * (instead of the one on the robot's half of the field). Falls back to the field-side rule
     * while it doesn't know yet. OFF until checked on the field.
     */
    public static boolean AIM_AT_UP_CELL = false;

    // ---------------- Deciding which CELL is up ----------------
    /** canSee() says yes for this long after a CELL was last seen. */
    public static double SEEN_TIMEOUT_MS = 500;
    /** Frames in a row that must agree before we believe a HIVE tipped. Stops one bad frame. */
    public static int CONFIRM_FRAMES = 3;
    /**
     * Which field half each CELL is on, for the turret targets (Turret.redHighX etc. split at
     * y = 70.75). true: the far-from-audience CELL is the high-y one. That follows from our field
     * frame (audience along y = 0) and the manual's tag list; see Utility/Field.java.
     */
    public static boolean FAR_CELL_IS_HIGH_Y = true;

    /**
     * When true, MainDrive fixes odometry drift with the tags (Utility/TagMemory explains how).
     * OFF until the camera mount below is found and the drift test on the tuner page passes.
     */
    public static boolean FIX_DRIFT = false;

    // ---------------- Camera mount (from "6. Camera" on the tuner page) ----------------
    // Robot frame: forward / left from the robot's center of rotation, up from the floor.
    // Pitch: + = tilted UP. Yaw: + = turned LEFT. Roll: + = clockwise as the camera sees it.
    // All 0 = not found yet, and nothing uses the camera for position.
    public static double CAMERA_FORWARD_IN = 0, CAMERA_LEFT_IN = 0, CAMERA_UP_IN = 0;
    public static double CAMERA_YAW_DEG = 0, CAMERA_PITCH_DEG = 0, CAMERA_ROLL_DEG = 0;

    public static boolean mountKnown() { return CAMERA_UP_IN != 0; }

    private static CameraMount mount() {
        return new CameraMount(CAMERA_FORWARD_IN, CAMERA_LEFT_IN, CAMERA_UP_IN,
                CAMERA_YAW_DEG, CAMERA_PITCH_DEG, CAMERA_ROLL_DEG);
    }

    public static void setMount(CameraMount m) {
        CAMERA_FORWARD_IN = m.forward;
        CAMERA_LEFT_IN = m.left;
        CAMERA_UP_IN = m.up;
        CAMERA_YAW_DEG = m.yaw;
        CAMERA_PITCH_DEG = m.pitch;
        CAMERA_ROLL_DEG = m.roll;
    }

    /** A tag in the newest frame, in the camera's frame: x right, y down, z away (inches). */
    public static class Tag {
        public final int id;
        public final double x, y, z;
        Tag(int id, double x, double y, double z) { this.id = id; this.x = x; this.y = y; this.z = z; }
    }

    private final HardwareMap hardwareMap;
    private Limelight3A limelight;

    private final EnumMap<Cell, Long> lastSeenNanos = new EnumMap<>(Cell.class);
    private Cell redUp = null, blueUp = null;
    private final Cell[] maybeUp = new Cell[2]; // red, blue: what the newest frames say
    private final int[] agree = new int[2];     // how many in a row said so
    private long lastResultStamp = -1;
    private int framesProcessed = 0;
    private final TreeSet<Integer> idsThisFrame = new TreeSet<>();
    private final List<Tag> tags = new ArrayList<>();
    private int framesUsed = 0;

    public Vision(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        reset();
    }

    // ---------------- Start / stop ----------------

    /** Starts the Limelight on PIPELINE. Returns false if it isn't in the config. */
    public boolean start() {
        if (limelight != null) return true;
        limelight = hardwareMap.tryGet(Limelight3A.class, LIMELIGHT_NAME);
        if (limelight == null) return false;
        limelight.setPollRateHz(POLL_RATE_HZ);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();
        return true;
    }

    public boolean isStarted() { return limelight != null; }

    public boolean isConnected() { return limelight != null && limelight.isConnected(); }

    public void stop() {
        if (limelight != null) limelight.stop();
        limelight = null;
    }

    /** Forget everything seen so far. */
    public void reset() {
        for (Cell c : Cell.values()) {
            lastSeenNanos.put(c, 0L);
        }
        maybeUp[0] = maybeUp[1] = null;
        agree[0] = agree[1] = 0;
        redUp = null;
        blueUp = null;
        framesProcessed = 0;
        framesUsed = 0;
        idsThisFrame.clear();
        tags.clear();
    }

    // ---------------- Every loop ----------------

    /** Reads the newest Limelight result (if it's new) and updates which CELLS are up. */
    public void update() {
        if (limelight == null) return;
        LLResult result = limelight.getLatestResult();
        if (result == null) return;
        // the Limelight sends faster or slower than our loop; only count each frame once
        long stamp = result.getControlHubTimeStampNanos();
        if (stamp == lastResultStamp) return;
        lastResultStamp = stamp;
        framesProcessed++;

        idsThisFrame.clear();
        tags.clear();
        EnumMap<Cell, Boolean> seen = new EnumMap<>(Cell.class);
        if (result.isValid()) {
            List<LLResultTypes.FiducialResult> found = result.getFiducialResults();
            if (found != null) {
                for (LLResultTypes.FiducialResult t : found) {
                    idsThisFrame.add(t.getFiducialId());
                    if (t.getTargetPoseCameraSpace() != null) {
                        Position p = t.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
                        // all 0 = the pipeline's 3D output is off
                        if (p.z > 0) tags.add(new Tag(t.getFiducialId(), p.x, p.y, p.z));
                    }
                    Cell c = Cell.forTag(t.getFiducialId());
                    if (c != null) seen.put(c, true);
                }
            }
        }

        long now = System.nanoTime();
        for (Cell c : seen.keySet()) lastSeenNanos.put(c, now);
        redUp = decide(0, redUp, upInFrame(seen, Cell.RED_FAR, Cell.RED_AUDIENCE));
        blueUp = decide(1, blueUp, upInFrame(seen, Cell.BLUE_FAR, Cell.BLUE_AUDIENCE));
    }

    /** Which of a HIVE's two CELLS is up according to this one frame, or null if it can't tell. */
    private Cell upInFrame(EnumMap<Cell, Boolean> seen, Cell a, Cell b) {
        boolean sawA = seen.containsKey(a), sawB = seen.containsKey(b);
        if (!sawA && !sawB) return null;
        if (sawA && sawB) { // the up one is higher in the picture
            double ha = slope(a), hb = slope(b);
            return Double.isNaN(ha) || Double.isNaN(hb) ? null : ha > hb ? a : b;
        }
        Cell one = sawA ? a : b, other = sawA ? b : a;
        double h = height(one);
        if (Double.isNaN(h)) return null; // mount not known: could be either
        return h > (Field.UP_TAG_HEIGHT + Field.DOWN_TAG_HEIGHT) / 2 ? one : other;
    }

    /** How high a CELL's tags are in the picture (up / away), NaN if there's no 3D position. */
    private double slope(Cell c) {
        double sum = 0;
        int n = 0;
        for (Tag t : tags) if (Cell.forTag(t.id) == c) { sum += -t.y / t.z; n++; }
        return n == 0 ? Double.NaN : sum / n;
    }

    /** Height of a CELL's tags off the floor (in), NaN until the camera mount is known. */
    private double height(Cell c) {
        if (!mountKnown()) return Double.NaN;
        double sum = 0;
        int n = 0;
        for (Tag t : tags) if (Cell.forTag(t.id) == c) { sum += mount().toRobot(t.x, t.y, t.z)[2]; n++; }
        return n == 0 ? Double.NaN : sum / n;
    }

    /** Keeps the current answer until CONFIRM_FRAMES in a row say something else. */
    private Cell decide(int hive, Cell current, Cell frame) {
        if (frame == null || frame != maybeUp[hive]) agree[hive] = 0;
        maybeUp[hive] = frame;
        if (frame != null) agree[hive]++;
        return agree[hive] >= CONFIRM_FRAMES ? frame : current;
    }

    private boolean isRecent(Cell c) {
        long t = lastSeenNanos.get(c);
        return t != 0 && (System.nanoTime() - t) / 1e6 <= SEEN_TIMEOUT_MS;
    }

    // ---------------- Answers ----------------

    /** Our HIVE's CELL that is up, or null if we haven't seen either yet. */
    public Cell getRaisedCell(PoseStorage.Alliance alliance) {
        return alliance == PoseStorage.Alliance.BLUE ? blueUp : redUp;
    }

    /** true = the up CELL is the high-y one, false = low-y, null = don't know yet. */
    public Boolean isRaisedCellOnHighY(PoseStorage.Alliance alliance) {
        Cell up = getRaisedCell(alliance);
        if (up == null) return null;
        return up.isFarSide() == FAR_CELL_IS_HIGH_Y;
    }

    public boolean canSee(Cell c) { return isRecent(c); }

    public int getFramesProcessed() { return framesProcessed; }

    /** Tag IDs in the newest frame, e.g. "[30, 31]". */
    public String getIdsThisFrame() { return idsThisFrame.toString(); }

    /** Tags with a position in the newest frame. */
    public List<Tag> getTags() { return tags; }

    /** The newest frame's tags from each HIVE's higher CELL (the up one, if it's in view). Works without the mount. */
    public List<Tag> getHighestCellTags() {
        List<Tag> out = new ArrayList<>();
        for (Tag t : tags) {
            Cell c = Cell.forTag(t.id);
            if (c == null) continue;
            boolean higher = true;
            for (Cell o : Cell.values()) if (o != c && o.alliance == c.alliance && slope(o) > slope(c)) higher = false;
            if (higher) out.add(t);
        }
        return out;
    }

    /**
     * How far odometry has drifted, from the nearest tag in a new frame: {dx, dy} to add to the
     * robot's position, or null. Call every loop, after update().
     */
    public double[] driftFix(TagMemory memory, Pose robot, double speed, double turnDeg) {
        if (!mountKnown() || framesUsed == framesProcessed) return null;
        framesUsed = framesProcessed;
        Tag near = null;
        for (Tag t : tags) if (near == null || t.z < near.z) near = t;
        if (near == null) return null;
        double[] r = mount().toRobot(near.x, near.y, near.z);
        return memory.look(near.id, robot.x(), robot.y(), robot.heading(), speed, turnDeg, r[0], r[1], r[2]);
    }

    public Limelight3A getLimelight() { return limelight; }

    /** One line for telemetry. */
    public String status() {
        return "red up: " + (redUp == null ? "?" : redUp.name())
                + "  blue up: " + (blueUp == null ? "?" : blueUp.name())
                + "  frames: " + framesProcessed;
    }
}
