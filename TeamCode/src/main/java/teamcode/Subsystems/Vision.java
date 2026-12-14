package teamcode.Subsystems;

import teamcode.RobotMap;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.EnumMap;
import java.util.List;
import java.util.TreeSet;

import teamcode.ComplexMath.Storage.PoseStorage;

/**
 * Limelight 3A (config name "limelight"): finds which CELL of each HIVE is up from the AprilTags.
 *
 * The tags are on the BOTTOM of each CELL, facing down. A CELL that is up shows its tags to a
 * camera looking up at the hive; a CELL that is down has its tags low and turned away. So
 * "we can see this CELL's tags" means "this CELL is up". Check that on the real field with
 * LimelightTest before turning on Vision.AIM_AT_UP_CELL.
 *
 * Tag IDs (manual): 30-33 red far from audience, 34-37 red audience side,
 *                   38-41 blue audience side, 42-45 blue far from audience.
 *
 * Limelight setup (web UI at http://172.29.0.1:5801 with the Limelight plugged into the hub):
 * pipeline PIPELINE = AprilTag (fiducial), family 36h11, tag size 82.55 mm (3.25 in).
 *
 * Use:
 *   robot.vision.start()                    init: false if there's no Limelight in the config
 *   robot.vision.update()                   every loop
 *   robot.vision.isRaisedCellOnHighY(all.)  true / false / null (don't know yet)
 * Nothing talks to the Limelight until start(), so OpModes that don't use it pay nothing.
 */
@Config
@Configurable // also editable in Panels (Configurables widget)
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
    /** A CELL counts as seen recently for this long. Bridges dropped frames. */
    public static double SEEN_TIMEOUT_MS = 500;
    /** Frames in a row a CELL must be seen before we believe it flipped up. Stops one bad frame. */
    public static int CONFIRM_FRAMES = 3;
    /**
     * Which field half each CELL is on, for the turret targets (Turret.redHighX etc. split at
     * y = 70.75). true: the far-from-audience CELL is the high-y one. That follows from our field
     * frame (audience along y = 0) and the manual's tag list; see Utility/Field.java.
     */
    public static boolean FAR_CELL_IS_HIGH_Y = true;

    // ---------------- Camera mount (from "4. Limelight setup" on the tuner page) ----------------
    // Robot frame: forward / left from the robot's center of rotation, up from the floor.
    // Pitch: + = tilted UP. Yaw: + = turned LEFT (counterclockwise). PLACEHOLDERS until measured.
    public static double CAMERA_FORWARD_IN = 0, CAMERA_LEFT_IN = 0, CAMERA_UP_IN = 0;
    public static double CAMERA_PITCH_DEG = 0, CAMERA_YAW_DEG = 0;

    private final HardwareMap hardwareMap;
    private Limelight3A limelight;

    private final EnumMap<Cell, Long> lastSeenNanos = new EnumMap<>(Cell.class);
    private final EnumMap<Cell, Integer> framesInARow = new EnumMap<>(Cell.class);
    private Cell redUp = null, blueUp = null;
    private long lastResultStamp = -1;
    private int framesProcessed = 0;
    private final TreeSet<Integer> idsThisFrame = new TreeSet<>();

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
            framesInARow.put(c, 0);
        }
        redUp = null;
        blueUp = null;
        framesProcessed = 0;
        idsThisFrame.clear();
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
        EnumMap<Cell, Boolean> seen = new EnumMap<>(Cell.class);
        if (result.isValid()) {
            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            if (tags != null) {
                for (LLResultTypes.FiducialResult t : tags) {
                    idsThisFrame.add(t.getFiducialId());
                    Cell c = Cell.forTag(t.getFiducialId());
                    if (c != null) seen.put(c, true);
                }
            }
        }

        long now = System.nanoTime();
        for (Cell c : Cell.values()) {
            if (seen.containsKey(c)) {
                lastSeenNanos.put(c, now);
                framesInARow.put(c, framesInARow.get(c) + 1);
            } else {
                framesInARow.put(c, 0);
            }
        }
        redUp = decide(redUp, Cell.RED_FAR, Cell.RED_AUDIENCE);
        blueUp = decide(blueUp, Cell.BLUE_FAR, Cell.BLUE_AUDIENCE);
    }

    /**
     * Switch to a CELL only once it's been seen CONFIRM_FRAMES in a row and the other one hasn't
     * been seen lately. Both seen at once (shouldn't happen) keeps the current answer.
     */
    private Cell decide(Cell current, Cell a, Cell b) {
        boolean aOk = framesInARow.get(a) >= CONFIRM_FRAMES;
        boolean bOk = framesInARow.get(b) >= CONFIRM_FRAMES;
        if (aOk && !bOk && current != a && !isRecent(b)) return a;
        if (bOk && !aOk && current != b && !isRecent(a)) return b;
        return current;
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

    public Limelight3A getLimelight() { return limelight; }

    /** One line for telemetry. */
    public String status() {
        return "red up: " + (redUp == null ? "?" : redUp.name())
                + "  blue up: " + (blueUp == null ? "?" : blueUp.name())
                + "  frames: " + framesProcessed;
    }
}
