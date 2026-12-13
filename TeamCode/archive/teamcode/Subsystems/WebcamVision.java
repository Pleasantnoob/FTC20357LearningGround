package teamcode.Subsystems;

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.EnumMap;
import java.util.List;
import java.util.function.BooleanSupplier;

import teamcode.ComplexMath.Storage.PoseStorage;

/**
 * Finds which CELL of our HIVE is up, using the AprilTag clusters under each CELL.
 *
 * How it works: the tags are on the BOTTOM of each CELL facing DOWN. The CELL that is up shows
 * its tags to a camera looking up at the hive; the CELL that is down has its tags near the floor,
 * where the camera can't see them. So "we can see a CELL's cluster" means "that CELL is up".
 *
 * Use:
 *   robot.vision.start();             // init: opens the camera (does nothing if there's no camera)
 *   robot.vision.update();            // every loop
 *   robot.vision.getRaisedCell(alliance)   // RED_SCORING, RED_AUDIENCE, ... or null = don't know yet
 *
 * Nothing opens the camera until start() is called, so OpModes that don't use it pay nothing.
 * Tunable values are in FTC Dashboard under "WebcamVision".
 */
@Config
/* Meet-3.1 webcam + AprilTag version of Vision, kept for CameraTest. The robot now uses the Limelight one in Vision.java. */
public class WebcamVision {

    /** The four CELLS. Names match the clusters in AprilTagGameDatabase.getBioBuzzTagLibrary(). */
    public enum Cell {
        RED_SCORING("RED SCORING", PoseStorage.Alliance.RED, 30),    // far from the audience
        RED_AUDIENCE("RED AUDIENCE", PoseStorage.Alliance.RED, 34),
        BLUE_AUDIENCE("BLUE AUDIENCE", PoseStorage.Alliance.BLUE, 38),
        BLUE_SCORING("BLUE SCORING", PoseStorage.Alliance.BLUE, 42); // far from the audience

        public final String clusterName;
        public final PoseStorage.Alliance alliance;
        public final int firstTagId;

        Cell(String clusterName, PoseStorage.Alliance alliance, int firstTagId) {
            this.clusterName = clusterName;
            this.alliance = alliance;
            this.firstTagId = firstTagId;
        }

        /** The other CELL on the same HIVE. */
        public Cell partner() {
            switch (this) {
                case RED_SCORING: return RED_AUDIENCE;
                case RED_AUDIENCE: return RED_SCORING;
                case BLUE_AUDIENCE: return BLUE_SCORING;
                default: return BLUE_AUDIENCE;
            }
        }

        public boolean isScoringSide() { return this == RED_SCORING || this == BLUE_SCORING; }
    }

    // ---------------- Camera ----------------
    public static String CAMERA_NAME = "Webcam 1";
    /** 640x480 is fast. Switch to 1280x720 together with USE_CALIBRATION, the calibration is for that size. */
    public static int RESOLUTION_WIDTH = 640;
    public static int RESOLUTION_HEIGHT = 480;
    /** Skips pixels to find tags faster. 2 is good up close, 1 sees farther but costs more CPU. */
    public static double DECIMATION = 2;

    /**
     * Last season's Arducam calibration (1280x720). Only correct at that resolution, so it's off
     * by default. Recalibrate this camera to be sure.
     */
    public static boolean USE_CALIBRATION = false;
    public static double FX = 909.96, FY = 909.96, CX = 634.50, CY = 347.54;

    // Camera mount on the robot. PLACEHOLDERS - measure from CAD. Only used for robot pose from tags,
    // which nothing needs yet; working out which CELL is up doesn't use these.
    public static double CAMERA_X_IN = 0, CAMERA_Y_IN = 0, CAMERA_Z_IN = 0;
    public static double CAMERA_YAW_DEG = 0, CAMERA_PITCH_DEG = 0, CAMERA_ROLL_DEG = 0;

    // ---------------- Deciding which CELL is up ----------------
    /** Ignore a cluster seen with less than this % of its 4 tags. 25 = one tag is enough. */
    public static int MIN_PERCENT_FOUND = 25;
    /** A CELL counts as up while its cluster was seen in the last this-many ms. Bridges dropped frames. */
    public static double SEEN_TIMEOUT_MS = 500;
    /** Frames in a row a CELL must be seen before we believe it flipped up. Stops one bad frame flipping the answer. */
    public static int CONFIRM_FRAMES = 3;

    /**
     * Field side of each CELL, for the turret targets (Turret.redHighX etc. use y = 72 to split).
     * PLACEHOLDER: true means the scoring-side (far from audience) CELL is the high-y one. Check it
     * on the field: point the camera at one CELL and see which name ScanTest shows.
     */
    public static boolean SCORING_CELL_IS_HIGH_Y = true;

    private final HardwareMap hardwareMap;
    private AprilTagProcessor aprilTag;
    private VisionPortal portal;

    // Per CELL: last time its cluster was seen, frames seen in a row, and the last detection.
    private final EnumMap<Cell, Long> lastSeenNanos = new EnumMap<>(Cell.class);
    private final EnumMap<Cell, Integer> framesInARow = new EnumMap<>(Cell.class);
    private final EnumMap<Cell, AprilTagClusterDetection> lastDetection = new EnumMap<>(Cell.class);
    // The CELL we believe is up on each HIVE (null = no idea yet).
    private Cell redUp = null;
    private Cell blueUp = null;
    private int framesProcessed = 0;

    public WebcamVision(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
    }

    // =====================================================================================
    // Start / stop
    // =====================================================================================

    /**
     * Opens the camera and starts looking for tags. Call once in init.
     * @return false if there's no camera in the config, the OpMode keeps running without vision.
     */
    public boolean initCamera() {
        if (portal != null) return true;
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, CAMERA_NAME);
        if (webcam == null) return false;

        AprilTagProcessor.Builder tagBuilder = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setCameraPose(
                        new Position(DistanceUnit.INCH, CAMERA_X_IN, CAMERA_Y_IN, CAMERA_Z_IN, 0),
                        new YawPitchRollAngles(AngleUnit.DEGREES, CAMERA_YAW_DEG, CAMERA_PITCH_DEG, CAMERA_ROLL_DEG, 0))
                .setDrawTagOutline(true)
                .setDrawTagID(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(false);
        if (USE_CALIBRATION) tagBuilder.setLensIntrinsics(FX, FY, CX, CY);
        aprilTag = tagBuilder.build();
        aprilTag.setDecimation((float) DECIMATION);

        portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(RESOLUTION_WIDTH, RESOLUTION_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG) // less USB bandwidth than YUY2
                .addProcessor(aprilTag)
                .build();
        resetPortal();
        return true;
    }

    public boolean isStarted() { return portal != null; }

    /** Shows the camera in FTC Dashboard (with tag outlines). */
    public void streamToDashboard(double maxFps) {
        if (portal != null) FtcDashboard.getInstance().startCameraStream(portal, maxFps);
    }

    /** Stops tag finding but keeps the camera open, so resume() is instant. Saves CPU in TeleOp. */
    public void pauseAprilTagProcessor() {
        if (portal != null) portal.setProcessorEnabled(aprilTag, false);
    }

    public void resumeAprilTagProcessor() {
        if (portal != null) portal.setProcessorEnabled(aprilTag, true);
    }

    /** Closes the camera for good. Reopening is slow, so only call this when the OpMode is done with it. */
    public void closePortal() {
        if (portal != null) portal.close();
        portal = null;
        aprilTag = null;
    }

    /** Forget everything seen so far (e.g. at the start of auto). */
    public void resetPortal() {
        for (Cell c : Cell.values()) {
            lastSeenNanos.put(c, 0L);
            framesInARow.put(c, 0);
            lastDetection.remove(c);
        }
        redUp = null;
        blueUp = null;
        framesProcessed = 0;
    }

    // =====================================================================================
    // Every loop
    // =====================================================================================

    /** Reads the newest camera frame (if there is one) and updates which CELLS are up. Call every loop. */
    public void updateScan() {
        if (aprilTag == null) return;
        // Fresh = only frames we haven't read yet, so a cluster isn't counted twice for one frame.
        List<AprilTagDetection> detections = aprilTag.getFreshDetections();
        if (detections == null) return;
        framesProcessed++;

        EnumMap<Cell, AprilTagClusterDetection> thisFrame = new EnumMap<>(Cell.class);
        for (AprilTagDetection d : detections) {
            if (!(d instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) d;
            if (cluster.percentClusterFound < MIN_PERCENT_FOUND) continue;
            Cell cell = cellFor(cluster);
            if (cell != null) thisFrame.put(cell, cluster);
        }

        for (Cell c : Cell.values()) {
            AprilTagClusterDetection seen = thisFrame.get(c);
            if (seen != null) {
                lastSeenNanos.put(c, seen.frameAcquisitionNanoTime);
                lastDetection.put(c, seen);
                framesInARow.put(c, framesInARow.get(c) + 1);
            } else {
                framesInARow.put(c, 0);
            }
        }

        redUp = decide(redUp, Cell.RED_SCORING, Cell.RED_AUDIENCE);
        blueUp = decide(blueUp, Cell.BLUE_SCORING, Cell.BLUE_AUDIENCE);
    }

    /**
     * Keeps the current answer unless the other CELL has been seen for CONFIRM_FRAMES frames
     * in a row and the current one hasn't been seen lately. Both seen at once (shouldn't happen
     * on a real hive) = keep the current answer.
     */
    private Cell decide(Cell current, Cell a, Cell b) {
        boolean aConfirmed = framesInARow.get(a) >= CONFIRM_FRAMES;
        boolean bConfirmed = framesInARow.get(b) >= CONFIRM_FRAMES;
        if (aConfirmed && !bConfirmed && (current != a) && !isRecent(b)) return a;
        if (bConfirmed && !aConfirmed && (current != b) && !isRecent(a)) return b;
        return current;
    }

    private boolean isRecent(Cell c) {
        long seen = lastSeenNanos.get(c);
        return seen != 0 && (System.nanoTime() - seen) / 1e6 <= SEEN_TIMEOUT_MS;
    }

    private static Cell cellFor(AprilTagClusterDetection cluster) {
        if (cluster.metadata == null) return null;
        for (Cell c : Cell.values()) {
            if (c.clusterName.equals(cluster.metadata.name)) return c;
        }
        return null;
    }

    // =====================================================================================
    // Answers
    // =====================================================================================

    /** The CELL on this alliance's HIVE that is up, or null if we haven't seen either yet. */
    public Cell getRaisedCell(PoseStorage.Alliance alliance) {
        return alliance == PoseStorage.Alliance.BLUE ? blueUp : redUp;
    }

    /** True if we know which CELL is up on this alliance's HIVE. */
    public boolean knowsRaisedCell(PoseStorage.Alliance alliance) {
        return getRaisedCell(alliance) != null;
    }

    /**
     * true = the up CELL is on the high-y half (Turret's "high" target), false = low-y half,
     * null = don't know yet. See SCORING_CELL_IS_HIGH_Y.
     */
    public BooleanSupplier isRaisedCellOnHighY(PoseStorage.Alliance alliance) {
        Cell up = getRaisedCell(alliance);
        if (up == null) return null;
        return () -> up.isScoringSide() == SCORING_CELL_IS_HIGH_Y;
    }

    /** True if this CELL's cluster was seen in the last SEEN_TIMEOUT_MS. */
    public boolean canSeeCluster(Cell cell) { return isRecent(cell); }

    /**
     * Last detection of this CELL's cluster (null if never seen). ftcPose gives range / bearing /
     * elevation in inches and degrees from the camera.
     */
    public AprilTagClusterDetection getLastDetection(Cell cell) { return lastDetection.get(cell); }

    /** Camera frames read since start() / reset(). Stuck at 0 = camera isn't streaming. */
    public int getFramesProcessed() { return framesProcessed; }

    public VisionPortal getPortal() { return portal; }

    /** One line for telemetry, e.g. "red up: RED_AUDIENCE  blue up: ?  frames: 42". */
    public String cellRaiseStatus() {
        return "red up: " + (redUp == null ? "?" : redUp.name())
                + "  blue up: " + (blueUp == null ? "?" : blueUp.name())
                + "  frames: " + framesProcessed;
    }
}
