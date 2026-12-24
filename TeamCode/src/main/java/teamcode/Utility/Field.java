package teamcode.Utility;

/**
 * Every BioBuzz field element, in the frame all our code uses (the Pedro visualizer frame).
 *
 * FRAME (checked against the manual's figures, 2026-12-12):
 *   Look at the field from the AUDIENCE. The audience is along the bottom wall.
 *   (0, 0)   = bottom-left corner = tile A1 = the RED GARDEN corner.
 *   +x       = to the right, toward the BLUE alliance wall. Red drivers stand along x = 0.
 *   +y       = away from the audience.
 *   heading  = 0 faces +x (away from the red drivers), counterclockwise is +.
 *   Red's robots start facing heading 0, blue's facing 180 (both looking at the hives).
 *
 * Sources: Competition Manual section 9 (TU06) and the Event Field Setup Guide V1.0.
 *   [manual] = a number printed in the manual. [setup] = from the setup guide's tile layout.
 *   [figure] = read off a manual figure (good to about 1 in).
 *   [estimate] = worked out from drawings, could be off by a few inches. Check on a real field.
 * The manual says field dimensions are +/- 1 in at events.
 *
 * Wall to wall is 141.5 in, not 144: the visualizer and real fields measure about 141.5 inside
 * the walls (the manual says "approximately 144"). 6 x 6 tiles, so one tile is 23.58 in.
 *
 * The field is symmetric by a 180 deg ROTATION about the center, not by a mirror. The other
 * alliance's version of any point: x -> SIZE - x, y -> SIZE - y, heading + 180 (rotX / rotY).
 */
public final class Field {
    private Field() {}

    /** Inside wall to inside wall, inches. */
    public static final double SIZE = 141.5;
    /** Field center (both x and y). */
    public static final double CENTER = SIZE / 2;
    /** One foam tile [setup: 6 x 6 tiles fill the field]. Tile seams are at multiples of this. */
    public static final double TILE = SIZE / 6;

    /** The other alliance's x for a point (180 deg rotation). */
    public static double rotX(double x) { return SIZE - x; }
    /** The other alliance's y for a point (180 deg rotation). */
    public static double rotY(double y) { return SIZE - y; }

    // ---------------- HIVES and CELLS (field center) ----------------
    // One frame in the middle holds two HIVES: red on the left (low x), blue on the right.
    // Each HIVE is a see-saw with one CELL at each end; the see-saw runs along y.

    /** Center of the red HIVE's pivot [manual: hive center to center 25.5 in, frame centered]. */
    public static final double RED_HIVE_X = CENTER - 25.5 / 2;   // 58.0
    /** Center of the blue HIVE's pivot. */
    public static final double BLUE_HIVE_X = CENTER + 25.5 / 2;  // 83.5
    /**
     * CELL centers along y, measured along the see-saw [manual fig 9-9: 18.84 in gap between
     * the cells + 12.04 in cell depth -> 30.88 in center to center].
     */
    public static final double HIGH_CELL_Y = CENTER + 30.88 / 2; // 86.19, far from the audience
    public static final double LOW_CELL_Y = CENTER - 30.88 / 2;  // 55.31, audience side
    // Where the UP cell's opening is (it's tipped 30 deg) is NOT known from the manual's text or
    // figures; we aim at the cell centers above until it's measured on a field or in the CAD.
    /** Pivot height [manual 43.95 in]. */
    public static final double HIVE_PIVOT_HEIGHT = 43.95;
    /** UP cell opening: bottom and top edge heights [manual fig 9-10: 53.5 / 65.6 in]. */
    public static final double UP_CELL_OPENING_LOW = 53.5, UP_CELL_OPENING_HIGH = 65.6;
    /** Lowest point of a tipped-down cell [manual fig 9-10: 30.6 in]. The tags are under it. */
    public static final double DOWN_CELL_BOTTOM_HEIGHT = 30.6;
    /** Cell opening [manual 20 wide x 14 tall x 12 deep]. */
    public static final double CELL_OPENING_WIDTH = 20, CELL_OPENING_HEIGHT = 14, CELL_DEPTH = 12;
    /** Frame footprint [manual 49.46 wide x 38.95 deep], centered on the field. */
    public static final double FRAME_WIDTH = 49.46, FRAME_DEPTH = 38.95;
    // Match start [setup 11.1]: red HIVE has its audience-side (LOW y) cell up, blue HIVE its
    // far-side (HIGH y) cell up. Each up cell starts with 3 nectar.

    // ---------------- AprilTags (36h11, 3.25 in) ----------------
    // Four per cell, on the BOTTOM of each cell facing DOWN at the tiles, bottom edge toward the
    // field center [manual 9.9]. Tipped 30 deg, a cell's tags lean toward whoever is standing on the
    // side of its HIGH end. So in front of an UP cell you see its tags, and often also the tags of
    // the DOWN cell behind it. From the other side you see neither.
    public static final int[] TAGS_RED_HIGH_Y = {30, 31, 32, 33};   // red cell, far from audience
    public static final int[] TAGS_RED_LOW_Y = {34, 35, 36, 37};    // red cell, audience side
    public static final int[] TAGS_BLUE_LOW_Y = {38, 39, 40, 41};   // blue cell, audience side
    public static final int[] TAGS_BLUE_HIGH_Y = {42, 43, 44, 45};  // blue cell, far from audience
    public static final double TAG_SIZE = 3.25;
    /**
     * Middle of the tags, inches off the floor. All 4 in a cell are the same height. Worked out from
     * the manual's hive drawing and the FTC SDK's tag layout (tools/camera_angle.py has the math).
     */
    public static final double UP_TAG_HEIGHT = 50.5, DOWN_TAG_HEIGHT = 34.7;

    // ---------------- GARDENS (tape, opposite corners) ----------------
    // [manual: 23 in x 2 in, tape on tile A1 (red) and F6 (blue)]. Along the audience wall (red)
    // and the far wall (blue), from the corner [figure 9-2]. Each starts with 4 pollen.
    public static final double RED_GARDEN_X_MIN = 0, RED_GARDEN_X_MAX = 23, RED_GARDEN_Y_MIN = 0, RED_GARDEN_Y_MAX = 2;
    public static final double BLUE_GARDEN_X_MIN = SIZE - 23, BLUE_GARDEN_X_MAX = SIZE,
            BLUE_GARDEN_Y_MIN = SIZE - 2, BLUE_GARDEN_Y_MAX = SIZE;

    // ---------------- LOADING ZONES (tape, against the alliance wall) ----------------
    // [manual: 23 in wide x 11 in deep; setup: red on tile A5, blue on tile F2].
    public static final double RED_LOADING_X_MIN = 0, RED_LOADING_X_MAX = 11,
            RED_LOADING_Y_MIN = 4 * TILE, RED_LOADING_Y_MAX = 5 * TILE;           // y 94.3 to 117.9
    public static final double BLUE_LOADING_X_MIN = SIZE - 11, BLUE_LOADING_X_MAX = SIZE,
            BLUE_LOADING_Y_MIN = 1 * TILE, BLUE_LOADING_Y_MAX = 2 * TILE;         // y 23.6 to 47.2

    // ---------------- FLOWERS (4, on the walls, at tile seams) ----------------
    // [setup fig 6-1] One flower per wall, each centered on a tile seam. FLOWER_INSET (how far the
    // flower's center sits off the wall) is an [estimate] from the flower drawing (fig 9-12).
    // Top opening 4 in across, 21.5 in up [manual].
    public static final double FLOWER_INSET = 3;
    public static final double FLOWER_TOP_HEIGHT = 21.5;
    /** Flower on the red (left, x = 0) wall. */
    public static final double FLOWER_RED_WALL_X = FLOWER_INSET, FLOWER_RED_WALL_Y = 2 * TILE;          // y 47.2
    /** Flower on the blue (right) wall. */
    public static final double FLOWER_BLUE_WALL_X = SIZE - FLOWER_INSET, FLOWER_BLUE_WALL_Y = 4 * TILE; // y 94.3
    /** Flower on the audience (bottom, y = 0) wall. */
    public static final double FLOWER_AUDIENCE_X = 4 * TILE, FLOWER_AUDIENCE_Y = FLOWER_INSET;          // x 94.3
    /** Flower on the far (top) wall. */
    public static final double FLOWER_FAR_X = 2 * TILE, FLOWER_FAR_Y = SIZE - FLOWER_INSET;             // x 47.2

    // ---------------- ALLIANCE AREAS (outside the field) ----------------
    // [manual: 97 in wide x 54 in deep; setup: spans tile seam 1 to seam 5]. Red is outside the
    // x = 0 wall, blue outside the x = SIZE wall, both from y = 1 tile to y = 5 tiles.
    public static final double ALLIANCE_AREA_Y_MIN = 1 * TILE, ALLIANCE_AREA_Y_MAX = 5 * TILE;

    // ---------------- Game pieces ----------------
    /** Pollen (yellow) and nectar (red / blue) ball diameters [manual]. */
    public static final double POLLEN_DIAMETER = 2.8, NECTAR_DIAMETER = 3.6;
}
