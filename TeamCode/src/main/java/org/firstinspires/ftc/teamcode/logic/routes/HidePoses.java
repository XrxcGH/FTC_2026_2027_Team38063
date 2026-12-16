package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Where a HIDE route ends (RED frame): in a free corner of our half, out of everyone's way. The whole robot stays at least
 * {@link #WALL_GAP_IN} off both walls, so the LEAVE is kept (QA21: touching any wall at the end of AUTO loses LEAVE; we keep
 * LEAVE_WALL_MARGIN_IN, 1.5 in, as a safety gap), and it never touches the LOADING ZONE.
 * Two corners: the rear one above the LOADING ZONE (tile A6), and the GARDEN corner (tile A1), used only once its POLLEN are taken.
 */
public final class HidePoses {
    /** Gap (in) from the robot to each wall of the corner. */
    static final double WALL_GAP_IN = 2.5;
    /** Gap (in) from the wedge tips (front edge) to the audience wall: above the 2.8 in GARDEN POLLEN row with room, so the robot never drives into the row with the intake off. */
    static final double AUDIENCE_GAP_IN = 5.0;
    /** Gap (in) kept between the robot and the LOADING ZONE when it drives past the zone to the rear corner (a partner may park there). */
    static final double ZONE_GAP_IN = 2.0;

    /**
     * Gap (in) from the robot to the RED wall after a long route: the drive up the whole side of the field (SHOOT 4, HIDE and FROM SHOT SPOT: HIDE:
     * about 115 in of backing up) or the long bank route (REAR BANK HIDE: about 270 in and a half turn). Odometry error grows with distance: on the
     * robot FROM SHOT SPOT: HIDE and REAR BANK HIDE stopped almost on the walls at 2.5 in, so these routes plan 1.7 in more.
     */
    public static final double LONG_LEG_RED_WALL_GAP_IN = 4.2;
    /**
     * Gap (in) from the robot to the REAR wall after a long route (see {@link #LONG_LEG_RED_WALL_GAP_IN}): 1.5 in more than a short route. Not more:
     * the robot must still stay {@link #ZONE_GAP_IN} above the LOADING ZONE (at 4.0 in it is about 3.2 in above it). 2026-12-09: was 4.2; the back
     * bumper made the robot 0.2 in longer, so facing the audience the spot is the same, and facing the rear or red wall it is 0.2 or 0.1 in nearer the rear wall.
     */
    public static final double LONG_LEG_REAR_WALL_GAP_IN = 4.0;
    /** The last short leg into the corner runs at this fraction of cruise speed, so the robot stops on the spot, not past it. */
    static final double CORNER_SPEED = 0.5;

    /** Heading (deg) of a robot facing the audience wall. */
    private static final double FACING_AUDIENCE_DEG = -90.0;
    /** The audience/red-wall corner (tile A1, the GARDEN corner, free once its POLLEN are taken): facing the audience wall. */
    public static final Pose2 AUDIENCE_CORNER = Pose2.ofDegrees(BioBuzzConstants.Robot.RIGHT_EXTENT_IN + WALL_GAP_IN, BioBuzzConstants.Robot.FRONT_EXTENT_IN + AUDIENCE_GAP_IN, FACING_AUDIENCE_DEG);

    private HidePoses() {
    }

    /** Robot bounds (in) around its center of rotation at this heading. */
    private static Rect boundsAt(double headingDeg) {
        return Footprint.of(Pose2.ofDegrees(0.0, 0.0, headingDeg)).bounds();
    }

    /**
     * The rear/red-wall corner (tile A6, above the LOADING ZONE) at this heading: the robot {@link #WALL_GAP_IN} off the red wall
     * and the rear wall. Pick the heading the robot already has, so it needs no turn.
     */
    public static Pose2 rearCorner(double headingDeg) {
        return rearCorner(headingDeg, WALL_GAP_IN);
    }

    /** The rear/red-wall corner at this heading, the robot this far (in) off the red wall and the rear wall. */
    public static Pose2 rearCorner(double headingDeg, double wallGapIn) {
        return rearCorner(headingDeg, wallGapIn, wallGapIn);
    }

    /** The rear/red-wall corner at this heading, the robot redWallGapIn (in) off the red wall and rearWallGapIn (in) off the rear wall. */
    public static Pose2 rearCorner(double headingDeg, double redWallGapIn, double rearWallGapIn) {
        Rect b = boundsAt(headingDeg);
        return Pose2.ofDegrees(redWallGapIn - b.minX, FieldGeometry.SIZE_IN - rearWallGapIn - b.maxY, headingDeg);
    }

    /** The rear corner after a long route, at this heading: {@link #LONG_LEG_RED_WALL_GAP_IN} and {@link #LONG_LEG_REAR_WALL_GAP_IN} off the walls. */
    public static Pose2 longLegRearCorner(double headingDeg) {
        return rearCorner(headingDeg, LONG_LEG_RED_WALL_GAP_IN, LONG_LEG_REAR_WALL_GAP_IN);
    }

    /** Gap (in) from the robot at this rear-corner pose to the red wall. */
    static double redWallGap(Pose2 hide) {
        return Footprint.of(hide).bounds().minX;
    }

    /** Gap (in) from the robot at this rear-corner pose to the rear wall. */
    static double rearWallGap(Pose2 hide) {
        return FieldGeometry.SIZE_IN - Footprint.of(hide).bounds().maxY;
    }

    /** The wall gaps in plain words: "4.2 in off the red wall and 4.0 in off the rear wall", or "2.5 in off both walls" when they match. */
    static String wallGapsText(Pose2 hide) {
        String red = String.format(Locale.ROOT, "%.1f", redWallGap(hide));
        String rear = String.format(Locale.ROOT, "%.1f", rearWallGap(hide));
        return red.equals(rear) ? red + " in off both walls" : red + " in off the red wall and " + rear + " in off the rear wall";
    }

    /** Robot x (in) of a straight drive past the LOADING ZONE at this heading: the robot {@link #ZONE_GAP_IN} clear of the zone's field edge. */
    public static double laneX(double headingDeg) {
        return FieldGeometry.RED_LOADING_ZONE_X_MAX_IN + ZONE_GAP_IN - boundsAt(headingDeg).minX;
    }

    /** Gap (in) between the robot at this hide pose and the LOADING ZONE (above it for the rear corner). */
    static double zoneGap(Pose2 hide) {
        Rect b = Footprint.of(hide).bounds();
        double above = b.minY - FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN;
        double below = FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN - b.maxY;
        double beside = b.minX - FieldGeometry.RED_LOADING_ZONE_X_MAX_IN;
        return Math.max(Math.max(above, below), beside);
    }

    /** The note of the last leg into the rear corner: the gaps, in plain words. */
    static String rearCornerNote(Pose2 hide) {
        return String.format(Locale.ROOT, "Ends in the corner above the LOADING ZONE, %s, so the LEAVE is kept (QA21), "
                + "and %.1f in above the zone, so the whole zone stays free for the partner. No PARK (5 points less), on purpose.", wallGapsText(hide), zoneGap(hide));
    }
}
