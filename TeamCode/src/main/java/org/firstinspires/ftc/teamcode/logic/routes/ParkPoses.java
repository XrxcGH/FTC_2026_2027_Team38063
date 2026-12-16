package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The LOADING ZONE parks every general auto uses (RED frame). The LOW parks sit at the zone's HIVE end ({@link ParkSide#RIGHT}): 6.5 in
 * overlap (PARK needs 3), about 3.8 in off the red wall (LEAVE needs 1.5), so 16 in of zone length stays free at the corner end for the
 * partner. {@link #at} gives the same park at the corner end ({@link ParkSide#LEFT}): the LOW pose mirrored in the zone's middle.
 */
public final class ParkPoses {
    /** How far (in) the parked robot reaches into the zone from its end. */
    static final double ZONE_OVERLAP_IN = 6.5;
    /** Robot y (in) of both parks: the robot's side edge is {@link #ZONE_OVERLAP_IN} past the zone's audience end. */
    private static final double LOW_Y = FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN - BioBuzzConstants.Robot.LEFT_EXTENT_IN + ZONE_OVERLAP_IN;

    /** Facing +x (the front toward the field), the back bumper 3.8 in off the red wall (12.0 - 8.228 rear). */
    public static final Pose2 LOW_FACING_FIELD = Pose2.ofDegrees(12.0, LOW_Y, 0.0);
    /** Facing the red wall (front first), the wedge tips 3.9 in off it (12.5 - 8.639 front). */
    public static final Pose2 LOW_FACING_WALL = Pose2.ofDegrees(12.5, LOW_Y, 180.0);

    private ParkPoses() {
    }

    /**
     * A LOW park moved to the chosen end of the zone: RIGHT keeps it, LEFT mirrors it in the zone's middle line (same x, same overlap
     * and wall gap; the heading mirrors too, so facing the field or the wall stays). The robot is as wide left as right, so it fits.
     */
    public static Pose2 at(ParkSide side, Pose2 low) {
        if (side == ParkSide.RIGHT) {
            return low;
        }
        double mirroredY = FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - low.y;
        return Pose2.ofDegrees(low.x, mirroredY, -low.headingDegrees());
    }
}
