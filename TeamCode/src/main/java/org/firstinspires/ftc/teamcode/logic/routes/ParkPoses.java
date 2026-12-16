package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The two LOADING ZONE parks every auto uses (RED frame). Both sit at the audience end of the zone: 6.5 in overlap (PARK needs 3),
 * about 3.8 in off the red wall (LEAVE needs 1.5), so 16 in of zone length stays free at the rear end for the partner.
 */
public final class ParkPoses {
    /** How far (in) the parked robot reaches into the zone from its audience end. */
    static final double ZONE_OVERLAP_IN = 6.5;
    /** Robot y (in) of both parks: the robot's side edge is {@link #ZONE_OVERLAP_IN} past the zone's audience end. */
    private static final double LOW_Y = FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN - BioBuzzConstants.Robot.LEFT_EXTENT_IN + ZONE_OVERLAP_IN;

    /** Facing +x (the front toward the field), the back bumper 3.8 in off the red wall (12.0 - 8.228 rear). */
    public static final Pose2 LOW_FACING_FIELD = Pose2.ofDegrees(12.0, LOW_Y, 0.0);
    /** Facing the red wall (front first), the wedge tips 3.9 in off it (12.5 - 8.639 front). */
    public static final Pose2 LOW_FACING_WALL = Pose2.ofDegrees(12.5, LOW_Y, 180.0);
    /** Extra gap (in) for a park after a long drive from the audience wall: odometry drifts more on it. */
    static final double LONG_DRIVE_EXTRA_GAP_IN = 2.0;
    /** Like {@link #LOW_FACING_WALL} but 2 in farther off the red wall (wedge tips 5.9 in off it), for the long drives from the audience wall. */
    public static final Pose2 LOW_FACING_WALL_LONG_DRIVE = Pose2.ofDegrees(LOW_FACING_WALL.x + LONG_DRIVE_EXTRA_GAP_IN, LOW_Y, 180.0);

    private ParkPoses() {
    }
}
