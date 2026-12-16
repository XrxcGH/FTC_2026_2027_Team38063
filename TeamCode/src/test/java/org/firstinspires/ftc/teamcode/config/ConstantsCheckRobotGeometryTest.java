package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;


import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Tests the robot-geometry checks in {@link ConstantsCheck}: the four edge distances from the center of rotation add up to the length and
 * width, the frame, corner wedges, shovel and ball exit fit the robot, and the TeleOp start pose fits the real (off-center) outline.
 */
public class ConstantsCheckRobotGeometryTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double REAR = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    private static final double SIDE = BioBuzzConstants.Robot.LEFT_EXTENT_IN;

    /** Runs the edge check with the shipped values except the ones given (null = keep). */
    private static ConstantsCheck.Report edges(Double front, Double rear, Double left, Double right, Double length, Double width,
                                               Double frameFront, Double launchForward, Double launchLeft) {
        return edges(front, rear, left, right, length, width, frameFront, null, null, null, launchForward, launchLeft);
    }

    /** As above, also with the wedge sides and the shovel reach (null = keep). */
    private static ConstantsCheck.Report edges(Double front, Double rear, Double left, Double right, Double length, Double width,
                                               Double frameFront, Double wedgeInner, Double wedgeOuter, Double shovelReach,
                                               Double launchForward, Double launchLeft) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkRobotEdges(r,
                front != null ? front : BioBuzzConstants.Robot.FRONT_EXTENT_IN,
                rear != null ? rear : BioBuzzConstants.Robot.REAR_EXTENT_IN,
                left != null ? left : BioBuzzConstants.Robot.LEFT_EXTENT_IN,
                right != null ? right : BioBuzzConstants.Robot.RIGHT_EXTENT_IN,
                length != null ? length : BioBuzzConstants.Robot.LENGTH_IN,
                width != null ? width : BioBuzzConstants.Robot.WIDTH_IN,
                frameFront != null ? frameFront : BioBuzzConstants.Robot.FRAME_FRONT_IN,
                wedgeInner != null ? wedgeInner : BioBuzzConstants.Robot.WEDGE_INNER_SIDE_IN,
                wedgeOuter != null ? wedgeOuter : BioBuzzConstants.Robot.WEDGE_OUTER_SIDE_IN,
                shovelReach != null ? shovelReach : BioBuzzConstants.Robot.SHOVEL_EXTENDED_REACH_IN,
                BioBuzzConstants.Robot.SHOVEL_SWING_REACH_IN,
                launchForward != null ? launchForward : BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                launchLeft != null ? launchLeft : BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN);
        return r;
    }

    // ---- Shipped numbers ----

    @Test
    public void theShippedExtentsAddUpToTheRobotAndTheChecksFindNothingToSay() {
        assertEquals(BioBuzzConstants.Robot.LENGTH_IN, FRONT + REAR, 0.005);
        assertEquals(BioBuzzConstants.Robot.WIDTH_IN, SIDE + BioBuzzConstants.Robot.RIGHT_EXTENT_IN, 0.005);
        ConstantsCheck.Report r = edges(null, null, null, null, null, null, null, null, null);
        assertTrue(r.errors.toString(), r.errors.isEmpty());
        assertTrue(r.warnings.toString(), r.warnings.isEmpty());
        ConstantsCheck.Report all = ConstantsCheck.run();
        assertTrue(all.errors.toString(), all.ok());
        // The robot (16.867 x 17.992 in) fits the 18 in start cube (rule R102), so INIT gives no size warning.
        assertTrue(all.warnings.toString(), all.warnings.isEmpty());
    }

    @Test
    public void theChassisEndsAtTheFrameAndThePerimeterAtTheWedgeTips() {
        // The Footprint body (chassis) ends at the frame front (7.087 in); the perimeter at the wedge tips (8.639 in, user tape 428.42 mm).
        Pose2 facingX = new Pose2(0.0, 0.0, 0.0);
        assertEquals(BioBuzzConstants.Robot.FRAME_FRONT_IN, Footprint.chassis(facingX).bounds().maxX, 1e-9);
        assertEquals(FRONT, Footprint.of(facingX).bounds().maxX, 1e-9);
        assertEquals("the wedges stick out 1.552 in past the frame", 1.552, FRONT - BioBuzzConstants.Robot.FRAME_FRONT_IN, 1e-9);
        assertEquals("428.42 mm, back bumper to wedge tips", 428.42 / 25.4, BioBuzzConstants.Robot.LENGTH_IN, 0.001);
    }

    // ---- Sums ----

    /**
     * Situation: front and rear distances that do not add up to the length (typo: rear 8.31 for 8.228).
     * Expected: an ERROR naming the constants and both numbers.
     */
    @Test
    public void frontPlusRearThatDisagreesWithTheLengthIsAnError() {
        ConstantsCheck.Report r = edges(null, 8.31, null, null, null, null, null, null, null);
        assertEquals(r.errors.toString(), 1, r.errors.size());
        String m = r.errors.get(0);
        assertTrue(m, m.contains("FRONT_EXTENT_IN (" + FRONT + ")") && m.contains("REAR_EXTENT_IN (8.31)")
                && m.contains("LENGTH_IN is " + BioBuzzConstants.Robot.LENGTH_IN));
        assertTrue(m, m.contains("add up to the robot's length"));
        // A rounding hair (0.004 in) is forgiven, 0.02 in is not.
        assertTrue(edges(null, REAR + 0.004, null, null, null, null, null, null, null).errors.isEmpty());
        assertFalse(edges(null, REAR + 0.02, null, null, null, null, null, null, null).errors.isEmpty());
    }

    @Test
    public void leftPlusRightThatDisagreesWithTheWidthIsAnError() {
        // A right edge half an inch too far out: the sides add up to half an inch more than the width.
        double wrongRight = Math.round((SIDE + 0.5) * 100.0) / 100.0;
        ConstantsCheck.Report r = edges(null, null, SIDE, wrongRight, null, null, null, null, null);
        assertEquals(r.errors.toString(), 1, r.errors.size());
        String m = r.errors.get(0);
        assertTrue(m, m.contains("LEFT_EXTENT_IN (" + SIDE + ")") && m.contains("RIGHT_EXTENT_IN (" + wrongRight + ")")
                && m.contains("WIDTH_IN is " + BioBuzzConstants.Robot.WIDTH_IN));
        // An off-center center of rotation (0.4 in) is fine while the two sides still add up to the width.
        double wide = BioBuzzConstants.Robot.WIDTH_IN;
        assertTrue(edges(null, null, SIDE + 0.4, wide - (SIDE + 0.4), null, null, null, null, null).errors.isEmpty());
    }

    @Test
    public void aChangedOverallSizeMustBeMatchedByTheExtents() {
        // The length re-measured as 18.2 in, but the extents forgotten.
        ConstantsCheck.Report r = edges(null, null, null, null, 18.2, null, null, null, null);
        assertEquals(r.errors.toString(), 1, r.errors.size());
        // Matching extents (front 9.972, rear 8.228) pass again.
        assertTrue(edges(18.2 - REAR, null, null, null, 18.2, null, null, null, null).errors.isEmpty());
    }

    @Test
    public void everyExtentMustBePositive() {
        assertFalse(edges(0.0, null, null, null, null, null, null, null, null).errors.isEmpty());
        assertFalse(edges(null, -1.0, null, null, null, null, null, null, null).errors.isEmpty());
        assertTrue(edges(null, -1.0, null, null, null, null, null, null, null).errors.get(0).contains("positive"));
    }

    // ---- Frame, wedges, shovel and ball exit ----

    /** Situation: a frame front at or past the wedge tips, or at the center. Expected: an ERROR naming FRAME_FRONT_IN. */
    @Test
    public void theFrameFrontMustBeBehindTheWedgeTips() {
        // The frame front ON the wedge tips (8.639) would leave no wedge; 0 would put the frame on the center of rotation.
        assertFalse(edges(null, null, null, null, null, null, FRONT, null, null).errors.isEmpty());
        assertTrue(edges(null, null, null, null, null, null, FRONT, null, null).errors.get(0).contains("Robot.FRAME_FRONT_IN ("));
        assertFalse(edges(null, null, null, null, null, null, 0.0, null, null).errors.isEmpty());
        assertTrue(edges(null, null, null, null, null, null, 7.0, null, null).errors.isEmpty());
    }

    /** Situation: wedge sides swapped, or an outer side past the side bumper. Expected: an ERROR naming WEDGE_INNER_SIDE_IN. */
    @Test
    public void theWedgeSidesMustBeInOrderAndInsideTheSideEdge() {
        assertFalse("inner past outer", edges(null, null, null, null, null, null, null, 8.6, 5.2, null, null, null).errors.isEmpty());
        assertFalse("outer past the side bumper (8.996)", edges(null, null, null, null, null, null, null, null, 9.2, null, null, null).errors.isEmpty());
        assertTrue(edges(null, null, null, null, null, null, null, null, 9.2, null, null, null).errors.get(0).contains("WEDGE_INNER_SIDE_IN"));
        assertTrue("outer on the side bumper is fine", edges(null, null, null, null, null, null, null, null, SIDE, null, null, null).errors.isEmpty());
    }

    /** Situation: a shovel that does not reach past the wedge tips. Expected: an ERROR naming SHOVEL_EXTENDED_REACH_IN. */
    @Test
    public void theExtendedShovelMustReachPastTheFront() {
        ConstantsCheck.Report r = edges(null, null, null, null, null, null, null, null, null, FRONT, null, null);
        assertEquals(r.errors.toString(), 1, r.errors.size());
        assertTrue(r.errors.get(0), r.errors.get(0).contains("SHOVEL_EXTENDED_REACH_IN"));
        // reaching past the swing reach (13.06) is wrong too: the swing reaches at least as far
        assertFalse(edges(null, null, null, null, null, null, null, null, null, 13.5, null, null).errors.isEmpty());
    }

    @Test
    public void theBallExitMustLieOnTheRobot() {
        // -8.228 is the rear edge itself: on the robot.
        assertTrue(edges(null, null, null, null, null, null, null, -REAR, null).warnings.isEmpty());
        // 0.5 in behind the rear edge: off the robot.
        ConstantsCheck.Report off = edges(null, null, null, null, null, null, null, -REAR - 0.5, null);
        assertEquals(off.warnings.toString(), 1, off.warnings.size());
        assertTrue(off.warnings.get(0), off.warnings.get(0).contains("outside the robot's perimeter"));
        // -8.9 in (as if the robot were centered) is 0.67 in behind the rear edge.
        assertFalse(edges(null, null, null, null, null, null, null, -8.9, null).warnings.isEmpty());
        // Millimeters mixed with inches, and a sign mistake (the shooter is at the BACK).
        assertFalse(edges(null, null, null, null, null, null, null, -203.0, null).warnings.isEmpty());
        assertFalse(edges(null, null, null, null, null, null, null, null, 25.0).warnings.isEmpty());
    }

    // ---- TeleOp default start pose ----

    @Test
    public void theDefaultStartIsTheFrontExtentFromTheAudienceWallSoTheFrontEdgeTouchesIt() {
        assertEquals(FRONT, AutoAimSettings.Positioning.DEFAULT_START_Y_IN, 1e-12);
        Pose2 start = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN, AutoAimSettings.Positioning.DEFAULT_START_Y_IN,
                AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG);
        assertEquals("front edge ON the audience wall", 0.0, Footprint.of(start).bounds().minY, 1e-9);
    }

    /**
     * Situation: front on the wall; back on the wall; front 8.0 in from it; back 0.3 in into it; 0.5 in into a side wall;
     * on the HIVE; 0.09 in of noise. Expected: on-wall and noise pass; the rest are one ERROR each (8.0 in pokes 0.64 in through).
     */
    @Test
    public void aStartWhoseRealFootprintPokesThroughAWallIsRejected() {
        FieldModel field = new FieldModel();
        ConstantsCheck.Report good = new ConstantsCheck.Report();
        ConstantsCheck.checkStartPose(good, field, "default start", Pose2.ofDegrees(60.0, FRONT, -90.0));
        assertTrue(good.errors.toString(), good.errors.isEmpty());
        // Facing away: the back edge is only 8.228 in from the center, so y = 8.228 is legal.
        ConstantsCheck.Report away = new ConstantsCheck.Report();
        ConstantsCheck.checkStartPose(away, field, "back to the wall", Pose2.ofDegrees(60.0, REAR, 90.0));
        assertTrue(away.errors.toString(), away.errors.isEmpty());
        // 8.0 in from the wall facing it: 0.64 in too close for a front edge 8.639 in from the center.
        ConstantsCheck.Report old = new ConstantsCheck.Report();
        ConstantsCheck.checkStartPose(old, field, "old default", Pose2.ofDegrees(60.0, 8.0, -90.0));
        assertEquals(old.errors.toString(), 1, old.errors.size());
        assertTrue(old.errors.get(0), old.errors.get(0).contains("old default puts the robot's real footprint 0.64"));
        assertTrue(old.errors.get(0), old.errors.get(0).contains("front " + FRONT + " in"));
        ConstantsCheck.Report tooClose = new ConstantsCheck.Report();
        ConstantsCheck.checkStartPose(tooClose, field, "too close", Pose2.ofDegrees(60.0, REAR - 0.3, 90.0));
        assertEquals(tooClose.errors.toString(), 1, tooClose.errors.size());
        ConstantsCheck.Report side = new ConstantsCheck.Report();
        ConstantsCheck.checkStartPose(side, field, "side", Pose2.ofDegrees(SIDE - 0.5, 30.0, 90.0));
        assertEquals(side.errors.toString(), 1, side.errors.size());
        ConstantsCheck.Report hive = new ConstantsCheck.Report();
        ConstantsCheck.checkStartPose(hive, field, "on the HIVE", Pose2.ofDegrees(FieldGeometry.CENTER_IN, FieldGeometry.CENTER_IN, 0.0));
        assertEquals(hive.errors.toString(), 1, hive.errors.size());
        assertTrue(hive.errors.get(0), hive.errors.get(0).contains("HIVE frame or a FLOWER plate"));
        // 0.09 in of noise is forgiven.
        ConstantsCheck.Report noise = new ConstantsCheck.Report();
        ConstantsCheck.checkStartPose(noise, field, "noise", Pose2.ofDegrees(60.0, FRONT - 0.09, -90.0));
        assertTrue(noise.errors.toString(), noise.errors.isEmpty());
    }
}
