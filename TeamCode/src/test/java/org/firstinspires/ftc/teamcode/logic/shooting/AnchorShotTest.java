package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The anchor shot: front against the audience wall, in line with the HIVE, the POLLEN scores at about 1125 ticks/s (squishy flywheel + weight).
 * Its range (40.14 in with the wedges, 2026-12-16; ball exit to cell opening center) is computed, not taped; the shot table must cover it.
 */
public class AnchorShotTest {
    /** Wording the guide and the constants must contain: check the computed anchor distance with a tape. */
    private static final String REMEASURE = "re-measure the distance from the ball exit to the cell opening center with a tape";

    private final FieldModel field = new FieldModel();
    private final ShotTable table = ShotTable.fromConstants();

    /** The audience cell of the red HIVE (the one UP at the start of the match). */
    private CellSpec cell() {
        return field.cell(Alliance.RED, Side.AUDIENCE);
    }

    /** Front edge (wedge tips) on the audience wall, middle over the HIVE axis, facing the wall. */
    private Pose2 anchorPose() {
        return new Pose2(cell().axisX, Footprint.frontExtentIn(), -Math.PI / 2.0);
    }

    /** Range (in) from the ball exit to the cell's aim point at the anchor pose. */
    private double modelRange() {
        CellSpec cell = cell();
        return ShotGeometry.rangeTo(anchorPose(), BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN,
                cell.originX, cell.originY);
    }

    /**
     * Situation: anchor pose, field numbers and the measured ball exit.
     * Expected: range = 40.14 in (8.639 front + 5.381 exit = 14.02 in from the wall), aim off only by the ball's sideways offset, table gives 1125 ticks/s (the measured speed).
     */
    @Test
    public void theModelsRangeForTheAnchorSpotFollowsFromTheFieldAndRobotNumbers() {
        Pose2 pose = anchorPose();
        CellSpec cell = cell();
        double range = modelRange();
        double exitY = ShotGeometry.launchY(pose, BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN);
        System.out.println(String.format(Locale.ROOT,
                "ANCHOR SHOT with the CAD field: front on the audience wall (center of rotation %.2f in from it), robot middle over the HIVE"
                        + " axis x = %.3f; ball exit %.2f in from the wall at %.2f in behind the center and %.2f in left of it; aim point (%.3f, %.3f);"
                        + " model range = %.3f in; shot table at that range = %.0f ticks per second (measured: 1125)",
                pose.y, pose.x, exitY, -BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN,
                cell.originX, cell.originY, range, table.velocityAt(range)));
        assertEquals("the ball exit is the front extent plus its distance behind the center of rotation from the wall",
                BioBuzzConstants.Robot.FRONT_EXTENT_IN - BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, exitY, 1e-9);
        assertEquals("the CAD aim point is 54.156 in from the wall", 54.156, cell.originY, 1e-6);
        assertEquals("range = aim point minus the exit distance (the ball is a hair off the axis: 0.197 in)", cell.originY - exitY, range, 0.01);
        assertEquals("the range the model works out for the anchor spot (54.156 - 14.02)", 40.14, range, 0.05);
        // The ball leaves slightly to one side of the middle, so the shooter is off the HIVE axis by that much only.
        double hair = Math.toDegrees(Math.atan2(Math.abs(BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN), range));
        assertEquals("off the HIVE axis only by the sideways offset of the ball", hair,
                Math.abs(Math.toDegrees(ShotGeometry.azimuthOffAxis(pose, BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                        BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN, cell))), 1e-3);
        double aim = Math.abs(Math.toDegrees(ShotGeometry.aimError(pose, BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN, cell.originX, cell.originY)));
        assertEquals("aimed, but for the sideways offset of the ball", hair, aim, 1e-3);
        assertTrue("that hair is inside the aim tolerance", aim < AutoPlanning.Checker.SHOOT_AIM_TOLERANCE_DEG);
        assertEquals(1125.0, table.velocityAt(range), 15.0);
    }

    /**
     * Situation: same pose with the drawing's ball exit (the frame back, 8.031 in behind the center of rotation) and the measured one (5.381 in behind).
     * Expected: the measured exit is 2.65 in nearer the front, so the ball is 2.65 in farther from the HIVE.
     */
    @Test
    public void theMeasuredExitIsNearerTheFrontThanTheDrawingsAndThatMovesTheRange() {
        CellSpec cell = cell();
        // CAD: the back of the frame channel (in); the back bumper (REAR_EXTENT_IN) is 0.197 in farther back
        double frameBack = 8.031;
        double drawingRange = ShotGeometry.rangeTo(anchorPose(), -frameBack, BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN,
                cell.originX, cell.originY);
        assertEquals(frameBack + BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, modelRange() - drawingRange, 0.01);
        assertEquals("2.65 in nearer the front", 2.65, modelRange() - drawingRange, 0.01);
    }

    /**
     * Situation: the shot table and the two anchor-range constants.
     * Expected: the table gives 1125 ticks/s at the model's range. PREFERRED_RANGE_IN and TUNER_START_RANGE_IN stay 39.0 in (the
     * range of the old flat-wheel front): 1.14 in short of the anchor start, inside the same flat 1125 ticks/s part of the table.
     */
    @Test
    public void theAnchorRowOfTheShotTableFollowsTheModelsRange() {
        double range = modelRange();
        assertTrue("the anchor range is inside the table", table.inRange(range, 0.0));
        assertEquals("at the speed the team measured", 1125.0, table.velocityAt(range), 1e-9);
        assertEquals(39.0, AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN, 1e-9);
        assertEquals(AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN, BioBuzzConstants.Shooter.TUNER_START_RANGE_IN, 1e-9);
        assertEquals("the anchor start is 1.14 in past the preferred range", 1.14, range - AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN, 0.05);
        assertEquals("same speed there", table.velocityAt(range), table.velocityAt(AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN), 1e-9);
    }

    /**
     * Situation: the route validator's standoff band and the anchor spot.
     * Expected: the spot is inside [SHOOT_STANDOFF_MIN_IN, SHOOT_STANDOFF_MAX_IN].
     */
    @Test
    public void theStandoffBandReachesTheAnchorSpot() {
        double range = modelRange();
        assertTrue("range " + range, range >= AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN && range <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
    }

    /**
     * Situation: the guide and the shot-table Javadoc are read as text.
     * Expected: both say the tape phrase; neither quotes the old 37.7 in.
     */
    @Test
    public void theChecklistAndTheConstantsTellTheTeamToCheckTheComputedAnchorWithATape() throws IOException {
        String checklist = flat(read("README.md"));
        assertTrue("README.md must say '" + REMEASURE + "'", checklist.contains(REMEASURE));
        String constants = flat(read("TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/BioBuzzConstants.java"));
        assertTrue("the Javadoc of Shooter.SHOT_TABLE must say '" + REMEASURE + "'", constants.contains(REMEASURE));
        assertFalse("the guide must not quote the old 37.7 in", checklist.contains("37.7"));
        assertFalse("the constants must not quote the old 37.7 in", constants.contains("37.7"));
    }

    /**
     * Situation: the planner is asked, from the anchor pose, where to stand for the audience cell.
     * Expected: it moves less than 2.5 in, picks a range within 1.5 in of the model's, and keeps the front edge out of the wall.
     */
    @Test
    public void theTeleOpPlannerKeepsTheAnchorSpotAsItsAnswerWithinTheWallClearance() {
        ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(table));
        ScoringPlanner.Solution s = planner.solve(anchorPose(), cell());
        assertTrue(s.toString(), s.ok());
        assertTrue("travel " + s.travelIn, s.travelIn < 2.5);
        assertEquals(modelRange(), s.rangeIn, 1.5);
        assertTrue("the front edge is not through the wall", Footprint.of(s.pose).bounds().minY >= -1e-9);
    }

    // ---- reading repo files

    /** A repo file as text (Gradle starts in TeamCode, an IDE may start in the repository root). */
    private static String read(String relativeToRepoRoot) throws IOException {
        File a = new File("../" + relativeToRepoRoot);
        File b = new File(relativeToRepoRoot);
        File use = a.exists() ? a : b;
        if (!use.exists()) {
            throw new AssertionError("Cannot find " + relativeToRepoRoot + " from " + new File(".").getAbsolutePath());
        }
        return new String(Files.readAllBytes(use.toPath()), StandardCharsets.UTF_8);
    }

    /** Text with whitespace runs and Javadoc stars turned into single spaces, so a wrapped sentence still matches. */
    private static String flat(String text) {
        return text.replaceAll("(?m)^\\s*\\*", " ").replaceAll("\\s+", " ");
    }
}
