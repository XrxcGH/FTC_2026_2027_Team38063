package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;

/**
 * Tests the FLOWER numbers from the CAD: plate, POLLEN stack, bottom ring hole (the SMALLER of CAD and manual), opening, wall bracket.
 * Checks that the constants and validator boxes agree, and that a start over the bracket is reported.
 */
public class FlowerCadNumbersTest {
    private static final double EPS = 1e-9;
    // FLOWER ring numbers only this test needs (CAD v26-27.2 and manual 9.7), in inches.
    private static final double BOTTOM_HOLE_CAD_IN = 3.04;
    private static final double BOTTOM_HOLE_MANUAL_IN = 2.79;
    /** The hole used for any clearance decision: the SMALLER of the two figures. */
    private static final double BOTTOM_HOLE_PLANNING_IN = Math.min(BOTTOM_HOLE_CAD_IN, BOTTOM_HOLE_MANUAL_IN);
    private static final double BOTTOM_RING_LIP_CAD_IN = 0.354;
    private static final double RETRIEVAL_OPENING_HEIGHT_IN = 3.55;
    private static final double RETRIEVAL_OPENING_DEPTH_IN = 3.58;
    private static final double MIDDLE_RING_HOLE_MIN_IN = 3.76;
    private final AllianceField red = new AllianceField(new FieldModel(), Alliance.RED);

    /**
     * Situation: the plate and POLLEN stack numbers of the red-wall FLOWER.
     * Expected: plate edge 5.033 in from the wall, 5.95 in long; POLLEN center line 2.634 in out, far side 4.034 in.
     */
    @Test
    public void thePlateAndThePollenNumbersFollowFromTheCad() {
        assertEquals(5.033, FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN, 1e-9);
        assertEquals(5.95, FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN, EPS);
        Rect plate = red.flowerPlate(0);  // red wall: x is the distance from the wall, y runs along it
        assertEquals(0.0, plate.minX, EPS);
        assertEquals(5.033, plate.maxX, 1e-9);
        assertEquals(5.95, plate.maxY - plate.minY, 1e-9);
        assertEquals("the plate is centered on the POLLEN stack", FieldGeometry.FLOWER_CENTERS_IN[0][1], (plate.minY + plate.maxY) / 2.0, 1e-9);
        assertEquals(2.634, FieldGeometry.FLOWER_POLLEN_CENTER_FROM_WALL_IN, EPS);
        assertEquals("the FLOWER center is the POLLEN center line", FieldGeometry.FLOWER_POLLEN_CENTER_FROM_WALL_IN,
                FieldGeometry.FLOWER_CENTERS_IN[0][0], EPS);
        double pollenFar = FieldGeometry.FLOWER_POLLEN_CENTER_FROM_WALL_IN + FieldGeometry.POLLEN_DIAMETER_IN / 2.0;
        assertEquals(4.034, pollenFar, 1e-9);
    }

    /**
     * Situation: bottom ring hole (CAD 3.04 in, manual 2.79 in).
     * Expected: both kept; the SMALLER one is used for clearance, so a 2.8 in POLLEN is held.
     */
    @Test
    public void theBottomHoleUsesTheSmallerOfTheTwoDisagreeingFigures() {
        assertEquals(3.04, BOTTOM_HOLE_CAD_IN, EPS);
        assertEquals(2.79, BOTTOM_HOLE_MANUAL_IN, EPS);
        assertEquals(2.79, BOTTOM_HOLE_PLANNING_IN, EPS);
        assertTrue(BOTTOM_HOLE_PLANNING_IN <= BOTTOM_HOLE_CAD_IN);
        assertTrue(BOTTOM_HOLE_PLANNING_IN <= BOTTOM_HOLE_MANUAL_IN);
        assertEquals(0.25, BOTTOM_HOLE_CAD_IN - BOTTOM_HOLE_PLANNING_IN, EPS);
        assertTrue("a POLLEN is wider than the manual's hole", FieldGeometry.POLLEN_DIAMETER_IN > BOTTOM_HOLE_PLANNING_IN);
        assertTrue("and narrower than the CAD's", FieldGeometry.POLLEN_DIAMETER_IN < BOTTOM_HOLE_CAD_IN);
    }

    /**
     * Situation: the retrieval opening, lip and middle ring. Expected: opening 3.55 in tall, 3.58 in deep (a 2.8 in POLLEN rolls out);
     * lip 0.354 in; the middle ring hole is at least 3.76 in (a 3.6 in NECTAR passes).
     */
    @Test
    public void theRetrievalOpeningTheLipAndTheMiddleRingMatchTheCad() {
        assertEquals(3.55, RETRIEVAL_OPENING_HEIGHT_IN, EPS);
        assertEquals(3.58, RETRIEVAL_OPENING_DEPTH_IN, EPS);
        assertTrue(FieldGeometry.POLLEN_DIAMETER_IN < RETRIEVAL_OPENING_HEIGHT_IN);
        double nectar = 3.6;
        assertTrue("a NECTAR does not fit the bottom ring hole, whichever figure is right", nectar > BOTTOM_HOLE_CAD_IN);
        assertTrue("it does fit the middle ring (at least 3.76 in), so the bottom hole is what keeps it in",
                nectar < MIDDLE_RING_HOLE_MIN_IN);
        assertEquals(0.354, BOTTOM_RING_LIP_CAD_IN, EPS);
    }

    /**
     * Situation: the wall bracket. Expected: 1.67 in out, 6.67 in long, 11.437 to 11.837 in above the tile (below the robot's top);
     * it reaches 0.36 in past the plate each side (inside the 0.5 in margin).
     */
    @Test
    public void theWallBracketIsInsideTheRobotsHeightAndItsOverhangIsInsideTheMargin() {
        assertEquals(1.67, FieldGeometry.FLOWER_BRACKET_PROTRUSION_IN, EPS);
        assertEquals(11.437, FieldGeometry.FLOWER_BRACKET_BOTTOM_Z_IN, EPS);
        assertEquals(11.837, FieldGeometry.FLOWER_BRACKET_TOP_Z_IN, EPS);
        assertTrue("a part of the robot that is taller than the bottom of the bracket can touch it",
                BioBuzzConstants.Robot.HEIGHT_IN > FieldGeometry.FLOWER_BRACKET_BOTTOM_Z_IN);
        Rect bracket = red.flowerBracket(0);
        assertEquals(0.0, bracket.minX, EPS);
        assertEquals(1.67, bracket.maxX, 1e-9);
        assertEquals(6.67, bracket.maxY - bracket.minY, 1e-9);
        Rect plate = red.flowerPlate(0);
        double overhang = (bracket.maxY - bracket.minY - (plate.maxY - plate.minY)) / 2.0;
        assertEquals(0.36, overhang, 1e-9);
        assertTrue("the plate keep-out margin covers the bracket's overhang", AutoPlanning.Checker.FLOWER_KEEPOUT_MARGIN_IN >= overhang);
    }

    private static List<Issue> start(double x, double y, double headingDeg) {
        return RouteValidator.check(AutoRoute.builder("x").start(x, y, headingDeg).waitSeconds(1).build());
    }

    private static int count(List<Issue> issues, Severity severity) {
        int n = 0;
        for (Issue i : issues) {
            if (i.rule == Rule.START_G304 && i.severity == severity) {
                n++;
            }
        }
        return n;
    }

    /**
     * Situation: BACK to the red wall by the FLOWER: 0.18 in over the bracket end; 0.2 in farther along; 0.3 in over the PLATE.
     * Expected: first a WARN naming the bracket, no ERROR; second clean; third the G304.D ERROR.
     */
    @Test
    public void aStartOverTheEndOfTheBracketIsAWarnButOverThePlateIsAnError() {
        double bracketEnd = FieldGeometry.FLOWER_CENTERS_IN[0][1] + FieldGeometry.FLOWER_BRACKET_ALONG_WALL_IN / 2.0;
        double side = BioBuzzConstants.Robot.RIGHT_EXTENT_IN;  // facing +x the robot's right side is toward -y
        List<Issue> over = start(BioBuzzConstants.Robot.REAR_EXTENT_IN, bracketEnd - 0.18 + side, 0);
        assertEquals(over.toString(), 1, count(over, Severity.WARN));
        assertEquals(over.toString(), 0, count(over, Severity.ERROR));
        boolean named = false;
        for (Issue i : over) {
            named |= i.message.contains("wall bracket of FLOWER 1");
        }
        assertTrue(over.toString(), named);
        List<Issue> clear = start(BioBuzzConstants.Robot.REAR_EXTENT_IN, bracketEnd + 0.02 + side, 0);
        assertTrue(clear.toString(), clear.isEmpty());
        double plateEnd = FieldGeometry.FLOWER_CENTERS_IN[0][1] + FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN / 2.0;
        List<Issue> onPlate = start(BioBuzzConstants.Robot.REAR_EXTENT_IN, plateEnd - 0.3 + side, 0);
        assertEquals(onPlate.toString(), 1, count(onPlate, Severity.ERROR));
        Footprint fp = Footprint.of(Pose2.ofDegrees(BioBuzzConstants.Robot.REAR_EXTENT_IN, bracketEnd - 0.18 + side, 0));
        assertTrue(fp.overlaps(red.flowerBracket(0)));
        assertFalse(fp.overlaps(red.flowerPlate(0)));
    }
}
