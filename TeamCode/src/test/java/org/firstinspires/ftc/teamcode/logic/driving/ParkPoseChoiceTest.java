package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.BruteForceFootprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/**
 * Tests the park-spot choice ({@link ParkAssist#choose}): which LOADING ZONE spot the assist picks; {@link BruteForceFootprint} judges it.
 * Spot = pose the robot is sent to; overlap = how far the outline reaches into the zone (in); cost = road length plus turning (in).
 */
public class ParkPoseChoiceTest {
    private static final double EPS = 1e-6;
    private static final RobotShape ROBOT = RobotShape.fromConstants();

    private static ParkAssist assist(Alliance alliance) {
        FieldModel field = new FieldModel();
        ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        return new ParkAssist(alliance, field, planner, ParkAssist.Config.fromConstants());
    }

    /**
     * Situation: the zone the assist uses, both alliances.
     * Expected: exactly {@code AllianceField.ownLoadingZone}: red x 0 to 11.573 in, y 94.584 to 117.274 in; blue is its half turn.
     */
    @Test
    public void theZoneIsTheOneTheRouteFrameworkUses() {
        FieldModel field = new FieldModel();
        for (Alliance alliance : Alliance.values()) {
            Rect expected = new AllianceField(field, alliance).ownLoadingZone();
            Rect zone = assist(alliance).zone();
            assertEquals(expected.minX, zone.minX, EPS);
            assertEquals(expected.maxX, zone.maxX, EPS);
            assertEquals(expected.minY, zone.minY, EPS);
            assertEquals(expected.maxY, zone.maxY, EPS);
        }
        Rect red = assist(Alliance.RED).zone();
        assertEquals(0.0, red.minX, EPS);
        assertEquals(FieldGeometry.RED_LOADING_ZONE_X_MAX_IN, red.maxX, EPS);
    }

    /**
     * Situation: facing +x, BACK against the red wall (0.25 in clearance), mid-zone, so the answer is easy to calculate.
     * Expected: overlap = zone depth minus the clearance (11.32 in); the blue twin gives the same.
     */
    @Test
    public void theOverlapMeasureAgreesWithAHandCalculation() {
        double clearance = AutoAimSettings.AutoShoot.WALL_CLEARANCE_IN;
        double centerY = 0.5 * (FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN);
        Pose2 red = new Pose2(clearance + ROBOT.rearIn(), centerY, 0.0);
        double depth = FieldGeometry.RED_LOADING_ZONE_X_MAX_IN - clearance;
        assertEquals(depth, assist(Alliance.RED).overlapIn(red), EPS);
        Pose2 blue = Alliance.BLUE.fromRed(red, FieldGeometry.SIZE_IN);
        assertEquals(depth, assist(Alliance.BLUE).overlapIn(blue), EPS);
        // the same robot in the OTHER zone counts for nothing
        assertEquals(0.0, assist(Alliance.BLUE).overlapIn(red), EPS);
        // facing the wall: the center is farther from it (the front sticks out 8.639 in), same overlap
        Pose2 facing = new Pose2(clearance + ROBOT.frontIn(), centerY, Math.PI);
        assertEquals(depth, assist(Alliance.RED).overlapIn(facing), EPS);
    }

    /**
     * Situation: robots on legal floor on a grid over the whole field (every 12 in, four headings), both alliances.
     * Expected: each gets a legal spot (clear of HIVE and FLOWER, overlap at least {@code Park.MIN_OVERLAP_IN}) and a road that ends on it.
     */
    @Test
    public void everyLegalStartGetsALegalSpotFromAnywhereOnTheField() {
        FieldModel field = new FieldModel();
        List<String> problems = new ArrayList<String>();
        int asked = 0;
        for (Alliance alliance : Alliance.values()) {
            ParkAssist assist = assist(alliance);
            for (double x = 12.0; x < field.size(); x += 12.0) {
                for (double y = 12.0; y < field.size(); y += 12.0) {
                    for (int deg = -135; deg <= 180; deg += 90) {
                        Pose2 start = Pose2.ofDegrees(x, y, deg);
                        if (!standsOnLegalFloor(field, start)) {
                            continue;
                        }
                        asked++;
                        ParkAssist.Plan plan = assist.choose(start);
                        String name = alliance + " " + start;
                        if (plan == null) {
                            problems.add(name + ": no spot");
                            continue;
                        }
                        problems.addAll(whyNotLegal(field, assist, name, plan));
                    }
                }
            }
        }
        assertTrue("asked " + asked + " starts; problems: " + problems, problems.isEmpty());
        assertTrue("asked " + asked, asked > 200);
    }

    /** True if the real outline at this pose is inside the field and clear of the HIVE frame and the FLOWER plates. */
    private static boolean standsOnLegalFloor(FieldModel field, Pose2 start) {
        double margin = AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN;
        if (BruteForceFootprint.wallPoke(start, ROBOT, field.fieldRect()) > 0.0) {
            return false;
        }
        for (Rect o : field.hardObstacles()) {
            if (BruteForceFootprint.overlaps(start, ROBOT, o.inflate(margin), 0.0)) {
                return false;
            }
        }
        return true;
    }

    private static List<String> whyNotLegal(FieldModel field, ParkAssist assist, String name, ParkAssist.Plan plan) {
        List<String> out = new ArrayList<String>();
        Pose2 spot = plan.pose;
        if (BruteForceFootprint.wallPoke(spot, ROBOT, field.fieldRect()) > 0.0) {
            out.add(name + ": the spot " + spot + " is through a wall");
        }
        for (Rect o : field.hardObstacles()) {
            if (BruteForceFootprint.overlaps(spot, ROBOT, o, 0.0)) {
                out.add(name + ": the spot " + spot + " is on " + o);
            }
        }
        if (!BruteForceFootprint.overlaps(spot, ROBOT, assist.zone(), 0.0)) {
            out.add(name + ": the spot " + spot + " is not in the zone");
        }
        if (assist.overlapIn(spot) < AutoAimSettings.Park.MIN_OVERLAP_IN - EPS) {
            out.add(name + ": the spot " + spot + " overlaps only " + assist.overlapIn(spot));
        }
        if (!plan.waypoints.isEmpty()) {
            double[] last = plan.waypoints.get(plan.waypoints.size() - 1);
            if (Math.hypot(last[0] - spot.x, last[1] - spot.y) > EPS) {
                out.add(name + ": the road does not end on the spot");
            }
        }
        return out;
    }

    /**
     * Situation: eight starts; a test search tries EVERY legal spot on a grid of 2 in and 5 headings.
     * Expected: no spot costs less than the one the assist chose.
     */
    @Test
    public void theChosenSpotIsTheCheapestOfAllLegalSpots() {
        double[][] starts = {{30, 30, 0}, {58.9, 9.8, -90}, {100, 110, 180}, {110, 30, 90}, {70.7, 100, 0}, {40, 125, 45}, {20, 70, 90}, {130, 130, -135}};
        for (Alliance alliance : Alliance.values()) {
            FieldModel field = new FieldModel();
            ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
            ParkAssist assist = new ParkAssist(alliance, field, planner, ParkAssist.Config.fromConstants());
            double rotation = AutoAimSettings.AutoShoot.PLAN_ROTATION_COST_IN_PER_DEG;
            for (double[] row : starts) {
                Pose2 start = alliance.fromRed(Pose2.ofDegrees(row[0], row[1], row[2]), field.size());
                ParkAssist.Plan chosen = assist.choose(start);
                assertNotNull(alliance + " " + start, chosen);
                double cheapest = Double.POSITIVE_INFINITY;
                // RED-frame headings: the current one, then the four square ones
                double[] headings = {alliance.toRed(start, field.size()).headingDegrees(), 0.0, 90.0, 180.0, -90.0};
                for (double rx = 0.0; rx <= 26.0; rx += 2.0) {
                    for (double ry = 80.0; ry <= 132.0; ry += 2.0) {
                        for (double h : headings) {
                            Pose2 spot = alliance.fromRed(Pose2.ofDegrees(rx, ry, h), field.size());
                            if (assist.overlapIn(spot) < AutoAimSettings.Park.MIN_OVERLAP_IN) {
                                continue;
                            }
                            ScoringPlanner.Route road = planner.routeTo(start, spot);
                            if (road != null) {
                                double cost = road.travelIn + rotation * Math.toDegrees(Angles.distance(start.heading, spot.heading));
                                cheapest = Math.min(cheapest, cost);
                            }
                        }
                    }
                }
                assertTrue(alliance + " " + start + ": chosen cost " + chosen.cost + " but a spot costs " + cheapest, chosen.cost <= cheapest + EPS);
            }
        }
    }

    /**
     * Situation: the same trips for RED and BLUE (each BLUE start is the half turn of the RED one).
     * Expected: same road cost, spot overlap and distance from the start.
     */
    @Test
    public void blueIsTheHalfTurnOfRed() {
        double[][] starts = {{30, 30, 0}, {58.9, 9.8, -90}, {100, 110, 180}, {110, 30, 90}, {70.7, 100, 0}, {40, 125, 45}, {20, 70, 90}};
        FieldModel field = new FieldModel();
        ParkAssist red = assist(Alliance.RED);
        ParkAssist blue = assist(Alliance.BLUE);
        for (double[] row : starts) {
            Pose2 redStart = Pose2.ofDegrees(row[0], row[1], row[2]);
            Pose2 blueStart = Alliance.BLUE.fromRed(redStart, field.size());
            ParkAssist.Plan a = red.choose(redStart);
            ParkAssist.Plan b = blue.choose(blueStart);
            assertNotNull(redStart.toString(), a);
            assertNotNull(blueStart.toString(), b);
            assertEquals(redStart.toString(), a.cost, b.cost, EPS);
            assertEquals(redStart.toString(), a.overlapIn, b.overlapIn, EPS);
            Pose2 twin = Alliance.BLUE.fromRed(a.pose, field.size());
            assertEquals(redStart.toString(), twin.x, b.pose.x, EPS);
            assertEquals(redStart.toString(), twin.y, b.pose.y, EPS);
            assertEquals(redStart.toString(), 0.0, Angles.distance(twin.heading, b.pose.heading), EPS);
        }
    }

    /**
     * Situation: robot deep inside its zone on legal floor, heading 30 degrees.
     * Expected: the spot is where it already stands, no road, zero cost (it just holds).
     */
    @Test
    public void aRobotAlreadyInTheZoneStaysWhereItIs() {
        for (Alliance alliance : Alliance.values()) {
            ParkAssist assist = assist(alliance);
            Pose2 here = alliance.fromRed(Pose2.ofDegrees(14.0, 106.0, 30.0), FieldGeometry.SIZE_IN);
            assertTrue(assist.overlapIn(here) >= AutoAimSettings.Park.MIN_OVERLAP_IN);
            ParkAssist.Plan plan = assist.choose(here);
            assertNotNull(plan);
            assertEquals(here.x, plan.pose.x, EPS);
            assertEquals(here.y, plan.pose.y, EPS);
            assertEquals(0.0, Angles.distance(here.heading, plan.pose.heading), EPS);
            assertTrue(plan.waypoints.isEmpty());
            assertEquals(0.0, plan.cost, EPS);
        }
    }

    /**
     * Situation: robot facing +x (back to the red wall), 23 in from the zone, nothing in the way.
     * Expected: the spot keeps the current heading; the road is one straight leg.
     */
    @Test
    public void itKeepsItsHeadingWhenThatIsTheNearestWay() {
        ParkAssist assist = assist(Alliance.RED);
        Pose2 start = Pose2.ofDegrees(34.0, 108.0, 0.0);
        ParkAssist.Plan plan = assist.choose(start);
        assertNotNull(plan);
        assertEquals(0.0, Angles.distance(start.heading, plan.pose.heading), EPS);
        assertEquals(1, plan.waypoints.size());
    }

    /**
     * Situation: start facing the red wall, 12 in from it, where keeping the heading is the longer way in.
     * Expected: chosen cost is not above the best same-heading spot (total time, not least turning).
     */
    @Test
    public void theChoiceWeighsTravelAndTurningTogether() {
        FieldModel field = new FieldModel();
        ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        ParkAssist assist = new ParkAssist(Alliance.RED, field, planner, ParkAssist.Config.fromConstants());
        Pose2 start = Pose2.ofDegrees(30.0, 105.0, 180.0);
        ParkAssist.Plan plan = assist.choose(start);
        assertNotNull(plan);
        double sameHeading = Double.POSITIVE_INFINITY;
        for (double rx = 0.0; rx <= 26.0; rx += 1.0) {
            for (double ry = 80.0; ry <= 132.0; ry += 1.0) {
                Pose2 spot = new Pose2(rx, ry, start.heading);
                if (assist.overlapIn(spot) >= AutoAimSettings.Park.MIN_OVERLAP_IN) {
                    ScoringPlanner.Route road = planner.routeTo(start, spot);
                    if (road != null) {
                        sameHeading = Math.min(sameHeading, road.travelIn);
                    }
                }
            }
        }
        assertTrue("chosen " + plan.cost + " vs same heading " + sameHeading, plan.cost <= sameHeading + EPS);
    }
}
