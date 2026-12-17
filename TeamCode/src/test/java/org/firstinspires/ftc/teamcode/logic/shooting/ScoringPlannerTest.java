package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.driving.PathPlanner;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;

/**
 * Tests {@link ShotGeometry} (distances, angles), {@link PathPlanner} (routes) and {@link ScoringPlanner} (picks the pose).
 * Ball exit: out the BACK; aim point = UP cell opening center; range = horizontal distance between them (in); cone = allowed standing area.
 */
public class ScoringPlannerTest {
    /** Allowed rounding error when comparing decimals: one millionth. */
    private static final double EPS = 1e-6;

    /** Shared fixture: the real field map, shot table, planner settings and planner, built from BioBuzzConstants. */
    private final FieldModel field = new FieldModel();
    private final ShotTable table = ShotTable.fromConstants();
    private final ScoringPlanner.Config cfg = ScoringPlanner.Config.fromConstants(table);
    private final ScoringPlanner planner = new ScoringPlanner(field, cfg);

    /** Tile C1 start (x = 58 in): facing the audience wall (-90 deg), front edge on it, so y = the front extent (in). */
    private static Pose2 c1Start() {
        return Pose2.ofDegrees(58.0, Footprint.frontExtentIn(), -90);
    }

    /** Tile B1 start (x = 35 in): front edge on the audience wall, like C1. */
    private static Pose2 b1Start() {
        return Pose2.ofDegrees(35.0, Footprint.frontExtentIn(), -90);
    }

    // ---------------------------------------------------------------- ShotGeometry

    /**
     * Situation: the robot at the C1 start (58, 8.639) facing -90 degrees (front edge on the audience wall), RED audience cell.
     * Expected: range about 39.01 in; shooter points within 3.5 degrees of the aim point (heading = bearing + half a turn).
     */
    @Test
    public void shooterPointsAtTheAimPointWhenHeadingIsBearingPlusHalfATurn() {
        // At C1 facing -90 the back faces +y, straight at the aim point.
        Pose2 c1 = c1Start();
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        double range = ShotGeometry.rangeTo(c1, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
        double exitY = c1.y - cfg.launchForwardIn;             // ball exit: front extent plus its distance behind the center
        double exitX = c1.x + cfg.launchLeftIn;                // facing -90 degrees, the robot's left is +x
        assertEquals(Math.hypot(exitX - cell.originX, cell.originY - exitY), range, EPS);
        assertEquals(cell.originY - exitY, range, 0.05);       // 0.076 in off the axis hardly changes it
        double err = Math.toDegrees(ShotGeometry.aimError(c1, cfg.launchForwardIn, cfg.launchLeftIn,
                cell.originX, cell.originY));
        assertTrue("C1 is nearly in line: " + err, Math.abs(err) < 3.5);
    }

    /**
     * Situation: ball exit at (50, 20), aim point (57.924, 54.156), launch point 8.9 in behind and 1.5 in left of center.
     * Expected: the pose gives back the ball exit (50, 20) and a zero aim error (forward and backward maths agree).
     */
    @Test
    public void poseForLaunchPointRoundTripsTheExitAndAimDirection() {
        Pose2 p = ShotGeometry.poseForLaunchPoint(50, 20, 57.924, 54.156, -8.9, 1.5);
        assertEquals(50, ShotGeometry.launchX(p, -8.9, 1.5), EPS);
        assertEquals(20, ShotGeometry.launchY(p, -8.9, 1.5), EPS);
        assertEquals(0.0, ShotGeometry.aimError(p, -8.9, 1.5, 57.924, 54.156), EPS);
    }

    // ---------------------------------------------------------------- PathPlanner

    /** The 20 x 20 in box in the middle of the 100 x 100 in test field. */
    private static Rect box() {
        return new Rect(40, 60, 40, 60);
    }

    /** A planner for the 100 x 100 in test field with {@link #box()} in it. */
    private static PathPlanner boxField() {
        return new PathPlanner(new Rect(0, 100, 0, 100), Collections.singletonList(box()));
    }

    /**
     * Situation: 100 x 100 in field with a 20 x 20 in box in the middle; start (10, 10), goal (90, 20) misses the box.
     * Expected: the route is just the goal point (no detours).
     */
    @Test
    public void straightRouteWhenNothingIsInTheWay() {
        PathPlanner pp = boxField();
        List<double[]> r = pp.plan(10, 10, 90, 20);
        assertNotNull(r);
        assertEquals(1, r.size());
        assertEquals(90, r.get(0)[0], EPS);
        assertEquals(20, r.get(0)[1], EPS);
    }

    /**
     * Situation: the same field; start (10, 50), goal (90, 50), box directly in between.
     * Expected: at least 2 points, length between 80 in (blocked straight line) and 95 in, and no leg crosses the box.
     */
    @Test
    public void routeBendsAroundAnObstacleThroughItsCorners() {
        PathPlanner pp = boxField();
        List<double[]> r = pp.plan(10, 50, 90, 50);
        assertNotNull(r);
        assertTrue("should detour", r.size() >= 2);
        double len = PathPlanner.length(10, 50, r);
        assertTrue(len > 80.0);
        assertTrue("detour should be short, was " + len, len < 95.0);
        // No leg crosses the obstacle.
        double x = 10, y = 50;
        Rect o = box();
        for (double[] w : r) {
            assertFalse(o.segmentCrossesInterior(x, y, w[0], w[1]));
            x = w[0];
            y = w[1];
        }
    }

    /** Situation: a goal inside the box, and a goal outside the field. Expected: plan() returns null (no route) for both. */
    @Test
    public void noRouteIntoAnObstacleOrOutOfBounds() {
        PathPlanner pp = boxField();
        assertNull(pp.plan(10, 10, 50, 50));      // goal inside
        assertNull(pp.plan(10, 10, 150, 50));     // goal outside
    }

    /**
     * Situation: the START point (42, 50) is inside the box.
     * Expected: the first waypoint is just outside the box and the route goes on to the goal.
     */
    @Test
    public void startInsideAnObstacleStepsOutFirst() {
        PathPlanner pp = boxField();
        List<double[]> r = pp.plan(42, 50, 90, 50);
        assertNotNull(r);
        assertTrue(r.size() >= 2);
        double[] first = r.get(0);
        assertFalse(box().containsStrictly(first[0], first[1]));
    }

    /**
     * Situation: a barrier spanning the whole field width between start (50, 10) and goal (50, 90).
     * Expected: plan() returns null.
     */
    @Test
    public void wallsOffGoalIsUnreachable() {
        PathPlanner pp = new PathPlanner(new Rect(0, 100, 0, 100), Arrays.asList(new Rect(-5, 105, 45, 55)));
        assertNull(pp.plan(50, 10, 50, 90));
    }

    // ---------------------------------------------------------------- ScoringPlanner

    /** Checks the rules every answer must obey (range band, cone, aim, clear footprint, route end, exit side). */
    private void assertGoodSolution(ScoringPlanner.Solution s, CellSpec cell) {
        assertTrue("expected a solution: " + s, s.ok());
        // Range inside the allowed band (1e-6 in of slack for rounding).
        assertTrue(s.rangeIn >= cfg.rangeMinIn - 1e-6 && s.rangeIn <= cfg.rangeMaxIn + 1e-6);
        assertTrue(Math.abs(s.azimuthDeg) <= cfg.coneHalfAngleDeg + 1e-6);
        double err = ShotGeometry.aimError(s.pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
        // 1e-6 radians: rounding only (the planner builds the pose with zero aim error).
        assertEquals(0.0, err, 1e-6);
        assertTrue(planner.standingPoseFree(s.pose));
        Rect box = ShotGeometry.footprint(s.pose, cfg.robot);
        for (Rect o : field.hardObstacles()) {
            assertFalse("overlaps an obstacle: " + o, box.overlaps(o));
        }
        double[] last = s.waypoints.get(s.waypoints.size() - 1);
        assertEquals(s.pose.x, last[0], EPS);
        assertEquals(s.pose.y, last[1], EPS);
        // The ball exit is on the side the opening faces.
        double ly = ShotGeometry.launchY(s.pose, cfg.launchForwardIn, cfg.launchLeftIn);
        if (cell.side == Side.AUDIENCE) {
            assertTrue(ly < cell.originY);
        } else {
            assertTrue(ly > cell.originY);
        }
    }

    /**
     * Situation: the robot starts at the C1 start (58, 8.639, -90), almost in place for the RED audience cell.
     * Expected: a good solution, under 5 in of travel, final heading within 4 degrees of -90 (no big pointless moves).
     */
    @Test
    public void fromTheC1StartTheRedAudienceCellNeedsAlmostNoMovement() {
        Pose2 c1 = c1Start();
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        ScoringPlanner.Solution s = planner.solve(c1, cell);
        assertGoodSolution(s, cell);
        assertTrue("travel " + s.travelIn, s.travelIn < 5.0);
        assertEquals(-90.0, s.pose.headingDegrees(), 4.0);
    }

    /**
     * Situation: the robot starts at the B1 start (35, 8.639, -90), on the red-wall side of the HIVE axis (x = 57.92).
     * Expected: a good solution ending nearer the HIVE axis (larger x) with under 25 in of travel.
     */
    @Test
    public void fromTheB1StartTheRobotMovesTowardTheCellAxisAndStaysInTheCone() {
        Pose2 b1 = b1Start();
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        ScoringPlanner.Solution s = planner.solve(b1, cell);
        assertGoodSolution(s, cell);
        assertTrue(s.pose.x > b1.x);                            // moved toward the HIVE axis (x = 57.92)
        assertTrue("travel " + s.travelIn, s.travelIn < 25.0);
    }

    /**
     * Situation: a RED start (40, 15, -100) and the half-turned BLUE start, for the RED audience and BLUE rear cells.
     * Expected: the blue answer is the red answer turned half a turn about the field center (same range).
     */
    @Test
    public void theBlueSolutionIsTheHalfTurnOfTheRedSolution() {
        Pose2 red = Pose2.ofDegrees(40.0, 15.0, -100);
        ScoringPlanner.Solution sr = planner.solve(red, field.cell(Alliance.RED, Side.AUDIENCE));
        Pose2 blue = Alliance.BLUE.fromRed(red, field.size());
        ScoringPlanner.Solution sb = planner.solve(blue, field.cell(Alliance.BLUE, Side.REAR));
        assertTrue(sr.ok() && sb.ok());
        Pose2 expected = Alliance.BLUE.fromRed(sr.pose, field.size());
        assertEquals(expected.x, sb.pose.x, 1e-6);
        assertEquals(expected.y, sb.pose.y, 1e-6);
        assertEquals(0.0, Math.toDegrees(Angles.distance(expected.heading, sb.pose.heading)), 1e-6);
        assertEquals(sr.rangeIn, sb.rangeIn, 1e-6);
    }

    /**
     * Situation: each alliance and each of its two cells (4 cases) starts from that alliance's C1 start pose.
     * Expected: all four get a good solution (covers the far-side cells and the rotated blue geometry).
     */
    @Test
    public void everyCellOfEveryAlliancePlansFromItsOwnStartingCorner() {
        for (Alliance a : Alliance.values()) {
            for (Side side : Side.values()) {
                CellSpec cell = field.cell(a, side);
                Pose2 start = a.fromRed(c1Start(), field.size());
                ScoringPlanner.Solution s = planner.solve(start, cell);
                assertGoodSolution(s, cell);
            }
        }
    }

    /**
     * Situation: from the C1 start to the RED REAR cell, on the other side of the HIVE.
     * Expected: a route of at least 2 points around the frame, ending beyond it at about +90 degrees; 100 to 175 in of travel.
     */
    @Test
    public void reachingTheFarSideGoesAroundTheHiveFrameAndStaysClear() {
        cfg.coneHalfAngleDeg = 30.0;   // fixed 30 deg cone: the heading check below (90 +- 30 deg) is that cone, not the shipped one
        Pose2 c1 = c1Start();
        CellSpec rear = field.cell(Alliance.RED, Side.REAR);
        ScoringPlanner.Solution s = planner.solve(c1, rear);
        assertGoodSolution(s, rear);
        assertTrue("needs bends: " + s.waypoints.size(), s.waypoints.size() >= 2);
        assertTrue(s.pose.y > field.hiveFrame().maxY);
        assertEquals(90.0, s.pose.headingDegrees(), 30.0);
        assertTrue("travel " + s.travelIn, s.travelIn > 100.0 && s.travelIn < 175.0);

        // No leg crosses the HIVE frame grown by the robot size.
        Rect keepOut = field.hiveFrame().inflate(cfg.robot.reachIn());
        double x = c1.x, y = c1.y;
        for (double[] w : s.waypoints) {
            assertFalse(keepOut.segmentCrossesInterior(x, y, w[0], w[1]));
            x = w[0];
            y = w[1];
        }
    }

    /**
     * Situation: a test-only setting insists on shooting from 45 to 60 in away, from C1 at the audience wall.
     * Expected: status NO_FEASIBLE_POSE and ok() is false (it says 'impossible' rather than break a rule).
     */
    @Test
    public void aRangeBandBeyondWhatTheWallAllowsHasNoFeasiblePose() {
        // The audience wall limits the range to about 40 in, so a 45-60 in band cannot be reached.
        ScoringPlanner.Config far = ScoringPlanner.Config.fromConstants(table);
        far.rangeMinIn = 45.0;
        far.rangeMaxIn = 60.0;
        far.coneHalfAngleDeg = 30.0;   // fixed 30 deg cone: at 37.5 deg off the center line a 45 in shot does fit beside the wall
        ScoringPlanner p = new ScoringPlanner(field, far);
        ScoringPlanner.Solution s = p.solve(c1Start(), field.cell(Alliance.RED, Side.AUDIENCE));
        assertEquals(ScoringPlanner.Status.NO_FEASIBLE_POSE, s.status);
        assertFalse(s.ok());
    }

    /**
     * Situation: ranges from 36 to 60 in are allowed, but only in line with the opening (cone of 0 degrees), from C1.
     * Expected: a pose is found and its range is not longer than the wall allows (40.14 in): the limit comes from the wall.
     */
    @Test
    public void theWallLimitOnRangeMatchesTheVerifiedGeometry() {
        // Farthest in-line range = aim point (54.156) minus the ball exit's distance from the wall (8.639 + 5.381 = 14.02) = 40.14 in.
        ScoringPlanner.Config wide = ScoringPlanner.Config.fromConstants(table);
        wide.rangeMinIn = 36.0;
        wide.rangeMaxIn = 60.0;
        wide.coneHalfAngleDeg = 0.0;
        ScoringPlanner p = new ScoringPlanner(field, wide);
        ScoringPlanner.Solution s = p.solve(c1Start(), field.cell(Alliance.RED, Side.AUDIENCE));
        assertTrue(s.ok());
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        double wallRange = cell.originY - (Footprint.frontExtentIn() - BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN);
        assertTrue("range " + s.rangeIn + " against the wall's " + wallRange, s.rangeIn <= wallRange + 0.05);
    }

    /**
     * Situation: front against the audience wall, in line with the RED audience cell (the anchor shot).
     * Expected: range 40.14 in (1.14 in past PREFERRED_RANGE_IN, same 1125 ticks/s); planner moves under 2.5 in, range within 1.1 in of the wall one.
     */
    @Test
    public void theRobotFrontAgainstTheWallInLineIsTheAnchorShot() {
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        Pose2 wallShot = new Pose2(cell.axisX, cfg.robot.frontIn(), -Math.PI / 2.0);
        double range = ShotGeometry.rangeTo(wallShot, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
        assertEquals(cell.originY - (cfg.robot.frontIn() - cfg.launchForwardIn), range, 0.01);        // 0.197 in sideways hardly changes it
        assertEquals("the anchor start is 1.14 in past the preferred range", AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN + 1.14, range, 0.05);
        assertEquals(1125.0, table.velocityAt(AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN), EPS);
        assertEquals(1125.0, table.velocityAt(range), EPS);
        // The robot middle is on the axis; the ball leaves 0.197 in to one side (a third of a degree at 40 in).
        double offAxisDeg = Math.abs(Math.toDegrees(ShotGeometry.azimuthOffAxis(wallShot, cfg.launchForwardIn, cfg.launchLeftIn, cell)));
        assertEquals(Math.toDegrees(Math.atan2(Math.abs(cfg.launchLeftIn), range)), offAxisDeg, 1e-3);
        // From there the planner only settles a few inches.
        ScoringPlanner.Solution s = planner.solve(wallShot, cell);
        assertTrue(s.ok());
        assertTrue("travel " + s.travelIn, s.travelIn < 2.5);   // a robot touching the wall is nudged off it by the wall clearance
        assertEquals(range, s.rangeIn, 1.1);
    }

    /**
     * Situation: the axis-aligned box (lined up with x and y) around the real robot at (60, 50), turned different ways.
     * Expected: it is NOT centered on the position (front reaches farther than rear) and grows when the robot turns.
     */
    @Test
    public void footprintBoxIsNotCenteredOnThePositionAndGrowsWhenTheRobotIsTurned() {
        RobotShape robot = cfg.robot;
        Rect down = ShotGeometry.footprint(new Pose2(60, 50, -Math.PI / 2.0), robot);
        double front = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        double rear = BioBuzzConstants.Robot.REAR_EXTENT_IN;
        double left = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
        double right = BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
        assertEquals(50 - front, down.minY, EPS);
        assertEquals(50 + rear, down.maxY, EPS);
        assertEquals(60 - right, down.minX, EPS);
        assertEquals(60 + left, down.maxX, EPS);
        Rect up = ShotGeometry.footprint(new Pose2(60, 50, Math.PI / 2.0), robot);
        assertEquals(50 - rear, up.minY, EPS);
        assertEquals(50 + front, up.maxY, EPS);
        Rect ahead = ShotGeometry.footprint(new Pose2(60, 50, 0.0), robot);
        assertEquals(60 - rear, ahead.minX, EPS);
        assertEquals(60 + front, ahead.maxX, EPS);
        // Turned 30 degrees: the four corners by hand.
        double h = Math.toRadians(30);
        double minX = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY;
        double maxY = Double.NEGATIVE_INFINITY;
        for (double[] c : new double[][] {{front, left}, {-rear, left}, {-rear, -right}, {front, -right}}) {
            double x = 60 + c[0] * Math.cos(h) - c[1] * Math.sin(h);
            double y = 50 + c[0] * Math.sin(h) + c[1] * Math.cos(h);
            minX = Math.min(minX, x);
            maxX = Math.max(maxX, x);
            minY = Math.min(minY, y);
            maxY = Math.max(maxY, y);
        }
        Rect turned = ShotGeometry.footprint(new Pose2(60, 50, h), robot);
        assertEquals(minX, turned.minX, EPS);
        assertEquals(maxX, turned.maxX, EPS);
        assertEquals(minY, turned.minY, EPS);
        assertEquals(maxY, turned.maxY, EPS);
        assertTrue("a turned robot needs a bigger box", turned.maxX - turned.minX > Math.max(robot.lengthIn(), robot.widthIn()) + 1.0);
    }

    /**
     * Situation: standAt for a route pose in open floor (35 in out, turned 10 deg off the aim) and for the C1 start (front on the wall).
     * Expected: the same spot both times; open floor: turned onto the aim point; on the wall: the route's own heading kept.
     */
    @Test
    public void standAtKeepsTheRoutesSpotAndAimsOnlyWhenTheTurnIsSafe() {
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        Pose2 open = Pose2.ofDegrees(cell.originX + 3.0, cell.originY - 35.0, -80.0);
        ScoringPlanner.Solution s = planner.standAt(c1Start(), cell, open);
        assertTrue(s.ok());
        assertEquals(0.0, Math.hypot(s.pose.x - open.x, s.pose.y - open.y), EPS);
        assertEquals("aimed", 0.0, ShotGeometry.aimError(s.pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY), 1e-6);
        assertEquals(ShotGeometry.rangeTo(s.pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY), s.rangeIn, EPS);
        assertEquals(1, s.waypoints.size());

        Pose2 wall = c1Start();
        ScoringPlanner.Solution w = planner.standAt(wall, cell, wall);
        assertTrue(w.ok());
        assertEquals(0.0, Math.hypot(w.pose.x - wall.x, w.pose.y - wall.y), EPS);
        boolean aimed = Math.abs(ShotGeometry.aimError(w.pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY)) < 1e-6;
        assertTrue("aimed only if the turn is safe", aimed ? planner.holdIsSafe(wall, w.pose) : w.pose.heading == wall.heading);
    }

    /** Situation: ranges at, just inside and just outside both ends of the band. Expected: inBand is true only inside. */
    @Test
    public void inBandIsTheShotTableLessTheMarginAtEachEnd() {
        assertTrue(planner.inBand(cfg.rangeMinIn));
        assertTrue(planner.inBand(cfg.rangeMaxIn));
        assertTrue(planner.inBand(0.5 * (cfg.rangeMinIn + cfg.rangeMaxIn)));
        assertFalse(planner.inBand(cfg.rangeMinIn - 0.01));
        assertFalse(planner.inBand(cfg.rangeMaxIn + 0.01));
        assertFalse("the table's own end is outside the band", planner.inBand(table.minRange() + 0.14));
    }

    /**
     * Situation: TeleOp scoring arc, match-start UP cell, robot 20/30/40 in out facing the shot heading: on the center line, and
     * 6/12/18 in to each side. Expected: on the line it shoots straight on; each side start stays on its own side; mirrored starts
     * get mirrored choices (within 7.5 deg: a FLOWER blocks +27.5/+30).
     */
    @Test
    public void scoringArcPicksStraightOnAndTheNearSide() {
        FieldModel field = new FieldModel();
        ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.scoringArc(ShotTable.fromConstants()));
        for (Alliance al : Alliance.values()) {
            CellSpec cell = field.cell(al, field.initialUpSide(al));
            double fh = cell.facingHeading;
            double ux = Math.cos(fh);
            double uy = Math.sin(fh);
            double vx = -uy;
            double vy = ux;
            for (double d : new double[]{20, 30, 40}) {
                ScoringPlanner.Solution mid = planner.solve(new Pose2(cell.originX + d * ux, cell.originY + d * uy, fh), cell);
                assertTrue(mid.ok());
                assertEquals(al + " d" + d, 0.0, mid.azimuthDeg, 2.5 + 1e-9);
                for (double l : new double[]{6, 12, 18}) {
                    ScoringPlanner.Solution right = planner.solve(new Pose2(cell.originX + d * ux + l * vx, cell.originY + d * uy + l * vy, fh), cell);
                    ScoringPlanner.Solution left = planner.solve(new Pose2(cell.originX + d * ux - l * vx, cell.originY + d * uy - l * vy, fh), cell);
                    assertTrue(right.ok() && left.ok());
                    assertTrue(al + " +" + l + ": " + right.azimuthDeg, right.azimuthDeg >= -1e-9);
                    assertTrue(al + " -" + l + ": " + left.azimuthDeg, left.azimuthDeg <= 1e-9);
                    assertEquals(al + " mirror", -left.azimuthDeg, right.azimuthDeg, 7.5 + 1e-9);
                }
            }
        }
    }

    /**
     * Situation: the cell UP after a tip (RED REAR, BLUE AUDIENCE), robot 30 in out and 12 in to the right of the center line.
     * Expected: at 38-39 in the FLOWER blocks the right side, but the whole range band opens it: the robot stays on the right.
     */
    @Test
    public void scoringArcOpensTheRightSideAfterATip() {
        FieldModel field = new FieldModel();
        ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.scoringArc(ShotTable.fromConstants()));
        for (Alliance al : Alliance.values()) {
            Side other = field.initialUpSide(al) == Side.AUDIENCE ? Side.REAR : Side.AUDIENCE;
            CellSpec cell = field.cell(al, other);
            double fh = cell.facingHeading;
            double x = cell.originX + 30 * Math.cos(fh) - 12 * Math.sin(fh);
            double y = cell.originY + 30 * Math.sin(fh) + 12 * Math.cos(fh);
            ScoringPlanner.Solution sol = planner.solve(new Pose2(x, y, fh), cell);
            assertTrue(sol.ok());
            assertTrue(al + " " + other + " right side: az " + sol.azimuthDeg + " at " + sol.rangeIn + " in", sol.azimuthDeg >= -1e-9);
        }
    }
}
