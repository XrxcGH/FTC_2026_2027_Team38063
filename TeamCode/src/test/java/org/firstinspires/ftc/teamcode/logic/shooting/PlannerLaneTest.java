package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.driving.RouteSweep;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.HiveSolid;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;

/**
 * Tests the planner and the lane under the HIVE ({@code AutoShoot.ALLOW_UNDER_HIVE}). Flag off (default): the route goes AROUND the whole
 * HIVE (G409 / G417). Flag on: only the feet are solid, so the lane between them is open (about 20 in shorter).
 */
public class PlannerLaneTest {
    private final FieldModel field = new FieldModel();
    private final ShotTable table = ShotTable.fromConstants();

    /** The real planner with the lane flag set as given. */
    private ScoringPlanner planner(boolean allowUnderHive) {
        ScoringPlanner.Config cfg = ScoringPlanner.Config.fromConstants(table);
        cfg.allowUnderHive = allowUnderHive;
        return new ScoringPlanner(field, cfg);
    }

    /** Same, with the shooting cone half-angle set (degrees). */
    private ScoringPlanner planner(boolean allowUnderHive, double coneHalfAngleDeg) {
        ScoringPlanner.Config cfg = ScoringPlanner.Config.fromConstants(table);
        cfg.allowUnderHive = allowUnderHive;
        cfg.coneHalfAngleDeg = coneHalfAngleDeg;
        return new ScoringPlanner(field, cfg);
    }

    /** Tile C1 start (x = 58 in, 0.076 in off the HIVE axis): front edge on the audience wall, facing it. */
    private static Pose2 c1() {
        return new Pose2(FieldGeometry.RED_HIVE_AXIS_X_IN + 0.076, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -Math.PI / 2.0);
    }

    /** The robot's rectangle every 0.25 in along the planned route. */
    private static List<Footprint> alongRoute(Pose2 start, ScoringPlanner.Solution s) {
        HeadingProfile profile = HeadingProfile.build(start, s.waypoints, s.pose.heading, s.turnHoldIn, s.turnSettleIn);
        List<Footprint> out = new ArrayList<Footprint>();
        for (double d = 0.0; d <= profile.length() + 1e-9; d += 0.25) {
            out.add(Footprint.of(profile.poseAt(Math.min(d, profile.length()))));
        }
        return out;
    }

    /** Smallest gap over the planned route between the robot's rectangle and the exact HIVE solid, in inches. */
    private double smallestGapToTheSolid(Pose2 start, ScoringPlanner.Solution s) {
        HiveSolid solid = field.hiveSolid();
        double worst = Double.POSITIVE_INFINITY;
        for (Footprint f : alongRoute(start, s)) {
            worst = Math.min(worst, solid.signedGap(f));
        }
        return worst;
    }

    /** Smallest gap over the route between the robot rectangle and the HIVE footprint box (in; negative = inside the box). */
    private double smallestGapToTheFrame(Pose2 start, ScoringPlanner.Solution s) {
        double worst = Double.POSITIVE_INFINITY;
        for (Footprint f : alongRoute(start, s)) {
            worst = Math.min(worst, f.signedGap(field.hiveFrame()));
        }
        return worst;
    }

    /**
     * Situation: flag off (default), from the C1 start on the audience side to the red REAR cell.
     * Expected: a good route that keeps the margin (extra clearance beyond the robot's size) from the whole HIVE footprint.
     */
    @Test
    public void byDefaultThePlannerGoesAroundTheWholeFrame() {
        assertFalse("the lane is off by default", AutoAimSettings.AutoShoot.ALLOW_UNDER_HIVE);
        assertFalse(ScoringPlanner.Config.fromConstants(table).allowUnderHive);
        ScoringPlanner.Solution s = planner(false).solve(c1(), field.cell(Alliance.RED, Side.REAR));
        assertTrue(s.toString(), s.ok());
        double gap = smallestGapToTheFrame(c1(), s);
        assertTrue("goes around the frame: " + gap, gap >= AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN - 0.06);
    }

    /**
     * Situation: flag on, same trip.
     * Expected: a good route more than 8 in shorter (9.0 in with the wedge front, 2026-12-16) that passes between the foot bars and
     * keeps the margin from the exact solid.
     */
    @Test
    public void withTheFlagTheRouteGoesThroughTheLaneAndIsShorter() {
        Pose2 start = c1();
        CellSpec rear = field.cell(Alliance.RED, Side.REAR);
        // 30 deg cone, as measured: a wider cone shortens the way around more (45 deg: saves 4.2 in)
        double cone = 30.0;
        ScoringPlanner.Solution around = planner(false, cone).solve(start, rear);
        ScoringPlanner.Solution lane = planner(true, cone).solve(start, rear);
        assertTrue(around.toString(), around.ok());
        assertTrue(lane.toString(), lane.ok());
        System.out.println(String.format(Locale.ROOT, "PLANNER lane vs around (C1 start to the red REAR cell): lane %.1f in, around %.1f in, saves %.1f in",
                lane.travelIn, around.travelIn, around.travelIn - lane.travelIn));
        assertTrue("saves " + (around.travelIn - lane.travelIn) + " in", around.travelIn - lane.travelIn > 8.0);
        assertTrue("through the footprint box", smallestGapToTheFrame(start, lane) < 0.0);
        assertTrue("with the margin to the solid: " + smallestGapToTheSolid(start, lane),
                smallestGapToTheSolid(start, lane) >= AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN - 0.06);
        assertEquals("back to the cell, inside the shooting cone", 90.0, lane.pose.headingDegrees(), cone + 1e-6);
        assertTrue(lane.pose.y > field.hiveFrame().maxY);
    }

    /**
     * Situation: flag on, trip from C1 to the AUDIENCE cell (near side, does not cross the HIVE).
     * Expected: the same route as with the flag off.
     */
    @Test
    public void aTripThatDoesNotCrossTheHiveIsUnchangedByTheFlag() {
        Pose2 start = c1();
        CellSpec audience = field.cell(Alliance.RED, Side.AUDIENCE);
        ScoringPlanner.Solution off = planner(false).solve(start, audience);
        ScoringPlanner.Solution on = planner(true).solve(start, audience);
        assertTrue(off.ok() && on.ok());
        assertEquals(off.pose.x, on.pose.x, 1e-9);
        assertEquals(off.pose.y, on.pose.y, 1e-9);
        assertEquals(off.travelIn, on.travelIn, 1e-9);
    }

    /**
     * Situation: 60 random seeded starts on the audience side of the red half (y 12 to 40), flag on, rear cell.
     * Expected: every route keeps the margin from the exact solid; a solution exists whenever one does with the flag off.
     */
    @Test
    public void randomStartsKeepTheMarginFromTheSolidAndNeverLoseASolution() {
        Random rng = new Random(2027);
        ScoringPlanner on = planner(true);
        ScoringPlanner off = planner(false);
        CellSpec rear = field.cell(Alliance.RED, Side.REAR);
        int solved = 0;
        for (int i = 0; i < 60; i++) {
            Pose2 start = new Pose2(12.0 + rng.nextDouble() * 50.0, 12.0 + rng.nextDouble() * 28.0, (rng.nextDouble() - 0.5) * 2.0 * Math.PI);
            ScoringPlanner.Solution without = off.solve(start, rear);
            ScoringPlanner.Solution with = on.solve(start, rear);
            if (without.ok()) {
                assertTrue("a solution with the flag whenever there is one without: " + start, with.ok());
            }
            if (with.ok()) {
                solved++;
                assertNotNull(with.waypoints);
                assertTrue("start " + start + ": gap to the solid " + smallestGapToTheSolid(start, with),
                        smallestGapToTheSolid(start, with) >= AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN - 0.06);
            }
        }
        assertTrue("solved " + solved, solved > 30);
    }

    /**
     * Situation: flag on, may a robot STAND in the middle of the lane, and on a foot bar?
     * Expected: the lane is free, a foot bar is not; with the flag off the lane is solid too.
     */
    @Test
    public void standingInTheLaneIsFreeOnlyWithTheFlag() {
        Pose2 inLane = new Pose2(FieldGeometry.CENTER_IN, FieldGeometry.CENTER_IN, Math.PI / 2.0);
        Pose2 onBar = new Pose2(FieldGeometry.CENTER_IN - 22.0, FieldGeometry.CENTER_IN, Math.PI / 2.0);
        assertTrue(planner(true).standingPoseFree(inLane));
        assertFalse(planner(true).standingPoseFree(onBar));
        assertFalse(planner(false).standingPoseFree(inLane));
        assertFalse(planner(false).standingPoseFree(onBar));
    }

    /**
     * Situation: {@link RouteSweep} gets the exact solid; a robot drives up the lane, another up a line through the left foot bar.
     * Expected: the first is safe, the second is a violation that names a solid.
     */
    @Test
    public void theRouteCheckJudgesPolygonsByTheirTrueShape() {
        RouteSweep.Settings settings = RouteSweep.Settings.fromConstants();
        RouteSweep sweep = new RouteSweep(field.fieldRect(), AutoAimSettings.AutoShoot.WALL_CLEARANCE_IN, field.flowerKeepOuts(), field.hardPolygons(),
                AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN, RobotShape.fromConstants(), settings);
        double x = FieldGeometry.CENTER_IN;
        List<double[]> up = new ArrayList<double[]>();
        up.add(new double[] {x, 110.0});
        assertNull(sweep.check(HeadingProfile.build(new Pose2(x, 30.0, Math.PI / 2.0), up, Math.PI / 2.0)));
        List<double[]> bar = new ArrayList<double[]>();
        bar.add(new double[] {FieldGeometry.CENTER_IN - 22.0, 110.0});
        RouteSweep.Violation v = sweep.check(HeadingProfile.build(new Pose2(FieldGeometry.CENTER_IN - 22.0, 30.0, Math.PI / 2.0), bar, Math.PI / 2.0));
        assertNotNull(v);
        assertTrue(v.what, v.what.startsWith("solid"));
    }
}
