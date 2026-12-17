package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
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
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.BruteForceFootprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.firstinspires.ftc.teamcode.logic.geometry.WallStarts;

/**
 * Tests that auto-drive never plans a route that clips a wall, the HIVE frame or a FLOWER plate, even from a wall or corner.
 * A turning square needs more room than its center, so each route is checked ({@link RouteSweep}) and repaired. Clip = through an obstacle.
 */
public class ScoringPlannerWallSafetyTest {
    private final FieldModel field = new FieldModel();
    private final ShotTable table = ShotTable.fromConstants();
    private final ScoringPlanner.Config cfg = ScoringPlanner.Config.fromConstants(table);
    private final ScoringPlanner planner = new ScoringPlanner(field, cfg);
    /** The robot's edges around its center of rotation (the real, off-center shape). */
    private final RobotShape robot = cfg.robot;
    /** Overlap (in) the referee forgives: the planner's tolerance plus rounding. */
    private final double tol = AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN + 1e-6;

    /** The route the drive will follow for a solution. */
    private static HeadingProfile driven(Pose2 start, ScoringPlanner.Solution s) {
        return HeadingProfile.build(start, s.waypoints, s.pose.heading, s.turnHoldIn, s.turnSettleIn);
    }

    /** The real planner with the wall-safety check switched off (huge sweep tolerance). */
    private ScoringPlanner uncheckedPlanner() {
        ScoringPlanner.Config off = ScoringPlanner.Config.fromConstants(table);
        off.sweepToleranceIn = 1.0e6;
        return new ScoringPlanner(field, off);
    }

    /** Slow referee's verdict: null if the robot never clips, else what it clips. */
    private String clip(Pose2 start, ScoringPlanner.Solution s) {
        return BruteForceFootprint.firstClip(driven(start, s), robot, field.fieldRect(), field.hardObstacles(), tol);
    }

    // ------------------------------------------------------------------ the starting poses (see WallStarts)

    /** A robot against a wall: 0 audience, 1 rear, 2 red, 3 blue; {@code gapIn} inches off it (0 = touching). */
    private Pose2 againstWall(int wall, double along, double headingDeg, double gapIn) {
        return WallStarts.againstWall(field, robot, wall, along, headingDeg, gapIn);
    }

    /** Every start next to a wall or in a corner: 12 headings, touching and 1.5 in off, 3 places along each wall. */
    private List<Pose2> allWallStarts() {
        return WallStarts.all(field, robot);
    }

    // ------------------------------------------------------------------ tests

    /**
     * Situation: 384 starts (walls and corners, 12 headings, touching and 1.5 in off), both alliances, both cells: 1536 plans.
     * Expected: every OK plan is clear for the referee and ends in the cone; at least 90% are OK; some needed a repair.
     */
    @Test
    public void everyRouteFromEveryWallAndCornerIsClearOfTheWallsTheHiveAndTheFlowers() {
        int plans = 0;
        int ok = 0;
        int repaired = 0;
        List<String> clips = new ArrayList<String>();
        for (Alliance alliance : Alliance.values()) {
            for (Pose2 start : allWallStarts()) {
                for (Side side : Side.values()) {
                    CellSpec cell = field.cell(alliance, side);
                    ScoringPlanner.Solution s = planner.solve(start, cell);
                    plans++;
                    if (!s.ok()) {
                        continue;
                    }
                    ok++;
                    if (s.turnHoldIn > 0.0 || s.turnSettleIn > 0.0) {
                        repaired++;
                    }
                    assertTrue("must end on a legal standing pose: " + s, planner.standingPoseFree(s.pose));
                    String why = clip(start, s);
                    if (why != null && clips.size() < 5) {
                        clips.add("start " + start + " to " + cell + ": " + why);
                    }
                }
            }
        }
        assertTrue("routes that clip: " + clips, clips.isEmpty());
        assertEquals(1536, plans);
        assertTrue("planner refused too many starts: " + ok + " of " + plans, ok >= 0.9 * plans);
        assertTrue("the repair code never ran (" + repaired + ")", repaired > 0);
    }

    /**
     * Situation: 600 random starts (fixed seed) clear of the HIVE and FLOWERS, any heading, both alliances, both cells.
     * Expected: every OK plan is clear of walls, HIVE and FLOWERS (referee); at least 95% are OK.
     */
    @Test
    public void randomStartsAnywhereOnTheFieldNeverClip() {
        Random rng = new Random(7);
        int plans = 0;
        int ok = 0;
        List<String> clips = new ArrayList<String>();
        while (plans < 1200) {
            Pose2 start = new Pose2(9.0 + rng.nextDouble() * (field.size() - 18.0),
                    9.0 + rng.nextDouble() * (field.size() - 18.0), (rng.nextDouble() - 0.5) * 2.0 * Math.PI);
            if (!planner.standingPoseFree(start)) {
                continue;                       // inside the HIVE or a FLOWER: no robot can be there
            }
            for (Alliance alliance : Alliance.values()) {
                CellSpec cell = field.cell(alliance, rng.nextBoolean() ? Side.AUDIENCE : Side.REAR);
                ScoringPlanner.Solution s = planner.solve(start, cell);
                plans++;
                if (!s.ok()) {
                    continue;
                }
                ok++;
                String why = clip(start, s);
                if (why != null && clips.size() < 5) {
                    clips.add("start " + start + " to " + cell + ": " + why);
                }
            }
        }
        assertTrue("routes that clip: " + clips, clips.isEmpty());
        assertTrue("planner refused too many starts: " + ok + " of " + plans, ok >= 0.95 * plans);
    }

    /**
     * Situation: the same 1536 plans with the wall-safety check switched off (huge tolerance).
     * Expected: the referee finds at least 20 clipping routes, so the clean result above means something.
     */
    @Test
    public void withoutTheCheckTheSameStartsDoClip() {
        ScoringPlanner unchecked = uncheckedPlanner();
        int clipping = 0;
        for (Alliance alliance : Alliance.values()) {
            for (Pose2 start : allWallStarts()) {
                for (Side side : Side.values()) {
                    ScoringPlanner.Solution s = unchecked.solve(start, field.cell(alliance, side));
                    if (s.ok() && clip(start, s) != null) {
                        clipping++;
                    }
                }
            }
        }
        assertTrue("only " + clipping + " clipping routes without the check", clipping >= 20);
    }

    /**
     * Situation: robot 0.3 to 1.5 in off the audience wall, 4 headings, 21 places (x 57 to 59 in), RED audience cell.
     * Expected: every OK plan is clear (referee), even the in-place spin of a route with no legs; check off: some clip.
     */
    @Test
    public void aShortRouteThatTurnsTheRobotNextToTheWallIsNeverPlannedUnlessTheSpinIsClear() {
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        ScoringPlanner unchecked = uncheckedPlanner();
        int emptySpinsThatClipWithoutTheCheck = 0;
        int plans = 0;
        List<String> clips = new ArrayList<String>();
        double[] gaps = {0.3, 0.7, 1.5};
        double[] headings = {0.0, 15.0, 90.0, 180.0};
        for (double gap : gaps) {
            for (double heading : headings) {
                for (int i = 0; i <= 20; i++) {
                    Pose2 start = againstWall(0, 57.0 + 0.1 * i, heading, gap);
                    if (!planner.standingPoseFree(start)) {
                        continue;
                    }
                    ScoringPlanner.Solution s = planner.solve(start, cell);
                    if (s.ok()) {
                        plans++;
                        String why = clip(start, s);
                        if (why != null && clips.size() < 5) {
                            clips.add("start " + start + ": " + why);
                        }
                    }
                    ScoringPlanner.Solution off = unchecked.solve(start, cell);
                    if (off.ok()) {
                        HeadingProfile p = driven(start, off);
                        if (p.isEmpty() && Math.toDegrees(Math.abs(p.turnInPlaceRad())) > AutoAimSettings.AutoShoot.APPROACH_HANDOFF_DEG
                                && clip(start, off) != null) {
                            emptySpinsThatClipWithoutTheCheck++;
                        }
                    }
                }
            }
        }
        assertTrue("plans " + plans, plans > 100);
        assertTrue("routes that clip: " + clips, clips.isEmpty());
        assertTrue("without the check some starts are planned as an empty route that spins the robot through the wall ("
                + emptySpinsThatClipWithoutTheCheck + ")", emptySpinsThatClipWithoutTheCheck > 0);
    }

    /**
     * Situation: the TeleOp default start (tile C1, facing -90) and the anchor shot, both for the RED audience cell.
     * Expected: no turn window or detour; under 2.5 in of travel; range at most the wall's, within 2.5 in of it; no clip.
     */
    @Test
    public void theDefaultStartAndTheAnchorShotPlanWithoutAnyRepair() {
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        Pose2 defaultStart = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG);
        Pose2 anchor = new Pose2(cell.axisX, robot.frontIn(), -0.5 * Math.PI);
        for (Pose2 start : new Pose2[]{defaultStart, anchor}) {
            ScoringPlanner.Solution s = planner.solve(start, cell);
            assertTrue("must plan from " + start + ": " + s, s.ok());
            assertEquals("no turn window needed from " + start, 0.0, s.turnHoldIn, 1e-9);
            assertEquals("no turn window needed from " + start, 0.0, s.turnSettleIn, 1e-9);
            assertTrue("travel " + s.travelIn, s.travelIn < 2.5);
            // The wall limits the range: aim point minus the ball exit's distance from the wall.
            double wallRange = cell.originY - (robot.frontIn() - BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN);
            assertTrue("range " + s.rangeIn + " against the wall's " + wallRange, s.rangeIn <= wallRange + 0.05 && s.rangeIn >= wallRange - 2.5);
            assertNull("clipped: " + clip(start, s), clip(start, s));
        }
    }

    /**
     * Situation: a RED robot at the audience wall below the HIVE, facing +90 degrees, must flip 180 degrees to shoot.
     * Expected: it keeps its heading while leaving the wall (hold above 0), then turns; no clip. With the check off it clips.
     */
    @Test
    public void aRobotFlippingAgainstTheWallGoesOutToOpenFloorBeforeItTurns() {
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        Pose2 start = againstWall(0, FieldGeometry.CENTER_IN, 90.0, 0.0);
        ScoringPlanner.Config cone30 = ScoringPlanner.Config.fromConstants(table);
        cone30.coneHalfAngleDeg = 30.0;   // fixed 30 deg cone: at 45 deg a spot 40 deg off is reached turning on the way, no repair
        ScoringPlanner.Solution s = new ScoringPlanner(field, cone30).solve(start, cell);
        assertTrue("must plan: " + s, s.ok());
        assertTrue("hold " + s.turnHoldIn, s.turnHoldIn > 1.0);
        assertTrue("first waypoint y " + s.waypoints.get(0)[1], s.waypoints.get(0)[1] > start.y + 3.0);
        assertTrue(driven(start, s).maxTurnRateDegPerIn() <= cfg.maxTurnDegPerIn + 1e-6);
        assertNull("clipped: " + clip(start, s), clip(start, s));

        ScoringPlanner.Solution unchecked = uncheckedPlanner().solve(start, cell);
        assertTrue(unchecked.ok());
        assertNotNull("the unchecked route must clip, or this test proves nothing", clip(start, unchecked));
    }

    /**
     * Situation: the same flip, but the robot can hardly turn while driving (1/1000 degree per inch).
     * Expected: NO_FEASIBLE_POSE (the controller stops with a fault); with the real setting the same start plans.
     */
    @Test
    public void whenNoSafeRepairExistsTheCandidateIsRejected() {
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        Pose2 start = againstWall(0, FieldGeometry.CENTER_IN, 90.0, 0.0);
        ScoringPlanner.Config cone30 = ScoringPlanner.Config.fromConstants(table);
        cone30.coneHalfAngleDeg = 30.0;   // fixed 30 deg cone: at 45 deg a spot needs no repair, so the turn limit never applies
        assertTrue(new ScoringPlanner(field, cone30).solve(start, cell).ok());
        ScoringPlanner.Config stiff = ScoringPlanner.Config.fromConstants(table);
        stiff.coneHalfAngleDeg = 30.0;
        stiff.maxTurnDegPerIn = 0.001;
        ScoringPlanner.Solution s = new ScoringPlanner(field, stiff).solve(start, cell);
        assertEquals(ScoringPlanner.Status.NO_FEASIBLE_POSE, s.status);
    }

    /**
     * Situation: every start of the big sweep, RED robot and RED cells only.
     * Expected: turns in a turn window stay within PATH_MAX_TURN_DEG_PER_IN (degrees per inch), the most the robot can follow.
     */
    @Test
    public void aSqueezedTurnIsNeverFasterThanTheRobotCanFollow() {
        int windowed = 0;
        for (Pose2 start : allWallStarts()) {
            for (Side side : Side.values()) {
                ScoringPlanner.Solution s = planner.solve(start, field.cell(Alliance.RED, side));
                if (s.ok() && (s.turnHoldIn > 0.0 || s.turnSettleIn > 0.0)) {
                    windowed++;
                    assertTrue("turn rate " + driven(start, s).maxTurnRateDegPerIn() + " from " + start,
                            driven(start, s).maxTurnRateDegPerIn() <= cfg.maxTurnDegPerIn + 1e-6);
                }
            }
        }
        assertTrue("no window was ever used (" + windowed + ")", windowed > 0);
    }

    /**
     * Situation: a RED robot flipping at the audience wall (RED AUDIENCE cell) and its half-turn image (BLUE, BLUE REAR cell).
     * Expected: the BLUE plan is the RED plan turned half a turn about the field center (same pose, hold and settle distances).
     */
    @Test
    public void theBlueRepairIsTheHalfTurnOfTheRedRepair() {
        Pose2 red = againstWall(0, 40.0, 150.0, 0.0);
        ScoringPlanner.Solution sr = planner.solve(red, field.cell(Alliance.RED, Side.AUDIENCE));
        Pose2 blue = Alliance.BLUE.fromRed(red, field.size());
        ScoringPlanner.Solution sb = planner.solve(blue, field.cell(Alliance.BLUE, Side.REAR));
        assertTrue(sr.ok() && sb.ok());
        Pose2 expected = Alliance.BLUE.fromRed(sr.pose, field.size());
        assertEquals(expected.x, sb.pose.x, 1e-6);
        assertEquals(expected.y, sb.pose.y, 1e-6);
        assertEquals(sr.turnHoldIn, sb.turnHoldIn, 1e-6);
        assertEquals(sr.turnSettleIn, sb.turnSettleIn, 1e-6);
        assertEquals(sr.waypoints.size(), sb.waypoints.size());
    }

    /**
     * Situation: front on the audience wall at B1, the spot 5 in away and 25 degrees turned; then the same move in open floor.
     * Expected: HOLD is not safe at the wall (a turn on the spot pokes a corner through it), so ALIGN must wait; in open floor it is.
     */
    @Test
    public void holdMayNotTurnTheRobotOnTheSpotAgainstAWall() {
        double front = robot.frontIn();
        Pose2 atWall = Pose2.ofDegrees(35.0, front, -90.0);
        assertFalse(planner.holdIsSafe(atWall, Pose2.ofDegrees(38.87, 12.83, -115.0)));
        assertTrue("no turn: nothing pokes", planner.holdIsSafe(atWall, atWall));
        assertTrue(planner.holdIsSafe(Pose2.ofDegrees(30.0, 30.0, -90.0), Pose2.ofDegrees(33.9, 33.7, -115.0)));
    }
}
