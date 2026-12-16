package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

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
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.firstinspires.ftc.teamcode.logic.geometry.WallStarts;

/**
 * The robot is NOT centered on its rotation point: front 8.639 in (wedge tips), back 8.228 in, sides 8.996 in. Facing = intake direction (0 = +x, 90 = +y).
 * Checks {@link Footprint}, {@link RouteSweep} and {@link ScoringPlanner} use all four; {@link BruteForceFootprint} is the referee.
 */
public class AsymmetricRobotTest {
    private static final double EPS = 1e-9;
    private static final RobotShape ROBOT = RobotShape.fromConstants();
    private static final double FRONT = ROBOT.frontIn();
    private static final double REAR = ROBOT.rearIn();
    private static final double SIDE = ROBOT.leftIn();
    private static final int[] FACINGS = {0, 90, 180, -90};

    private final FieldModel field = new FieldModel();
    private final ScoringPlanner.Config cfg = ScoringPlanner.Config.fromConstants(ShotTable.fromConstants());
    private final ScoringPlanner planner = new ScoringPlanner(field, cfg);

    // ---- the four distances

    /**
     * Situation: the robot touches the audience wall (y = 0), facing each of the four directions.
     * Expected: center of rotation is 8.639 in from the wall facing it, 8.228 in facing away, 8.996 in sideways (same from the rear wall).
     */
    @Test
    public void theCenterIsADifferentDistanceFromTheWallForEachFacing() {
        double[][] expected = {{0, SIDE}, {90, REAR}, {180, SIDE}, {-90, FRONT}};
        for (double[] e : expected) {
            Pose2 audience = WallStarts.againstWall(field, ROBOT, 0, 60.0, e[0], 0.0);
            assertEquals("audience wall, facing " + e[0], e[1], audience.y, EPS);
            Pose2 rear = WallStarts.againstWall(field, ROBOT, 1, 60.0, e[0], 0.0);
            // Facing +90 the FRONT is toward the rear wall; facing -90 the back is.
            double expectedRear = e[0] == 90 ? FRONT : e[0] == -90 ? REAR : SIDE;
            assertEquals("rear wall, facing " + e[0], FieldGeometry.SIZE_IN - expectedRear, rear.y, EPS);
            Pose2 red = WallStarts.againstWall(field, ROBOT, 2, 60.0, e[0], 0.0);
            double expectedRed = e[0] == 180 ? FRONT : e[0] == 0 ? REAR : SIDE;
            assertEquals("red wall, facing " + e[0], expectedRed, red.x, EPS);
            Pose2 blue = WallStarts.againstWall(field, ROBOT, 3, 60.0, e[0], 0.0);
            double expectedBlue = e[0] == 0 ? FRONT : e[0] == 180 ? REAR : SIDE;
            assertEquals("blue wall, facing " + e[0], FieldGeometry.SIZE_IN - expectedBlue, blue.x, EPS);
        }
    }

    // ---- Footprint against the referee

    /**
     * Situation: 12 headings (every 30 deg) at every wall (3 places each) and corner, touching and 0.3 in too close.
     * Expected: the referee and {@link Footprint#signedOvershoot} agree: 0 in for the touching outline, 0.3 in for the nudged one.
     */
    @Test
    public void everyFacingAtEveryWallAndCornerTouchesExactlyAndPokesWhenNudgedIn() {
        Rect box = field.fieldRect();
        int checked = 0;
        for (Pose2 touching : WallStarts.all(field, ROBOT)) {
            // WallStarts.all lists gap 0 and gap 1.5; only the touching ones count here.
            double poke = BruteForceFootprint.wallPoke(touching, ROBOT, box);
            Rect b = Footprint.of(touching).bounds();
            double nearest = Math.min(Math.min(box.maxX - b.maxX, b.minX - box.minX), Math.min(box.maxY - b.maxY, b.minY - box.minY));
            if (nearest > 1e-6) {
                continue;                                   // gap 1.5 in variant
            }
            assertEquals("touching " + touching, 0.0, poke, 1e-9);
            assertEquals("signed overshoot of the touching outline " + touching, 0.0, Footprint.of(touching).signedOvershoot(box), 1e-9);
            checked++;
            // Push it 0.3 in toward every wall it touches.
            double dx = Math.abs(b.minX - box.minX) < 1e-6 ? -0.3 : Math.abs(box.maxX - b.maxX) < 1e-6 ? 0.3 : 0.0;
            double dy = Math.abs(b.minY - box.minY) < 1e-6 ? -0.3 : Math.abs(box.maxY - b.maxY) < 1e-6 ? 0.3 : 0.0;
            Pose2 nudged = new Pose2(touching.x + dx, touching.y + dy, touching.heading);
            assertEquals("0.3 in in " + touching, 0.3, BruteForceFootprint.wallPoke(nudged, ROBOT, box), 1e-9);
            assertEquals(0.3, Footprint.of(nudged).signedOvershoot(box), 1e-9);
        }
        // 12 headings x (4 walls x 3 places + 4 corners) = 192 touching starts
        assertEquals(192, checked);
    }

    // ---- ScoringPlanner: the standing check and the wall limit

    /**
     * Situation: the planner's standing check at the wall clearance (0.25 in) for every wall, corner and facing, then 0.05 in closer.
     * Expected: free at the clearance, not free 0.05 in closer.
     */
    @Test
    public void thePlannerKeepsTheClearanceFromEveryWallForEveryFacing() {
        double clearance = cfg.wallClearanceIn;
        int checked = 0;
        for (int deg : FACINGS) {
            for (int wall = 0; wall < 4; wall++) {
                for (double along : new double[] {30.0, 72.0, 114.0}) {
                    Pose2 ok = WallStarts.againstWall(field, ROBOT, wall, along, deg, clearance + 1e-6);
                    assertTrue("free at the clearance: wall " + wall + " facing " + deg + " " + ok, planner.standingPoseFree(ok));
                    Pose2 tooClose = WallStarts.againstWall(field, ROBOT, wall, along, deg, clearance - 0.05);
                    assertFalse("0.05 in closer: wall " + wall + " facing " + deg + " " + tooClose, planner.standingPoseFree(tooClose));
                    checked++;
                }
            }
            for (int corner = 0; corner < 4; corner++) {
                Pose2 ok = WallStarts.inCorner(field, ROBOT, corner, deg, clearance + 1e-6);
                assertTrue("free in corner " + corner + " facing " + deg, planner.standingPoseFree(ok));
                assertFalse("0.05 in closer in corner " + corner + " facing " + deg,
                        planner.standingPoseFree(WallStarts.inCorner(field, ROBOT, corner, deg, clearance - 0.05)));
                checked++;
            }
        }
        assertEquals(4 * (12 + 4), checked);
    }

    /** In-line planner settings where only the wall limits the range. */
    private static ScoringPlanner.Config wallLimited() {
        ScoringPlanner.Config c = ScoringPlanner.Config.fromConstants(ShotTable.fromConstants());
        c.rangeMinIn = 34.0;
        c.rangeMaxIn = 42.0;
        c.rangeStepIn = 0.01;
        c.coneHalfAngleDeg = 0.0;
        c.preferredRangeIn = 42.0;                      // farther than the wall allows, so the wall limits the range
        c.rangeCostPerIn = 100.0;                       // short of it costs more than any driving, so the planner goes to the limit
        return c;
    }

    /**
     * Situation: in-line audience-cell shot where the wall is the only range limit.
     * Expected: the FRONT edge sits on the wall clearance (8.639 + 0.25 = 8.889 in); a centered robot would be 0.21 in too close.
     */
    @Test
    public void theWallLimitOfTheShotUsesTheFrontExtentWhenTheRobotFacesTheWall() {
        CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);
        ScoringPlanner.Config c = wallLimited();
        Pose2 start = new Pose2(cell.axisX, FRONT, -Math.PI / 2.0);
        ScoringPlanner.Solution s = new ScoringPlanner(field, c).solve(start, cell);
        assertTrue(s.toString(), s.ok());
        assertEquals("center of rotation 8.639 + 0.25 in from the wall", FRONT + c.wallClearanceIn, s.pose.y, 0.02);
        double exitBehind = -BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;           // ball exit 5.381 in behind the center of rotation
        assertEquals("ball exit " + exitBehind + " in farther out", FRONT + c.wallClearanceIn + exitBehind, ShotGeometry.launchY(s.pose, c.launchForwardIn, c.launchLeftIn), 0.02);
        assertEquals(cell.originY - (FRONT + c.wallClearanceIn + exitBehind), s.rangeIn, 0.02);
        assertEquals(-90.0, s.pose.headingDegrees(), 1e-6);
        // the real front edge is exactly on the clearance
        assertEquals(c.wallClearanceIn, Footprint.of(s.pose).bounds().minY, 0.02);

        // A centered robot (front edge half the length from the center) with the real ball exit.
        ScoringPlanner.Config centered = wallLimited();
        centered.robot = RobotShape.centered(BioBuzzConstants.Robot.LENGTH_IN, BioBuzzConstants.Robot.WIDTH_IN);
        ScoringPlanner.Solution wrong = new ScoringPlanner(field, centered).solve(start, cell);
        assertTrue(wrong.ok());
        assertEquals("the centered planner stands 0.76 in too close to the wall", s.pose.y - (FRONT - BioBuzzConstants.Robot.LENGTH_IN / 2.0), wrong.pose.y, 0.02);
        double realFrontEdge = Footprint.of(wrong.pose).bounds().minY;
        assertTrue("with the real extents that pose leaves the front edge only " + realFrontEdge + " in off the wall",
                realFrontEdge < c.wallClearanceIn - 0.2);
    }

    // ---- RouteSweep: a leg along each wall, facing every way

    private RouteSweep sweepWith(double clearance) {
        return new RouteSweep(field.fieldRect(), clearance, field.hardObstacles(), cfg.keepOutMarginIn, ROBOT, RouteSweep.Settings.fromConstants());
    }

    private static HeadingProfile slide(Pose2 from, Pose2 to) {
        List<double[]> waypoints = new ArrayList<double[]>();
        waypoints.add(new double[] {to.x, to.y});
        return HeadingProfile.build(from, waypoints, from.heading);
    }

    /**
     * Situation: a 30 in slide along each wall, each facing, 0.5 in off the wall (legal), then ending 0.5 in INSIDE it.
     * Expected: the sweep calls the first safe and the second a violation of that wall; the referee agrees.
     */
    @Test
    public void aSlideAlongAnyWallFacingAnyWayIsSafeWhenClearAndCaughtWhenItGoesIn() {
        // Where a 30 in slide along each wall stays clear of the FLOWER plates and the HIVE: {wall, from, to}
        double[][] runs = {{0, 30, 60}, {1, 70, 100}, {2, 70, 100}, {3, 30, 60}};
        RouteSweep sweep = sweepWith(cfg.wallClearanceIn);
        double tol = AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN + 1e-6;
        int checked = 0;
        for (double[] run : runs) {
            for (int deg : FACINGS) {
                int wall = (int) run[0];
                Pose2 a = WallStarts.againstWall(field, ROBOT, wall, run[1], deg, 0.5);
                Pose2 b = WallStarts.againstWall(field, ROBOT, wall, run[2], deg, 0.5);
                HeadingProfile clear = slide(a, b);
                assertNull("wall " + wall + " facing " + deg + ": " + sweep.check(clear), sweep.check(clear));
                assertNull(BruteForceFootprint.firstClip(clear, ROBOT, field.fieldRect(), field.hardObstacles(), tol));

                Pose2 c = WallStarts.againstWall(field, ROBOT, wall, run[2], deg, -0.5);
                HeadingProfile into = slide(a, c);
                RouteSweep.Violation v = sweep.check(into);
                assertNotNull("wall " + wall + " facing " + deg + " must be caught", v);
                assertNotNull("the referee sees the clip too", BruteForceFootprint.firstClip(into, ROBOT, field.fieldRect(), field.hardObstacles(), tol));
                checked++;
            }
        }
        assertEquals(16, checked);
    }

    /**
     * Situation: the robot spinning in place near the audience wall.
     * Expected: it turns only if its center is at least 12.47 in (hypot(8.639, 8.996)) plus clearance from the wall; the referee agrees.
     */
    @Test
    public void spinningInPlaceNeedsTheFullCircumscribedRadiusFromAWall() {
        RouteSweep sweep = sweepWith(cfg.wallClearanceIn);
        double r = sweep.reachIn();
        assertEquals(ROBOT.reachIn(), r, EPS);
        // farthest corner (a front one)
        assertEquals(Math.hypot(Math.max(FRONT, REAR), Math.max(ROBOT.leftIn(), ROBOT.rightIn())), r, 0.001);
        double x = 60.0;
        assertTrue(sweep.anyHeadingIsSafeAt(x, r + cfg.wallClearanceIn + 0.01));
        assertFalse(sweep.anyHeadingIsSafeAt(x, r + cfg.wallClearanceIn - 0.01));
        // Referee: spin the real outline in 1 deg steps at those two distances
        double tol = AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN;
        assertTrue(spinPoke(x, r + 0.01) <= 1e-9);
        assertTrue("a spin one inch too close pokes " + spinPoke(x, r - 1.0), spinPoke(x, r - 1.0) > 0.9 - tol);
        // A centered rectangle would give 12.58 in, 0.17 in short of the real room.
        assertTrue(Math.hypot(BioBuzzConstants.Robot.LENGTH_IN / 2.0, BioBuzzConstants.Robot.WIDTH_IN / 2.0) < r - 0.1);
    }

    private double spinPoke(double x, double y) {
        double worst = 0.0;
        for (int deg = 0; deg < 360; deg++) {
            worst = Math.max(worst, BruteForceFootprint.wallPoke(Pose2.ofDegrees(x, y, deg), ROBOT, field.fieldRect()));
        }
        return worst;
    }

    // ---- the TeleOp default start

    /** Situation: the TeleOp default start. Expected: the front edge is exactly on the audience wall, not through it. */
    @Test
    public void theTeleOpDefaultStartStandsFreeAndTouchesTheWall() {
        Pose2 start = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN, AutoAimSettings.Positioning.DEFAULT_START_Y_IN,
                AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG);
        assertEquals("the front edge is on the audience wall", 0.0, BruteForceFootprint.wallPoke(start, ROBOT, field.fieldRect()), EPS);
        assertEquals(0.0, Footprint.of(start).bounds().minY, EPS);
    }
}
