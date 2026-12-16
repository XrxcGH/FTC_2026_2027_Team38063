package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.BruteForceFootprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.firstinspires.ftc.teamcode.logic.geometry.WallStarts;

/**
 * Tests {@link RouteSweep}: the robot's turning rectangle must stay off walls, the HIVE frame and FLOWER plates along a route.
 * Gap = free space (in), 0 = touching. Clearance = gap a route must keep. {@link BruteForceFootprint} is the slow referee.
 */
public class RouteSweepTest {
    private static final double EPS = 1e-6;
    /** Plain 18.0 in square (the start cube) CENTERED on the robot position (the real, off-center robot is tested elsewhere). */
    private static final double SIZE = 18.0;
    private static final double HALF = SIZE / 2.0;
    private static final RobotShape SQUARE = RobotShape.centered(SIZE, SIZE);
    private static final double CLEAR = AutoAimSettings.AutoShoot.WALL_CLEARANCE_IN;
    private static final double TOL = AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN;
    /** A plain 100 x 100 in test field. */
    private static final Rect BOX = new Rect(0, 100, 0, 100);

    private static RouteSweep sweep(Rect field, double wallClear, List<Rect> obstacles, double margin) {
        return new RouteSweep(field, wallClear, obstacles, margin, SQUARE, RouteSweep.Settings.fromConstants());
    }

    private static RouteSweep plain() {
        return sweep(BOX, CLEAR, Collections.<Rect>emptyList(), 0.0);
    }

    private static HeadingProfile route(Pose2 start, double endHeadingDeg, double... xy) {
        List<double[]> wps = new ArrayList<double[]>();
        for (int i = 0; i < xy.length; i += 2) {
            wps.add(new double[]{xy[i], xy[i + 1]});
        }
        return HeadingProfile.build(start, wps, Math.toRadians(endHeadingDeg));
    }

    // ---------------------------------------------------------------- walls

    /**
     * Situation: the robot drives 40 in down the middle of the field at the same heading.
     * Expected: safe (nothing nearby to report).
     */
    @Test
    public void aRouteThroughTheMiddleOfTheFieldIsSafe() {
        assertNull(plain().check(route(Pose2.ofDegrees(30, 50, 0), 0, 70, 50)));
    }

    /**
     * Situation: starts 0.25 in off the audience wall (y = 0) facing -90, drives 40 in along it while turning 25 degrees.
     * Expected: a wall violation early on (a corner swings into the wall; the referee agrees). Without the turn it is safe.
     */
    @Test
    public void turningWhileDrivingAlongAWallSwingsACornerThroughIt() {
        Pose2 start = Pose2.ofDegrees(20, HALF + CLEAR, -90);
        HeadingProfile turning = route(start, -65, 60, HALF + CLEAR);
        RouteSweep.Violation v = plain().check(turning);
        assertNotNull("a 25 degree turn along the wall must be caught", v);
        assertTrue(v.what, v.what.startsWith("wall y = 0.0"));
        assertTrue("caught early, at " + v.distanceIn, v.distanceIn < 20.0);
        assertTrue(v.gapIn < v.requiredIn);
        String clip = BruteForceFootprint.firstClip(turning, SQUARE, BOX, Collections.<Rect>emptyList(), 2.0);
        assertNotNull("the referee must see a real clip too", clip);

        // Safe twins.
        assertNull(plain().check(route(start, -90, 60, HALF + CLEAR)));
        assertNull(plain().check(route(Pose2.ofDegrees(20, 30, -90), -65, 60, 30)));
    }

    /**
     * Situation: in a field corner (9.15 in from both walls) the robot turns 90 degrees during a 0.6 in nudge.
     * Expected: a violation, though the first and last footprints fit: mid-turn the corners swing out toward the walls.
     */
    @Test
    public void turningInAPlaceNextToAWallSweepsTheCorners() {
        double c = HALF + CLEAR;
        RouteSweep.Violation v = plain().check(route(Pose2.ofDegrees(c, c, 0), 90, c + 0.6, c));
        assertNotNull(v);
        assertTrue(v.what, v.what.startsWith("wall"));
        assertNull(plain().check(route(Pose2.ofDegrees(14, 14, 0), 90, 14.6, 14)));
    }

    /**
     * Situation: starts touching the audience wall (gap 0), drives 40 in along it (a) at gap 0, (b) sinking 0.9 in toward it.
     * Expected: (a) safe, (b) a violation: touching is allowed, squeezing harder than at the start is not.
     */
    @Test
    public void aRobotThatStartsTouchingAWallMayStayTouchingButNotPushThrough() {
        Pose2 start = Pose2.ofDegrees(20, HALF, -90);
        assertNull(plain().check(route(start, -90, 60, HALF)));
        RouteSweep.Violation v = plain().check(route(start, -90, 60, HALF - 0.9));
        assertNotNull(v);
        assertTrue(v.what, v.what.startsWith("wall y = 0.0"));
    }

    /**
     * Situation: the robot starts 20 in from the wall and drives to 0.1, 0.25 (the clearance), 0.21 and 0.19 in from it.
     * Expected: 0.1 and 0.19 in are violations; 0.25 and 0.21 in are safe (0.05 in tolerance).
     */
    @Test
    public void aRobotThatStartsClearMustKeepTheWallClearance() {
        Pose2 start = Pose2.ofDegrees(20, 20, -90);
        assertNotNull(plain().check(route(start, -90, 60, HALF + 0.1)));
        assertNull(plain().check(route(start, -90, 60, HALF + CLEAR)));
        assertNull(plain().check(route(start, -90, 60, HALF + CLEAR - 0.04)));
        assertNotNull(plain().check(route(start, -90, 60, HALF + CLEAR - 0.06)));
    }

    /**
     * Situation: a route whose ONLY problem is its final pose, 4 in from the wall.
     * Expected: a violation at the very end of the route (the last pose is always checked).
     */
    @Test
    public void theFinalPoseIsAlwaysChecked() {
        HeadingProfile p = route(Pose2.ofDegrees(50, 50, 0), 0, 50, 20, 50, 4);
        RouteSweep.Violation v = plain().check(p);
        assertNotNull(v);
        assertTrue("the violation starts at the end: " + v, v.distanceIn > p.length() - 6.0);
    }

    /**
     * Situation: an empty route (nothing to drive) that asks for no turn.
     * Expected: null (safe): the robot cannot hit anything new.
     */
    @Test
    public void anEmptyRouteThatDoesNotTurnIsSafe() {
        HeadingProfile none = HeadingProfile.build(Pose2.ofDegrees(5, 5, 0), Collections.<double[]>emptyList(), 0.0);
        assertNull(plain().check(none));
        // A nudge shorter than the short-leg limit, same heading.
        assertNull(plain().check(route(Pose2.ofDegrees(5, 5, 0), 0, 5.3, 5)));
    }

    /**
     * Situation: the real robot, 0.33 in off the wall, turns to -90 degrees at a point 0.4 in away (no legs: a spin in place).
     * Expected: a wall violation (a corner swings through the wall); the referee agrees. No turn, or far from a wall: safe.
     */
    @Test
    public void anEmptyRouteThatTurnsTheRobotNextToTheWallSwingsACornerThroughIt() {
        FieldModel field = new FieldModel();
        RobotShape real = RobotShape.fromConstants();
        RouteSweep s = new RouteSweep(field.fieldRect(), CLEAR, field.hardObstacles(),
                AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN, real, RouteSweep.Settings.fromConstants());
        Pose2 start = Pose2.ofDegrees(58.0, 11.0, 15);
        HeadingProfile spin = HeadingProfile.build(start, Collections.singletonList(new double[]{57.92, 10.63}), Math.toRadians(-90));
        assertTrue("the premise: no legs", spin.isEmpty());
        RouteSweep.Violation v = s.check(spin);
        assertNotNull("a 105 degree spin 0.33 in from the wall must be caught", v);
        assertTrue(v.what, v.what.startsWith("wall y = 0.0"));
        assertTrue(v.gapIn < v.requiredIn);
        String clip = BruteForceFootprint.firstClip(spin, real, field.fieldRect(), field.hardObstacles(), TOL);
        assertNotNull("the referee must see the clip too", clip);
        assertTrue(clip, clip.contains("turning in place"));

        // Safe twins. The nudge goes 0.4 in AWAY from the wall (moving toward it would be a violation of its own).
        HeadingProfile noTurn = HeadingProfile.build(start, Collections.singletonList(new double[]{57.92, 11.37}), start.heading);
        assertTrue(noTurn.isEmpty());
        assertNull(s.check(noTurn));
        HeadingProfile farFromTheWall = HeadingProfile.build(Pose2.ofDegrees(58.0, 30.0, 15),
                Collections.singletonList(new double[]{57.92, 29.63}), Math.toRadians(-90));
        assertTrue(farFromTheWall.isEmpty());
        assertNull(s.check(farFromTheWall));
        assertNull(BruteForceFootprint.firstClip(farFromTheWall, real, field.fieldRect(), field.hardObstacles(), TOL));
    }

    /**
     * Situation: the real robot, front against the audience wall, turns 180 degrees in place (no waypoint).
     * Expected: a violation: staying that close is allowed, but a spin swinging a corner through the wall is not.
     */
    @Test
    public void aSpinThatStartsTouchingTheWallMayNotPushThroughIt() {
        FieldModel field = new FieldModel();
        RobotShape real = RobotShape.fromConstants();
        RouteSweep s = new RouteSweep(field.fieldRect(), CLEAR, field.hardObstacles(),
                AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN, real, RouteSweep.Settings.fromConstants());
        Pose2 touching = WallStarts.againstWall(field, real, 0, 58.0, -90, 0.0);
        HeadingProfile flip = HeadingProfile.build(touching, Collections.<double[]>emptyList(), Math.toRadians(90));
        RouteSweep.Violation v = s.check(flip);
        assertNotNull(v);
        assertTrue(v.what, v.what.startsWith("wall y = 0.0"));
        assertNotNull(BruteForceFootprint.firstClip(flip, real, field.fieldRect(), field.hardObstacles(), TOL));
        // Holding still against the wall, same heading: fine.
        assertNull(s.check(HeadingProfile.build(touching, Collections.<double[]>emptyList(), touching.heading)));
    }

    // ---------------------------------------------------------------- obstacles

    /**
     * Situation: a 20 x 20 in box mid-field; the robot passes 1.1 in from it (a) keeping its heading, (b) turning 45 degrees.
     * Expected: (a) safe, (b) a violation naming the obstacle: a turned square's corners reach 12.6 in from its center.
     */
    @Test
    public void turningPastAnObstacleSwingsACornerIntoIt() {
        List<Rect> box = Collections.singletonList(new Rect(40, 60, 40, 60));
        RouteSweep s = sweep(BOX, CLEAR, box, 0.0);
        Pose2 start = Pose2.ofDegrees(12, 30, 0);
        assertNull(s.check(route(start, 0, 88, 30)));
        RouteSweep.Violation v = s.check(route(start, 45, 88, 30));
        assertNotNull(v);
        assertTrue(v.what, v.what.startsWith("obstacle 0"));
        assertNotNull(BruteForceFootprint.firstClip(route(start, 45, 88, 30), SQUARE, BOX, box, TOL));
    }

    /**
     * Situation: the same box with a 1.5 in margin; the robot passes without turning at a gap of 1.1 in, then 2 in.
     * Expected: 1.1 in is a violation, 2 in is safe (obstacles keep a margin like walls keep a clearance).
     */
    @Test
    public void theObstacleMarginIsKept() {
        List<Rect> box = Collections.singletonList(new Rect(40, 60, 40, 60));
        RouteSweep s = sweep(BOX, CLEAR, box, 1.5);
        assertNotNull(s.check(route(Pose2.ofDegrees(12, 30, 0), 0, 88, 30)));        // gap 1.1 in
        assertNull(s.check(route(Pose2.ofDegrees(12, 29, 0), 0, 88, 29)));           // gap 2.1 in
    }

    /**
     * Situation: a robot drives up the left wall through the left-wall FLOWER plate; a second robot drives 10 in further out.
     * Expected: the first is a violation naming an obstacle (the plate); the second stays beyond the plate's margin: safe.
     */
    @Test
    public void aFlowerPlateIsAnObstacle() {
        FieldModel field = new FieldModel();
        RouteSweep s = sweep(field.fieldRect(), CLEAR, field.hardObstacles(), AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN);
        RouteSweep.Violation v = s.check(route(Pose2.ofDegrees(9.15, 20, 90), 90, 9.15, 80));
        assertNotNull(v);
        assertTrue(v.what, v.what.startsWith("obstacle"));
        assertNull(s.check(route(Pose2.ofDegrees(20, 20, 90), 90, 20, 80)));
    }

    /**
     * Situation: a robot drives up past the HIVE frame 2.4 in away: (a) heading 90 degrees, (b) turning from 90 to 45 degrees.
     * Expected: (a) safe (2.4 in beats the 1.5 in margin); (b) a violation naming the obstacle; the referee agrees.
     */
    @Test
    public void turningPastTheRealHiveFrameSwingsACornerIntoItsMargin() {
        FieldModel field = new FieldModel();
        double margin = AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN;
        List<Rect> hive = Collections.singletonList(field.hiveFrame());
        RouteSweep s = sweep(field.fieldRect(), CLEAR, hive, margin);
        // The square's right side (HALF from its center) is 2.4 in from the frame.
        double x = field.hiveFrame().minX - 2.4 - HALF;
        Pose2 start = Pose2.ofDegrees(x, 30, 90);
        assertNull(s.check(route(start, 90, x, 110)));
        RouteSweep.Violation v = s.check(route(start, 45, x, 110));
        assertNotNull(v);
        assertTrue(v.what, v.what.startsWith("obstacle 0"));
        // The referee shrinks boxes by its tolerance, so give it a box grown by the margin.
        Rect grown = field.hiveFrame().inflate(margin);
        assertNotNull(BruteForceFootprint.firstClip(route(start, 45, x, 110), SQUARE, field.fieldRect(),
                Collections.singletonList(grown), TOL));
        assertNull(BruteForceFootprint.firstClip(route(start, 90, x, 110), SQUARE, field.fieldRect(),
                Collections.singletonList(grown), TOL));
    }

    /**
     * Situation: a tiny 2 x 2 in robot, a coarse look (every 5 in) and a 0.1 in thick wall that falls between two samples.
     * Expected: the check still finds it; a thin wall off the path is not reported.
     */
    @Test
    public void aThinObstacleCannotSlipBetweenSamples() {
        RouteSweep.Settings coarse = RouteSweep.Settings.fromConstants();
        coarse.stepIn = 5.0;
        coarse.stepDeg = 45.0;
        Rect thin = new Rect(52.0, 52.1, 0, 100);
        RouteSweep s = new RouteSweep(BOX, 0.0, Collections.singletonList(thin), 0.0, RobotShape.centered(2.0, 2.0), coarse);
        HeadingProfile p = route(Pose2.ofDegrees(10, 50, 0), 0, 90, 50);
        RouteSweep.Violation v = s.check(p);
        assertNotNull("must catch a 0.1 in wall between samples", v);
        assertTrue(v.what, v.what.startsWith("obstacle 0"));
        // A 0.1 in thick wall off the robot's path (it ends at y = 40) is no problem.
        RouteSweep elsewhere = new RouteSweep(BOX, 0.0, Collections.singletonList(new Rect(52.0, 52.1, 0, 40)), 0.0,
                RobotShape.centered(2.0, 2.0), coarse);
        assertNull(elsewhere.check(p));
    }

    /**
     * Situation: a route that sinks into the wall.
     * Expected: the violation has the distance along the route, a pose, the wall name and gap numbers.
     */
    @Test
    public void aViolationSaysWhereAndWhat() {
        RouteSweep.Violation v = plain().check(route(Pose2.ofDegrees(20, 20, -90), -90, 60, 20, 60, 5));
        assertNotNull(v);
        assertTrue(v.distanceIn > 0.0);
        assertNotNull(v.pose);
        assertTrue(v.what.startsWith("wall"));
        assertTrue(v.gapIn < v.requiredIn);
        assertTrue(v.toString().contains(v.what));
    }

    // ---------------------------------------------------------------- the signed gap

    /**
     * Situation: gaps between a square and a box at known poses, worked out by hand.
     * Expected: 4 in apart: 4; touching: 0; overlapping by 3 in: -3; turned 45 degrees and 4 in away: still 4.
     */
    @Test
    public void theGapIsPositiveApartZeroTouchingAndNegativeOverlapping() {
        Rect box = new Rect(20, 40, 0, 20);
        assertEquals(4.0, RouteSweep.gapToRect(Footprint.of(Pose2.ofDegrees(20 - 4 - HALF, 10, 0), SQUARE), box), EPS);
        assertEquals(0.0, RouteSweep.gapToRect(Footprint.of(Pose2.ofDegrees(20 - HALF, 10, 0), SQUARE), box), EPS);
        assertEquals(-3.0, RouteSweep.gapToRect(Footprint.of(Pose2.ofDegrees(20 - HALF + 3, 10, 0), SQUARE), box), EPS);
        // Turned 45 degrees, a corner points at the box.
        double reach = HALF * Math.sqrt(2.0);
        double gap = RouteSweep.gapToRect(Footprint.of(Pose2.ofDegrees(20 - reach - 4, 10, 45), SQUARE), box);
        assertEquals(4.0, gap, 1e-9);
    }

    // ---------------------------------------------------------------- agreement with the slow referee

    /**
     * Situation: 400 random routes (1 to 3 waypoints, random final heading) on a 100 in field with two boxes, no margins.
     * Expected: SAFE = the referee finds no clip; UNSAFE with a gap worse than -0.2 in = it finds one. Both occur often.
     */
    @Test
    public void agreesWithTheSlowRefereeOnRandomRoutes() {
        List<Rect> boxes = Arrays.asList(new Rect(40, 60, 40, 60), new Rect(75, 80, 10, 30));
        RouteSweep s = sweep(BOX, 0.0, boxes, 0.0);
        Random rng = new Random(2024);
        int safe = 0;
        int unsafe = 0;
        int trials = 0;
        while (trials < 400) {
            Pose2 start = new Pose2(10 + rng.nextDouble() * 80, 10 + rng.nextDouble() * 80, (rng.nextDouble() - 0.5) * 6.0);
            // Only starts clear of everything.
            if (BruteForceFootprint.wallPoke(start, SQUARE, BOX) > 0.0) {
                continue;
            }
            boolean startClear = true;
            for (Rect b : boxes) {
                if (BruteForceFootprint.overlaps(start, SQUARE, b, 0.0)) {
                    startClear = false;
                }
            }
            if (!startClear) {
                continue;
            }
            trials++;
            List<double[]> wps = new ArrayList<double[]>();
            int n = 1 + rng.nextInt(3);
            for (int i = 0; i < n; i++) {
                wps.add(new double[]{10 + rng.nextDouble() * 80, 10 + rng.nextDouble() * 80});
            }
            HeadingProfile p = HeadingProfile.build(start, wps, (rng.nextDouble() - 0.5) * 6.0);
            RouteSweep.Violation v = s.check(p);
            String clip = BruteForceFootprint.firstClip(p, SQUARE, BOX, boxes, TOL);
            if (v == null) {
                safe++;
                assertNull("the check let a clip through: " + clip, clip);
            } else {
                unsafe++;
                if (v.gapIn < -0.2) {
                    assertNotNull("the check reported a clip the referee cannot see: " + v, BruteForceFootprint.firstClip(
                            p, SQUARE, BOX, boxes, TOL / 2.0));
                }
            }
        }
        assertTrue("safe routes " + safe, safe > 20);
        assertTrue("unsafe routes " + unsafe, unsafe > 20);
    }
}
