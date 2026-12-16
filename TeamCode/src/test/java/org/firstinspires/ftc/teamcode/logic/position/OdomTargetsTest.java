package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/**
 * {@link OdomTargets}: field targets turned into the odometry frame. The math must match {@link FieldPoseEstimator#toOdom}; a route is
 * handed out as the SAME list while it is unchanged (the drive restarts a route on a new list) and T moved less than the limits.
 */
public class OdomTargetsTest {
    private static final double LIMIT_IN = AutoAimSettings.Positioning.ROUTE_REBUILD_SHIFT_IN;
    private static final double LIMIT_DEG = AutoAimSettings.Positioning.ROUTE_REBUILD_SHIFT_DEG;
    private static final double TARGET_IN = AutoAimSettings.Positioning.TARGET_REBUILD_SHIFT_IN;
    private static final double TARGET_DEG = AutoAimSettings.Positioning.TARGET_REBUILD_SHIFT_DEG;

    /** A FOLLOW command through {@code route} to {@code end}. */
    private static AutoShootController.Outputs follow(List<double[]> route, Pose2 end) {
        AutoShootController.Outputs o = new AutoShootController.Outputs();
        o.driveMode = AutoShootController.DriveMode.FOLLOW;
        o.waypoints = route;
        o.holdPose = end;
        o.turnHoldIn = 5.0;
        o.turnSettleIn = 7.0;
        return o;
    }

    /** A HOLD command at {@code p}. */
    private static AutoShootController.Outputs hold(Pose2 p) {
        AutoShootController.Outputs o = new AutoShootController.Outputs();
        o.driveMode = AutoShootController.DriveMode.HOLD;
        o.holdPose = p;
        return o;
    }

    /** field = R(theta) * odom + t (the TeleOp park and FLOWER assists use it with a frozen T). */
    private static Pose2 toField(Pose2 odom, double[] t) {
        return OdomTargets.toField(odom, t);
    }

    /**
     * Situation: estimators seeded with random start poses (so random corrections T), random field poses.
     * Expected: OdomTargets.toOdom equals the estimator's own toOdom, and turning back gives the field pose.
     */
    @Test
    public void theMathMatchesTheEstimatorAndTurnsBack() {
        Random rng = new Random(3);
        for (int k = 0; k < 200; k++) {
            FieldPoseEstimator est = new FieldPoseEstimator(new FieldModel(), null, FieldPoseEstimator.Config.fromConstants());
            Pose2 odom = new Pose2(rng.nextDouble() * 100 - 50, rng.nextDouble() * 100 - 50, rng.nextDouble() * 7 - 3.5);
            Pose2 start = new Pose2(rng.nextDouble() * 144, rng.nextDouble() * 144, rng.nextDouble() * 7 - 3.5);
            est.seedStart(start, odom);
            double[] t = est.correction();
            Pose2 f = new Pose2(rng.nextDouble() * 144, rng.nextDouble() * 144, rng.nextDouble() * 7 - 3.5);
            Pose2 a = OdomTargets.toOdom(f, t);
            Pose2 b = est.toOdom(f);
            assertEquals(b.x, a.x, 1e-9);
            assertEquals(b.y, a.y, 1e-9);
            assertEquals(0.0, Angles.distance(b.heading, a.heading), 1e-9);
            Pose2 back = toField(a, t);
            assertEquals(f.x, back.x, 1e-9);
            assertEquals(f.y, back.y, 1e-9);
            assertEquals(0.0, Angles.distance(f.heading, back.heading), 1e-9);
            // turning the seeded odometry pose into the field gives the start pose (what the TeleOp park and FLOWER assists do with a frozen T)
            Pose2 seeded = OdomTargets.toField(odom, t);
            assertEquals(start.x, seeded.x, 1e-9);
            assertEquals(start.y, seeded.y, 1e-9);
            assertEquals(0.0, Angles.distance(start.heading, seeded.heading), 1e-9);
            // the start pose maps onto the odometry pose it was seeded at
            Pose2 s = OdomTargets.toOdom(start, t);
            assertEquals(odom.x, s.x, 1e-9);
            assertEquals(odom.y, s.y, 1e-9);
        }
    }

    /**
     * Situation: a route converted; the same list again with T moved a little (under all limits); then the END moved past the target
     * limit but no point past the route limit; then past the route limit; then a turn.
     * Expected: the same list while under all limits; an END drift gives a NEW odometry list (the drive restarts toward the right
     * end) without asking the owner to re-plan; past the route limit the owner is asked to re-plan.
     */
    @Test
    public void aRouteIsKeptUntilTheCorrectionMovesPastTheLimits() {
        OdomTargets ot = new OdomTargets(3.0, 3.0, 0.75, 1.0);
        List<double[]> route = new ArrayList<double[]>(Arrays.asList(new double[]{40.0, 30.0}, new double[]{60.0, 50.0}));
        Pose2 end = Pose2.ofDegrees(60.0, 50.0, 90.0);
        double[] t0 = {10.0, -5.0, Math.toRadians(30.0)};

        AutoShootController.Outputs a = ot.convert(follow(route, end), t0);
        assertTrue(ot.changed());
        assertEquals(AutoShootController.DriveMode.FOLLOW, a.driveMode);
        assertEquals(2, a.waypoints.size());
        assertEquals(5.0, a.turnHoldIn, 0.0);
        assertEquals(7.0, a.turnSettleIn, 0.0);
        Pose2 w1 = toField(new Pose2(a.waypoints.get(1)[0], a.waypoints.get(1)[1], 0.0), t0);
        assertEquals(60.0, w1.x, 1e-9);
        assertEquals(50.0, w1.y, 1e-9);
        assertEquals(0.0, Angles.distance(toField(a.holdPose, t0).heading, end.heading), 1e-9);

        // Under all limits: same list, not changed, not shifted.
        double[] small = {t0[0] + 0.5, t0[1], t0[2] + Math.toRadians(0.1)};
        AutoShootController.Outputs b = ot.convert(follow(route, end), small);
        assertSame(a.waypoints, b.waypoints);
        assertFalse(ot.changed());
        assertFalse(ot.routeShifted(small));

        // END moved 2 in (past 0.75, under 3): no re-plan, but the same field route gets a fresh odometry copy ending on the spot.
        double[] endMoved = {t0[0] + 2.0, t0[1], t0[2]};
        assertFalse(ot.routeShifted(endMoved));
        AutoShootController.Outputs c = ot.convert(follow(route, end), endMoved);
        assertTrue(ot.changed());
        assertNotSame(a.waypoints, c.waypoints);
        Pose2 e = toField(c.holdPose, endMoved);
        assertEquals(60.0, e.x, 1e-9);
        assertEquals(50.0, e.y, 1e-9);

        // Past the route limit since the last conversion: the owner should plan again.
        double[] moved = {endMoved[0] + 3.5, endMoved[1], endMoved[2]};
        assertTrue(ot.routeShifted(moved));

        // A new route list (a new plan) is converted at once, even with the same T.
        List<double[]> other = new ArrayList<double[]>(route);
        AutoShootController.Outputs d = ot.convert(follow(other, end), endMoved);
        assertNotSame(c.waypoints, d.waypoints);
        assertTrue(ot.changed());
    }

    /**
     * Situation: T turns about the route's own end point (so the end does not move), the route has a far point.
     * Expected: a re-plan past the 3 deg route limit, none under it; the END did not move, so no fresh copy either.
     */
    @Test
    public void aTurnAloneCountsAsAShift() {
        OdomTargets ot = new OdomTargets(3.0, 3.0, 0.75, 1.0);
        List<double[]> route = new ArrayList<double[]>();
        route.add(new double[]{0.0, 0.0});
        ot.convert(follow(route, new Pose2(0.0, 0.0, 0.0)), new double[]{0.0, 0.0, 0.0});
        assertTrue(ot.routeShifted(new double[]{0.0, 0.0, Math.toRadians(3.5)}));
        double[] small = {0.0, 0.0, Math.toRadians(2.5)};
        assertFalse(ot.routeShifted(small));
        ot.convert(follow(route, new Pose2(0.0, 0.0, 0.0)), small);
        assertFalse(ot.changed());
    }

    /**
     * Situation: a HOLD at the same numbers (a new Pose2 object each loop), then T jitters a little, then moves past the limit;
     * then a hold at a different pose.
     * Expected: the same odometry target while under the limit (no re-issue in the drive), a new one past it or for a new pose.
     */
    @Test
    public void aHoldIsKeptUntilTheCorrectionMovesPastTheLimit() {
        OdomTargets ot = OdomTargets.fromConstants();
        double[] t0 = {3.0, 4.0, 0.2};
        AutoShootController.Outputs a = ot.convert(hold(new Pose2(50.0, 40.0, 1.0)), t0);
        assertTrue(ot.changed());
        AutoShootController.Outputs b = ot.convert(hold(new Pose2(50.0, 40.0, 1.0)), new double[]{3.2, 4.1, 0.205});
        assertFalse(ot.changed());
        assertSame(a.holdPose, b.holdPose);
        assertFalse("a hold is not a route", ot.routeShifted(new double[]{30.0, 30.0, 1.0}));
        // Moved 2x the target limit (still under the route limit): a hold is converted again, so the robot is never left short of it.
        AutoShootController.Outputs mid = ot.convert(hold(new Pose2(50.0, 40.0, 1.0)), new double[]{3.0 + 2.0 * TARGET_IN, 4.0, 0.2});
        assertTrue(ot.changed());
        assertNotSame(a.holdPose, mid.holdPose);
        AutoShootController.Outputs c = ot.convert(hold(new Pose2(50.0, 40.0, 1.0)), new double[]{3.0 + 1.2 * LIMIT_IN, 4.0, 0.2});
        assertTrue(ot.changed());
        assertNotSame(a.holdPose, c.holdPose);
        AutoShootController.Outputs d = ot.convert(hold(new Pose2(51.0, 40.0, 1.0)), new double[]{3.0 + 1.2 * LIMIT_IN, 4.0, 0.2});
        assertTrue(ot.changed());
        assertEquals(c.holdPose.x + Math.cos(0.2), d.holdPose.x, 1e-9);
    }

    /**
     * Situation: a "stay here" HOLD (holdInPlace, where the camera aligned the robot) and T moves a long way.
     * Expected: the same odometry target (the robot is not pulled off the spot the camera chose); a normal hold moves.
     */
    @Test
    public void aStayHereHoldIsNeverMovedByTheCorrection() {
        OdomTargets ot = OdomTargets.fromConstants();
        double[] t0 = {3.0, 4.0, 0.2};
        AutoShootController.Outputs in = hold(new Pose2(50.0, 40.0, 1.0));
        in.holdInPlace = true;
        AutoShootController.Outputs a = ot.convert(in, t0);
        AutoShootController.Outputs again = hold(new Pose2(50.0, 40.0, 1.0));
        again.holdInPlace = true;
        AutoShootController.Outputs b = ot.convert(again, new double[]{3.0 + 5.0 * LIMIT_IN, 4.0, 0.2 + Math.toRadians(5.0)});
        assertFalse(ot.changed());
        assertSame(a.holdPose, b.holdPose);
        AutoShootController.Outputs planned = ot.convert(hold(new Pose2(50.0, 40.0, 1.0)), new double[]{3.0 + 5.0 * LIMIT_IN, 4.0, 0.2});
        assertTrue(ot.changed());
        assertNotSame(a.holdPose, planned.holdPose);
    }

    /**
     * Situation: ROBOT (camera steering) and MANUAL commands.
     * Expected: robot-centric power passes through untouched; no target, nothing changed; reset forgets a kept route.
     */
    @Test
    public void robotAndManualPassThroughAndResetForgets() {
        OdomTargets ot = OdomTargets.fromConstants();
        AutoShootController.Outputs r = new AutoShootController.Outputs();
        r.driveMode = AutoShootController.DriveMode.ROBOT;
        r.cmdForward = 0.3;
        r.cmdStrafe = -0.2;
        r.cmdTurn = 0.1;
        AutoShootController.Outputs o = ot.convert(r, new double[]{5.0, 5.0, 1.0});
        assertEquals(AutoShootController.DriveMode.ROBOT, o.driveMode);
        assertEquals(0.3, o.cmdForward, 0.0);
        assertEquals(-0.2, o.cmdStrafe, 0.0);
        assertEquals(0.1, o.cmdTurn, 0.0);
        assertNull(o.holdPose);
        assertFalse(ot.changed());
        assertEquals(AutoShootController.DriveMode.MANUAL, ot.convert(new AutoShootController.Outputs(), new double[]{0, 0, 0}).driveMode);

        List<double[]> route = new ArrayList<double[]>();
        route.add(new double[]{10.0, 10.0});
        ot.convert(follow(route, new Pose2(10.0, 10.0, 0.0)), new double[]{0, 0, 0});
        assertTrue(ot.routeShifted(new double[]{50.0, 0.0, 0.0}));
        ot.reset();
        assertFalse(ot.routeShifted(new double[]{50.0, 0.0, 0.0}));
    }

    /**
     * Situation: the shipped limits.
     * Expected: the route limit is Positioning.ROUTE_REBUILD_SHIFT_IN; the END refresh happens past TARGET_REBUILD_SHIFT_IN; both
     * target limits are under the arrive and align tolerances (else the robot could stop short of its spot).
     */
    @Test
    public void limitsComeFromTheConstants() {
        OdomTargets ot = OdomTargets.fromConstants();
        List<double[]> route = new ArrayList<double[]>();
        route.add(new double[]{0.0, 0.0});
        ot.convert(follow(route, new Pose2(0.0, 0.0, 0.0)), new double[]{0, 0, 0});
        assertFalse(ot.routeShifted(new double[]{LIMIT_IN - 0.01, 0, 0}));
        assertTrue(ot.routeShifted(new double[]{LIMIT_IN + 0.01, 0, 0}));
        ot.convert(follow(route, new Pose2(0.0, 0.0, 0.0)), new double[]{TARGET_IN - 0.01, 0, 0});
        assertFalse(ot.changed());
        ot.convert(follow(route, new Pose2(0.0, 0.0, 0.0)), new double[]{TARGET_IN + 0.01, 0, 0});
        assertTrue(ot.changed());
        assertTrue(TARGET_IN < AutoAimSettings.Park.ARRIVE_IN && TARGET_IN < AutoAimSettings.AutoShoot.ALIGN_POS_TOL_IN);
        assertTrue(TARGET_DEG < AutoAimSettings.AutoShoot.ALIGN_HEADING_TOL_DEG);
    }
}
