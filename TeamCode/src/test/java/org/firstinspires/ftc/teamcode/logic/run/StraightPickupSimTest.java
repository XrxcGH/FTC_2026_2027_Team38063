package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FirstTip;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.StartShortcuts;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StraightPickup;

/**
 * The GARDEN pick-up on the simulated robot (bug from the robot: the robot slid sideways into the POLLEN and knocked them away).
 * Near the POLLEN row the robot may only drive straight along its heading, with the intake on while it drives in; it lines up first.
 */
public class StraightPickupSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double SIZE = FieldGeometry.SIZE_IN;
    /** The zone near the POLLEN: a front edge this close to the audience wall (in) is within 1 in of the POLLEN tops. */
    private static final double NEAR_WALL_IN = FieldGeometry.POLLEN_DIAMETER_IN + 1.0;
    /** The x range (in) of the GARDEN POLLEN row, RED frame. */
    private static final double ROW_MIN_X = FieldGeometry.RED_GARDEN_POLLEN_X_IN[0] - FieldGeometry.POLLEN_DIAMETER_IN / 2.0;
    private static final double ROW_MAX_X = FieldGeometry.RED_GARDEN_POLLEN_X_IN[FieldGeometry.RED_GARDEN_POLLEN_X_IN.length - 1]
            + FieldGeometry.POLLEN_DIAMETER_IN / 2.0;
    /** Near the row: sideways speed (in/s) and turn rate (deg/s) that count as "only straight". */
    private static final double MAX_SIDEWAYS_IN_S = 0.5;
    private static final double MAX_TURN_DEG_S = 3.0;
    /** Near the row: the robot's heading stays within this (deg) of the pick-up heading. */
    private static final double MAX_HEADING_OFF_DEG = 2.0;
    /** Faster than this toward the wall (in/s) counts as driving in. */
    private static final double MOVING_IN_S = 0.5;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    private static boolean hasError(AutoRoute route) {
        for (Issue i : RouteValidator.check(route)) {
            if (i.isError()) {
                return true;
            }
        }
        return false;
    }

    private static boolean hasGardenIntake(AutoRoute r) {
        for (Step s : r.steps()) {
            if (s instanceof Step.Intake && ((Step.Intake) s).source() == IntakeSource.GARDEN) {
                return true;
            }
        }
        return false;
    }

    /** Every route with a GARDEN pick-up, both alliances: the catalog and the GARDEN start shortcut from its standard starts. */
    private static List<AutoRoute> gardenRoutes() {
        List<AutoRoute> red = new ArrayList<AutoRoute>();
        List<AutoRoute> all = new ArrayList<AutoRoute>(RouteCatalog.all());
        // the GARDEN routes dropped from the menu on 2026-12-16 (it has none left), kept as test routes
        all.add(RemovedRoutes.gardenCarryPark());
        all.add(RemovedRoutes.rearBank());
        all.add(RemovedRoutes.gardenTopUpPark());
        for (AutoRoute r : all) {
            if (hasGardenIntake(r)) {
                red.add(r);
            }
        }
        for (StartShortcuts.Shortcut s : StartShortcuts.all()) {
            for (Pose2 start : s.standardStarts) {
                AutoRoute r = s.template.build(start);
                if (hasGardenIntake(r)) {
                    red.add(r);
                }
            }
        }
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute r : red) {
            for (Alliance a : Alliance.values()) {
                out.add(r.forAlliance(a));
            }
        }
        return out;
    }

    private static String name(AutoRoute r) {
        return r.id() + "/" + r.alliance();
    }

    /** The lowest point (in, RED frame y) of the front edge over the POLLEN row's x range; infinity if the edge is not over the row. */
    private static double frontEdgeHeightOverRow(Pose2 own, Alliance a) {
        Pose2 p = a.toRed(own, SIZE);
        double x0 = p.fieldX(FRONT, BioBuzzConstants.Robot.LEFT_EXTENT_IN);
        double y0 = p.fieldY(FRONT, BioBuzzConstants.Robot.LEFT_EXTENT_IN);
        double x1 = p.fieldX(FRONT, -BioBuzzConstants.Robot.RIGHT_EXTENT_IN);
        double y1 = p.fieldY(FRONT, -BioBuzzConstants.Robot.RIGHT_EXTENT_IN);
        // the part of the edge whose x is over the row (t from 0 at one corner to 1 at the other)
        double tA;
        double tB;
        if (Math.abs(x1 - x0) < 1e-9) {
            if (x0 < ROW_MIN_X || x0 > ROW_MAX_X) {
                return Double.POSITIVE_INFINITY;
            }
            tA = 0.0;
            tB = 1.0;
        } else {
            double tMin = (ROW_MIN_X - x0) / (x1 - x0);
            double tMax = (ROW_MAX_X - x0) / (x1 - x0);
            tA = Math.max(0.0, Math.min(tMin, tMax));
            tB = Math.min(1.0, Math.max(tMin, tMax));
            if (tA > tB) {
                return Double.POSITIVE_INFINITY;
            }
        }
        return Math.min(y0 + tA * (y1 - y0), y0 + tB * (y1 - y0));
    }

    /** What one run did near the POLLEN row. */
    private static final class NearRow {
        int ticks;
        int drivingIn;
        double worstSidewaysInS;
        double worstTurnDegS;
        double worstHeadingOffDeg;
        double worstOffLineIn;
        int drivingInWithIntakeOff;
        String firstProblem;
    }

    /**
     * Runs the route and checks every tick: while the front edge is near the POLLEN row, the robot moves only along its heading, stays on
     * the straight line of the GARDEN pick-up, and runs the intake whenever it drives in toward the wall.
     */
    private static NearRow runAndWatch(RouteWorld w, StraightPickup pickup) {
        NearRow n = new NearRow();
        Alliance a = w.plan.route().alliance();
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            Pose2 p = w.pose();
            if (frontEdgeHeightOverRow(p, a) > NEAR_WALL_IN) {
                continue;
            }
            n.ticks++;
            double forward = w.vx * Math.cos(p.heading) + w.vy * Math.sin(p.heading);
            double sideways = Math.abs(-w.vx * Math.sin(p.heading) + w.vy * Math.cos(p.heading));
            double turn = Math.abs(Math.toDegrees(w.omega));
            double headingOff = Math.toDegrees(Angles.distance(p.heading, pickup.pickUp.heading));
            double offLine = pickup.offLineIn(p);
            n.worstSidewaysInS = Math.max(n.worstSidewaysInS, sideways);
            n.worstTurnDegS = Math.max(n.worstTurnDegS, turn);
            n.worstHeadingOffDeg = Math.max(n.worstHeadingOffDeg, headingOff);
            n.worstOffLineIn = Math.max(n.worstOffLineIn, offLine);
            boolean bad = sideways > MAX_SIDEWAYS_IN_S || turn > MAX_TURN_DEG_S || headingOff > MAX_HEADING_OFF_DEG
                    || offLine > AutoPlanning.Run.INTAKE_LINEUP_TOL_IN;
            if (forward > MOVING_IN_S) {
                n.drivingIn++;
                if (!w.lastOut.intakeOn) {
                    n.drivingInWithIntakeOff++;
                    bad = true;
                }
            }
            if (bad && n.firstProblem == null) {
                n.firstProblem = String.format("t=%.2f s at %s, phase %s: sideways %.2f in/s, turn %.1f deg/s, heading off %.1f deg, %.2f in off the line,"
                        + " forward %.2f in/s, intake %s", w.t, p, w.lastOut.status.phase, sideways, turn, headingOff, offLine, forward,
                        w.lastOut.intakeOn ? "on" : "off");
            }
        }
        return n;
    }

    /** The straight pick-up of the route's first GARDEN INTAKE (in the route's own alliance frame). */
    private static StraightPickup firstGardenPickup(RouteAnalysis plan) {
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                return StraightPickup.of((Step.Intake) info.step);
            }
        }
        throw new AssertionError("no GARDEN INTAKE in " + plan.route().id());
    }

    /**
     * Situation: every route with a GARDEN pick-up (catalog and GARDEN start shortcut), RED and BLUE, run on the simulated robot.
     * Expected: the route is legal; while any part of the front edge is within (POLLEN top + 1 in) of the audience wall over the POLLEN
     * row, the robot moves only straight along its heading, on the straight line in, and the intake is on whenever it drives in.
     */
    @Test
    public void everyGardenRouteDrivesOnlyStraightNearThePollenWithTheIntakeOnWhileDrivingIn() {
        List<AutoRoute> routes = gardenRoutes();
        assertTrue("some GARDEN routes: " + routes.size(), routes.size() >= 10);
        for (AutoRoute r : routes) {
            assertFalse(name(r) + " has no ERROR: " + RouteValidator.check(r), hasError(r));
            RouteWorld w = new RouteWorld(r.analyze());
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
            NearRow n = runAndWatch(w, firstGardenPickup(w.plan));
            assertTrue(name(r) + ": finished", w.executor.finished());
            assertTrue(name(r) + ": no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
            assertTrue(name(r) + ": it reached the POLLEN row (" + n.ticks + " ticks near it)", n.ticks > 0);
            assertTrue(name(r) + ": it drove in toward the POLLEN (" + n.drivingIn + " ticks)", n.drivingIn > 0);
            assertTrue(name(r) + ": only straight near the POLLEN, first problem " + n.firstProblem, n.firstProblem == null);
            assertTrue(name(r) + ": took POLLEN from the GARDEN", w.takenFromGarden > 0);
            assertTrue(name(r) + ": never more than 4 (G407): " + w.maxHeld, w.maxHeld <= GameRules.POLLEN_CAPACITY);
            assertEquals(name(r) + ": the runner counts what the simulation took", w.balls, w.executor.pollenHeld());
        }
    }

    /**
     * Situation: the robot ends a DRIVE sideways beside the GARDEN (slide pose, x 30) and the INTAKE comes next with no line-up DRIVE.
     * Expected: the runner lines up in front of the GARDEN first, then drives straight in with the intake on; nothing is swept sideways.
     */
    @Test
    public void anIntakeStartedFromASidewaysPoseLinesUpInFrontFirst() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = AutoRoute.builder("sideways").start(FieldGeometry.RED_HIVE_AXIS_X_IN, FRONT, -90).shootUp(4)
                    .driveConstant(30.0, 14.8, -90).intakeGarden(5.9, 1.4, 9.5, FRONT + 0.8, -90, 4).build().forAlliance(a);
            RouteWorld w = new RouteWorld(r.analyze());
            StraightPickup pickup = firstGardenPickup(w.plan);
            NearRow n = runAndWatch(w, pickup);
            String what = name(r);
            assertTrue(what + ": finished", w.executor.finished());
            int lineUp = w.phases.indexOf(RouteExecutor.Phase.INTAKE_LINE_UP);
            int in = w.phases.indexOf(RouteExecutor.Phase.INTAKE_APPROACH);
            // holds 0, so all 4 fit: at the wall it wiggles at once, it never stands (Auto.GARDEN_WIGGLE_COUNT)
            int wiggle = w.phases.indexOf(RouteExecutor.Phase.INTAKE_WIGGLE);
            int out = w.phases.indexOf(RouteExecutor.Phase.INTAKE_RETREAT);
            assertTrue(what + ": line up, drive in, wiggle, back out, in that order: " + w.phases, lineUp >= 0 && lineUp < in && in < wiggle && wiggle < out);
            assertFalse(what + ": it never stands at the GARDEN: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKING));
            assertTrue(what + ": it drove in", n.drivingIn > 0);
            assertTrue(what + ": only straight near the POLLEN, first problem " + n.firstProblem, n.firstProblem == null);
            assertEquals(what + ": took the 4 it can reach", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
            assertTrue(what + ": ends backed out at the line-up pose, at " + w.pose(), w.pose().distanceTo(pickup.lineUp) < AutoPlanning.Run.ARRIVE_POS_TOL_IN + 0.5);
        }
    }

    /** Shoots 4, drives to the GARDEN line-up pose moved by (dx, dy) in, then the GARDEN INTAKE (RED frame, facing the wall). */
    private static AutoRoute lineUpOffBy(double dx, double dy, Alliance a) {
        double lineUpY = FRONT + 0.8 + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
        return AutoRoute.builder("off_line").start(FieldGeometry.RED_HIVE_AXIS_X_IN, FRONT, -90).shootUp(4)
                .driveConstant(9.5 + dx, lineUpY + dy, -90).intakeGarden(5.9, 1.4, 9.5, FRONT + 0.8, -90, 4).build().forAlliance(a);
    }

    /** Runs the route with the robot stuck (like a wall, or a small error the drive will not fix) for the whole line-up. */
    private static RouteWorld runStuckDuringLineUp(AutoRoute r) {
        RouteWorld w = new RouteWorld(r.analyze());
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.frozen = w.lastOut != null && w.lastOut.status.phase == RouteExecutor.Phase.INTAKE_LINE_UP;
            w.tick();
        }
        return w;
    }

    /**
     * Situation (bug from the review): the line-up DRIVE ends 1.3 in beside the straight line in, or 1.3 in short of the line-up pose,
     * and the robot then cannot close that small gap (stopped counted as arrived after 0.6 s, but it was not within 1 in).
     * Expected: it still drives straight in from where it stands and takes all 4; it never drives sideways near the POLLEN.
     */
    @Test
    public void aSmallLineUpErrorTheDriveWillNotFixStillTakesThePollen() {
        double[][] offsets = {{1.3, 0.0}, {-1.3, 0.0}, {0.0, 1.3}};
        for (Alliance a : Alliance.values()) {
            for (double[] o : offsets) {
                AutoRoute r = lineUpOffBy(o[0], o[1], a);
                RouteWorld w = runStuckDuringLineUp(r);
                String what = name(r) + " off by " + o[0] + ", " + o[1];
                assertTrue(what + ": it lined up first: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_LINE_UP));
                assertTrue(what + ": no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
                assertEquals(what + ": took the 4 it can reach", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
            }
        }
    }

    /**
     * Situation: the line-up DRIVE ends 3 in beside the straight line in and the robot cannot move closer.
     * Expected: the pick-up is skipped (driving in from there would be too far off), with a PROBLEM line; nothing is taken.
     */
    @Test
    public void aBigLineUpErrorSkipsThePickUp() {
        AutoRoute r = lineUpOffBy(3.0, 0.0, Alliance.RED);
        RouteWorld w = runStuckDuringLineUp(r);
        assertEquals("nothing taken", 0, w.takenFromGarden);
        assertTrue("a PROBLEM says why: " + w.executor.failures(), w.executor.failures().toString().contains("could not line up"));
    }

    /**
     * Situation: an old-style route that slides sideways along the wall straight onto the pick-up pose, then the INTAKE.
     * Expected: the watch of these tests sees the sideways sweep over the POLLEN (so a pass above really means "only straight").
     */
    @Test
    public void theWatchCatchesARouteThatSlidesSidewaysOntoThePollen() {
        AutoRoute r = AutoRoute.builder("old_slide").start(FieldGeometry.RED_HIVE_AXIS_X_IN, FRONT, -90).shootUp(4)
                .driveConstant(9.5, FRONT + 0.8, -90).intakeGarden(5.9, 1.4, 9.5, FRONT + 0.8, -90, 4).build();
        RouteWorld w = new RouteWorld(r.analyze());
        NearRow n = runAndWatch(w, firstGardenPickup(w.plan));
        assertTrue("the sideways slide onto the POLLEN is seen", n.firstProblem != null);
        assertTrue("it was sideways: " + n.worstSidewaysInS + " in/s", n.worstSidewaysInS > MAX_SIDEWAYS_IN_S);
    }

    /**
     * Situation: the robot shoots 3 (holds 1) and the route asks for all 4 GARDEN POLLEN (the checker flags it; the runner is the last net).
     * The intake is on during the straight drive in too.
     * Expected: the GARDEN gives 4 (the wedges reach the corner one), so the G407 clock (from when the wedge tips reach the POLLEN)
     * stops the intake early: the robot takes the 3 that fit, the intake is off before a 5th could come in, and it never holds more
     * than 4.
     */
    @Test
    public void holdingOneItTakesTheThreeThatFitEvenWithTheIntakeOnDuringTheDriveIn() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = AutoRoute.builder("hold_one").start(FieldGeometry.RED_HIVE_AXIS_X_IN, FRONT, -90).shootUp(3)
                    .driveConstant(9.5, FRONT + 0.8 + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, -90)
                    .intakeGarden(5.9, 1.4, 9.5, FRONT + 0.8, -90, 4).build().forAlliance(a);
            RouteWorld w = new RouteWorld(r.analyze());
            double intakeOnSec = 0.0;
            boolean onDuringDriveIn = false;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                if (w.lastOut.intakeOn) {
                    intakeOnSec += RouteWorld.DT;
                    onDuringDriveIn |= w.lastOut.status.phase == RouteExecutor.Phase.INTAKE_APPROACH;
                }
            }
            String what = name(r);
            assertEquals(what + ": the volley fired 3", 3, w.shotsFired);
            assertTrue(what + ": the intake was on during the drive in", onDuringDriveIn);
            assertTrue(what + ": the intake ran: " + intakeOnSec, intakeOnSec > 0.0);
            assertEquals(what + ": took the 3 that fit", 3, w.takenFromGarden);
            assertTrue(what + ": never more than 4 held: " + w.maxHeld, w.maxHeld <= GameRules.POLLEN_CAPACITY);
            assertTrue(what + ": the intake went off before a 5th could come in: " + w.intakeOnWhenFullSec,
                    w.intakeOnWhenFullSec < w.gardenSecPerPollen);
            assertEquals(what + ": the runner counts 1 + 3 (it errs on the full side)", GameRules.POLLEN_CAPACITY, w.executor.pollenHeld());
        }
    }

    /**
     * Situation: the line-up stops 1.3 in beside the line in, toward the field (more than INTAKE_LINEUP_TOL_IN, within the drive-in
     * limit), RED x 9.3 like the routes. Expected: the drive in goes back onto the planned line before the wedge tips reach the POLLEN,
     * so the wall-side tip stays outboard of the corner POLLEN's center (it would pin that POLLEN on the wall 1.3 in farther in).
     */
    @Test
    public void aLineUpThatStopsBesideTheLineStillDrivesInOnThePlannedLine() {
        double x = 9.3;
        double pickUpY = FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN;
        double lineUpY = pickUpY + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
        AutoRoute r = AutoRoute.builder("beside").start(FieldGeometry.RED_HIVE_AXIS_X_IN, FRONT, -90).shootUp(4)
                .driveConstant(x + 1.3, lineUpY, -90).intakeGarden(5.735, 1.4, x, pickUpY, -90, 4).build();
        RouteWorld w = new RouteWorld(r.analyze());
        while (w.t < LIMIT && w.executor.phase() != RouteExecutor.Phase.INTAKE_LINE_UP) {
            w.tick();
        }
        assertEquals("test premise: it lines up first", RouteExecutor.Phase.INTAKE_LINE_UP, w.executor.phase());
        w.frozen = true;        // stays 1.3 in beside the line until the drive in starts
        while (w.t < LIMIT && w.executor.phase() == RouteExecutor.Phase.INTAKE_LINE_UP) {
            w.tick();
        }
        assertEquals("it drives in from there", RouteExecutor.Phase.INTAKE_APPROACH, w.executor.phase());
        w.frozen = false;
        double xAtPollen = Double.NaN;
        while (w.t < LIMIT && Double.isNaN(xAtPollen)) {
            w.tick();
            if (w.pose().y - FRONT <= FieldGeometry.POLLEN_DIAMETER_IN) {
                xAtPollen = w.pose().x;
            }
        }
        double wallTipX = xAtPollen - BioBuzzConstants.Robot.WEDGE_OUTER_SIDE_IN;
        assertTrue("wall-side wedge tip at x " + wallTipX + " is outboard of the corner POLLEN (x " + FieldGeometry.RED_GARDEN_POLLEN_X_IN[0] + ")",
                wallTipX < FieldGeometry.RED_GARDEN_POLLEN_X_IN[0]);
        w.runUntilFinished(LIMIT + 1.0);
        assertEquals("took all 4", 4, w.takenFromGarden);
    }

    /**
     * Situation: a GARDEN route's plan.
     * Expected: the INTAKE ends at the line-up pose, 7 in behind the pick-up pose along its heading, and its time includes the straight
     * drive in and the back-out; the validator sweeps both (a back-out through a wall would be an ERROR).
     */
    @Test
    public void thePlanEndsTheGardenIntakeBackedOutAtTheLineUpPose() {
        AutoRoute r = RemovedRoutes.gardenCarryPark();
        RouteAnalysis plan = r.analyze();
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            if (!(info.step instanceof Step.Intake)) {
                continue;
            }
            Step.Intake in = (Step.Intake) info.step;
            StraightPickup sp = info.straightPickup;
            assertTrue("a GARDEN INTAKE has a straight pick-up", sp != null);
            assertEquals("the route drove to the line-up pose: no move of its own", null, info.approach);
            assertEquals(BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, sp.lineUp.distanceTo(in.robotPose()), 1e-9);
            assertEquals("backed off along the heading (facing the wall: up the field)", in.robotPose().y + sp.standoffIn, sp.lineUp.y, 1e-9);
            assertEquals(in.robotPose().x, sp.lineUp.x, 1e-9);
            assertTrue("the step ends at the line-up pose", info.to.distanceTo(sp.lineUp) < 1e-9);
            assertTrue("the time counts the drive in, the dwell and the back-out", info.durationSec > in.dwellSec() + 1.0);
            assertEquals(info.durationSec, info.pickupSec, 1e-9);
        }
    }
}
