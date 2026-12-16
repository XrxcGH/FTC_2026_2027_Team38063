package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.StartShortcuts;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StraightPickup;

/**
 * The GARDEN pick-up of all 4 on the simulated robot (the runner the robot uses): it drives in with the intake on, and as soon as it
 * reaches the wall (the pick-up pose, or stopped short pushing on the wall) it backs up 6 in at once, drives in again until the wall,
 * then backs out. It never stands still at the GARDEN and never goes deeper than the pick-up pose.
 */
public class GardenWiggleSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    private final int shippedCount = BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT;
    private final double shippedDwell = BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC;

    @After
    public void restore() {
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = shippedCount;
        BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC = shippedDwell;
        PoseStore.clear();
    }

    private static RouteAnalysis.StepInfo firstGarden(RouteAnalysis plan) {
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                return info;
            }
        }
        throw new AssertionError("no GARDEN INTAKE in " + plan.route().id());
    }

    /** What one run did at the GARDEN, measured along the straight line in (in: 0 = line-up pose, 7 = pick-up pose). */
    private static final class Watch {
        double deepestOnDriveIn = Double.NEGATIVE_INFINITY;
        double deepestInWiggle = Double.NEGATIVE_INFINITY;
        double shallowestInWiggle = Double.POSITIVE_INFINITY;
        double deepestAfterBackUp = Double.NEGATIVE_INFINITY;
        int wiggleTicks;
        int wiggleTicksIntakeOff;
        double wiggleStartSec = Double.NaN;
        double retreatStartSec = Double.NaN;
        /** First tick the robot touched {@code RouteWorld.wallMinY} on the drive in, and in the wiggle after backing up (s). */
        double driveInWallSec = Double.NaN;
        double wiggleWallSec = Double.NaN;
    }

    private static Watch run(RouteWorld w, StraightPickup line) {
        Watch n = new Watch();
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            RouteExecutor.Phase phase = w.lastOut.status.phase;
            double along = line.alongIn(w.pose());
            boolean onWall = w.pose().y <= w.wallMinY + 1e-9;
            if (phase == RouteExecutor.Phase.INTAKE_APPROACH) {
                n.deepestOnDriveIn = Math.max(n.deepestOnDriveIn, along);
                if (onWall && Double.isNaN(n.driveInWallSec)) {
                    n.driveInWallSec = w.t;
                }
            }
            if (phase == RouteExecutor.Phase.INTAKE_WIGGLE) {
                if (Double.isNaN(n.wiggleStartSec)) {
                    n.wiggleStartSec = w.t;
                }
                n.wiggleTicks++;
                if (!w.lastOut.intakeOn) {
                    n.wiggleTicksIntakeOff++;
                }
                n.deepestInWiggle = Math.max(n.deepestInWiggle, along);
                n.shallowestInWiggle = Math.min(n.shallowestInWiggle, along);
                if (n.shallowestInWiggle < n.deepestOnDriveIn - 1.0) {
                    // backed up more than 1 in: from here on it drives in again
                    n.deepestAfterBackUp = Math.max(n.deepestAfterBackUp, along);
                    if (onWall && Double.isNaN(n.wiggleWallSec)) {
                        n.wiggleWallSec = w.t;
                    }
                }
            }
            if (phase == RouteExecutor.Phase.INTAKE_RETREAT && Double.isNaN(n.retreatStartSec)) {
                n.retreatStartSec = w.t;
            }
        }
        return n;
    }

    /**
     * Situation: route 5 (shoot 4, GARDEN 4, park), RED and BLUE, on the simulated robot.
     * Expected: drive in, wiggle, back out, in that order, and NO standing phase at the GARDEN. In the wiggle the robot backs up close
     * to the 6 in asked (the loose 4 in arrival must not end the leg early), drives in again to the pick-up pose (never deeper, 0.25 in
     * for the simulated overshoot), with the intake on the whole time; the back-out starts as soon as the wiggle ends. It takes all 4,
     * finishes with no problem, and the wiggle is not longer than the plan says.
     */
    @Test
    public void route5BacksUpSixInchesAtTheWallWithNoStandingPhase() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RouteCatalog.byId(SelfTipRoutes.GARDEN_CARRY_PARK).forAlliance(a);
            RouteWorld w = new RouteWorld(r.analyze());
            RouteAnalysis.StepInfo g = firstGarden(w.plan);
            StraightPickup line = g.straightPickup;
            Watch n = run(w, line);
            String what = r.id() + "/" + a;
            assertTrue(what + ": finished", w.executor.finished());
            assertTrue(what + ": no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
            int in = w.phases.indexOf(RouteExecutor.Phase.INTAKE_APPROACH);
            int wiggle = w.phases.indexOf(RouteExecutor.Phase.INTAKE_WIGGLE);
            int out = w.phases.indexOf(RouteExecutor.Phase.INTAKE_RETREAT);
            assertTrue(what + ": drive in, wiggle, back out: " + w.phases, in >= 0 && in < wiggle && wiggle < out);
            assertFalse(what + ": no standing phase: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKING));
            assertEquals(what + ": one wiggle phase", 1, countOf(w, RouteExecutor.Phase.INTAKE_WIGGLE));
            assertTrue(what + ": the drive in reached the pick-up pose: " + n.deepestOnDriveIn, n.deepestOnDriveIn > line.standoffIn - 0.75);
            double backed = n.deepestOnDriveIn - n.shallowestInWiggle;
            double asked = BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN;
            assertTrue(what + ": backed up close to the " + asked + " in asked: " + backed, backed >= asked - 1.1);
            assertTrue(what + ": not much more than the " + asked + " in asked: " + backed, backed <= asked + 0.6);
            assertTrue(what + ": never behind the line-up pose: " + n.shallowestInWiggle, n.shallowestInWiggle >= -0.25);
            assertTrue(what + ": drove in again to the wall: " + n.deepestAfterBackUp, n.deepestAfterBackUp > line.standoffIn - 0.75);
            assertTrue(what + ": never deeper than the pick-up pose: " + n.deepestInWiggle, n.deepestInWiggle <= line.standoffIn + 0.25);
            assertEquals(what + ": the intake is on during the whole wiggle", 0, n.wiggleTicksIntakeOff);
            assertEquals(what + ": took the 4 it can reach", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
            assertEquals(what + ": the runner counts what the simulation took", w.balls, w.executor.pollenHeld());
            // the wiggle legs and the waits at the wall (one before each back-up)
            double planned = w.plan.timing().gardenWiggleSeconds(line, g.pollenBefore > 0) + w.plan.timing().gardenWallPauseSeconds(line);
            double actual = n.retreatStartSec - n.wiggleStartSec;
            // the plan counts a settle after each leg, so it is never shorter than the wiggle the robot drives
            assertTrue(what + ": the wiggle took " + actual + " s, the plan " + planned + " s", actual > 1.0 && actual <= planned + 2 * RouteWorld.DT);
        }
    }

    /**
     * Situation: route 5 (RED), but the robot is stopped 1 in short of the pick-up pose (like the wall or POLLEN it pushes on): farther
     * than the 0.5 in "at the wall" distance, inside the 4 in loose one.
     * Expected: each drive in ends Auto.GARDEN_WALL_STALL_SEC (0.2 s) after the robot hits the wall, not 0.6 s (the loose rule):
     * it backs up at once. No problem, all 4 taken, no standing phase.
     */
    @Test
    public void aDriveInEndsSoonAfterItHitsTheWall() {
        AutoRoute r = RouteCatalog.byId(SelfTipRoutes.GARDEN_CARRY_PARK);
        RouteWorld w = new RouteWorld(r.analyze());
        StraightPickup line = firstGarden(w.plan).straightPickup;
        w.wallMinY = line.pickUp.y + 1.0;
        assertTrue("test premise: the wall is the alliance wall below the robot", line.pickUp.heading < 0 && line.pickUp.y < 20);
        Watch n = run(w, line);
        double stall = BioBuzzConstants.Auto.GARDEN_WALL_STALL_SEC;
        assertTrue("finished", w.executor.finished());
        assertTrue("no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
        assertFalse("no standing phase: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKING));
        assertTrue("it hit the wall on the drive in", !Double.isNaN(n.driveInWallSec));
        double first = n.wiggleStartSec - n.driveInWallSec;
        assertTrue("the drive in ended " + first + " s after the wall, about " + stall + " s",
                first >= stall - RouteWorld.DT && first <= stall + 3 * RouteWorld.DT);
        assertTrue("it hit the wall again in the wiggle", !Double.isNaN(n.wiggleWallSec));
        // the back-out starts after the wait at the wall
        double second = n.retreatStartSec - n.wiggleWallSec - BioBuzzConstants.Auto.GARDEN_WALL_PAUSE_SEC;
        assertTrue("the wiggle drive in ended " + second + " s after the wall, about " + stall + " s",
                second >= stall - RouteWorld.DT && second <= stall + 3 * RouteWorld.DT);
        assertTrue("well before the 0.6 s loose arrival", Math.max(first, second) < BioBuzzConstants.Auto.GARDEN_WALL_STALL_SEC + 0.2);
        double backed = n.deepestOnDriveIn - n.shallowestInWiggle;
        // from 1 in short it backs up 6 in: right to the line-up pose (never behind it), less its 1 in arrive distance
        assertTrue("backed up close to 6 in from where it stopped: " + backed,
                backed >= Math.min(BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN, n.deepestOnDriveIn) - 1.1);
        assertTrue("never behind the line-up pose: " + n.shallowestInWiggle, n.shallowestInWiggle >= -0.25);
        assertEquals("took the 4 it can reach", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
        assertEquals(w.balls, w.executor.pollenHeld());
    }

    /**
     * Situation: a runner whose intake speed is a tenth of the plan's (like a robot pushing on POLLEN, still moving), so the wiggle
     * legs are much slower than planned.
     * Expected: the wiggle starts, but it is cut when the planned wiggle time is used up: the robot backs out right then (never a
     * standing dwell), so a slow wiggle never makes the robot later than the plan at the GARDEN.
     */
    @Test
    public void aSlowWiggleStopsWhenThePlannedWiggleTimeIsUp() {
        AutoRoute r = takeAll(4);
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.intakeSpeedFraction = BioBuzzConstants.Auto.INTAKE_APPROACH_SPEED_FRACTION / 10;
        cfg.gardenWallStallSpeedInS = 0.1;     // slow but moving: not stopped on the wall
        RouteWorld w = new RouteWorld(r.analyze(), cfg);
        RouteAnalysis.StepInfo g = firstGarden(w.plan);
        // the first wait at the wall, then the wiggle legs and its waits (the runner's budget)
        double planned = w.plan.timing().gardenWiggleSeconds(g.straightPickup, false) + w.plan.timing().gardenWallPauseSeconds(g.straightPickup);
        assertTrue("test premise: a wiggle is planned: " + planned, planned > 1.0);
        Watch n = run(w, g.straightPickup);
        assertTrue("it wiggled: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_WIGGLE));
        double atWall = n.retreatStartSec - n.wiggleStartSec;
        assertEquals("time in the wiggle " + atWall + " s, planned " + planned + " s", planned, atWall, 2 * RouteWorld.DT);
        assertFalse("no standing dwell: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKING));
        assertTrue("it backed out: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_RETREAT));
    }

    /**
     * Situation: the GARDEN start shortcut on the simulated robot (holds 0, so room for 4; it asks for all 4 like the GARDEN routes,
     * 2026-12-16, was 3). Expected: it wiggles with no standing phase (the GARDEN always wiggles), takes 4, and the runner counts 4.
     */
    @Test
    public void theGardenShortcutWigglesAndTakesAllFour() {
        int runs = 0;
        for (StartShortcuts.Shortcut s : StartShortcuts.all()) {
            for (Pose2 start : s.standardStarts) {
                AutoRoute r = s.template.build(start);
                RouteAnalysis plan = r.analyze();
                RouteAnalysis.StepInfo g = null;
                for (RouteAnalysis.StepInfo info : plan.steps()) {
                    if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                        g = info;
                    }
                }
                if (g == null) {
                    continue;
                }
                RouteWorld w = new RouteWorld(plan);
                run(w, g.straightPickup);
                assertTrue(r.id() + ": it wiggles: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_WIGGLE));
                assertFalse(r.id() + ": no standing: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKING));
                assertEquals(r.id() + ": took 4", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
                assertEquals(r.id() + ": the runner counts what the simulation took", w.balls, w.executor.pollenHeld());
                runs++;
            }
        }
        assertTrue("found the GARDEN shortcut", runs > 0);
    }

    /** Shoots 4 (holds 0), drives to the GARDEN line-up pose and takes {@code count} GARDEN POLLEN (RED frame, facing the wall). */
    private static AutoRoute takeAll(int count) {
        double front = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        return AutoRoute.builder("take_" + count).start(FieldGeometry.RED_HIVE_AXIS_X_IN, front, -90).shootUp(4)
                .driveConstant(9.5, front + 0.8 + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, -90)
                .intakeGarden(5.9, 1.4, 9.5, front + 0.8, -90, count).build();
    }

    /** Situation: Auto.GARDEN_WIGGLE_COUNT = 0. Expected: in, the wait at the wall, out: no back-up, no standing phase, the 3 it can reach taken. */
    @Test
    public void withNoWiggleTheRunnerDrivesInAndBacksOutAtOnce() {
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 0;
        AutoRoute r = RouteCatalog.byId(SelfTipRoutes.GARDEN_CARRY_PARK);
        RouteWorld w = new RouteWorld(r.analyze());
        Watch n = run(w, firstGarden(w.plan).straightPickup);
        assertTrue(w.executor.finished());
        assertTrue("no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
        assertTrue("no back-up at the wall: " + n.shallowestInWiggle, n.shallowestInWiggle >= n.deepestOnDriveIn - 1.0);
        assertFalse("no standing: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKING));
        assertEquals(BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, w.takenFromGarden);
    }

    /**
     * Situation: the robot shoots 3 (holds 1) and the route asks for all 4 GARDEN POLLEN.
     * Expected: it still wiggles (the GARDEN always wiggles), in the plan and on the robot. The GARDEN gives 4, so the G407 clock (from
     * when the wedge tips reach the POLLEN) stops the intake early: it takes the 3 that fit, the intake is off before a 5th could come
     * in, it never holds more than 4, and ends backed out.
     */
    @Test
    public void holdingOneItStillWigglesAndNeverHoldsMoreThanFour() {
        double front = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        AutoRoute r = AutoRoute.builder("hold_one").start(FieldGeometry.RED_HIVE_AXIS_X_IN, front, -90).shootUp(3)
                .driveConstant(9.5, front + 0.8 + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, -90)
                .intakeGarden(5.9, 1.4, 9.5, front + 0.8, -90, 4).build();
        RouteWorld w = new RouteWorld(r.analyze());
        assertEquals("a wiggle in the plan", 1, firstGarden(w.plan).straightPickup.wiggles);
        assertFalse("no standing in the plan", firstGarden(w.plan).straightPickup.dwells);
        double intakeOnSec = 0.0;
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            if (w.lastOut.intakeOn) {
                intakeOnSec += RouteWorld.DT;
            }
        }
        assertEquals("the volley fired 3", 3, w.shotsFired);
        assertTrue("it wiggles on the robot: " + w.phases, w.phases.contains(RouteExecutor.Phase.INTAKE_WIGGLE));
        assertTrue("the intake ran: " + intakeOnSec, intakeOnSec > 0.0);
        assertEquals("took the 3 that fit", GameRules.POLLEN_CAPACITY - 1, w.takenFromGarden);
        assertTrue("never more than 4 held: " + w.maxHeld, w.maxHeld <= GameRules.POLLEN_CAPACITY);
        assertTrue("the intake went off before a 5th could come in: " + w.intakeOnWhenFullSec, w.intakeOnWhenFullSec < w.gardenSecPerPollen);
        Pose2 end = w.pose();
        assertTrue("it ends backed out: " + end, firstGarden(w.plan).straightPickup.alongIn(end) < 2.5);
    }

    private static int countOf(RouteWorld w, RouteExecutor.Phase phase) {
        int n = 0;
        for (RouteExecutor.Phase p : w.phases) {
            if (p == phase) {
                n++;
            }
        }
        return n;
    }
}
