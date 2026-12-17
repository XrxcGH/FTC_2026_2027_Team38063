package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;

/** Tests {@link ParkGuard}: which steps a late robot keeps, the time it needs to PARK, and when it must leave. */
public class ParkGuardTest {
    private static final double CLOCK = GameRules.AUTO_DURATION_SEC;
    /** POLLEN enough for every tipping volley. */
    private static final int PLENTY = 99;

    /**
     * Situation: the shipped settings. Expected: on, a 0.2 s run-time spare for the guard and the late checks (user, 2026-12-17; the
     * plans keep the full 30 s: their late-volley margin stays 0), factor 1 (the plan's own times).
     */
    @Test
    public void theShippedSettings() {
        assertTrue(AutoPlanning.Run.PARK_GUARD_ON);
        assertEquals(0.2, AutoPlanning.Run.PARK_GUARD_MARGIN_SEC, 1e-12);
        assertEquals(0.2, AutoPlanning.Run.LATE_VOLLEY_RUN_MARGIN_SEC, 1e-12);
        assertEquals(0.0, AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC, 1e-12);
        assertEquals(0.0, AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC, 1e-12);
        assertEquals(1.0, AutoPlanning.Run.PARK_GUARD_TIME_FACTOR, 1e-12);
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        assertEquals(AutoPlanning.Run.LATE_VOLLEY_RUN_MARGIN_SEC, cfg.lateVolleyParkMarginSec, 0.0);
    }

    /** Situation: 20 s + 10 s needed against a 30 s clock, a hair either side. Expected: exactly 30 s still fits; past it is due. */
    @Test
    public void dueAtTheExactBoundary() {
        assertFalse(ParkGuard.due(20.0, 10.0, CLOCK, 0.0));
        assertFalse(ParkGuard.due(20.0, 10.0 - 1e-9, CLOCK, 0.0));
        assertTrue(ParkGuard.due(20.0, 10.0 + 1e-9, CLOCK, 0.0));
        assertTrue("a margin leaves earlier", ParkGuard.due(20.0, 10.0, CLOCK, 1e-9));
    }

    /**
     * Situation: the time factor 2 at every clock hold (the robot at its start 5 s before its time) and at every PARK.
     * Expected: the 5 s wait for the hold is not scaled, only the time after it; PARK's own time is doubled; and a tail with no
     * clock hold after a step is exactly twice the plan's time.
     */
    @Test
    public void theTimeFactorScalesDrivingAndStepsNotAClockHold() {
        int holds = 0;
        int parks = 0;
        for (Case c : cases()) {
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                if (s.index == 0 || s.skipped) {
                    continue;
                }
                int held = s.pollenBefore;
                String at = c.name + " step " + (s.index + 1);
                ParkGuard.Tail one = ParkGuard.Tail.of(c.plan, s.index, held, null, -1, c.late, false, null, false, ParkGuard.ALWAYS_CLEAR, null, 1.0);
                ParkGuard.Tail two = ParkGuard.Tail.of(c.plan, s.index, held, null, -1, c.late, false, null, false, ParkGuard.ALWAYS_CLEAR, null, 2.0);
                if (s.step instanceof Step.Wait && ((Step.Wait) s.step).isUntil()) {
                    double until = ((Step.Wait) s.step).untilSec();
                    double need = ParkGuard.needSecNow(two, s, two.kept(s.index), s.from, 0.0, until - 5.0, 0.0, ParkGuard.ALWAYS_CLEAR);
                    assertEquals(at + ": the hold is not scaled", 5.0 + two.afterSec(s.index, until), need, 1e-9);
                    holds++;
                }
                if (s.step.kind() == StepKind.PARK) {
                    double need = ParkGuard.needSecNow(two, s, two.kept(s.index), s.from, 0.0, s.startSec, 0.0, ParkGuard.ALWAYS_CLEAR);
                    assertEquals(at + ": PARK", 2.0 * s.durationSec, need, 1e-9);
                    parks++;
                }
                if (!holdAfter(c.plan, s.index)) {
                    assertEquals(at + ": no hold after it", 2.0 * one.afterSec(s.index, s.endSec()), two.afterSec(s.index, s.endSec()), 1e-9);
                }
            }
        }
        assertTrue("clock holds checked", holds > 0);
        assertTrue("PARK steps checked", parks > 0);
    }

    /** True if a WAIT until a clock time comes after step {@code index}. */
    private static boolean holdAfter(RouteAnalysis plan, int index) {
        for (int j = index + 1; j < plan.steps().size(); j++) {
            Step s = plan.step(j).step;
            if (s instanceof Step.Wait && ((Step.Wait) s).isUntil()) {
                return true;
            }
        }
        return false;
    }

    /**
     * Situation: every step of every menu route (both alliances; full, late and no-tip plans), from step 1, the robot holding plenty of
     * POLLEN (every tipping volley can be loaded).
     * Expected: PARK is kept; a tipping volley is kept, any other volley is cut; pick-ups and tip waits are cut; every WAIT is kept (a
     * clock hold keeps a partner safe); a DRIVE leg is kept only after the last cuttable step; a step left out is never kept.
     */
    @Test
    public void keptStepsFollowTheRulesOnEveryPlan() {
        int tipping = 0;
        int cutVolleys = 0;
        int holds = 0;
        for (Case c : cases()) {
            ParkGuard.Tail t = ParkGuard.Tail.of(c.plan, 1, PLENTY, null, -1, c.late, false, null, false, ParkGuard.ALWAYS_CLEAR, null);
            int last = t.lastCuttable();
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                AutoRoute route = c.plan.route();
                boolean kept = t.kept(s.index);
                String at = c.name + " step " + (s.index + 1) + " " + s.step.kind();
                if (s.index == 0 || t.leftOut(s.index)) {
                    assertFalse(at + ": left out", kept);
                    continue;
                }
                switch (s.step.kind()) {
                    case PARK:
                        assertTrue(at, kept);
                        break;
                    case SHOOT:
                        // a volley for "no tip seen" is a bonus shot: cut too
                        assertEquals(at, ParkGuard.tipping(s, route), kept);
                        tipping += kept ? 1 : 0;
                        cutVolleys += kept ? 0 : 1;
                        break;
                    case INTAKE:
                    case WAIT_FOR_TIP:
                        assertFalse(at, kept);
                        break;
                    case WAIT:
                        assertTrue(at, kept);
                        holds += ((Step.Wait) s.step).isUntil() ? 1 : 0;
                        break;
                    case DRIVE:
                        assertEquals(at, s.index > last, kept);
                        break;
                    default:
                        throw new AssertionError(at);
                }
                if (s.index > last) {
                    assertFalse(at + ": nothing cuttable after the last cuttable step", ParkGuard.cuttable(s, route));
                }
            }
        }
        assertTrue("some tipping volleys", tipping > 0);
        assertTrue("some volleys that may be cut", cutVolleys > 0);
        assertTrue("some clock holds", holds > 0);
    }

    /**
     * Situation: every menu route plan from step 1, the robot holding no POLLEN (every pick-up is cut once the guard fires).
     * Expected: no tipping volley is kept: the robot could not load it, so it is cut too (not counted, not run).
     */
    @Test
    public void aTippingVolleyTheRobotCannotLoadIsCut() {
        int checked = 0;
        for (Case c : cases()) {
            ParkGuard.Tail t = ParkGuard.Tail.of(c.plan, 1, 0, null, -1, c.late, false, null, false, ParkGuard.ALWAYS_CLEAR, null);
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                if (s.index > 0 && !t.leftOut(s.index) && ParkGuard.tipping(s, c.plan.route())) {
                    assertFalse(c.name + " step " + (s.index + 1), t.kept(s.index));
                    checked++;
                }
            }
        }
        assertTrue("tipping volleys checked", checked > 0);
    }

    /**
     * Situation: every WAIT until a clock time (the partner-safety holds), the robot at its start 5 s before its time.
     * Expected: it is kept, and the time to PARK is the 5 s wait plus the time after it.
     */
    @Test
    public void aClockHoldIsKeptAndCountedToItsTime() {
        int holds = 0;
        for (Case c : cases()) {
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                if (s.index == 0 || s.skipped || !(s.step instanceof Step.Wait) || !((Step.Wait) s.step).isUntil()) {
                    continue;
                }
                double until = ((Step.Wait) s.step).untilSec();
                int held = s.pollenBefore;
                double need = ParkGuard.needSecAtStart(c.plan, s.index, s.from, held, c.late, false, until - 5.0, ParkGuard.ALWAYS_CLEAR);
                double after = ParkGuard.needSec(c.plan, s.index + 1, s.to, held, c.late, false, 0.0, until, ParkGuard.ALWAYS_CLEAR);
                assertEquals(c.name + " step " + (s.index + 1), 5.0 + after, need, 1e-9);
                holds++;
            }
        }
        assertTrue("clock holds checked", holds > 0);
    }

    /**
     * Situation: the start of every cut DRIVE leg of every menu route plan.
     * Expected: while it runs the guard counts the leg running on: its planned time (at least the straight move) plus the time after
     * it, clear or not. Once cut, if it is clear and the next kept step is a straight leg ({@link ParkGuard#legFromHere}): that leg
     * from here (its planned time, at least the straight move to its end) plus the time after it, no drive to its start first; any
     * other kept step: at least the move to where it starts plus its planned time.
     */
    @Test
    public void aCutDriveLegCountsWhatTheRunnerDoes() {
        int legs = 0;
        int fromHere = 0;
        for (Case c : cases()) {
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                if (s.index == 0 || s.step.kind() != StepKind.DRIVE) {
                    continue;
                }
                int held = s.pollenBefore;
                ParkGuard.Tail t = ParkGuard.Tail.of(c.plan, s.index, held, null, -1, c.late, false, null, false, ParkGuard.NEVER_CLEAR, null);
                if (t.kept(s.index) || t.leftOut(s.index)) {
                    continue;
                }
                String at = c.name + " step " + (s.index + 1);
                double leg = ParkGuard.runningKeptSec(s, s.from, 0.0, c.plan.timing(), held > 0);
                double runs = ParkGuard.needSecAtStart(c.plan, s.index, s.from, held, c.late, false, s.startSec, ParkGuard.NEVER_CLEAR);
                assertEquals(at + ": not clear", leg + ParkGuard.needSec(c.plan, s.index + 1, s.to, held, c.late, false, 0.0, s.startSec + leg,
                        ParkGuard.NEVER_CLEAR), runs, 1e-9);
                legs++;
                int k = t.nextKept(s.index);
                if (k >= c.plan.steps().size() || c.plan.step(k).step instanceof Step.Wait) {
                    continue;              // no kept step after it (the leg runs), or a clock hold (counted to its time)
                }
                RouteAnalysis.StepInfo next = c.plan.step(k);
                assertEquals(at + ": clear, still running", leg + ParkGuard.needSec(c.plan, s.index + 1, s.to, held, c.late, false, 0.0,
                        s.startSec + leg, ParkGuard.ALWAYS_CLEAR),
                        ParkGuard.needSecAtStart(c.plan, s.index, s.from, held, c.late, false, s.startSec, ParkGuard.ALWAYS_CLEAR), 1e-9);
                double straight = ParkGuard.needSec(c.plan, s.index, s.from, held, c.late, false, 0.0, s.startSec, ParkGuard.ALWAYS_CLEAR);
                if (ParkGuard.legFromHere(s.from, next)) {
                    double kept = Math.max(next.durationSec, c.plan.timing().moveSeconds(s.from, next.to, held > 0));
                    ParkGuard.Tail clear = ParkGuard.Tail.of(c.plan, s.index, held, null, -1, c.late, false, null, false, ParkGuard.ALWAYS_CLEAR, null);
                    assertEquals(at + ": clear, step " + (k + 1) + " from here", kept + clear.afterSec(k, s.startSec + kept), straight, 1e-9);
                    fromHere++;
                    continue;
                }
                assertTrue(at + ": clear", straight >= c.plan.timing().moveSeconds(s.from, next.from, held > 0) + next.durationSec - 1e-9);
            }
        }
        assertTrue("cut DRIVE legs checked", legs > 0);
        assertTrue("kept legs that drive from here checked", fromHere > 0);
    }

    /**
     * Situation: the robot stands where the PARK step starts, and at the route start.
     * Expected: at PARK it needs exactly PARK's planned time; at the start it needs no more than the whole plan.
     */
    @Test
    public void theNeededTimeSumsTheKeptSteps() {
        for (Case c : cases()) {
            RouteAnalysis.StepInfo park = parkStep(c.plan);
            if (park == null || park.skipped) {
                continue;
            }
            int held = park.pollenBefore;
            for (ParkGuard.Clearance clear : new ParkGuard.Clearance[] {ParkGuard.ALWAYS_CLEAR, ParkGuard.NEVER_CLEAR}) {
                assertEquals(c.name, park.durationSec, ParkGuard.needSec(c.plan, park.index, park.from, held, c.late, false, 0.0, park.startSec,
                        clear), 1e-9);
                assertEquals(c.name + ": the extra time is added", park.durationSec + 1.5,
                        ParkGuard.needSec(c.plan, park.index, park.from, held, c.late, false, 1.5, park.startSec, clear), 1e-9);
                RouteAnalysis.StepInfo first = c.plan.step(1);
                double fromStart = ParkGuard.needSec(c.plan, 1, first.from, first.pollenBefore, c.late, false, 0.0, first.startSec, clear);
                assertTrue(c.name + ": " + fromStart + " s", fromStart <= c.plan.totalSeconds() + 1e-9);
            }
        }
    }

    /**
     * Situation: a kept step that runs: its planned time minus the time it already ran, at least the straight move to its end.
     * Expected: at its start the planned time; after all of it the straight move (0 if the robot is at its end).
     */
    @Test
    public void aRunningKeptStepCountsWhatIsLeft() {
        RouteAnalysis plan = RouteCatalog.all().get(0).analyze();
        RouteAnalysis.StepInfo park = parkStep(plan);
        assertEquals(park.durationSec, ParkGuard.runningKeptSec(park, park.from, 0.0, plan.timing(), false), 1e-9);
        assertEquals(0.0, ParkGuard.runningKeptSec(park, park.to, park.durationSec + 1.0, plan.timing(), false), 1e-9);
    }

    /**
     * THE KEY TEST: a robot on plan is never told to leave early. At the start of every step of every menu route (both alliances;
     * full, late and no-tip plans; a cut leg's straight move clear or not) the guard with the shipped margin and factor is not due.
     * Prints the smallest slack per route.
     */
    @Test
    public void onPlanTheGuardNeverFires() {
        StringBuilder report = new StringBuilder();
        for (Case c : cases()) {
            double slack = Double.POSITIVE_INFINITY;
            String where = "";
            for (RouteAnalysis.StepInfo s : c.plan.steps()) {
                if (s.index == 0) {
                    continue;                                   // START
                }
                for (ParkGuard.Clearance clear : new ParkGuard.Clearance[] {ParkGuard.ALWAYS_CLEAR, ParkGuard.NEVER_CLEAR}) {
                    double need = ParkGuard.needSecAtStart(c.plan, s.index, s.from, s.pollenBefore, c.late, false, s.startSec, clear);
                    assertFalse(String.format(Locale.ROOT, "%s step %d %s at %.2f s: needs %.2f s to PARK", c.name, s.index + 1,
                                    s.step.kind(), s.startSec, need),
                            ParkGuard.due(s.startSec, need, CLOCK, AutoPlanning.Run.PARK_GUARD_MARGIN_SEC));
                    double left = CLOCK - s.startSec - need;
                    if (left < slack) {
                        slack = left;
                        where = "step " + (s.index + 1) + " " + s.step.kind() + (clear == ParkGuard.NEVER_CLEAR ? " (not clear)" : "");
                    }
                }
            }
            report.append(String.format(Locale.ROOT, "%-44s smallest slack %5.2f s at %s%n", c.name, slack, where));
        }
        System.out.print(report);
    }

    /** One plan to check, its name and whether the runner is on the late branch with it. */
    private static final class Case {
        final RouteAnalysis plan;
        final String name;
        final boolean late;

        Case(RouteAnalysis plan, String name, boolean late) {
            this.plan = plan;
            this.name = name;
            this.late = late;
        }
    }

    /** Every menu route, both alliances: the full plan, the late plan and the no-tip plan (as {@code markTipFailed} sets the branch). */
    private static java.util.List<Case> cases() {
        java.util.List<Case> out = new java.util.ArrayList<Case>();
        for (AutoRoute red : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                RouteAnalysis full = red.forAlliance(a).analyze();
                String name = red.id() + " " + a;
                out.add(new Case(full, name, false));
                if (full.latePlan() != null) {
                    out.add(new Case(full.latePlan(), name + " late", true));
                }
                if (full.giveUpPlan() != null) {
                    out.add(new Case(full.giveUpPlan(), name + " no tip", full.lateBranchWait() != null));
                }
            }
        }
        return out;
    }

    private static RouteAnalysis.StepInfo parkStep(RouteAnalysis plan) {
        for (RouteAnalysis.StepInfo s : plan.steps()) {
            if (s.step.kind() == StepKind.PARK) {
                return s;
            }
        }
        return null;
    }
}
