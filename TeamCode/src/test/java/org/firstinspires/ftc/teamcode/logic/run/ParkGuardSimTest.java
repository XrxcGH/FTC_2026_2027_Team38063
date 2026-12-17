package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;

/**
 * The AUTO park guard ({@link ParkGuard}) on the simulated robot (realistic drive): every menu route, RED and BLUE, both park sides.
 * Forced to fire at the start of each step in turn (and halfway through the long steps), the run still ends PARKED by 30 s, with no
 * clip of a wall, the HIVE or a FLOWER plate, no POLLEN into a cell that faces down, and no clock hold (a partner-safety WAIT) ended
 * early. With the clock stopping earlier it fires by itself and parks whenever the run without it does. Not forced, it never
 * changes a run.
 */
public class ParkGuardSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    /** A step this long (s) or longer is also cut halfway through. */
    private static final double LONG_STEP_SEC = 2.0;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /** One route to run, with its name ("id alliance park side"). */
    private static final class Case {
        final AutoRoute route;
        final String name;

        Case(AutoRoute route, String side) {
            this.route = route;
            this.name = route.id() + " " + route.alliance() + " " + side;
        }
    }

    /** Every menu route for both alliances and (if it has a choice) both park sides. */
    private static List<Case> routes() {
        List<Case> out = new ArrayList<Case>();
        for (AutoRoute planned : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                if (RouteCatalog.hasFixedPark(planned)) {
                    out.add(new Case(planned.forAlliance(a), "fixed park"));
                    continue;
                }
                for (ParkSide side : ParkSide.values()) {
                    out.add(new Case(RouteCatalog.withParkSide(planned, side).forAlliance(a), "park " + side));
                }
            }
        }
        return out;
    }

    private static RouteWorld world(RouteAnalysis plan, boolean guardOn) {
        return world(plan, guardOn, LIMIT);
    }

    /** @param clockStopSec route time (s) the AUTO clock stops everything */
    private static RouteWorld world(RouteAnalysis plan, boolean guardOn, double clockStopSec) {
        return world(plan, guardOn, clockStopSec, AutoPlanning.Run.PARK_GUARD_MARGIN_SEC, AutoPlanning.Run.PARK_GUARD_TIME_FACTOR);
    }

    /** @param marginSec the guard leaves this much earlier (s); @param factor the planned time to PARK times this */
    private static RouteWorld world(RouteAnalysis plan, boolean guardOn, double clockStopSec, double marginSec, double factor) {
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.parkGuardOn = guardOn;
        cfg.clockStopSec = clockStopSec;
        cfg.parkGuardMarginSec = marginSec;
        cfg.parkGuardTimeFactor = factor;
        RouteWorld w = new RouteWorld(plan, cfg);
        w.realisticDrive = true;
        double tip = plan.route().partnerTipSec();
        w.partnerTipAt = Double.isNaN(tip) ? Double.POSITIVE_INFINITY : tip;   // the partner tips when the route plans it
        return w;
    }

    /**
     * A run of the world that also checks the clock holds: a WAIT until a clock time (a partner-safety hold) never ends before its
     * time, unless its branch leaves it out ("step skipped").
     */
    private static final class Run {
        final RouteWorld w;
        private int lastIndex;
        final List<String> holdsCut = new ArrayList<String>();

        Run(RouteWorld w) {
            this.w = w;
        }

        private double stuckFrom;
        private double stuckUntil;

        void tick() {
            w.frozen = w.t + RouteWorld.DT >= stuckFrom && w.t + RouteWorld.DT < stuckUntil;
            w.tick();
            int i = Math.min(w.executor.stepIndex(), w.plan.steps().size());
            for (int j = lastIndex; j < i; j++) {
                Step s = w.plan.route().step(j);
                if (s instanceof Step.Wait && ((Step.Wait) s).isUntil() && w.t < ((Step.Wait) s).untilSec() - 1e-9 && !branchSkipped(j)) {
                    holdsCut.add(String.format(Locale.ROOT, "step %d WAIT until %.1f s ended at %.2f s", j + 1, ((Step.Wait) s).untilSec(), w.t));
                }
            }
            lastIndex = Math.max(lastIndex, i);
        }

        /** True if step {@code j} was left out by its branch (late, no tip, a tip seen), not by the park guard. */
        private boolean branchSkipped(int j) {
            for (RouteExecutor.Event e : w.executor.events()) {
                if (e.stepNumber == j + 1 && e.text.contains("step skipped")) {
                    return true;
                }
            }
            return false;
        }

        /** The robot is stuck (cannot move) for {@code sec} (s) from route time {@code fromSec} (s); 0 s = never. */
        void stuck(double fromSec, double sec) {
            stuckFrom = fromSec;
            stuckUntil = fromSec + sec;
        }

        void runUntilFinished(double maxSec) {
            while (w.t < maxSec && !w.executor.finished()) {
                tick();
            }
        }

        /** Runs until step {@code k} has begun, then {@code extraSec} (s) more (or until that step ends). False if the run never got there. */
        boolean runTo(int k, double extraSec) {
            while (w.t < LIMIT + 1.0 && !w.executor.finished() && w.executor.stepIndex() < k) {
                tick();
            }
            if (w.executor.stepIndex() != k || w.executor.finished()) {
                return false;
            }
            double end = w.t + extraSec;
            while (w.t < end && w.executor.stepIndex() == k && !w.executor.finished()) {
                tick();
            }
            return w.executor.stepIndex() == k && !w.executor.finished();
        }
    }

    /** Route time (s) the park guard fired, or NaN if it did not. */
    private static double guardSec(RouteWorld w) {
        for (RouteExecutor.Event e : w.executor.events()) {
            if (e.text.startsWith("park guard: ") && e.text.contains("on to PARK")) {
                return e.timeSec;
            }
        }
        return Double.NaN;
    }

    /** True if the run ends as its plan says: PARKED in the zone (a HIDE route: out of it), off the walls. */
    private static boolean parked(RouteWorld w) {
        Pose2 p = w.pose();
        Footprint f = Footprint.of(p);
        boolean inZone = f.clippedBounds(w.plan.field().ownLoadingZone()) != null;
        Rect b = f.bounds();
        double m = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN - 0.5;      // half an inch for the simulated follower's stopping error
        double s = w.field.size();
        boolean offWalls = b.minX >= m && b.minY >= m && b.maxX <= s - m && b.maxY <= s - m;
        return (w.plan.park() ? inZone : !inZone) && offWalls;
    }

    /**
     * What is wrong with the end of a run ("" = nothing): over, not stopped by the clock, no clip, no G417, no clock hold cut, parked
     * (or, after the guard fired, the runner says the move to PARK did not arrive in time).
     */
    private static String problems(Run run) {
        RouteWorld w = run.w;
        StringBuilder bad = new StringBuilder();
        if (!w.executor.finished()) {
            bad.append(String.format(Locale.ROOT, " not over (t=%.2f, %s);", w.t, w.lastOut.status.line()));
        }
        if (!w.executor.stoppedBy().isEmpty()) {
            bad.append(" stopped before the route was over: ").append(w.executor.stoppedBy()).append(';');
        }
        for (String h : run.holdsCut) {
            bad.append(" clock hold cut: ").append(h).append(';');
        }
        if (w.clipTicks > 0) {
            bad.append(" clip: ").append(w.firstClip).append(';');
        }
        if (w.shotsAtDownCell > 0) {
            bad.append(" ").append(w.shotsAtDownCell).append(" POLLEN into a cell facing down (G417);");
        }
        if (w.maxHeld > GameRules.POLLEN_CAPACITY) {
            bad.append(" held ").append(w.maxHeld).append(" (G407);");
        }
        if (w.balls != w.executor.pollenHeld()) {
            bad.append(" POLLEN count ").append(w.executor.pollenHeld()).append(" vs ").append(w.balls).append(';');
        }
        if (!parked(w)) {
            // not parked: only allowed if, after the guard fired, the move to PARK did not arrive in time (and the runner says so)
            double fired = guardSec(w);
            boolean said = false;
            for (RouteExecutor.Event e : w.executor.events()) {
                said |= e.failure && e.timeSec >= fired && (e.text.startsWith("did not reach the park pose in time")
                        || e.text.startsWith("park guard: the straight move did not arrive in time"));
            }
            if (!said) {
                bad.append(" ended at ").append(w.pose()).append(w.plan.park() ? " not PARKED" : " not hidden").append(" and no reason;");
            }
        }
        return bad.toString();
    }

    /**
     * Situation: every menu route, both alliances, both park sides; the park guard forced to fire at the start of each step in turn, and
     * halfway through each step of 2 s or more.
     * Expected: every run is over by 30 s, never clips (wall, HIVE, FLOWER plate), never shoots into a cell that faces down (G417), and
     * ends PARKED (a HIDE route: out of the zone) or names the move that did not arrive.
     */
    @Test
    public void aForcedGuardAtAnyStepStillParksSafely() {
        List<String> bad = new ArrayList<String>();
        int runs = 0;
        int cuts = 0;
        for (Case c : routes()) {
            AutoRoute r = c.route;
            RouteAnalysis plan = r.analyze();
            for (int k = 1; k < r.size(); k++) {
                RouteAnalysis.StepInfo info = plan.step(k);
                double[] at = info.durationSec >= LONG_STEP_SEC ? new double[] {0.0, info.durationSec / 2.0} : new double[] {0.0};
                for (double extra : at) {
                    Run run = new Run(world(plan, true));
                    RouteWorld w = run.w;
                    if (!run.runTo(k, extra)) {
                        continue;         // that step was skipped or already over (e.g. a no-tip step): nothing to force there
                    }
                    w.executor.forceParkGuard();
                    run.runUntilFinished(LIMIT + 1.0);
                    runs++;
                    String what = String.format(Locale.ROOT, "%s, guard at step %d (%s) +%.1f s", c.name, k + 1,
                            info.step.kind(), extra);
                    if (!w.executor.parkGuardFired()) {
                        bad.add(what + ": the guard did not fire");
                        continue;
                    }
                    for (RouteExecutor.Event e : w.executor.events()) {
                        cuts += e.text.contains("DRIVE leg cut") ? 1 : 0;
                    }
                    String p = problems(run);
                    if (!p.isEmpty()) {
                        bad.add(what + ":" + p);
                    }
                }
            }
        }
        System.out.println("park guard forced in " + runs + " runs, " + cuts + " DRIVE legs replaced by a clear straight move");
        assertTrue("runs that were forced", runs > 0);
        assertTrue("forced park guard runs with trouble:\n" + String.join("\n", bad), bad.isEmpty());
    }

    /**
     * Situation: every GARDEN pick-up and FLOWER collect of every menu route, both alliances, both park sides; the guard forced one
     * loop after each stage of it begins (line up, seat, shovel out, drive in, wait at the wall, wiggles, back out) and halfway
     * through that stage.
     * Expected: every run ends safely and PARKED (see {@link #problems}), and the POLLEN count matches the robot: a drive in cut
     * before the back wall counts none, a cut at the wall counts what it took.
     */
    @Test
    public void aForcedGuardInsideAPickUpOrCollectStillParksSafely() {
        List<String> bad = new ArrayList<String>();
        int runs = 0;
        for (Case c : routes()) {
            RouteAnalysis plan = c.route.analyze();
            // when each stage of each pick-up begins on plan (guard on, not fired): {step, s}
            List<double[]> starts = new ArrayList<double[]>();
            RouteWorld base = world(plan, true);
            int lastStep = -1;
            RouteExecutor.Phase lastPhase = null;
            while (base.t < LIMIT + 1.0 && !base.executor.finished()) {
                base.tick();
                int i = base.executor.stepIndex();
                RouteExecutor.Phase ph = base.executor.phase();
                if (i < plan.steps().size() && plan.step(i).step.kind() == StepKind.INTAKE && (i != lastStep || ph != lastPhase)) {
                    starts.add(new double[] {i, base.t});
                }
                lastStep = i;
                lastPhase = ph;
            }
            for (int n = 0; n < starts.size(); n++) {
                int k = (int) starts.get(n)[0];
                double from = starts.get(n)[1];
                boolean sameStep = n + 1 < starts.size() && (int) starts.get(n + 1)[0] == k;
                double to = sameStep ? starts.get(n + 1)[1] : from + RouteWorld.DT;
                for (double at : new double[] {from, (from + to) / 2.0}) {
                    Run run = new Run(world(plan, true));
                    RouteWorld w = run.w;
                    while (w.t < at - 1e-9 && !w.executor.finished()) {
                        run.tick();
                    }
                    if (w.executor.stepIndex() != k) {
                        bad.add(String.format(Locale.ROOT, "%s step %d at %.2f s: not the same run as on plan", c.name, k + 1, at));
                        continue;
                    }
                    String what = String.format(Locale.ROOT, "%s, guard in step %d (%s) at %.2f s", c.name, k + 1, w.executor.phase(), at);
                    w.executor.forceParkGuard();
                    run.runUntilFinished(LIMIT + 1.0);
                    runs++;
                    String p = problems(run);
                    if (!p.isEmpty()) {
                        bad.add(what + ":" + p);
                    }
                }
            }
        }
        System.out.println("park guard forced inside pick-ups and collects: " + runs + " runs");
        assertTrue("runs that were forced", runs > 0);
        assertTrue("forced park guard runs in pick-ups with trouble:\n" + String.join("\n", bad), bad.isEmpty());
    }

    /**
     * Situation: partner_b6_red_flower_tip_park RED (park LEFT), the partner tips at 8.4 s (late: the late branch), the clock stops at
     * 17 s. The leg after the first volley leads to a FLOWER collect the guard cuts; the next kept step is the straight leg into the zone.
     * Expected: that leg drives from where the robot is (no trip down the corridor and back), so the guard fires late enough for the
     * whole volley: the same shots as with the guard off, and PARKED.
     */
    @Test
    public void aLateRobotDrivesTheNextStraightLegFromWhereItIs() {
        AutoRoute r = RouteCatalog.withParkSide(RouteCatalog.byId("partner_b6_red_flower_tip_park"), ParkSide.LEFT).forAlliance(Alliance.RED);
        RouteAnalysis plan = r.analyze();
        RouteWorld on = world(plan, true, 17.0);
        RouteWorld off = world(plan, false, 17.0);
        for (RouteWorld w : new RouteWorld[] {on, off}) {
            w.partnerTipAt = 8.4;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
            }
        }
        boolean fromHere = false;
        for (RouteExecutor.Event e : on.executor.events()) {
            fromHere |= e.text.contains("drives from where the robot is");
        }
        assertTrue("the guard fired", on.executor.parkGuardFired());
        assertTrue("the next leg drives from where the robot is: " + firstGuardEvent(on), fromHere);
        assertEquals("shots, guard on vs off", off.shotTimes.size(), on.shotTimes.size());
        assertTrue("PARKED at " + on.pose(), parked(on));
    }

    /**
     * Situation: partner_b6_red_flower_tip_park RED (park LEFT), the partner tipping when planned; the clock stop chosen so the guard
     * fires in the very loop the tip wait would see the tip (found from the run without the guard).
     * Expected: the wait gives up (the guard's time counts the no-tip plan): no "camera has seen" in that loop, and the run PARKS.
     */
    @Test
    public void aTipSeenTheLoopTheGuardFiresIsLeftForTheNoTipPlan() {
        AutoRoute r = RouteCatalog.withParkSide(RouteCatalog.byId("partner_b6_red_flower_tip_park"), ParkSide.LEFT).forAlliance(Alliance.RED);
        RouteAnalysis plan = r.analyze();
        RouteWorld base = world(plan, false);
        while (base.t < LIMIT + 1.0 && !base.executor.finished()) {
            base.tick();
        }
        double seenSec = seenSec(base);
        assertTrue("the run without the guard sees the tip", !Double.isNaN(seenSec));
        int found = 0;
        for (double clock = seenSec + 1.0; clock <= seenSec + 4.0; clock += RouteWorld.DT) {
            RouteWorld w = world(plan, true, clock);
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
            }
            if (Math.abs(guardSec(w) - seenSec) > 1e-9) {
                continue;
            }
            found++;
            String what = String.format(Locale.ROOT, "clock %.2f s, guard at %.2f s", clock, seenSec);
            assertTrue(what + ": the tip is not taken in the guard's loop", Double.isNaN(seenSec(w)) || seenSec(w) > seenSec);
            assertTrue(what + ": the tip wait gave up", w.executor.tipNeverConfirmed());
            assertTrue(what + ": PARKED at " + w.pose(), parked(w));
        }
        assertTrue("a clock where the guard fires in the loop the tip is seen", found > 0);
    }

    /** Route time (s) the tip wait saw the tip, or NaN. */
    private static double seenSec(RouteWorld w) {
        for (RouteExecutor.Event e : w.executor.events()) {
            if (e.text.contains("the camera has seen")) {
                return e.timeSec;
            }
        }
        return Double.NaN;
    }

    /**
     * Situation: every full-plan volley that tips the HIVE, every menu route, both alliances, both park sides; the guard forced as the
     * volley starts, and at the start (and halfway through the long ones) of each step that feeds it: the steps after the volley
     * before it (tip wait, pick-ups, collects, legs).
     * Expected: the volley fires its tip POLLEN, or none: cut because the robot holds fewer than the tip needs (the pick-ups are cut),
     * or skipped because the tip wait gave up. Never a few leftovers that cannot tip. (A collect the guard backs out of counts its
     * POLLEN as assumed; if the hopper really holds fewer, the volley fires all it has.) And the run still ends safely and PARKED.
     */
    @Test
    public void aForcedGuardNearATippingVolleyFiresItsTipOrNothing() {
        List<String> bad = new ArrayList<String>();
        int checked = 0;
        int tips = 0;
        int none = 0;
        for (Case c : routes()) {
            AutoRoute r = c.route;
            RouteAnalysis plan = r.analyze();
            int first = 1;
            for (int k = 1; k < r.size(); k++) {
                RouteAnalysis.StepInfo info = plan.step(k);
                if (info.step.kind() != StepKind.SHOOT) {
                    continue;
                }
                int feedFrom = first;
                first = k + 1;
                if (!info.tipped || info.tipNeeded <= 0 || r.giveUpOnly(k)) {
                    continue;
                }
                for (int f = feedFrom; f <= k; f++) {
                    RouteAnalysis.StepInfo at = plan.step(f);
                    double[] extras = at.durationSec >= LONG_STEP_SEC && f < k ? new double[] {0.0, at.durationSec / 2.0} : new double[] {0.0};
                    for (double extra : extras) {
                        Run run = new Run(world(plan, true));
                        RouteWorld w = run.w;
                        if (!run.runTo(f, extra)) {
                            continue;
                        }
                        w.executor.forceParkGuard();
                        while (w.t < LIMIT + 1.0 && !w.executor.finished() && w.executor.stepIndex() < k) {
                            run.tick();
                        }
                        String what = String.format(Locale.ROOT, "%s step %d (needs %d), guard at step %d (%s) +%.1f s", c.name, k + 1,
                                info.tipNeeded, f + 1, at.step.kind(), extra);
                        if (w.executor.stepIndex() < k) {
                            bad.add(what + ": the volley was never reached");
                            continue;
                        }
                        // the volley began this loop (a cut or skipped one also ended in it: it fires nothing)
                        int heldAtStart = w.executor.pollenHeld();
                        int realAtStart = w.balls;
                        int before = w.shotTimes.size();
                        while (w.t < LIMIT + 1.0 && !w.executor.finished() && w.executor.stepIndex() == k) {
                            run.tick();
                        }
                        int fired = w.shotTimes.size() - before;
                        checked++;
                        boolean ok = fired >= info.tipNeeded
                                || (fired == 0 && (heldAtStart < info.tipNeeded || w.executor.tipNeverConfirmed()))
                                || (realAtStart < info.tipNeeded && fired == realAtStart);
                        tips += fired >= info.tipNeeded ? 1 : 0;
                        none += fired == 0 ? 1 : 0;
                        if (!ok) {
                            bad.add(String.format(Locale.ROOT, "%s: fired %d (held %d, really %d)", what, fired, heldAtStart, realAtStart));
                        }
                        run.runUntilFinished(LIMIT + 1.0);
                        String p = problems(run);
                        if (!p.isEmpty()) {
                            bad.add(what + ":" + p);
                        }
                    }
                }
            }
        }
        System.out.println("tipping volleys checked with the guard forced at them or the steps feeding them: " + checked + " (" + tips
                + " fired the tip, " + none + " fired none)");
        assertTrue("tipping volleys checked", checked > 0);
        assertTrue("tipping volleys with leftovers or trouble:\n" + String.join("\n", bad), bad.isEmpty());
    }

    /**
     * Situation: every menu route, both alliances, both park sides, on plan (the partner tips when planned), guard on and guard off.
     * Expected: the guard never fires, and both runs are the same: the same events at the same times, the same pose and the same
     * outputs every loop (drive command, flywheel, feeder, gate, intake, shovel).
     */
    @Test
    public void onPlanTheGuardChangesNothing() {
        List<String> bad = new ArrayList<String>();
        for (Case c : routes()) {
            RouteAnalysis plan = c.route.analyze();
            RouteWorld on = world(plan, true);
            RouteWorld off = world(plan, false);
            String what = c.name;
            List<Pose2> posesOn = new ArrayList<Pose2>();
            List<Pose2> posesOff = new ArrayList<Pose2>();
            List<String> outOn = new ArrayList<String>();
            List<String> outOff = new ArrayList<String>();
            while (on.t < LIMIT + 1.0 && !on.executor.finished()) {
                on.tick();
                posesOn.add(on.pose());
                outOn.add(outputs(on.lastOut));
            }
            while (off.t < LIMIT + 1.0 && !off.executor.finished()) {
                off.tick();
                posesOff.add(off.pose());
                outOff.add(outputs(off.lastOut));
            }
            if (on.executor.parkGuardFired()) {
                bad.add(what + ": the guard fired on plan: " + firstGuardEvent(on));
                continue;
            }
            if (!sameEvents(on.executor.events(), off.executor.events()) || !samePoses(posesOn, posesOff) || !outOn.equals(outOff)) {
                bad.add(what + ": the run differs with the guard on");
            }
        }
        assertTrue("on-plan runs changed by the park guard:\n" + String.join("\n", bad), bad.isEmpty());
    }

    /**
     * Situation: every menu route, both alliances, both park sides, ideal and realistic drive, the partner tipping on time, 3 s late and
     * never (a route without a partner: once); the runner with the shipped run-time spares (Run.PARK_GUARD_MARGIN_SEC,
     * Run.LATE_VOLLEY_RUN_MARGIN_SEC) and with both at 0.
     * Expected: the same run on every loop (step, phase, pose, outputs) and the same events: the spare never changes an on-plan run
     * (user, 2026-12-17). 0.25 s would already shorten route 1's rear FLOWER collect (LEFT park, realistic drive).
     */
    @Test
    public void onPlanTheRunMarginsChangeNothing() {
        List<String> bad = new ArrayList<String>();
        int runs = 0;
        for (Case c : routes()) {
            RouteAnalysis plan = c.route.analyze();
            double tip = c.route.partnerTipSec();
            double[] tips = Double.isNaN(tip) ? new double[] {Double.POSITIVE_INFINITY} : new double[] {tip, tip + 3.0, Double.POSITIVE_INFINITY};
            for (boolean realistic : new boolean[] {false, true}) {
                for (double t : tips) {
                    RouteExecutor.Config shipped = RouteExecutor.Config.fromConstants();
                    RouteExecutor.Config none = RouteExecutor.Config.fromConstants();
                    none.parkGuardMarginSec = 0.0;
                    none.lateVolleyParkMarginSec = 0.0;
                    List<String> a = loops(plan, shipped, realistic, t);
                    List<String> b = loops(plan, none, realistic, t);
                    runs++;
                    if (!a.equals(b)) {
                        int i = 0;
                        while (i < Math.min(a.size(), b.size()) && a.get(i).equals(b.get(i))) {
                            i++;
                        }
                        bad.add(String.format(Locale.ROOT, "%s, %s drive, tip %.1f s: first difference at loop %d:%n  shipped %s%n  no spare %s",
                                c.name, realistic ? "realistic" : "ideal", t, i, i < a.size() ? a.get(i) : "-", i < b.size() ? b.get(i) : "-"));
                    }
                }
            }
        }
        System.out.println("on-plan runs with and without the run-time spare: " + runs);
        assertTrue("on-plan runs changed by the run-time spare:\n" + String.join("\n", bad), bad.isEmpty());
    }

    /** One run as text, a line per loop (step, phase, exact pose, outputs), then the events. */
    private static List<String> loops(RouteAnalysis plan, RouteExecutor.Config cfg, boolean realistic, double tipAt) {
        RouteWorld w = new RouteWorld(plan, cfg);
        w.realisticDrive = realistic;
        w.partnerTipAt = tipAt;
        List<String> out = new ArrayList<String>();
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            Pose2 p = w.pose();
            out.add(String.format(Locale.ROOT, "t=%.2f step %d %s %s %s %s | %s", w.t, w.executor.stepIndex() + 1, w.executor.phase(),
                    Double.doubleToLongBits(p.x), Double.doubleToLongBits(p.y), Double.doubleToLongBits(p.heading), outputs(w.lastOut)));
        }
        for (RouteExecutor.Event e : w.executor.events()) {
            out.add(String.format(Locale.ROOT, "event %s s step %d %s %s", Double.doubleToLongBits(e.timeSec), e.stepNumber, e.failure, e.text));
        }
        PoseStore.clear();
        return out;
    }

    /** The guard's margin (s) and time factor at the top of their tunable ranges (AutoPlanning.Run.PARK_GUARD_*). */
    private static final double EAGER_MARGIN_SEC = 2.0;
    private static final double EAGER_FACTOR = 2.0;

    private static String what(Case c, double[] late) {
        return String.format(Locale.ROOT, "%s, clock stops at %.0f s, stuck %.0f s from %.0f s", c.name, late[0], late[2], late[1]);
    }

    /** One loop's outputs as text: the drive command, flywheel, feeder, gate, intake and shovel. */
    private static String outputs(RouteExecutor.Outputs o) {
        DriveCommand d = o.drive;
        return String.format(Locale.ROOT, "%s %s %s %s %s %s %s %s | %s %s %s %s %s %s %s %s", d.kind, d.pose, d.leg == null ? "-" : d.leg.end(),
                d.waypoints == null ? "-" : d.waypoints.size(), d.speedFraction, d.forward, d.strafe, d.turn, o.setPose, o.flywheelTps,
                o.feederOn, o.feederCreep, o.gateOpen, o.intakeOn, o.shovelOut, o.shovelLift);
    }

    /**
     * Situation: every menu route, both alliances, both park sides, the partner tipping when planned, but the robot late: the AUTO
     * clock stops early (29 s, 28 s, ... 14 s: the same to the guard as a slow robot), or the robot is stuck for 3 or 6 s from 3, 8,
     * 13 or 18 s. Guard on and guard off.
     * Expected: the guard fires by itself, before the clock stops; every run that parks with the guard off also parks with it on;
     * no clock hold is cut (also with the guard's margin and factor at the top of their ranges); no clip and no POLLEN into a cell facing down that the run without the guard does not have too.
     */
    @Test
    public void aSelfFiringGuardParksWheneverTheRunWithoutItDoes() {
        List<String> bad = new ArrayList<String>();
        int runs = 0;
        int fired = 0;
        int parkedOn = 0;
        int parkedOff = 0;
        List<double[]> lates = new ArrayList<double[]>();     // {clock stop s, stuck from s, stuck for s}
        for (double clock = LIMIT - 1.0; clock >= 14.0 - 1e-9; clock -= 1.0) {
            lates.add(new double[] {clock, 0.0, 0.0});
        }
        for (double from : new double[] {3.0, 8.0, 13.0, 18.0}) {
            for (double sec : new double[] {3.0, 6.0}) {
                lates.add(new double[] {LIMIT, from, sec});
            }
        }
        for (Case c : routes()) {
            RouteAnalysis plan = c.route.analyze();
            for (double[] late : lates) {
                Run off = new Run(world(plan, false, late[0]));
                Run on = new Run(world(plan, true, late[0]));
                // the guard at the top of its tunable ranges (it leaves much earlier): it still never cuts a clock hold
                Run eager = new Run(world(plan, true, late[0], EAGER_MARGIN_SEC, EAGER_FACTOR));
                for (Run r : new Run[] {off, on, eager}) {
                    r.stuck(late[1], late[2]);
                    r.runUntilFinished(LIMIT + 1.0);
                }
                runs++;
                if (!eager.holdsCut.isEmpty()) {
                    bad.add(what(c, late) + ", margin 2 s, factor 2: " + eager.holdsCut);
                }
                String what = what(c, late);
                double at = guardSec(on.w);
                if (!Double.isNaN(at)) {
                    fired++;
                    if (at >= late[0]) {
                        bad.add(String.format(Locale.ROOT, "%s: the guard fired at %.2f s, after the clock stopped", what, at));
                    }
                }
                boolean offParks = parked(off.w);
                boolean onParks = parked(on.w);
                parkedOff += offParks ? 1 : 0;
                parkedOn += onParks ? 1 : 0;
                if (offParks && !onParks) {
                    bad.add(String.format(Locale.ROOT, "%s: parks with the guard off, not with it on (guard at %.2f s: %s; ends at %s, %s)", what, at,
                            firstGuardEvent(on.w), on.w.pose(), on.w.executor.stoppedBy()));
                }
                // a clip or a shot at a cell facing down counts only if the run without the guard has none (a stuck robot may clip anyway)
                boolean clip = on.w.clipTicks > 0 && off.w.clipTicks == 0;
                boolean downCell = on.w.shotsAtDownCell > off.w.shotsAtDownCell;
                if (!on.holdsCut.isEmpty() || clip || downCell) {
                    bad.add(what + ": " + on.holdsCut + (clip ? " clip: " + on.w.firstClip : "") + (downCell ? " G417" : ""));
                }
            }
        }
        System.out.println(String.format(Locale.ROOT, "late runs: %d, guard fired in %d, parked with the guard on %d, off %d", runs, fired,
                parkedOn, parkedOff));
        assertTrue("the guard fired by itself", fired > 0);
        assertTrue("late runs where the guard did worse:\n" + String.join("\n", bad), bad.isEmpty());
    }

    private static String firstGuardEvent(RouteWorld w) {
        for (RouteExecutor.Event e : w.executor.events()) {
            if (e.text.startsWith("park guard")) {
                return String.format(Locale.ROOT, "%.2f s step %d: %s", e.timeSec, e.stepNumber, e.text);
            }
        }
        return "?";
    }

    private static boolean sameEvents(List<RouteExecutor.Event> a, List<RouteExecutor.Event> b) {
        if (a.size() != b.size()) {
            return false;
        }
        for (int i = 0; i < a.size(); i++) {
            RouteExecutor.Event x = a.get(i);
            RouteExecutor.Event y = b.get(i);
            if (x.timeSec != y.timeSec || x.stepNumber != y.stepNumber || !x.text.equals(y.text) || x.failure != y.failure) {
                return false;
            }
        }
        return true;
    }

    private static boolean samePoses(List<Pose2> a, List<Pose2> b) {
        if (a.size() != b.size()) {
            return false;
        }
        for (int i = 0; i < a.size(); i++) {
            Pose2 x = a.get(i);
            Pose2 y = b.get(i);
            if (x.x != y.x || x.y != y.y || x.heading != y.heading) {
                return false;
            }
        }
        return true;
    }

    /** The guard's own numbers stay the shipped ones in these runs. */
    @Test
    public void theRunsUseTheShippedGuard() {
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        assertTrue("guard on", cfg.parkGuardOn);
        assertEquals(AutoPlanning.Run.PARK_GUARD_MARGIN_SEC, cfg.parkGuardMarginSec, 0.0);
        assertEquals(AutoPlanning.Run.PARK_GUARD_TIME_FACTOR, cfg.parkGuardTimeFactor, 0.0);
    }
}
