package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/**
 * Drives the two PARTNER TEAMS routes (M^2 for TEAM M, WATER BEARS for COASTSIDE CIRCUITS) with the real {@link RouteExecutor} on the
 * simulated robot, both alliances: the partner tipping at the time the route assumes (8 s), at the latest tip the text promises, never,
 * and with a robot slower than the plan. Every tick checks the partner rules: M^2 is out of Team M's spot by 13.5 s and out from under the
 * HIVE and its spill zone by 15.5 s; WATER BEARS stays out of Coastside's crossing from 9 to 11 s.
 */
public class PartnerTeamRoutesSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    private static final double SETTLE = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /** What the partner-rule watch saw during one run. */
    private static final class Watch {
        /** Last time (s) the robot was under the HIVE frame or in the rear cell's spill zone (M^2); NaN if never. */
        double lastUnderOrInSpill = Double.NaN;
        /** Last time (s) the robot was under the HIVE frame; NaN if never. */
        double lastUnder = Double.NaN;
        /** First time (s) the robot touched Team M's spot after it must be clear of it (M^2); NaN if never. */
        double inTeamMSpot = Double.NaN;
        /** First time (s) the robot touched Coastside's crossing between 9 and 11 s (WATER BEARS); NaN if never. */
        double inCoastsideCrossing = Double.NaN;
    }

    private static Watch watch(RouteWorld w) {
        Watch seen = new Watch();
        Rect frame = w.plan.field().hiveFrame();
        Rect rearSpill = w.plan.field().spillZone(w.plan.field().alliance(), w.plan.field().initialUpSide().opposite());
        Rect teamM = PartnerTeamRoutes.inFrame(w.plan, PartnerTeamRoutes.TEAM_M_SPOT);
        Rect crossing = PartnerTeamRoutes.inFrame(w.plan, PartnerTeamRoutes.COASTSIDE_CROSSING);
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            Footprint f = Footprint.of(w.pose());
            if (f.overlaps(frame) || f.overlaps(rearSpill)) {
                seen.lastUnderOrInSpill = w.t;
            }
            if (f.overlaps(frame)) {
                seen.lastUnder = w.t;
            }
            if (Double.isNaN(seen.inTeamMSpot) && w.t >= PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC && f.overlaps(teamM)) {
                seen.inTeamMSpot = w.t;
            }
            if (Double.isNaN(seen.inCoastsideCrossing) && w.t >= PartnerTeamRoutes.COASTSIDE_CROSSING_FROM_SEC
                    && w.t <= PartnerTeamRoutes.COASTSIDE_PARKED_SEC && f.overlaps(crossing)) {
                seen.inCoastsideCrossing = w.t;
            }
        }
        return seen;
    }

    private static boolean isM2(AutoRoute r) {
        return r.id().equals(PartnerTeamRoutes.M2);
    }

    /** POLLEN in the volley: M^2 fires 2 (Team M's 4 make 6, no tip over our robot), WATER BEARS all 4. */
    private static int volley(AutoRoute r) {
        return isM2(r) ? PartnerTeamRoutes.M2_VOLLEY : PartnerTeamRoutes.WATER_BEARS_VOLLEY;
    }

    /** 4 POLLEN out of each FLOWER: M^2 releases one FLOWER, WATER BEARS two. */
    private static int flowerPollen(AutoRoute r) {
        return isM2(r) ? GameRules.FLOWER_POLLEN : 2 * GameRules.FLOWER_POLLEN;
    }

    /** Runs the route with the partner tipping at {@code tipAt} (s), watching the partner rules. */
    private static Watch run(RouteWorld w, AutoRoute r, double tipAt, String what) {
        w.partnerTipAt = tipAt;
        Watch seen = watch(w);
        assertPartnerRules(what, r, seen);
        return seen;
    }

    /** The partner rules, checked on the simulated robot (not on the plan). */
    private static void assertPartnerRules(String what, AutoRoute r, Watch seen) {
        if (isM2(r)) {
            assertTrue(what + ": in Team M's spot at " + seen.inTeamMSpot, Double.isNaN(seen.inTeamMSpot));
            assertTrue(what + ": under the HIVE or in its spill zone until " + seen.lastUnderOrInSpill,
                    seen.lastUnderOrInSpill <= PartnerTeamRoutes.M2_SAFE_BY_SEC);
        } else {
            assertTrue(what + ": in Coastside's crossing at " + seen.inCoastsideCrossing, Double.isNaN(seen.inCoastsideCrossing));
            assertTrue(what + ": under the HIVE at " + seen.lastUnder, Double.isNaN(seen.lastUnder));
        }
    }

    /**
     * A simulated world on the realistic drive (speeds that lag, as on the robot): the FLOWER wiggle brakes near each slide's end,
     * and on the ideal drive (speed jumps at once) that eases in slowly, so these timing checks would run out of time there only.
     */
    private static RouteWorld world(RouteAnalysis plan) {
        RouteWorld w = new RouteWorld(plan);
        w.realisticDrive = true;
        return w;
    }

    /** What every run needs: done in time, no clip, every FLOWER released, no POLLEN taken, parked in the zone off every wall. */
    private static void assertFinishedAndParked(String what, AutoRoute r, RouteWorld w) {
        assertTrue(what + ": finished at " + w.t + " s: " + w.lastOut.status.line(), w.executor.finished());
        assertTrue(what + ": inside the AUTO limit, ended at " + w.t, w.t <= LIMIT + 2 * RouteWorld.DT);
        assertEquals(what + ": no clip of a wall, the HIVE or a FLOWER plate; first " + w.firstClip, 0, w.clipTicks);
        assertEquals(what + ": every FLOWER gave all its POLLEN", flowerPollen(r), w.releasedFromFlowers);
        assertEquals(what + ": the robot took none of it", 4 - w.shotsFired, w.balls);
        assertTrue(what + ": never more than 4 (G407): " + w.maxHeld, w.maxHeld <= GameRules.POLLEN_CAPACITY);
        assertEquals(what + ": the runner counts what the simulation holds", w.balls, w.executor.pollenHeld());
        assertEquals(what + ": it did not run out of time", "", w.executor.stoppedBy());
        Footprint f = Footprint.of(w.pose());
        assertNotNull(what + ": in the LOADING ZONE at " + w.pose(), f.clippedBounds(w.plan.field().ownLoadingZone()));
        Rect b = f.bounds();
        double m = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN - 0.5;      // half an inch for the simulated follower's stopping error
        double s = w.field.size();
        assertTrue(what + ": off every wall (LEAVE) at " + w.pose(), b.minX >= m && b.minY >= m && b.maxX <= s - m && b.maxY <= s - m);
    }

    /** The team routes where the partner tips first (M&Ms is ours to tip: the all-routes sim tests cover it). */
    private static List<AutoRoute> partnerTipRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute r : PartnerTeamRoutes.routes()) {
            if (!r.id().equals(PartnerTeamRoutes.M_AND_MS)) {
                out.add(r);
            }
        }
        return out;
    }

    @Test
    public void withThePartnerTippingOnTimeBothRoutesShootReleaseEveryFlowerAndPark() {
        for (AutoRoute red : partnerTipRoutes()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                double tipAt = r.partnerTipSec();
                String what = r.id() + "/" + a + ", tip at " + tipAt;
                RouteWorld w = world(r.analyze());
                run(w, r, tipAt, what);
                assertFinishedAndParked(what, r, w);
                assertEquals(what + ": the volley was fired", volley(r), w.shotTimes.size());
                assertEquals(what + ": all into the cell that came up", volley(r), w.shotsIntoUpCell);
                for (double shot : w.shotTimes) {
                    assertTrue(what + ": a POLLEN left at " + shot + " s, before the cell was seen UP for " + SETTLE + " s", shot >= tipAt + SETTLE);
                }
                assertFalse(what, w.executor.tipNeverConfirmed());
                assertTrue(what + ": nothing failed: " + w.executor.failures(), w.executor.failures().isEmpty());
            }
        }
    }

    @Test
    public void withNoTipBothRoutesSkipTheVolleyButStillReleaseEveryFlowerAndPark() {
        for (AutoRoute red : partnerTipRoutes()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                String what = r.id() + "/" + a + ", no tip";
                RouteWorld w = world(r.analyze());
                run(w, r, Double.POSITIVE_INFINITY, what);
                assertFinishedAndParked(what, r, w);
                assertEquals(what + ": no POLLEN left the robot", 0, w.shotTimes.size());
                assertEquals(what + ": it still holds its 4 pre-loads", 4, w.balls);
                assertTrue(what, w.executor.tipNeverConfirmed());
                assertTrue(what + ": the reason is recorded: " + w.executor.failures(), w.executor.failures().toString().contains("gave up waiting"));
            }
        }
    }

    /** Route time (s) when the simulated robot starts its WAIT_FOR_TIP (the partner tips on time). */
    private static double simulatedWaitStart(AutoRoute r) {
        RouteWorld w = world(r.analyze());
        w.partnerTipAt = r.partnerTipSec();
        while (w.t < LIMIT && (w.lastOut == null || w.lastOut.status.phase != RouteExecutor.Phase.WAITING_FOR_TIP)) {
            w.tick();
        }
        return w.t;
    }

    /**
     * Situation (review): the simulated robot drives faster than the plan, so it reached the wait early and hid a give-up time that left
     * no room for the camera's 0.5 s steady count. Expected: held back at the start so it reaches the wait 0.2 s LATER than the plan,
     * the robot still sees the tip in time and fires its volley.
     */
    @Test
    public void aRobotSlowerThanThePlanStillGetsTheVolley() {
        for (AutoRoute red : partnerTipRoutes()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                double planned = PartnerTeamRoutes.waitStart(r.analyze());
                double delay = Math.max(0.0, planned - simulatedWaitStart(r)) + 0.2;
                RouteWorld w = world(r.analyze());
                w.partnerTipAt = r.partnerTipSec();
                w.frozen = true;
                w.runFor(delay);
                w.frozen = false;
                w.runUntilFinished(LIMIT + 1.0);
                String what = r.id() + "/" + a + ", held back " + delay + " s";
                assertEquals(what + ": the volley was fired; " + w.executor.failures(), volley(r), w.shotTimes.size());
                assertTrue(what + ": finished at " + w.t, w.executor.finished());
                assertEquals(what + ": it did not run out of time", "", w.executor.stoppedBy());
            }
        }
    }

    @Test
    public void aTipAtTheLatestTimeTheTextPromisesStillGetsTheVolley() {
        for (AutoRoute red : partnerTipRoutes()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                double tipAt = PartnerTeamRoutes.quotedLatestTip(r.analyze());      // the latest tip the text promises (with its margin)
                String what = r.id() + "/" + a + ", late tip at " + tipAt;
                RouteWorld w = world(r.analyze());
                run(w, r, tipAt, what);
                assertFinishedAndParked(what, r, w);
                assertEquals(what + ": the volley was fired", volley(r), w.shotTimes.size());
            }
        }
    }

    /**
     * Situation: WATER BEARS holds until 11.0 s on the route clock. Expected: the simulated robot (which may drive faster than the plan)
     * does not leave the hold before 11.0 s, so it never meets Coastside crossing into the zone.
     */
    @Test
    public void waterBearsLeavesTheHoldOnlyAtTheClockTime() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = PartnerTeamRoutes.routes().get(1).forAlliance(a);
            RouteWorld w = world(r.analyze());
            w.partnerTipAt = r.partnerTipSec();
            double holdStart = Double.NaN;
            double holdEnd = Double.NaN;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                boolean waiting = w.lastOut.status.phase == RouteExecutor.Phase.WAITING;
                if (waiting && Double.isNaN(holdStart)) {
                    holdStart = w.t;
                }
                if (!waiting && !Double.isNaN(holdStart) && Double.isNaN(holdEnd)) {
                    holdEnd = w.t;
                }
            }
            assertTrue(a + ": finished in time", w.executor.finished() && w.t <= LIMIT);
            // With the slower wiggle (2026-12-11) the robot can reach the hold after the clock time: then it does not wait at all.
            if (!Double.isNaN(holdStart)) {
                assertTrue(a + ": left the hold at " + holdEnd, holdEnd >= PartnerTeamRoutes.COASTSIDE_PARKED_SEC);
                assertTrue(a + ": left the hold at " + holdEnd, holdEnd <= PartnerTeamRoutes.COASTSIDE_PARKED_SEC + 2 * RouteWorld.DT);
            }
        }
    }

    /**
     * Situation (user, 2026-12-07): M^2 shoots by the rear wall where it starts, after a 1.7 in settle move (about the runner's 1.5 in
     * arrival tolerance). Expected, both alliances, tip on time: the runner really drives the settle leg (a tiny first leg must get
     * within a quarter of its length, not count as done almost at once), so the robot is near the shooting spot when it
     * starts to wait and on it when it fires, its back on the cell within the camera's band, its outline never into a wall, and from
     * the wait until the volley is over at least WALL_CLEARANCE_IN (0.25 in) off every wall.
     */
    @Test
    public void m2SettlesOntoItsShootingSpotBeforeItWaitsAndShoots() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = PartnerTeamRoutes.routes().get(0).forAlliance(a);
            RouteAnalysis plan = r.analyze();
            Pose2 spot = plan.step(3).shootPose;
            double settle = r.startPose().distanceTo(spot);
            RouteWorld w = world(plan);
            w.partnerTipAt = r.partnerTipSec();
            Pose2 atWait = null;
            Pose2 atShot = null;
            double wallGap = Double.POSITIVE_INFINITY;
            double wallGapSettled = Double.POSITIVE_INFINITY;
            while (w.t < LIMIT + 1.0 && !w.executor.finished() && w.executor.stepIndex() <= 3) {
                w.tick();
                if (atWait == null && w.lastOut.status.phase == RouteExecutor.Phase.WAITING_FOR_TIP) {
                    atWait = w.pose();
                }
                if (atShot == null && !w.shotTimes.isEmpty()) {
                    atShot = w.pose();
                }
                Rect b = Footprint.of(w.pose()).bounds();
                double s = w.field.size();
                double gap = Math.min(Math.min(b.minX, b.minY), Math.min(s - b.maxX, s - b.maxY));
                wallGap = Math.min(wallGap, gap);
                if (atWait != null) {
                    wallGapSettled = Math.min(wallGapSettled, gap);
                }
            }
            String what = r.id() + "/" + a;
            assertNotNull(what + ": waited", atWait);
            assertNotNull(what + ": fired", atShot);
            assertTrue(what + ": " + atWait + " when it starts to wait, " + spot + " planned",
                    atWait.distanceTo(spot) <= 0.25 * settle + 0.05);
            assertTrue(what + ": " + atShot + " at the first shot", atShot.distanceTo(spot) <= 0.25);
            assertTrue(what + ": heading at the first shot " + atShot.headingDegrees(),
                    Math.toDegrees(Angles.distance(atShot.heading, spot.heading))
                            <= PartnerTeamRoutes.M2_AIM_BAND_DEG);
            assertTrue(what + ": closest to a wall " + wallGap + " in (the start is ON it)", wallGap >= -1e-9);
            assertTrue(what + ": closest to a wall from the wait " + wallGapSettled + " in",
                    wallGapSettled >= AutoAimSettings.AutoShoot.WALL_CLEARANCE_IN - 1e-6);
        }
    }

    /**
     * Situation (review): WATER BEARS on time, but the robot is stuck for 0.3 s (or 0.5 s) on the drive past Coastside, 0.3 s into it
     * (a brush past Coastside, a slow follower). Before, a 0.25 s stall made it give up and skip all 4 shots. Expected: it still fires
     * all 4, never under the HIVE, and parks in time (the second release is cut short if needed).
     * 0.5 s, was 1.0 s: with the slower wiggle slides (2026-12-11) the first release ends at about 11.0 s on the simulated drive (10.3 s
     * planned, 9.5 s before), the 11 s hold no longer soaks any of it up, and the robot reaches the wait about 0.5 s after the plan: about
     * 0.75 s is left before the give-up time (unchanged), not the 1.3 s the plan shows.
     */
    @Test
    public void waterBearsStuckOnTheDrivePastCoastsideStillShootsAll4() {
        for (double stall : new double[] {0.3, 0.5}) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = PartnerTeamRoutes.routes().get(1).forAlliance(a);
                RouteAnalysis plan = r.analyze();
                int driveStep = -1;
                for (RouteAnalysis.StepInfo info : plan.steps()) {
                    if (info.step instanceof Step.WaitForTip) {
                        driveStep = info.index - 1;       // the drive past Coastside ends at the wait
                    }
                }
                RouteWorld w = world(plan);
                w.partnerTipAt = r.partnerTipSec();
                double stallFrom = Double.NaN;
                while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                    if (Double.isNaN(stallFrom) && w.lastOut != null && w.lastOut.status.stepNumber - 1 == driveStep) {
                        stallFrom = w.t + 0.3;
                    }
                    w.frozen = !Double.isNaN(stallFrom) && w.t >= stallFrom && w.t < stallFrom + stall;
                    w.tick();
                }
                String what = r.id() + "/" + a + ", stuck " + stall + " s past Coastside";
                assertFalse(what + ": " + w.executor.failures(), w.executor.tipNeverConfirmed());
                assertEquals(what + ": all 4 fired; " + w.executor.failures(), PartnerTeamRoutes.WATER_BEARS_VOLLEY, w.shotTimes.size());
                assertTrue(what + ": finished at " + w.t, w.executor.finished() && w.t <= LIMIT + 2 * RouteWorld.DT);
                assertEquals(what + ": it did not run out of time", "", w.executor.stoppedBy());
                assertNotNull(what + ": parked", Footprint.of(w.pose()).clippedBounds(w.plan.field().ownLoadingZone()));
            }
        }
    }

    /**
     * Situation (review): M^2 with a weak flywheel that sits just under the shot counter's dip line (still inside the at-speed window). Before,
     * the feeder let all 4 POLLEN out (4 + Team M's 4 tip the rear cell) and the volley ran to 16.2 s, under the HIVE when Team M's shot
     * can tip it. Expected, for flywheels from 90 to 100 % of the target and a tip on time or at the promised latest: never more than
     * M2_VOLLEY (2) POLLEN leave the robot, and the volley step is over by its end-by time.
     */
    @Test
    public void m2NeverFiresAFourthPollenAndEndsItsVolleyInTimeWithAWeakFlywheel() {
        AutoRoute r = PartnerTeamRoutes.routes().get(0);
        RouteAnalysis plan = r.analyze();
        double endBy = ((Step.Shoot) r.step(3)).endBySec();
        for (double frac : new double[] {1.0, 0.96, 0.95, 0.94, 0.935, 0.93, 0.92, 0.90}) {
            for (double tipAt : new double[] {r.partnerTipSec(), PartnerTeamRoutes.quotedLatestTip(plan)}) {
                RouteWorld w = world(plan);
                w.partnerTipAt = tipAt;
                w.flyMaxFrac = frac;
                double volleyOver = Double.NaN;
                while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                    w.tick();
                    if (Double.isNaN(volleyOver) && w.lastOut.status.stepNumber - 1 > 3) {
                        volleyOver = w.t;
                    }
                }
                String what = "flywheel " + frac + ", tip " + tipAt;
                assertTrue(what + ": " + w.shotTimes, w.shotTimes.size() <= PartnerTeamRoutes.M2_VOLLEY);
                assertTrue(what + ": volley over at " + volleyOver, volleyOver <= endBy + 2 * RouteWorld.DT);
                assertTrue(what + ": finished at " + w.t, w.executor.finished());
            }
        }
    }

    /**
     * Situation (review): WATER BEARS, Coastside tips at the latest time the text promises and the flywheel only reaches 95 %, so the
     * volley ends late (about 21.9 s). Before, the rear-wall FLOWER release was skipped whole (only 4 POLLEN out, about 6 s of AUTO
     * unused). Expected: the second release is cut short, not skipped: more than 4 FLOWER POLLEN out, parked in the zone by 30 s.
     */
    @Test
    public void waterBearsAfterALateSlowVolleyCutsTheSecondReleaseShortInsteadOfSkippingIt() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = PartnerTeamRoutes.routes().get(1).forAlliance(a);
            RouteAnalysis plan = r.analyze();
            RouteWorld w = world(plan);
            w.flyMaxFrac = 0.95;
            w.partnerTipAt = PartnerTeamRoutes.quotedLatestTip(plan);
            w.runUntilFinished(LIMIT + 1.0);
            String what = r.id() + "/" + a + ", late tip, 95 % flywheel";
            assertEquals(what + ": the volley was fired; " + w.executor.failures(), PartnerTeamRoutes.WATER_BEARS_VOLLEY, w.shotTimes.size());
            assertTrue(what + ": part of the second FLOWER released, got " + w.releasedFromFlowers + "; " + w.executor.failures(),
                    w.releasedFromFlowers > GameRules.FLOWER_POLLEN);
            assertTrue(what + ": finished at " + w.t, w.executor.finished() && w.t <= LIMIT + 2 * RouteWorld.DT);
            assertEquals(what + ": it did not run out of time", "", w.executor.stoppedBy());
            assertNotNull(what + ": parked", Footprint.of(w.pose()).clippedBounds(w.plan.field().ownLoadingZone()));
        }
    }

    /**
     * Situation (review): WATER BEARS' first wiggle (red-wall FLOWER) holds 0.1 s longer at each push and release (1.0 s in all over its 5
     * cycles). With 5 + 5 wiggles (user, 2026-12-05) the robot reaches the hold after 11.0 s, so only the second release's spare wiggle
     * soaks this up (before, with 4 + 4, the hold and the 2 s margin took 3.2 s). Expected: all 4 POLLEN of the first FLOWER released
     * with no "ran short of time" PROBLEM (the runner cuts the LAST spare first), then the route parks in time.
     */
    @Test
    public void waterBearsSlowFirstWiggleUsesTheLastSpareAndReleasesAllFour() {
        double push = BioBuzzConstants.Auto.FLOWER_WIGGLE_PUSH_HOLD_SEC;
        double release = BioBuzzConstants.Auto.FLOWER_WIGGLE_RELEASE_HOLD_SEC;
        try {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = PartnerTeamRoutes.routes().get(1).forAlliance(a);
                RouteAnalysis plan = r.analyze();        // planned with the normal holds
                int firstFlower = -1;
                for (RouteAnalysis.StepInfo info : plan.steps()) {
                    if (info.press != null) {
                        firstFlower = info.index;
                        break;
                    }
                }
                RouteWorld w = world(plan);
                w.partnerTipAt = r.partnerTipSec();
                BioBuzzConstants.Auto.FLOWER_WIGGLE_PUSH_HOLD_SEC = push + 0.1;          // 5 cycles x 0.2 s = 1.0 s slower holds
                BioBuzzConstants.Auto.FLOWER_WIGGLE_RELEASE_HOLD_SEC = release + 0.1;
                int firstRelease = -1;
                while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                    w.tick();
                    if (firstRelease < 0 && w.executor.stepIndex() > firstFlower) {
                        firstRelease = w.releasedFromFlowers;
                        BioBuzzConstants.Auto.FLOWER_WIGGLE_PUSH_HOLD_SEC = push;
                        BioBuzzConstants.Auto.FLOWER_WIGGLE_RELEASE_HOLD_SEC = release;
                    }
                }
                String what = r.id() + "/" + a + ", first wiggle 1.0 s slower";
                assertEquals(what + ": all 4 out of the first FLOWER; " + w.executor.failures(), GameRules.FLOWER_POLLEN, firstRelease);
                assertFalse(what + ": " + w.executor.failures(), w.executor.failures().toString().contains("ran short of time"));
                assertTrue(what + ": finished at " + w.t, w.executor.finished() && w.t <= LIMIT + 2 * RouteWorld.DT);
                assertEquals(what + ": it did not run out of time", "", w.executor.stoppedBy());
                assertNotNull(what + ": parked", Footprint.of(w.pose()).clippedBounds(w.plan.field().ownLoadingZone()));
            }
        } finally {
            BioBuzzConstants.Auto.FLOWER_WIGGLE_PUSH_HOLD_SEC = push;
            BioBuzzConstants.Auto.FLOWER_WIGGLE_RELEASE_HOLD_SEC = release;
        }
    }

    /**
     * Situation (review): Auto.AIM_AFTER_PRESPIN_SEC = 2.0 (Kinetic accepts it, no INIT warning). The M^2 give-up was raised only to the
     * planned tip confirm (8.5 s), so the camera, one frame late, never confirmed an on-time tip in time: the volley was always
     * skipped. Expected: an on-time tip still gets the volley, and the robot is out from under the HIVE by 15.5 s.
     */
    @Test
    public void m2WithTheLongestAimAfterPreSpinStillShootsAnOnTimeTip() {
        double aim = BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC;
        try {
            BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC = BioBuzzConstants.Auto.AIM_SPINUP_SEC;
            for (Alliance a : Alliance.values()) {
                AutoRoute r = PartnerTeamRoutes.routes().get(0).forAlliance(a);
                String what = r.id() + "/" + a + ", AIM_AFTER_PRESPIN_SEC " + BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC;
                RouteWorld w = world(r.analyze());
                run(w, r, r.partnerTipSec(), what);
                assertTrue(what + ": the volley was fired; " + w.executor.failures(), w.shotTimes.size() >= 1);
                assertTrue(what + ": never more than " + PartnerTeamRoutes.M2_VOLLEY, w.shotTimes.size() <= PartnerTeamRoutes.M2_VOLLEY);
                assertTrue(what + ": finished at " + w.t, w.executor.finished() && w.t <= LIMIT + 2 * RouteWorld.DT);
            }
        } finally {
            BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC = aim;
        }
    }
}
