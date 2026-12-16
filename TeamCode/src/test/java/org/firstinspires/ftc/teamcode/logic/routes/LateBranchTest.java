package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.junit.Test;

/**
 * Tests the LATE branch of a camera wait ({@code AutoRoute.Builder.lateAfter} and {@code fullPlanOnly}): the planner plans both
 * branches, the validator checks both, and the TIP 2 routes (routes 2 and 3, since 2026-12-16) use it: a tip seen by the switch time
 * gets the full plan, a later one gets shoot 4, collect, PARK holding 4.
 */
public class LateBranchTest {
    private static final double EPS = 1e-9;
    private static final double SETTLE = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;

    private static AutoRoute merged() {
        return RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK);
    }

    private static Step.WaitForTip waitOf(RouteAnalysis a) {
        return (Step.WaitForTip) a.lateBranchWait().step;
    }

    /**
     * Situation: a small route at the rear shot: wait (switch at {@code switchSec}), shoot 4, a full-plan-only volley, drive into the
     * zone, park.
     */
    private static AutoRoute.Builder small(double giveUpSec, double switchSec) {
        Pose2 s = FlowerRoutes.B6_START;
        Pose2 shot = FlowerRoutes.REAR_FLOWER_SHOT;
        Pose2 park = PartnerTipRoutes.PARK_1;
        return AutoRoute.builder("late_test").partnerTipsFirst(5.0).title("TIP 2: test").description("d").startTile("B6")
                .start(s.x, s.y, s.headingDegrees())
                .driveConstant(s.x, FlowerRoutes.REAR_FLOWER_LINE_UP.y, 90.0)
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, FlowerRoutes.REAR_SHOT_BEND_Y)
                .waitForTip(giveUpSec).giveUpByAutoEnd().lateAfter(switchSec)
                .shootUp(shot.x, shot.y, shot.headingDegrees(), 2)
                .shootUp(shot.x, shot.y, shot.headingDegrees(), 2).fullPlanOnly()
                .driveLinear(park.x, park.y, park.headingDegrees())
                .park(park.x, park.y, park.headingDegrees());
    }

    /** Situation: the builder. Expected: lateAfter marks the last wait, fullPlanOnly the last step; both are kept for BLUE. */
    @Test
    public void theBuilderMarksTheWaitAndTheFullPlanSteps() {
        AutoRoute r = small(20.0, 10.0).build();
        Step.WaitForTip w = (Step.WaitForTip) r.step(3);
        assertTrue(w.hasLateBranch());
        assertEquals(10.0, w.lateAfterSec(), EPS);
        assertTrue(w.describe(), w.describe().contains("late branch"));
        assertFalse(r.fullPlanOnly(4));
        assertTrue(r.fullPlanOnly(5));
        assertTrue(r.hasFullPlanOnlySteps());
        AutoRoute blue = r.forAlliance(Alliance.BLUE);
        assertTrue(blue.fullPlanOnly(5));
        assertEquals(10.0, ((Step.WaitForTip) blue.step(3)).lateAfterSec(), EPS);
        assertFalse("a plain wait has no late branch", new Step.WaitForTip(20.0, "").hasLateBranch());
    }

    /**
     * Situation: the late plan of the small route.
     * Expected: the tip at switch - settle (seen at the switch); the full-plan-only volley is skipped (no time, nothing fired); the rest
     * runs and parks; the plan is marked late.
     */
    @Test
    public void theLatePlanSkipsTheFullPlanStepsAndStillParks() {
        RouteAnalysis a = small(20.0, 10.0).build().analyze();
        assertFalse(a.isLatePlan());
        RouteAnalysis late = a.latePlan();
        assertNotNull(late);
        assertTrue(late.isLatePlan());
        assertEquals(10.0 - SETTLE, late.partnerTipSec(), 1e-6);
        assertTrue(late.step(5).skipped);
        assertEquals(0.0, late.step(5).durationSec, EPS);
        assertFalse(late.step(4).skipped);
        assertEquals("only the first 2", 2, late.pollenShot());
        assertEquals(4, a.pollenShot());
        assertTrue(late.park());
        assertTrue(late.leave());
        assertNull("a route with no late branch has no late plan", RouteCatalog.byId(PartnerTeamRoutes.WATER_BEARS).analyze().latePlan());
    }

    /** Situation: the latest partner tip of a route with a late branch. Expected: no later than the switch time less the settle time. */
    @Test
    public void theLatestPartnerTipIsCappedBySwitch() {
        RouteAnalysis a = small(20.0, 8.0).build().analyze();
        assertEquals(8.0 - SETTLE, a.latestPartnerTipSec(), 1e-6);
    }

    /**
     * Situation: the validator on wrong late branches.
     * Expected: a switch time at or after the give-up, or before the assumed tip is confirmed, is a TIP_ASSUMPTION WARN on the wait.
     */
    @Test
    public void aSwitchTimeOutsideTheWaitIsAWarn() {
        List<Issue> never = RouteValidator.check(small(12.0, 12.0).build());
        assertTrue(never.toString(), has(never, 3, "the late branch never runs"));
        List<Issue> early = RouteValidator.check(small(20.0, 4.0).build());
        assertTrue(early.toString(), has(early, 3, "so the planned run is the late branch"));
        List<Issue> fine = RouteValidator.check(small(20.0, 10.0).build());
        assertFalse(fine.toString(), has(fine, 3, "the late branch never runs") || has(fine, 3, "so the planned run is the late branch"));
    }

    /**
     * Situation: the drive into the zone is also full-plan-only, so in the late branch the PARK step has to move the robot itself.
     * Expected: the validator checks the late branch's steps and names the branch ("LATE BRANCH"); the full plan alone has no such finding.
     */
    @Test
    public void theValidatorChecksTheLateBranchToo() {
        Pose2 park = PartnerTipRoutes.PARK_1;
        AutoRoute.Builder b = small(20.0, 10.0);
        AutoRoute r = AutoRoute.builder("late_park_test").partnerTipsFirst(5.0).title("TIP 2: test").description("d").startTile("B6")
                .start(FlowerRoutes.B6_START.x, FlowerRoutes.B6_START.y, 90.0)
                .driveConstant(FlowerRoutes.B6_START.x, FlowerRoutes.REAR_FLOWER_LINE_UP.y, 90.0)
                .driveConstant(FlowerRoutes.REAR_FLOWER_SHOT.x, FlowerRoutes.REAR_FLOWER_SHOT.y, FlowerRoutes.REAR_FLOWER_SHOT.headingDegrees())
                    .via(FlowerRoutes.REAR_FLOWER_SHOT.x, FlowerRoutes.REAR_SHOT_BEND_Y)
                .waitForTip(20.0).giveUpByAutoEnd().lateAfter(10.0)
                .shootUp(FlowerRoutes.REAR_FLOWER_SHOT.x, FlowerRoutes.REAR_FLOWER_SHOT.y, FlowerRoutes.REAR_FLOWER_SHOT.headingDegrees(), 4)
                .driveLinear(park.x, park.y, park.headingDegrees()).fullPlanOnly()
                .park(park.x, park.y, park.headingDegrees())
                .build();
        boolean late = false;
        for (Issue i : RouteValidator.check(r)) {
            late |= i.message.startsWith("LATE BRANCH (tip seen after 10.0 s): ") && i.stepIndex == 6;
        }
        assertTrue(RouteValidator.check(r).toString(), late);
        for (Issue i : RouteValidator.check(b.build())) {
            assertFalse(i.toString(), i.message.startsWith("LATE BRANCH"));
        }
    }

    /**
     * Situation: route 2 (the merged partner FLOWER route).
     * Expected: the switch time is the full plan's latest give-up less the runner's late-volley park margin, rounded down; the give-up is
     * the late branch's latest (rounded down) and after the switch; both count to the end of AUTO.
     */
    @Test
    public void theMergedRoutesSwitchAndGiveUpAreTheLatestEachBranchAllows() {
        RouteAnalysis a = merged().analyze();
        RouteAnalysis.StepInfo wait = a.lateBranchWait();
        assertNotNull(wait);
        Step.WaitForTip w = waitOf(a);
        assertTrue(w.giveUpByAutoEnd());
        double switchSec = a.lateAfterSec(wait);
        double fullLatest = a.latestGiveUpSec(wait);
        double expected = Math.floor((fullLatest - AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC) * 10.0) / 10.0;
        assertEquals(expected, switchSec, 1e-6);
        assertTrue("the switch leaves the full plan time to park: " + switchSec + " / " + fullLatest, switchSec <= fullLatest);
        RouteAnalysis late = a.latePlan();
        double lateLatest = late.latestGiveUpSec(late.step(wait.index));
        assertTrue(w.giveUpSec() + " / " + lateLatest, w.giveUpSec() <= lateLatest + EPS);
        assertTrue(w.giveUpSec() + " / " + lateLatest, w.giveUpSec() > lateLatest - 0.1 - EPS);
        assertTrue(w.giveUpSec() > switchSec);
        assertTrue(merged().description().contains(String.format(java.util.Locale.ROOT, "SEEN BY %.1f s", switchSec)));
        assertTrue(merged().description().contains(String.format(java.util.Locale.ROOT, "up to %.1f s", w.giveUpSec())));
    }

    /**
     * Situation: the three outcomes of route 2 and route 3 (its LATE branch since 2026-12-16).
     * Expected: FULL: 8 shot, our tip, 28 points, empty. LATE (tip seen at the switch): 4 shot, the FLOWER's 4 held, 8 points, PARKED.
     * NO TIP: nothing shot, the collect skipped (G407), 4 held, 8 points, PARKED. Each ends inside the AUTO limit.
     */
    @Test
    public void theMergedRouteParksInEveryBranch() {
        for (AutoRoute route : new AutoRoute[] {merged(), RouteCatalog.byId(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK)}) {
            for (Alliance al : Alliance.values()) {
                RouteAnalysis a = route.forAlliance(al).analyze();
                assertEquals(8, a.pollenShot());
                assertEquals(1, a.tips());
                assertEquals(GameRules.LEAVE_POINTS + GameRules.PARK_POINTS + GameRules.TIP_POINTS, a.points());
                assertEquals(0, a.pollenEnd());
                RouteAnalysis late = a.latePlan();
                assertEquals(4, late.pollenShot());
                assertEquals(0, late.tips());
                assertEquals(GameRules.FLOWER_POLLEN, late.pollenEnd());
                assertTrue(late.park() && late.leave());
                assertEquals(GameRules.LEAVE_POINTS + GameRules.PARK_POINTS, late.points());
                assertTrue(late.totalSeconds() <= GameRules.AUTO_DURATION_SEC);
                RouteAnalysis none = a.giveUpPlan();
                assertEquals(0, none.pollenShot());
                assertEquals(GameRules.PRELOAD_POLLEN, none.pollenEnd());
                assertTrue(none.park() && none.leave());
                assertEquals(GameRules.LEAVE_POINTS + GameRules.PARK_POINTS, none.points());
                for (Issue i : RouteValidator.check(route.forAlliance(al))) {
                    assertFalse(route.id() + " " + al + ": " + i, i.isError());
                    assertFalse(route.id() + " " + al + ": " + i, i.message.startsWith("LATE BRANCH"));
                }
            }
        }
    }

    private static boolean has(List<Issue> issues, int step, String text) {
        for (Issue i : issues) {
            if (i.stepIndex == step && i.rule == Issue.Rule.TIP_ASSUMPTION && i.message.contains(text)) {
                return true;
            }
        }
        return false;
    }
}
