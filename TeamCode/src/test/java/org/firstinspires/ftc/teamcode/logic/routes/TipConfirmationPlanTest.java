package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/**
 * Tests the plan side of "the camera decides, a time never does" (runtime side: {@code TipConfirmationTest}):
 * a volley after OUR tip waits for the camera; {@code giveUpPlan} drops it (validator flags lost LEAVE or PARK); spill counts from the tip.
 */
public class TipConfirmationPlanTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double SETTLE = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
    private static final double TIP_SEC = BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC;
    private static final double EPS = 1e-9;
    private static final double REAR_X = 61.5;
    private static final double REAR_Y = 130.0;
    private static final double OFF_WALL_Y = 112.0;
    /** Robot center y (in) whose rear edge (8.228 in back), facing the audience wall, is about 0.8 in short of the spill zone (zone starts at y 30.67 in). */
    private static final double AT_THE_ZONE_Y = 21.673;
    /** Robot center x (in) near C1: the right side edge (8.996 in out) stays just short of the OPPONENT's spill zone (x 66.89). */
    private static final double ZONE_X = 57.896;

    private static AutoRoute.Builder partnerRear() {
        return AutoRoute.builder("partner_rear").start(REAR_X, FieldGeometry.SIZE_IN - FRONT, 90).partnerTipsFirst();
    }

    /** Partner route: wait for the tip, fire 4 at the rear cell, then drive off the rear wall. */
    private static AutoRoute.Builder volleyThenLeave(double giveUp) {
        return partnerRear().waitForTip(giveUp).shootUp(REAR_X, REAR_Y, 90, 4).driveConstant(REAR_X, OFF_WALL_Y, 90);
    }

    /** Partner route that drives to the edge of the AUDIENCE spill zone and waits there. */
    private static AutoRoute.Builder partnerAtZoneEdge() {
        return AutoRoute.builder("partner").start(ZONE_X, FRONT, -90).partnerTipsFirst().driveConstant(ZONE_X, AT_THE_ZONE_Y, -90);
    }

    private static int count(List<Issue> issues, Rule rule, Severity severity) {
        int n = 0;
        for (Issue i : issues) {
            if (i.rule == rule && i.severity == severity) {
                n++;
            }
        }
        return n;
    }

    @Test
    public void theVolleyAfterOurOwnTipWaitsForTheCameraToSeeTheNewCellSteady() {
        // Two volleys from the same pose, the second aimed at the cell that comes up with OUR tip:
        // without the settle time it would start the moment the first tip lands.
        RouteAnalysis a = FastFeederRobot.analyze(AutoRoute.builder("two").start(58, FRONT, -90)
                .shootUp(58, 30, -90, 4).shootSide(Side.REAR, 58, 30, -90, 2).build());
        RouteAnalysis.StepInfo first = a.step(1);
        RouteAnalysis.StepInfo second = a.step(2);
        assertTrue(first.tipped);
        assertEquals("the first volley is not waiting for any tip", 0.0, first.confirmWaitSec, EPS);
        assertFalse(first.tipDependent);
        // The first volley ends when the 3rd POLLEN has left; it lands one flight time later, then the camera needs the settle time.
        assertEquals("the robot stands at its pose until the camera has seen the cell steady", BioBuzzConstants.Auto.BALL_FLIGHT_SEC + SETTLE, second.confirmWaitSec, EPS);
        assertEquals("the first POLLEN of the second volley leaves no earlier than the confirmed tip", first.tipSec + SETTLE, second.launchSec, EPS);
        assertEquals("and the wait is part of the step", second.confirmWaitSec + BioBuzzConstants.Auto.AIM_SPINUP_SEC
                + 2 * BioBuzzConstants.Auto.TIME_PER_SHOT_SEC, second.durationSec, EPS);
        assertTrue("it goes into the cell that is UP only because of our tip", second.tipDependent);
        assertTrue(second.targetWasUp);
    }

    @Test
    public void aRobotThatWasBusyLongEnoughHasNothingLeftToWaitFor() {
        // 3 s of other work between the tip and the next volley: the camera has long confirmed it, so the volley starts at once.
        RouteAnalysis a = AutoRoute.builder("two").start(58, FRONT, -90)
                .shootUp(58, 30, -90, 4).waitSeconds(3.0).shootSide(Side.REAR, 58, 30, -90, 2).build().analyze();
        assertEquals(0.0, a.step(3).confirmWaitSec, EPS);
        assertTrue("still tip-dependent: the camera confirmed it, but the volley relies on that", a.step(3).tipDependent);
        assertEquals(a.step(3).startSec, a.step(3).launchSec, EPS);
    }

    @Test
    public void aVolleyAtTheCellThatIsUpFromTheStartIsNotTipDependent() {
        RouteAnalysis a = AutoRoute.builder("first").start(58, FRONT, -90).shootUp(4).build().analyze();
        assertFalse(a.step(1).tipDependent);
        assertTrue(a.tipDependentSteps().isEmpty());
        assertFalse(a.dependsOnTipConfirmation());
        assertNull("nothing to give up on", a.giveUpPlan());
    }

    @Test
    public void everyVolleyAtTheCellThatComesUpWithThePartnersTipIsTipDependent() {
        RouteAnalysis a = partnerRear().waitForTip(20).shootUp(REAR_X, REAR_Y, 90, 4).shootUp(REAR_X, REAR_Y, 90, 4).build().analyze();
        assertEquals(Arrays.asList(2, 3), a.tipDependentSteps());
        assertTrue(a.dependsOnTipConfirmation());
        // Even a volley that starts before the assumed tip, aimed at the cell that comes up with it, depends on the tip (an ERROR).
        RouteAnalysis early = partnerRear().shootSide(Side.REAR, REAR_X, REAR_Y, 90, 4).build().analyze();
        assertEquals(Collections.singletonList(1), early.tipDependentSteps());
        // A volley at the cell that is UP when the route starts does not need anybody's tip.
        RouteAnalysis old = AutoRoute.builder("old").start(58, FRONT, -90).partnerTipsFirst().shootSide(Side.AUDIENCE, 2).build().analyze();
        assertTrue(old.tipDependentSteps().isEmpty());
    }

    @Test
    public void theRobotStopsWaitingAtTheGiveUpTimeOrAtTheLatestTheRestAllowsWhicheverIsEarlier() {
        RouteAnalysis early = partnerRear().waitForTip(15).shootUp(REAR_X, REAR_Y, 90, 4).build().analyze();
        assertEquals("the deadline of the step comes first", 15.0, early.effectiveGiveUpSec(early.step(1)), EPS);
        RouteAnalysis late = partnerRear().waitForTip(28).shootUp(REAR_X, REAR_Y, 90, 4).build().analyze();
        assertTrue(late.latestGiveUpSec(late.step(1)) < 28.0);
        assertEquals("the AUTO limit comes first", late.latestGiveUpSec(late.step(1)), late.effectiveGiveUpSec(late.step(1)), EPS);
        assertTrue("only a WAIT_FOR_TIP has one", Double.isNaN(late.effectiveGiveUpSec(late.step(2))));
    }

    @Test
    public void whenTheTipIsNeverConfirmedTheRobotWaitsLeavesTheVolleyOutAndStillLeaves() {
        RouteAnalysis plan = volleyThenLeave(20).build().analyze();
        RouteAnalysis g = plan.giveUpPlan();
        assertNotNull(g);
        assertSame("built once", g, plan.giveUpPlan());
        assertEquals(plan.effectiveGiveUpSec(plan.step(1)), g.step(1).endSec(), EPS);
        assertTrue(g.step(1).endSec() > plan.step(1).endSec());
        // The volley is left out: no time, nothing fired, no tip, the robot has not moved.
        RouteAnalysis.StepInfo volley = g.step(2);
        assertTrue(volley.skipped);
        assertEquals(0.0, volley.durationSec, EPS);
        assertEquals(volley.from.x, volley.to.x, EPS);
        assertEquals(volley.from.y, volley.to.y, EPS);
        assertEquals("the 4 pre-loads are still in the robot", GameRules.PRELOAD_POLLEN, volley.pollenAfter);
        assertEquals(0, g.tips());
        assertEquals(0, g.pollenShot());
        assertTrue(g.tipEvents().isEmpty());
        assertEquals(plan.step(0).to.y, g.step(3).from.y, EPS);
        assertTrue(g.leave());
        assertEquals("LEAVE is still earned, the safe points do not depend on the tip", GameRules.LEAVE_POINTS, g.points());
        assertTrue(g.totalSeconds() <= RouteAnalysis.timeBudgetSec());
        assertFalse("none of the steps of the normal plan is marked skipped", plan.step(2).skipped);
    }

    @Test
    public void ourOwnSecondVolleyIsLeftOutTooWhenTheCameraCannotConfirmOurTip() {
        // Our own second volley depends on our own tip: with a dead camera it is left out too (no camera, no shot).
        RouteAnalysis plan = FastFeederRobot.analyze(AutoRoute.builder("two").start(58, FRONT, -90)
                .shootUp(58, 30, -90, 4).shootSide(Side.REAR, 58, 30, -90, 2).driveConstant(58, 20, -90).build());
        RouteAnalysis g = plan.giveUpPlan();
        assertNotNull(g);
        assertFalse("the first volley is at the cell that is up from the start, it goes ahead", g.step(1).skipped);
        assertTrue(g.step(1).tipped);
        assertTrue(g.step(2).skipped);
        assertEquals(plan.step(1).endSec(), g.step(2).startSec, EPS);
        assertEquals("only the first volley fires, and it stops at its tip", 3, g.pollenShot());
    }

    @Test
    public void aFlowerCollectAfterALeftOutVolleyIsSkippedAndCostsNoTime() {
        // The shovel collect needs an empty robot: after the volley it takes the FLOWER's 4; without it the robot skips the collect.
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[1];
        RouteAnalysis plan = partnerRear().waitForTip(20).shootUp(REAR_X, REAR_Y, 90, 4)
                .intakeFlower(flower[0], flower[1], 4).build().analyze();
        assertEquals("the normal plan fires 4 and collects the FLOWER's 4", GameRules.FLOWER_POLLEN, plan.pollenGained());
        RouteAnalysis g = plan.giveUpPlan();
        assertEquals("the give-up plan still holds its 4 pre-loads and takes none", 0, g.pollenGained());
        assertEquals(GameRules.POLLEN_CAPACITY, g.pollenEnd());
        assertTrue("the collect is skipped", g.step(3).skipped);
        assertEquals("and costs no time", 0.0, g.step(3).durationSec, EPS);
    }

    @Test
    public void theGiveUpPlanOfABlueRouteIsTheHalfTurnOfTheRedOne() {
        RouteAnalysis red = volleyThenLeave(20).build().analyze().giveUpPlan();
        RouteAnalysis blue = volleyThenLeave(20).build().forAlliance(Alliance.BLUE).analyze().giveUpPlan();
        assertEquals(red.totalSeconds(), blue.totalSeconds(), EPS);
        assertEquals(red.points(), blue.points());
        assertEquals(red.leave(), blue.leave());
        assertEquals(FieldGeometry.SIZE_IN - red.endPose().x, blue.endPose().x, 1e-6);
    }

    @Test
    public void aPartnerRouteThatEndsOnTheVolleyLosesItsLeaveWhenTheTipNeverComesAndTheValidatorSaysSo() {
        // No drive after the volley: the normal plan ends 14 in off the rear wall (LEAVE), but a robot that never fires stays touching it.
        AutoRoute r = partnerRear().waitForTip(20).shootUp(REAR_X, REAR_Y, 90, 4).build();
        assertTrue("the normal plan earns LEAVE", r.analyze().leave());
        assertFalse("the give-up plan does not", r.analyze().giveUpPlan().leave());
        for (Alliance alliance : Alliance.values()) {
            List<Issue> l = RouteValidator.check(r.forAlliance(alliance));
            Issue found = null;
            for (Issue i : l) {
                if (i.rule == Rule.TIP_ASSUMPTION && i.message.contains("without LEAVE")) {
                    found = i;
                }
            }
            assertNotNull(alliance + ": " + l, found);
            assertEquals(Severity.WARN, found.severity);
            assertEquals("on the last step", 2, found.stepIndex);
            assertTrue(found.message, found.message.contains("if the tip these 1 volley depends on is never confirmed"));
            assertTrue(found.message, found.message.contains("the partner is late or never tips, or the camera is dead"));
            assertTrue(found.message, found.message.contains("no camera, no shot"));
            assertTrue(found.message, found.message.contains("without LEAVE (3 points)"));
            assertTrue(found.message, found.message.contains("Put the safe steps (the drive off the wall and the PARK) after the volley"));
        }
    }

    @Test
    public void aPartnerRouteWithTheSafeStepsAfterTheVolleyHasNothingToWarnAbout() {
        AutoRoute r = volleyThenLeave(20).build();
        for (Alliance alliance : Alliance.values()) {
            List<Issue> l = RouteValidator.check(r.forAlliance(alliance));
            for (Issue i : l) {
                assertFalse(alliance + ": " + i, i.message.contains("never confirmed"));
            }
        }
    }

    @Test
    public void aVolleyFiredFromInsideTheLoadingZoneLosesBothLeaveAndParkInTheGiveUpPlan() {
        // The normal plan ends at the volley's pose in the LOADING ZONE (LEAVE 3 + PARK 5); skipping the volley earns neither.
        AutoRoute r = partnerRear().waitForTip(20).shootSide(Side.REAR, 10.5, 106.0, 0, 4).build();
        assertTrue(r.analyze().leave() && r.analyze().park());
        assertFalse(r.analyze().giveUpPlan().leave() || r.analyze().giveUpPlan().park());
        List<Issue> l = RouteValidator.check(r);
        Issue found = null;
        for (Issue i : l) {
            if (i.rule == Rule.TIP_ASSUMPTION && i.message.contains("never confirmed")) {
                found = i;
            }
        }
        assertNotNull(l.toString(), found);
        assertTrue(found.message, found.message.contains("without LEAVE and PARK (8 points)"));
    }

    /**
     * Situation: our volley tips the cell; the robot stands just short of its spill zone, waits, then steps 1 in into it.
     * Expected: a step while the POLLEN still fall (TIP_FALL_WINDOW_SEC after the tip) is a G409 ERROR; once they are down it is fine.
     * The camera's confirm time is NOT added: the rule is about falling POLLEN, not about seeing the tip.
     */
    @Test
    public void theSpillZoneIsForbiddenOnlyWhileThePollenFall() {
        double fall = GameRules.TIP_FALL_WINDOW_SEC;
        // The volley ends (time per shot - flight time) after the tip lands.
        double volleyEndAfterTip = BioBuzzConstants.Auto.TIME_PER_SHOT_SEC - BioBuzzConstants.Auto.BALL_FLIGHT_SEC;
        AutoRoute.Builder own = AutoRoute.builder("own").start(ZONE_X, FRONT, -90).shootUp(ZONE_X, AT_THE_ZONE_Y, -90, 4);
        List<Issue> inside = RouteValidator.check(own.waitSeconds(Math.max(0.0, fall - volleyEndAfterTip - 0.3))
                .driveConstant(ZONE_X, AT_THE_ZONE_Y + 1.0, -90).build());
        assertEquals(inside.toString(), 1, count(inside, Rule.SPILL_G409, Severity.ERROR));
        AutoRoute.Builder own2 = AutoRoute.builder("own2").start(ZONE_X, FRONT, -90).shootUp(ZONE_X, AT_THE_ZONE_Y, -90, 4);
        List<Issue> outside = RouteValidator.check(own2.waitSeconds(fall).driveConstant(ZONE_X, AT_THE_ZONE_Y + 1.0, -90).build());
        assertEquals(outside.toString(), 0, count(outside, Rule.SPILL_G409, Severity.ERROR));
        Issue issue = null;
        for (Issue i : inside) {
            if (i.rule == Rule.SPILL_G409) {
                issue = i;
            }
        }
        assertTrue(issue.message, issue.message.contains("while its POLLEN fall"));
        assertTrue(issue.message, issue.message.contains("Be out of the zone until"));
    }

    /**
     * Situation: the partner's tip; the robot waits at the zone's edge, then steps 1 in into it just before and just after the fall ends.
     * Expected: before = a G409 ERROR naming the partner's tip; after = fine (no camera settle time on top).
     */
    @Test
    public void thePartnersFallWindowStartsAtItsAssumedTip() {
        double fall = GameRules.TIP_FALL_WINDOW_SEC;
        double t0 = partnerAtZoneEdge().build().analyze().totalSeconds();
        assertTrue("the first drive is over well before the tip", t0 < TIP_SEC);
        List<Issue> inside = RouteValidator.check(partnerAtZoneEdge()
                .waitSeconds(TIP_SEC + fall - 0.3 - t0).driveConstant(ZONE_X, AT_THE_ZONE_Y + 1.0, -90).build());
        assertEquals(inside.toString(), 1, count(inside, Rule.SPILL_G409, Severity.ERROR));
        assertTrue(inside.toString(), inside.toString().contains("the partner's assumed tip"));
        List<Issue> outside = RouteValidator.check(partnerAtZoneEdge()
                .waitSeconds(TIP_SEC + fall + 0.05 - t0).driveConstant(ZONE_X, AT_THE_ZONE_Y + 1.0, -90).build());
        assertEquals(outside.toString(), 0, count(outside, Rule.SPILL_G409, Severity.ERROR));
    }
}
