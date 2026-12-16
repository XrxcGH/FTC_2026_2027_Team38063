package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.render.RouteGallery;
import org.junit.Test;

import java.util.Collections;

/**
 * Tests the expected points: each HIVE TIP counts with the chance that enough POLLEN land ({@code Auto.PLAN_SHOT_SUCCESS}).
 * LEAVE and PARK count in full.
 */
public class ExpectedPointsTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double P = BioBuzzConstants.Auto.PLAN_SHOT_SUCCESS;
    private static final double EPS = 1e-9;

    /** Situation: at least 3 of 4 POLLEN must land, each with the chance 0.6. Expected: 0.4752 (about 47.5 percent), the first tip. */
    @Test
    public void threeOfFourAtSixTenthsIsFortySevenPointFivePercent() {
        assertEquals(0.4752, TipModel.chanceAtLeast(4, 3, 0.6), EPS);
    }

    /** Situation: all 8 of 8 must land at 0.6. Expected: about 1.7 percent, so a second tip from one volley is not a plan. */
    @Test
    public void eightOfEightAtSixTenthsIsAboutTwoPercent() {
        assertEquals(0.01679616, TipModel.chanceAtLeast(8, 8, 0.6), EPS);
    }

    /** Situation: figures from the benchmark research. Expected: the same percentages. */
    @Test
    public void theResearchedFiguresComeOutAsPublished() {
        assertEquals(0.407, TipModel.chanceAtLeast(4, 3, 0.56), 5e-4);
        assertEquals(0.616, TipModel.chanceAtLeast(4, 3, 0.68), 5e-4);
        assertEquals(0.819, TipModel.chanceAtLeast(4, 3, 0.80), 5e-4);
        assertEquals(0.950, TipModel.chanceAtLeast(8, 3, 0.6), 5e-4);
        assertEquals(0.163, TipModel.chanceAtLeast(9, 8, 0.68), 5e-4);
    }

    /**
     * Situation: edge cases of the formula.
     * Expected: needing nothing is certain, needing more than are fired is impossible, chance 0 or 1 is sure.
     */
    @Test
    public void theCornersOfTheFormulaAreRight() {
        assertEquals(1.0, TipModel.chanceAtLeast(4, 0, 0.6), 0.0);
        assertEquals(1.0, TipModel.chanceAtLeast(0, 0, 0.6), 0.0);
        assertEquals(1.0, TipModel.chanceAtLeast(4, -2, 0.6), 0.0);
        assertEquals(0.0, TipModel.chanceAtLeast(3, 4, 0.99), 0.0);
        assertEquals(1.0, TipModel.chanceAtLeast(4, 4, 1.0), 0.0);
        assertEquals(0.0, TipModel.chanceAtLeast(4, 1, 0.0), 0.0);
        assertEquals(1.0 - Math.pow(0.4, 5), TipModel.chanceAtLeast(5, 1, 0.6), EPS);
    }

    /** Situation: every need from 0 to 6 of 6 shots, compared with listing all 64 outcomes (which POLLEN land). Expected: the same. */
    @Test
    public void itAgreesWithListingEveryOutcome() {
        double p = 0.37;
        int shots = 6;
        for (int needed = 0; needed <= shots + 1; needed++) {
            double byListing = 0.0;
            for (int outcome = 0; outcome < (1 << shots); outcome++) {
                int landed = Integer.bitCount(outcome);
                double chance = 1.0;
                for (int shot = 0; shot < shots; shot++) {
                    chance *= (outcome >> shot & 1) == 1 ? p : 1.0 - p;
                }
                if (landed >= needed) {
                    byListing += chance;
                }
            }
            assertEquals("need " + needed, byListing, TipModel.chanceAtLeast(shots, needed, p), EPS);
        }
    }

    /** The standard route: shoot the 4 pre-loads (the first tip needs 3), leave through the left corridor and park. */
    private static RouteAnalysis standard() {
        return RouteAnalysisTest.corridorPark().build().analyze();
    }

    /**
     * Situation: LEAVE 3 + PARK 5 and one tip needing 3 of the 4 pre-loads, each POLLEN landing with the chance 0.6.
     * Expected: 8 + 20 x 0.4752 = 17.504 points, below the 28 the route can claim. With the measured 100% (2026-12-15): all 28.
     */
    @Test
    public void theStandardRouteExpectsLeaveAndParkInFullAndTheTipAtItsChance() {
        RouteAnalysis a = standard();
        assertEquals(28, a.points());
        assertEquals(0.4752, a.tipChance(a.step(1), 0.6), EPS);
        assertEquals(0.4752, a.expectedTips(0.6), EPS);
        assertEquals(20 * 0.4752, a.expectedTipPoints(0.6), EPS);
        assertEquals(8 + 20 * 0.4752, a.expectedPoints(0.6), EPS);
        assertTrue(a.expectedPoints(0.6) < a.points());
        // the planned chance (Auto.PLAN_SHOT_SUCCESS)
        assertEquals(TipModel.chanceAtLeast(4, 3, P), a.tipChance(a.step(1)), EPS);
        assertEquals(8 + 20 * TipModel.chanceAtLeast(4, 3, P), a.expectedPoints(), EPS);
        assertTrue(a.expectedPoints() <= a.points());
    }

    /** Situation: a route that shoots nothing. Expected: no tip counted; the estimate is exactly LEAVE plus PARK. */
    @Test
    public void aRouteWithoutATipExpectsExactlyItsLeaveAndPark() {
        RouteAnalysis a = AutoRoute.builder("no_tip").start(58, FRONT, -90).driveConstant(30, 14.8, -90).driveReverseTangent(30, 100)
                .driveLinear(12, 108, 0).park(12, 108, 0).build().analyze();
        assertEquals(0, a.tips());
        assertEquals(8, a.points());
        assertEquals(8.0, a.expectedPoints(), 0.0);
        assertEquals(0.0, a.expectedTips(P), 0.0);
        assertTrue(a.expectedPointsText(), a.expectedPointsText().contains("no tip is counted"));
    }

    /**
     * Situation: 3 of 4 at the UP cell, then 4 + 4 into the empty cell that comes up (needs 8).
     * Expected: the second tip needs the first: 0.4752 x 0.6^8.
     */
    @Test
    public void aSecondTipCountsOnlyWhenTheFirstOneHappened() {
        AutoRoute r = AutoRoute.builder("second").start(35, FRONT, -90)
                .shootUp(4).intakeFlower(2.4, 48, 3).shootUp(4).intakeFlower(2.4, 48, 4).shootUp(4).build();
        RouteAnalysis a = r.analyze();
        assertEquals(2, a.tips());
        double first = 0.4752;
        double second = Math.pow(0.6, 8);
        assertEquals(first, a.tipChance(a.step(1), 0.6), EPS);
        assertEquals("8 of the 8 POLLEN fired at that cell since it came up", second, a.tipChance(a.step(5), 0.6), EPS);
        assertEquals("the volley that does not tip has no chance of its own", 0.0, a.tipChance(a.step(3), 0.6), 0.0);
        assertEquals(first * second, a.tipChanceWithEarlierTips(a.step(5), 0.6), EPS);
        assertEquals(first + first * second, a.expectedTips(0.6), EPS);
        assertEquals(20 * (first + first * second), a.expectedTipPoints(0.6), EPS);
        assertTrue(a.expectedPointsText(), a.expectedPointsText().contains("tip 2 needs 8 of the 8"));
    }

    /**
     * Situation: 4 + 3 + 2 POLLEN into the empty cell.
     * Expected: the 9th POLLEN is a spare, so the tip needs 8 of the 9 fired at that cell.
     */
    @Test
    public void aSpareMakesTheSecondTipLikelierThanExactlyEight() {
        RouteAnalysis a = AutoRoute.builder("nine").start(35, FRONT, -90)
                .shootUp(4).shootSide(Side.REAR, 4).shootSide(Side.REAR, 3).shootSide(Side.REAR, 2).build().analyze();
        double nineTries = TipModel.chanceAtLeast(9, 8, 0.6);
        assertEquals(nineTries, a.tipChance(a.step(4), 0.6), EPS);
        assertTrue("9 tries beat exactly 8", nineTries > Math.pow(0.6, 8));
        assertEquals(TipModel.chanceAtLeast(9, 8, P), a.tipChance(a.step(4)), EPS);
    }

    /**
     * Situation: the chance of each POLLEN is a parameter.
     * Expected: at 1 the estimate is the ceiling; at 0 only LEAVE and PARK are left.
     */
    @Test
    public void theEstimateRunsFromTheCeilingDownToLeaveAndPark() {
        RouteAnalysis a = standard();
        assertEquals(a.points(), a.expectedPoints(1.0), EPS);
        assertEquals(a.leavePoints() + a.parkPoints(), a.expectedPoints(0.0), EPS);
        assertTrue("a better shooter expects more", a.expectedPoints(0.8) > a.expectedPoints(0.6));
    }

    /**
     * Situation: the routes that assume the partner shoots the first tip (the menu's PARTNER TIP routes shoot the second one).
     * Expected: the partner's 20 points are not in the expectation, even for a perfect shooter: only our own tip counts.
     */
    @Test
    public void thePartnersTipIsNeverPartOfTheExpectation() {
        java.util.List<AutoRoute> routes = new java.util.ArrayList<AutoRoute>(PartnerTipRoutes.routes());
        routes.add(RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK));
        for (AutoRoute r : routes) {
            RouteAnalysis a = r.analyze();
            assertEquals(r.id(), 1, a.partnerTips());
            assertEquals(r.id(), GameRules.TIP_POINTS * a.tips(), a.expectedTipPoints(1.0), 0.0);
            assertEquals(r.id(), a.leavePoints() + a.parkPoints() + GameRules.TIP_POINTS * a.tips(), a.expectedPoints(1.0), 0.0);
            assertEquals(r.id(), a.leavePoints() + a.parkPoints(), a.expectedPoints(0.0), 0.0);
        }
    }

    /**
     * Situation: the standard route with the measured chance (100%, 2026-12-15).
     * Expected: the text says it is an estimate, quotes three of four, 100 percent, and adds up (8 + 20 = 28).
     */
    @Test
    public void theTextIsPlainWordsAndLabelledAsAnEstimate() {
        assertEquals("the measured AUTO shot success", 1.0, P, 0.0);
        String t = standard().expectedPointsText();
        assertTrue(t, t.startsWith("about 28.0 (an estimate, not a promise)"));
        assertTrue(t, t.contains("LEAVE 3 + PARK 5 are certain if the route gets there"));
        assertTrue(t, t.contains("plus 20.0 for the HIVE TIP"));
        assertTrue(t, t.contains("the tip needs 3 of the 4 POLLEN fired at the UP cell to land, which is 100.0 percent"));
        assertTrue(t, t.contains("Auto.PLAN_SHOT_SUCCESS"));
        assertTrue(t, t.contains("measured 100% in AUTO on 2026-12-15"));
        for (int i = 0; i < t.length(); i++) {
            assertTrue("plain ASCII", t.charAt(i) < 128);
        }
    }

    /**
     * Situation: the gallery page of the whole catalog.
     * Expected: the summary table has the column and each route's section has the labelled line.
     */
    @Test
    public void theGalleryShowsTheEstimateNextToTheCeilingForEveryRoute() {
        String html = RouteGallery.debugIndexHtml(RouteCatalog.all());
        assertTrue(html.contains("<th>Expected points (estimate)</th>"));
        assertTrue(html.contains("<th>Our AUTO points</th>"));
        int lines = 0;
        String label = "Expected AUTO points (estimate)";
        for (int at = html.indexOf(label); at >= 0; at = html.indexOf(label, at + 1)) {
            lines++;
        }
        assertEquals("one line in every route's table", RouteCatalog.all().size(), lines);
        assertTrue(html.contains("an estimate, not a promise"));
        assertFalse("the ceiling line is labelled Our AUTO points", html.contains("the most this route can score"));
    }

    /**
     * Situation: the standard route. Expected: the tip completes {@code Auto.TIP_SETTLE_PLAN_SEC} after the tipping POLLEN leaves;
     * the text says whether that is before the buzzer or inside the 8 s transition (still AUTO).
     */
    @Test
    public void aTipIsPlannedCompleteFiveAndAHalfSecondsAfterItsPollenLeaves() {
        RouteAnalysis a = standard();
        double lands = a.step(1).tipSec;
        double left = lands - BioBuzzConstants.Auto.BALL_FLIGHT_SEC;
        assertEquals(left + BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC, a.lastTipCompleteSec(), EPS);
        assertEquals(left + BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC, new TimingModel().tipCompleteAtSec(lands), EPS);
        assertTrue(a.lastTipCompleteText(), a.lastTipCompleteText().contains("before the 30.0 s buzzer"));

        // slower settle: past the buzzer but before TELEOP at 38 s, so it still counts as AUTO
        TimingModel.Params slow = new TimingModel.Params();
        slow.tipCompletePlanSec = GameRules.AUTO_DURATION_SEC;
        RouteAnalysis late = RouteAnalysis.of(RouteAnalysisTest.corridorPark().build(), new FieldModel(), new TimingModel(slow));
        assertTrue(late.lastTipCompleteText(), late.lastTipCompleteText().contains("still counts as AUTO"));
        slow.tipCompletePlanSec = GameRules.AUTO_DURATION_SEC + GameRules.TRANSITION_SEC;
        RouteAnalysis tooLate = RouteAnalysis.of(RouteAnalysisTest.corridorPark().build(), new FieldModel(), new TimingModel(slow));
        assertTrue(tooLate.lastTipCompleteText(), tooLate.lastTipCompleteText().contains("would count as TELEOP"));
    }

    /** Situation: a route with no volley of its own. Expected: no completion time (NaN) and no text. */
    @Test
    public void aRouteThatTipsNothingHasNoTipCompletionTime() {
        RouteAnalysis a = AutoRoute.builder("none").start(58, FRONT, -90).waitSeconds(1.0).build().analyze();
        assertTrue(Double.isNaN(a.lastTipCompleteSec()));
        assertEquals("", a.lastTipCompleteText());
        assertEquals(Collections.emptyList(), a.tipEvents());
    }
}
