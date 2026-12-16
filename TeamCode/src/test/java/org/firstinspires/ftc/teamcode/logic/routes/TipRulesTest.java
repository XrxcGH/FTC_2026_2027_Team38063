package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/**
 * Tests the HIVE tip rules (G417, G409, first-tip assumption): a route that breaks each rule and a legal route next to it.
 * Every route is checked for RED and for its BLUE half turn, and both must agree.
 */
public class TipRulesTest {
    /** Distance from the center of rotation to a wall touched by the FRONT edge (8.639 in). */
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double TIP_SEC = BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC;
    /** The camera must see the tipped cell steady this long (s) before the robot calls the HIVE fully tipped. */
    private static final double SETTLE = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
    private static final String CONFIRMED = String.format(Locale.ROOT, "%.1f s", TIP_SEC + SETTLE);
    private static final double REAR_X = 61.0;
    private static final double REAR_Y = 130.0;
    /** y (in) the partner routes drive to after their volley: off the rear wall (a safe LEAVE step, done whether or not the tip comes). */
    private static final double OFF_WALL_Y = 120.0;     // off the rear wall, above the opponent HIVE's spill zone (y up to 110.7)
    /** {x, y} (in) of the FLOWER on the rear wall. */
    private static final double[] REAR_FLOWER = FieldGeometry.FLOWER_CENTERS_IN[1];

    /** Validates for RED and for its BLUE half turn; both must give the same findings. */
    private static List<Issue> validate(AutoRoute.Builder b) {
        AutoRoute red = b.build();
        List<Issue> r = RouteValidator.check(red);
        List<Issue> blue = RouteValidator.check(red.forAlliance(Alliance.BLUE));
        assertEquals("red and blue findings differ:\n" + r + "\n" + blue, signature(r), signature(blue));
        return r;
    }

    private static List<String> signature(List<Issue> issues) {
        List<String> out = new ArrayList<String>();
        for (Issue i : issues) {
            out.add(i.severity + "/" + i.rule + "/" + i.stepIndex);
        }
        return out;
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

    private static Issue first(List<Issue> issues, Rule rule, Severity severity) {
        for (Issue i : issues) {
            if (i.rule == rule && i.severity == severity) {
                return i;
            }
        }
        throw new AssertionError("no " + severity + " for " + rule + " in " + issues);
    }

    /** Partner route from the rear wall (tile C6), set up to shoot the REAR cell from a pose clear of the rear-wall FLOWER. */
    private static AutoRoute.Builder partnerRear() {
        return AutoRoute.builder("partner_rear").start(61.0, FieldGeometry.SIZE_IN - FRONT, 90).partnerTipsFirst();
    }

    /** The volley at the rear cell followed by the safe drive off the wall. */
    private static AutoRoute.Builder thenLeave(AutoRoute.Builder b) {
        return b.driveConstant(REAR_X, OFF_WALL_Y, 90);
    }

    @Test
    public void aCameraGatedVolleyThatIsBiggerThanTheTipNeedsIsFineForAFeederThatStopsInTime() {
        // 2 POLLEN, take 2 back from the floor, then fire 4: the 1st of those 4 is the tip, and a feeder that stops at once stops there.
        AutoRoute.Builder b = AutoRoute.builder("late").start(58, FRONT, -90)
                .shootUp(2).intakeFloor(60, 30, FieldGeometry.RED_HIVE_AXIS_X_IN, 30, -90, 2).shootUp(4);
        List<Issue> l = FastFeederRobot.check(b.build());
        assertEquals(l.toString(), 0, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
        assertEquals(l.toString(), 0, count(l, Rule.SHOOT_TARGET, Severity.WARN));
        assertEquals("3 of the 4 are spare", 0, count(l, Rule.TIP_MARGIN, Severity.WARN));
    }

    @Test
    public void aTimedVolleyThatKeepsFiringAfterTheTipIsAWarning() {
        // Timed volley (6 s): the 3rd of 4 POLLEN tips the HIVE; the 4th goes into a cell that is already tipping down.
        List<Issue> l = validate(AutoRoute.builder("timed").start(58, FRONT, -90).shootUp(4).launchSeconds(6.0));
        assertEquals(l.toString(), 1, count(l, Rule.SHOOT_TARGET, Severity.WARN));
        assertEquals("QA12 allows adding to a HIVE that moves, so a WARN and not an ERROR", 0, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
        Issue issue = first(l, Rule.SHOOT_TARGET, Severity.WARN);
        assertEquals("the volley is step 2", 1, issue.stepIndex);
        assertTrue(issue.message, issue.message.contains("TIMED"));
        assertTrue(issue.message, issue.message.contains("tips with POLLEN 3 of the 4"));
        assertTrue(issue.message, issue.message.contains("the last 1 would be launched into a cell that is already tipping down"));
        assertTrue(issue.message, issue.message.contains("QA12"));
        assertTrue(issue.message, issue.message.contains("G417"));
        assertTrue(issue.message, issue.message.contains("a cell tips at 8 POLLEN-equivalents"));
        // The same volley without the fixed time is gated by the camera: a feeder that stops in time has nothing to say.
        assertEquals(0, count(FastFeederRobot.check(AutoRoute.builder("gated").start(58, FRONT, -90).shootUp(4).build()), Rule.SHOOT_TARGET, Severity.WARN));
        // A timed volley of exactly the 3 that tip fires nothing after the tip.
        assertEquals(0, count(validate(AutoRoute.builder("exact").start(58, FRONT, -90).shootUp(3).launchSeconds(5.0)), Rule.SHOOT_TARGET,
                Severity.WARN));
    }

    @Test
    public void aVolleyWhoseLastPollenIsTheTipIsFine() {
        assertEquals(0, count(validate(AutoRoute.builder("one").start(58, FRONT, -90).shootUp(4)), Rule.SHOOT_TARGET, Severity.ERROR));
        // 2 + 1 into the same cell: the last POLLEN of the second volley tips.
        assertEquals(0, count(validate(AutoRoute.builder("two").start(58, FRONT, -90).shootUp(2).shootUp(1)), Rule.SHOOT_TARGET,
                Severity.ERROR));
        assertEquals(0, count(validate(AutoRoute.builder("three").start(58, FRONT, -90).shootUp(2)), Rule.SHOOT_TARGET,
                Severity.ERROR));
    }

    @Test
    public void aFirstTipWithExactlyThreePollenHasNoSpareAndIsAWarning() {
        // 3 NECTAR + 3 POLLEN CAN tip the cell, but it depends on where the NECTAR sit and where the POLLEN land.
        List<Issue> l = validate(AutoRoute.builder("exact").start(58, FRONT, -90).shootUp(3));
        assertEquals(l.toString(), 1, count(l, Rule.TIP_MARGIN, Severity.WARN));
        Issue issue = first(l, Rule.TIP_MARGIN, Severity.WARN);
        assertEquals(1, issue.stepIndex);
        assertTrue(issue.message, issue.message.contains("puts 3 POLLEN into the AUDIENCE cell, exactly the 3 that tip it"));
        assertTrue(issue.message, issue.message.contains("no spare"));
        assertTrue(issue.message, issue.message.contains("depends on where the NECTAR sit"));
        assertTrue(issue.message, issue.message.contains("Plan 4 POLLEN"));
        assertEquals("only a warning: it tips on a calibrated field", 0, count(l, Rule.TIP_MARGIN, Severity.ERROR));
        assertTrue(RouteValidator.isRunnable(l));
    }

    @Test
    public void aFirstTipWithTheFourPreloadsHasOneSpareAndNoWarning() {
        // Fire the 4 pre-loads at the up cell: 3 tip it, 1 is spare.
        List<Issue> l = validate(AutoRoute.builder("preloads").start(58, FRONT, -90).shootUp(4));
        assertEquals(l.toString(), 0, count(l, Rule.TIP_MARGIN, Severity.WARN));
        assertEquals(1, AutoRoute.builder("p").start(58, FRONT, -90).shootUp(4).build().analyze().minimumTipSpare());
    }

    @Test
    public void aSecondTipWithExactlyEightPollenIntoAnEmptyCellNeedsNoSpare() {
        // After our own tip the rear cell is empty: 4 + 4 are exactly the 8 that tip it, as planned (no spare for an empty cell).
        List<Issue> tight = validate(AutoRoute.builder("tight").start(58, FRONT, -90).shootUp(4)
                .shootSide(Side.REAR, 4).shootSide(Side.REAR, 4));
        assertEquals(tight.toString(), 0, count(tight, Rule.TIP_MARGIN, Severity.WARN));
        // 4 + 3 + 2 puts 9 into it: the 8th tips it and the 9th is extra.
        List<Issue> nine = validate(AutoRoute.builder("nine").start(58, FRONT, -90).shootUp(4)
                .shootSide(Side.REAR, 4).shootSide(Side.REAR, 3).shootSide(Side.REAR, 2));
        assertEquals(nine.toString(), 0, count(nine, Rule.TIP_MARGIN, Severity.WARN));
    }

    @Test
    public void thePartnersOwnTipIsNotOurSpareToWorryAbout() {
        // A route that only waits for the partner's tip tips nothing itself: the margin rule has nothing to judge.
        List<Issue> l = validate(partnerRear().waitForTip(20));
        assertEquals(l.toString(), 0, count(l, Rule.TIP_MARGIN, Severity.WARN));
    }

    @Test
    public void waitingForTheTipAndThenShootingTheRearCellIsClean() {
        // Give up at 20 s. Tip assumed at 12 s plus a volley of about 6 s: the route is over by about 18 s, inside the 28 s budget.
        List<Issue> l = validate(thenLeave(partnerRear().waitForTip(20).shootUp(REAR_X, REAR_Y, 90, 4)));
        assertTrue("no findings expected, got " + l, l.isEmpty());
        assertTrue(validate(thenLeave(partnerRear().waitForTip(20).shootSide(Side.REAR, REAR_X, REAR_Y, 90, 4))).isEmpty());
    }

    @Test
    public void shootingTheCellThatComesUpBeforeThePartnerTipsWithoutWaitingIsAnError() {
        List<Issue> l = validate(partnerRear().shootSide(Side.REAR, REAR_X, REAR_Y, 90, 4));
        assertEquals(l.toString(), 1, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
        Issue issue = first(l, Rule.SHOOT_TARGET, Severity.ERROR);
        assertEquals(1, issue.stepIndex);
        assertEquals("an ERROR, not the WARN that a cell that is DOWN gets in a route that shoots the first tip itself", 0,
                count(l, Rule.SHOOT_TARGET, Severity.WARN));
        assertTrue(issue.message, issue.message.contains("REAR cell"));
        assertTrue(issue.message, issue.message.contains("partner's tip"));
        assertTrue(issue.message, issue.message.contains("G417"));
        assertTrue(issue.message, issue.message.contains("WAIT_FOR_TIP"));
        assertTrue(issue.message, issue.message.contains(String.format(Locale.ROOT, "%.1f s", TIP_SEC)));
        assertFalse("an ERROR means the route cannot be run as written", RouteValidator.isRunnable(l));
    }

    @Test
    public void aWaitThatEndsBeforeTheTipDoesNotMakeTheShootLegalAndTheMessageSaysSo() {
        List<Issue> l = validate(partnerRear().waitForTip(3).shootSide(Side.REAR, REAR_X, REAR_Y, 90, 4));
        assertEquals(l.toString(), 1, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
        Issue issue = first(l, Rule.SHOOT_TARGET, Severity.ERROR);
        assertTrue(issue.message, issue.message.contains("WAIT_FOR_TIP at step 2"));
        assertTrue(issue.message, issue.message.contains("gives up at 3.0 s"));
        assertTrue(issue.message, issue.message.contains("raise the give-up time to at least " + CONFIRMED));
        assertTrue("the robot would skip the volley", issue.message.contains("skip this volley"));
        // and the wait itself is reported: it gives up before the tip is confirmed
        Issue wait = first(l, Rule.TIP_ASSUMPTION, Severity.WARN);
        assertEquals(1, wait.stepIndex);
        assertTrue(wait.message, wait.message.contains("gives up"));
        assertTrue(wait.message, wait.message.contains("at least " + CONFIRMED));
    }

    @Test
    public void aWaitThatEndsAtTheTipButBeforeTheCameraHasSeenItSteadyIsStillAnError() {
        // A wait that ends exactly at the assumed tip (12 s) is 0.5 s too early: the camera needs the settle time.
        List<Issue> l = validate(partnerRear().waitForTip(TIP_SEC).shootUp(REAR_X, REAR_Y, 90, 4));
        assertEquals(l.toString(), 1, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
        Issue issue = first(l, Rule.SHOOT_TARGET, Severity.ERROR);
        assertTrue(issue.message, issue.message.contains("confirmed"));
        assertTrue(issue.message, issue.message.contains("the camera must see the cell steady first"));
        assertTrue(issue.message, issue.message.contains(CONFIRMED));
        assertEquals(0, count(validate(partnerRear().waitForTip(TIP_SEC + SETTLE).shootUp(REAR_X, REAR_Y, 90, 4)), Rule.SHOOT_TARGET,
                Severity.ERROR));
    }

    @Test
    public void aShootAtTheCellThatComesUpNeedsAWaitForTipEvenAfterTheAssumedTipTime() {
        // A plain 13 s WAIT is not a WAIT_FOR_TIP. Partners tip at different times, so only the camera may allow the shot.
        List<Issue> l = validate(partnerRear().waitSeconds(TIP_SEC + 1.0).shootSide(Side.REAR, REAR_X, REAR_Y, 90, 4));
        assertEquals(l.toString(), 1, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
        Issue issue = first(l, Rule.SHOOT_TARGET, Severity.ERROR);
        assertEquals("the shoot is step 3", 2, issue.stepIndex);
        assertTrue(issue.message, issue.message.contains("no WAIT_FOR_TIP before it"));
        assertTrue(issue.message, issue.message.contains("camera"));
        assertTrue(issue.message, issue.message.contains("never because a time has passed"));
        assertFalse(RouteValidator.isRunnable(l));
        // "The UP cell" is the same cell by then, so shootUp is just as wrong.
        List<Issue> up = validate(partnerRear().waitSeconds(TIP_SEC + 1.0).shootUp(REAR_X, REAR_Y, 90, 4));
        assertEquals(up.toString(), 1, count(up, Rule.SHOOT_TARGET, Severity.ERROR));
        assertEquals(0, count(validate(partnerRear().waitForTip(20).shootUp(REAR_X, REAR_Y, 90, 4)), Rule.SHOOT_TARGET, Severity.ERROR));
    }

    @Test
    public void aWaitForTipAfterTheShootDoesNotCountBecauseItComesTooLate() {
        List<Issue> l = validate(partnerRear().shootSide(Side.REAR, REAR_X, REAR_Y, 90, 4).waitForTip(20));
        assertEquals(l.toString(), 1, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
        assertEquals(1, first(l, Rule.SHOOT_TARGET, Severity.ERROR).stepIndex);
    }

    @Test
    public void everyShootAtTheComingUpCellNeedsAWaitNotOnlyTheFirst() {
        // One WAIT_FOR_TIP before the first volley covers the later volleys too: the cell stays up.
        List<Issue> l = validate(partnerRear().waitForTip(18).shootUp(REAR_X, REAR_Y, 90, 4)
                .intakeFlower(REAR_FLOWER[0], REAR_FLOWER[1], 4).shootUp(REAR_X, REAR_Y, 90, 4));
        assertEquals(l.toString(), 0, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
    }

    @Test
    public void aRouteThatShootsTheFirstTipItselfNeedsNoWait() {
        // SELF: no partner tip, so no wait: the second volley goes into the cell that came up with OUR tip.
        List<Issue> l = validate(AutoRoute.builder("self").start(58, FRONT, -90).shootUp(4).shootUp(4));
        assertEquals(l.toString(), 0, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
        assertEquals(0, count(l, Rule.TIP_ASSUMPTION, Severity.WARN));
    }

    @Test
    public void aRouteThatShootsTheFirstTipItselfKeepsTheWarnForACellThatIsDown() {
        // SELF: the REAR cell is DOWN at the start and nobody tips it, so the WARN stays a WARN.
        List<Issue> l = validate(AutoRoute.builder("self").start(61.0, FieldGeometry.SIZE_IN - FRONT, 90).shootSide(Side.REAR, REAR_X, REAR_Y, 90, 4));
        assertEquals(l.toString(), 1, count(l, Rule.SHOOT_TARGET, Severity.WARN));
        assertEquals(0, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
        assertTrue(first(l, Rule.SHOOT_TARGET, Severity.WARN).message.contains("AUDIENCE cell is the UP one"));
    }

    @Test
    public void aVolleyAtTheOldCellThatIsStillFiringWhenThePartnerTipsItIsAWarning() {
        // Wait 10.5 s, then 4 POLLEN at the UP cell: the volley runs about 11.3 s to 16.8 s, and the partner tips that cell at 12 s.
        List<Issue> l = validate(AutoRoute.builder("race").start(58, FRONT, -90).partnerTipsFirst().waitSeconds(10.5).shootUp(4));
        assertEquals(l.toString(), 1, count(l, Rule.SHOOT_TARGET, Severity.WARN));
        Issue issue = first(l, Rule.SHOOT_TARGET, Severity.WARN);
        assertEquals(2, issue.stepIndex);
        assertTrue(issue.message, issue.message.contains("tipping down"));
        // A volley that is over before the tip is fine: 2 POLLEN at the audience cell starting at 0 s end at about 4.5 s.
        List<Issue> early = validate(AutoRoute.builder("early").start(58, FRONT, -90).partnerTipsFirst().shootSide(Side.AUDIENCE, 2));
        assertEquals(early.toString(), 0, count(early, Rule.SHOOT_TARGET, Severity.WARN));
    }

    @Test
    public void aWaitForTipInARouteThatShootsTheFirstTipItselfIsAWarning() {
        List<Issue> self = validate(AutoRoute.builder("self").start(58, FRONT, -90).waitForTip(5));
        assertEquals(self.toString(), 1, count(self, Rule.TIP_ASSUMPTION, Severity.WARN));
        Issue issue = first(self, Rule.TIP_ASSUMPTION, Severity.WARN);
        assertEquals(1, issue.stepIndex);
        assertTrue(issue.message, issue.message.contains("WE shoot the first tip"));
        assertEquals("only a warning: the step does nothing", 0, count(self, Rule.TIP_ASSUMPTION, Severity.ERROR));
        List<Issue> partner = validate(AutoRoute.builder("partner").start(61.0, FieldGeometry.SIZE_IN - FRONT, 90).partnerTipsFirst().waitForTip(20));
        assertEquals(partner.toString(), 0, count(partner, Rule.TIP_ASSUMPTION, Severity.WARN));
    }

    @Test
    public void aGiveUpTimeLaterThanTheRestOfTheRouteCanAffordIsAWarningThatNamesTheLatestOne() {
        // The volley after the wait takes about 6 s and the route must be over by 28 s: waiting until 25 s could overrun.
        List<Issue> l = validate(thenLeave(partnerRear().waitForTip(25).shootUp(REAR_X, REAR_Y, 90, 4)));
        List<Issue> late = new ArrayList<Issue>();
        for (Issue i : l) {
            if (i.rule == Rule.TIP_ASSUMPTION && i.message.contains("run past the AUTO limit")) {
                late.add(i);
            }
        }
        assertEquals(l.toString(), 1, late.size());
        assertEquals(Severity.WARN, late.get(0).severity);
        assertEquals(1, late.get(0).stepIndex);
        assertTrue(late.get(0).message, late.get(0).message.contains("gives up at 25.0 s"));
        // The message names the latest fine time: the number the analysis reports.
        RouteAnalysis a = thenLeave(partnerRear().waitForTip(25).shootUp(REAR_X, REAR_Y, 90, 4)).build().analyze();
        double latest = a.latestGiveUpSec(a.step(1));
        assertTrue(late.get(0).message, late.get(0).message.contains(String.format(Locale.ROOT, "%.1f s", latest)));
        assertEquals("only a warning: the robot cuts the wait there by itself", 0, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
        List<Issue> ok = validate(thenLeave(partnerRear().waitForTip(Math.floor(latest * 10) / 10).shootUp(REAR_X, REAR_Y, 90, 4)));
        assertEquals(ok.toString(), 0, count(ok, Rule.TIP_ASSUMPTION, Severity.WARN));
    }

    @Test
    public void aPartnerRouteWithLittleSlackIsAWarning() {
        // Gives up at 13 s: the tip is assumed at 12 s, so a partner 1 s slower already breaks the route.
        List<Issue> l = validate(thenLeave(partnerRear().waitForTip(13).shootUp(REAR_X, REAR_Y, 90, 4)));
        assertEquals(l.toString(), 1, count(l, Rule.TIP_ASSUMPTION, Severity.WARN));
        Issue issue = first(l, Rule.TIP_ASSUMPTION, Severity.WARN);
        assertEquals("on the WAIT_FOR_TIP", 1, issue.stepIndex);
        assertTrue(issue.message, issue.message.contains("latest tip this route can still use is 12.5 s"));
        assertTrue(issue.message, issue.message.contains("0.5 s of slack"));
        assertTrue(issue.message, issue.message.contains("the WAIT_FOR_TIP gives up at 13.0 s"));
        assertEquals("a warning, not an error: it works with the assumed tip", 0, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
        // Zero slack: the wait gives up at the very moment the assumed tip is confirmed.
        List<Issue> zero = validate(thenLeave(partnerRear().waitForTip(TIP_SEC + SETTLE).shootUp(REAR_X, REAR_Y, 90, 4)));
        assertEquals(zero.toString(), 1, count(zero, Rule.TIP_ASSUMPTION, Severity.WARN));
        assertTrue(first(zero, Rule.TIP_ASSUMPTION, Severity.WARN).message.contains("0.0 s of slack"));
    }

    @Test
    public void theSlackWarningStartsExactlyBelowTheMinimum() {
        double min = AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC;
        // Enough slack: the latest tip is exactly `min` seconds after the assumed one.
        assertEquals(0, count(validate(thenLeave(partnerRear().waitForTip(TIP_SEC + SETTLE + min).shootUp(REAR_X, REAR_Y, 90, 4))), Rule.TIP_ASSUMPTION,
                Severity.WARN));
        assertEquals(1, count(validate(thenLeave(partnerRear().waitForTip(TIP_SEC + SETTLE + min - 0.25).shootUp(REAR_X, REAR_Y, 90, 4))), Rule.TIP_ASSUMPTION,
                Severity.WARN));
    }

    @Test
    public void aSlowRouteAfterTheWaitUsesUpTheSlackBecauseTheAutoLimitComesFirst() {
        // About 20 s of work after the tip only fits if the tip comes by about 8 s: no slack at all, whatever the give-up time says.
        AutoRoute.Builder slow = partnerRear().waitForTip(20).shootUp(REAR_X, REAR_Y, 90, 4)
                .intakeFlower(REAR_FLOWER[0], REAR_FLOWER[1], 4).shootUp(REAR_X, REAR_Y, 90, 4);
        List<Issue> l = validate(slow);
        RouteAnalysis a = slow.build().analyze();
        assertTrue("the budget, not the give-up time, is the limit: " + a.latestPartnerTipSec(), a.latestPartnerTipSec() < 20.0);
        boolean sawSlack = false;
        for (Issue i : l) {
            if (i.rule == Rule.TIP_ASSUMPTION && i.message.contains("slack")) {
                sawSlack = true;
                assertTrue(i.message, i.message.contains("the steps after the wait take"));
            }
        }
        assertTrue(l.toString(), sawSlack);
    }

    @Test
    public void aPartnerRouteThatDoesNotDependOnTheTipHasNothingToWarnAbout() {
        // It just walks off the rear wall and never shoots at the cell that comes up: any partner time is fine.
        List<Issue> l = validate(partnerRear().driveConstant(61.0, 120, 90));
        assertEquals(l.toString(), 0, count(l, Rule.TIP_ASSUMPTION, Severity.WARN));
        assertEquals(0, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
    }

    @Test
    public void tippingTheHiveOurselvesBeforeThePartnersAssumedTimeIsAWarning() {
        // 4 pre-loads at the start: our tip is at about 6 s, before the assumed 12 s.
        List<Issue> l = validate(AutoRoute.builder("early").start(58, FRONT, -90).partnerTipsFirst().shootUp(4));
        assertEquals(l.toString(), 1, count(l, Rule.TIP_ASSUMPTION, Severity.WARN));
        Issue issue = first(l, Rule.TIP_ASSUMPTION, Severity.WARN);
        assertEquals("on the volley that tips", 1, issue.stepIndex);
        assertTrue(issue.message, issue.message.contains("before the partner's tip"));
        // The same route written for a robot that shoots the first tip itself has no such finding.
        assertEquals(0, count(validate(AutoRoute.builder("self").start(58, FRONT, -90).shootUp(4)), Rule.TIP_ASSUMPTION,
                Severity.WARN));
    }

    @Test
    public void standingUnderTheAudienceCellWhenThePartnerTipsItIsAnError() {
        // Start at C1, drive to y = 39 in and wait inside the spill zone (y 30.67 to 75.05 in).
        // x 57.896: the right side edge (8.996 in out) stays just short of the OPPONENT's spill zone (x 66.89)
        List<Issue> l = validate(AutoRoute.builder("zone").start(57.896, FRONT, -90).partnerTipsFirst()
                .driveConstant(57.896, 39, -90).waitSeconds(15));
        assertEquals(l.toString(), 1, count(l, Rule.SPILL_G409, Severity.ERROR));
        Issue issue = first(l, Rule.SPILL_G409, Severity.ERROR);
        assertEquals("the wait is step 3", 2, issue.stepIndex);
        assertTrue(issue.message, issue.message.contains("AUDIENCE cell"));
        assertTrue(issue.message, issue.message.contains("partner's assumed tip"));
        assertTrue(issue.message, issue.message.contains("G409"));
        assertEquals("nothing else is wrong with that route", 1, l.size());
    }

    @Test
    public void standingOutsideTheSpillZoneWhenThePartnerTipsIsFine() {
        // y = 14.8 in (standard shooting pose): the rear edge is 47.8 in from the pivot line, past the 40 in the balls reach.
        assertEquals(0, count(validate(AutoRoute.builder("clear").start(58, FRONT, -90).partnerTipsFirst()
                .driveConstant(58, 14.8, -90).waitSeconds(15)), Rule.SPILL_G409, Severity.ERROR));
        assertEquals(0, count(validate(partnerRear().waitForTip(20).shootUp(REAR_X, REAR_Y, 90, 4)), Rule.SPILL_G409,
                Severity.ERROR));
    }

    /**
     * Situation: a robot waits for the partner's tip (12 s), facing the audience wall, rear edge toward the HIVE.
     * Expected: y (in) = 14.8 and 20 are outside the spill zone; 26, 30, 32 and 36 are INSIDE: one G409 ERROR and nothing else.
     */
    @Test
    public void aRobotStandingWhereTheBallsOfTheTippedCellLandIsAnErrorNotJustOneUnderTheCell() {
        double[] clear = {14.8, 20.0};
        double[] inLandingBand = {26.0, 30.0, 32.0, 36.0};
        // x 57.896: the right side edge (8.996 in out) stays just short of the OPPONENT's spill zone (x 66.89)
        double x = 57.896;
        for (double y : clear) {
            List<Issue> l = validate(AutoRoute.builder("band").start(x, FRONT, -90).partnerTipsFirst().driveConstant(x, y, -90).waitSeconds(15));
            assertEquals("y = " + y + ": " + l, 0, count(l, Rule.SPILL_G409, Severity.ERROR));
        }
        AllianceField f = new AllianceField(new FieldModel(), Alliance.RED);
        Rect oldZone = f.cellPlan(Alliance.RED, Side.AUDIENCE, true).inflate(GameRules.TIP_SPILL_MARGIN_IN);
        for (double y : inLandingBand) {
            List<Issue> l = validate(AutoRoute.builder("band").start(x, FRONT, -90).partnerTipsFirst().driveConstant(x, y, -90).waitSeconds(15));
            assertEquals("y = " + y + ": " + l, 1, count(l, Rule.SPILL_G409, Severity.ERROR));
            assertEquals("only the spill rule reports it (the HIVE keep-out starts farther in): " + l, 1, l.size());
            // A zone of just the cell footprint plus the margin (26 in out from the pivot line) would miss these robots at y <= 32.
            if (y <= 32.0) {
                assertFalse("y = " + y, Footprint.of(new Pose2(x, y, -Math.PI / 2.0)).overlaps(oldZone));
            }
        }
    }

    /**
     * Situation: the spill zone of the tipped cell, both alliances, both cells.
     * Expected: red AUDIENCE zone is x [41.39, 74.45], y [30.67, 75.05] in; REAR is its mirror, blue is the half turn of red.
     */
    @Test
    public void theSpillZoneIsTheCellsWidthFromJustPastThePivotLineOutToWhereTheBallsLand() {
        AllianceField red = new AllianceField(new FieldModel(), Alliance.RED);
        double center = FieldGeometry.CENTER_IN;
        Rect audience = red.spillZone(Alliance.RED, Side.AUDIENCE);
        assertEquals(41.39, audience.minX, 0.01);
        assertEquals(74.45, audience.maxX, 0.01);
        assertEquals(center - GameRules.TIP_SPILL_REACH_IN, audience.minY, 1e-9);
        assertEquals(30.67, audience.minY, 0.01);
        assertEquals(75.05, audience.maxY, 0.01);
        Rect rear = red.spillZone(Alliance.RED, Side.REAR);
        assertEquals(audience.minX, rear.minX, 1e-9);
        assertEquals(2.0 * center - audience.maxY, rear.minY, 1e-9);
        assertEquals(2.0 * center - audience.minY, rear.maxY, 1e-9);
        Rect blueRear = red.spillZone(Alliance.BLUE, Side.REAR);
        Rect expectedBlue = audience.rotated180(center, center);
        assertEquals(expectedBlue.minX, blueRear.minX, 1e-9);
        assertEquals(expectedBlue.maxX, blueRear.maxX, 1e-9);
        assertEquals(expectedBlue.minY, blueRear.minY, 1e-9);
        assertEquals(expectedBlue.maxY, blueRear.maxY, 1e-9);
        for (boolean up : new boolean[] {true, false}) {
            Rect cell = red.cellPlan(Alliance.RED, Side.AUDIENCE, up);
            assertTrue(up + ": " + cell, audience.minX <= cell.minX && audience.maxX >= cell.maxX && audience.minY <= cell.minY && audience.maxY >= cell.maxY);
        }
    }

    /**
     * Situation: the standard shooting poses (34, 37.7 and 30 in from the aim point), held while the tipped cell spills.
     * Expected: all are OUTSIDE the zone; a pose 20 in from the aim point (too close) is inside. TIP_SPILL_REACH_IN is the knob.
     */
    @Test
    public void everyLegalShootingPoseIsOutsideTheSpillZoneAndOneMuchCloserIsInside() {
        AllianceField f = new AllianceField(new FieldModel(), Alliance.RED);
        Rect zone = f.spillZone(Alliance.RED, Side.AUDIENCE);
        CellSpec cell = f.cell(Side.AUDIENCE);
        Pose2 nominal = f.nominalShootPose(Side.AUDIENCE);
        assertFalse("nominal pose " + nominal, Footprint.of(nominal).overlaps(zone));
        double nominalRearOut = FieldGeometry.CENTER_IN - Footprint.of(nominal).bounds().maxY;
        assertTrue("rear edge " + nominalRearOut + " in out", nominalRearOut > GameRules.TIP_SPILL_REACH_IN);
        // A pose on the HIVE axis facing the audience wall, ball exit {standoff} in from the aim point (exit is 5.381 in BEHIND the center).
        for (double standoff : new double[] {AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN, AutoPlanning.Checker.SHOOT_STANDOFF_NOMINAL_IN,
                AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN, 37.7}) {
            Pose2 p = new Pose2(cell.originX, cell.originY - standoff + BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, -Math.PI / 2.0);
            assertFalse("standoff " + standoff + " at " + p, Footprint.of(p).overlaps(zone));
        }
        Pose2 tooClose = new Pose2(cell.originX, cell.originY - 20.0 + BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, -Math.PI / 2.0);
        assertTrue("20 in from the aim point " + tooClose, Footprint.of(tooClose).overlaps(zone));
    }

    @Test
    public void theSpillRuleAlsoCoversTheWholeTimeAfterTheRouteHasEnded() {
        // The route is over at about 2 s, the assumed tip is at 12 s: the robot still stands in the zone then.
        List<Issue> l = validate(AutoRoute.builder("end").start(58, FRONT, -90).partnerTipsFirst().driveConstant(58, 39, -90));
        assertEquals(l.toString(), 1, count(l, Rule.SPILL_G409, Severity.ERROR));
        assertEquals("on the last step", 1, first(l, Rule.SPILL_G409, Severity.ERROR).stepIndex);
        assertEquals(0, count(validate(AutoRoute.builder("end2").start(58, FRONT, -90).partnerTipsFirst()
                .driveConstant(58, 14.8, -90)), Rule.SPILL_G409, Severity.ERROR));
    }

    @Test
    public void drivingIntoTheZoneWhileThePollenFallIsAnErrorButOnceTheyAreDownItIsFine() {
        // Our volley tips the HIVE; the next leg drives toward the cell and reaches the zone while the POLLEN still fall.
        List<Issue> l = validate(AutoRoute.builder("own").start(58, FRONT, -90).shootUp(4).driveConstant(58, 39, -90));
        assertEquals(l.toString(), 1, count(l, Rule.SPILL_G409, Severity.ERROR));
        Issue issue = first(l, Rule.SPILL_G409, Severity.ERROR);
        assertEquals("the drive is step 3", 2, issue.stepIndex);
        assertTrue(issue.message, issue.message.contains("the HIVE tip of step 2"));
        List<Issue> late = validate(AutoRoute.builder("late").start(58, FRONT, -90).shootUp(4)
                .waitSeconds(GameRules.TIP_FALL_WINDOW_SEC + 0.5).driveConstant(58, 39, -90));
        assertEquals(late.toString(), 0, count(late, Rule.SPILL_G409, Severity.ERROR));
    }

    @Test
    public void theShootingPoseItselfIsOutsideTheSpillZoneOfTheCellItTips() {
        // Standing at the nominal standoff pose (34 in from the aim point) while the cell spills is the normal case.
        assertEquals(0, count(validate(AutoRoute.builder("shoot").start(58, FRONT, -90).shootUp(4).waitSeconds(5)),
                Rule.SPILL_G409, Severity.ERROR));
    }
}
