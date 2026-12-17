package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.junit.Test;

/** Tests that the timing estimate is plausible, grows with distance and follows the constants. */
public class TimingModelTest {
    private static final double EPS = 1e-9;
    private final TimingModel model = new TimingModel();
    private final double v = BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC;
    private final double a = BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2;

    @Test
    public void aLongLegIsRampUpPlusCruisePlusRampDown() {
        double d = 100.0;
        assertEquals(d / v + v / a, model.translationSeconds(d, 1.0), EPS);
    }

    @Test
    public void aShortLegNeverReachesCruiseSpeed() {
        double d = 10.0;
        assertTrue("test premise: leg shorter than the ramp distance", d < v * v / a);
        assertEquals(2.0 * Math.sqrt(d / a), model.translationSeconds(d, 1.0), EPS);
    }

    @Test
    public void theTwoFormulasMeetAtTheRampDistance() {
        double d = v * v / a;
        double below = model.translationSeconds(d - 1e-6, 1.0);
        double above = model.translationSeconds(d + 1e-6, 1.0);
        assertEquals(below, above, 1e-4);
    }

    @Test
    public void longerIsSlowerAndSlowerSpeedFractionIsSlower() {
        double last = 0;
        for (double d = 1; d <= 200; d += 3) {
            double t = model.translationSeconds(d, 1.0);
            assertTrue("monotone in distance at " + d, t > last);
            last = t;
        }
        assertTrue(model.translationSeconds(80, 0.5) > model.translationSeconds(80, 1.0));
        assertEquals(0.0, model.translationSeconds(0.0, 1.0), EPS);
    }

    @Test
    public void turningUsesTheTurnRate() {
        double rate = BioBuzzConstants.Auto.TURN_RATE_DEG_PER_SEC;
        assertEquals(90.0 / rate, model.turnSeconds(Math.toRadians(90)), EPS);
        assertEquals(90.0 / rate, model.turnSeconds(Math.toRadians(-90)), EPS);
    }

    @Test
    public void aLegCostsTheLongerOfDrivingAndTurningPlusSettle() {
        double settle = BioBuzzConstants.Auto.SETTLE_SEC;
        DrivePath straight = DrivePath.of(Pose2.ofDegrees(0, 0, 0),
                (Step.Drive) AutoRoute.builder("a").start(0, 0, 0).driveTangent(100, 0).build().step(1));
        assertEquals(model.translationSeconds(100, 1.0) + settle, model.legSeconds(straight, 1.0), EPS);

        // A 2 in leg that starts 91 degrees off: the robot turns on the spot first, then drives (the turn is not hidden in the drive).
        DrivePath turning = DrivePath.of(Pose2.ofDegrees(62, 118.1, -91.1),
                (Step.Drive) AutoRoute.builder("a").start(0, 0, 0).driveReverseTangent(60, 118.1, -90).build().step(1));
        double turn = model.turnSeconds(turning.totalTurnRadians());
        assertEquals(turn, model.preTurnSeconds(turning), EPS);
        assertEquals(turn + model.translationSeconds(2.0, 1.0) + settle, model.legSeconds(turning, 1.0), EPS);

        // A leg that turns while it drives (no turn on the spot): the longer of the two, plus the turn-while-driving cost (90 deg: all of it).
        DrivePath linear = DrivePath.of(Pose2.ofDegrees(0, 0, 0),
                (Step.Drive) AutoRoute.builder("a").start(0, 0, 0).driveLinear(100, 0, 90).build().step(1));
        assertEquals(0.0, model.preTurnSeconds(linear), EPS);
        assertEquals(Math.max(model.translationSeconds(100, 1.0), model.turnSeconds(Math.toRadians(90)))
                + BioBuzzConstants.Auto.TURN_WHILE_DRIVING_PLAN_SEC + settle, model.legSeconds(linear, 1.0), EPS);
    }

    @Test
    public void aLegThatDoesNotMoveCostsNothing() {
        DrivePath none = DrivePath.of(Pose2.ofDegrees(5, 5, 90),
                (Step.Drive) AutoRoute.builder("a").start(0, 0, 0).driveLinear(5, 5, 90).build().step(1));
        assertEquals(0.0, model.legSeconds(none, 1.0), EPS);
        assertEquals(0.0, model.moveSeconds(Pose2.ofDegrees(5, 5, 90), Pose2.ofDegrees(5, 5, 90)), EPS);
    }

    @Test
    public void anImplicitMoveIncludesTheTurnInPlace() {
        double settle = BioBuzzConstants.Auto.SETTLE_SEC;
        // Same place, turn from -90 to -115 degrees = 25 degrees.
        double t = model.moveSeconds(Pose2.ofDegrees(35, 9.2, -90), Pose2.ofDegrees(35, 9.2, -115));
        assertEquals(model.turnSeconds(Math.toRadians(25)) + settle, t, 1e-9);
    }

    @Test
    public void shootCostsAimPlusFeedPerPollenUnlessItHasAFixedDuration() {
        Step.Shoot four = (Step.Shoot) AutoRoute.builder("a").start(0, 0, 0).shootUp(4).build().step(1);
        Step.Shoot eight = (Step.Shoot) AutoRoute.builder("a").start(0, 0, 0).shootUp(8).build().step(1);
        assertEquals(BioBuzzConstants.Auto.AIM_SPINUP_SEC + 4 * BioBuzzConstants.Auto.TIME_PER_SHOT_SEC,
                model.shootSeconds(four), EPS);
        assertEquals(4 * BioBuzzConstants.Auto.TIME_PER_SHOT_SEC,
                model.shootSeconds(eight) - model.shootSeconds(four), EPS);
        Step.Shoot fixed = four.withFixedSeconds(5.0);
        assertEquals(5.0, model.shootSeconds(fixed), EPS);
    }

    /**
     * Situation: the same volley after 0, 0.4, 1.0 and 5 s of pre-spin (the flywheel spun up during the drive or wait before it).
     * Expected: no pre-spin costs the full aim and spin-up; pre-spin takes off the spin-up part only, never the aim part, so the
     * saving stops at AIM_SPINUP_SEC - AIM_AFTER_PRESPIN_SEC (1.0 s with the shipped numbers).
     */
    @Test
    public void preSpinTakesOffOnlyTheSpinUpPartAndTheSavingIsCapped() {
        double spinUp = BioBuzzConstants.Auto.AIM_SPINUP_SEC;
        double aim = BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC;
        double shot = BioBuzzConstants.Auto.TIME_PER_SHOT_SEC;
        assertTrue("test premise: the aim after a pre-spin is shorter than a spin-up", aim < spinUp);
        Step.Shoot four = (Step.Shoot) AutoRoute.builder("a").start(0, 0, 0).shootUp(4).build().step(1);
        assertEquals("from a stop", spinUp, model.aimSeconds(0.0), EPS);
        assertEquals("partly spun up", aim + (spinUp - aim - 0.1), model.aimSeconds(0.1), EPS);
        assertEquals("fully spun up", aim, model.aimSeconds(spinUp - aim), EPS);
        assertEquals("capped: a long wait saves no more", aim, model.aimSeconds(5.0), EPS);
        assertEquals("plus the gate opening the still time cannot hide", aim + model.gateWaitSeconds(5.0) + 4 * shot,
                model.shootSeconds(four, 4, 5.0), EPS);
        assertEquals("no pre-spin = as before", model.shootSeconds(four), model.shootSeconds(four, 4, 0.0), EPS);
        assertEquals("a timed volley keeps its time", 5.0, model.shootSeconds(four.withFixedSeconds(5.0), 4, 5.0), EPS);
    }

    /**
     * Situation: the shipped gate numbers (OPEN_SEC 0.25 s, STILL_SEC 0.1 s, ALIGN_SETTLE_SEC 0.2 s) from a stop and fully pre-spun.
     * Expected: from a stop the robot stands still long enough (ALIGN settle + the spin-up left) to hide the whole opening: 0 s.
     * Fully pre-spun only the ALIGN settle is still: the gate opens 0.1 s into it, so 0.25 - (0.2 - 0.1) = 0.15 s is left to wait.
     * The spin-up from a stop costs nothing extra.
     */
    @Test
    public void theGateWaitIsOnlyThePartOfTheOpeningNotHiddenByStandingStill() {
        TimingModel.Params p = new TimingModel.Params();
        p.aimSpinUpSec = 2.0;
        p.aimAfterPreSpinSec = 1.0;
        p.gateOpenSec = 0.25;
        p.gateStillSec = 0.1;
        p.alignSettleStillSec = 0.2;
        TimingModel m = new TimingModel(p);
        assertEquals("from a stop: settle 0.2 + spin-up left 1.0", 1.2, m.stillBeforeFeedSeconds(0.0), EPS);
        assertEquals(0.0, m.gateWaitSeconds(0.0), EPS);
        assertEquals("fully pre-spun: the settle only", 0.2, m.stillBeforeFeedSeconds(5.0), EPS);
        assertEquals(0.15, m.gateWaitSeconds(5.0), EPS);
        // 0.9 s of pre-spin: 0.1 s of spin-up left after the aim, so 0.3 s still and 0.2 s hidden
        assertEquals(0.3, m.stillBeforeFeedSeconds(0.9), EPS);
        assertEquals(0.05, m.gateWaitSeconds(0.9), EPS);
        // the pre-spin while driving is never counted as still: more pre-spin never hides more of the gate
        double prev = -1.0;
        for (double pre = 0.0; pre <= 3.0; pre += 0.05) {
            double w = m.gateWaitSeconds(pre);
            assertTrue("never negative or above OPEN_SEC: " + w, w >= -EPS && w <= p.gateOpenSec + EPS);
            assertTrue("more pre-spin never shortens the gate wait", w >= prev - EPS);
            prev = w;
        }
        Step.Shoot four = (Step.Shoot) AutoRoute.builder("a").start(0, 0, 0).shootUp(4).build().step(1);
        assertEquals(m.aimSeconds(5.0) + 0.15 + 4 * m.timePerShotSec(), m.shootSeconds(four, 4, 5.0), EPS);
        assertEquals("from a stop the gate adds nothing", m.aimSeconds(0.0) + 4 * m.timePerShotSec(), m.shootSeconds(four, 4, 0.0), EPS);
    }

    /**
     * Situation: gate settings at their edges. Expected: STILL_SEC as long as the still time counts the whole OPEN_SEC; OPEN_SEC 0
     * adds nothing; no settle credit (the gate's still limits below the ALIGN limits) counts the whole OPEN_SEC when pre-spun.
     */
    @Test
    public void theGateWaitAtTheEdgesOfItsSettings() {
        TimingModel.Params p = new TimingModel.Params();
        p.aimSpinUpSec = 2.0;
        p.aimAfterPreSpinSec = 1.0;
        p.gateOpenSec = 0.25;
        p.gateStillSec = 1.0;
        p.alignSettleStillSec = 0.2;
        assertEquals(0.25, new TimingModel(p).gateWaitSeconds(5.0), EPS);
        assertEquals("1.2 s still - 1.0 s = 0.2 s hidden", 0.05, new TimingModel(p).gateWaitSeconds(0.0), EPS);
        p.gateStillSec = 0.1;
        p.gateOpenSec = 0.0;
        assertEquals(0.0, new TimingModel(p).gateWaitSeconds(5.0), EPS);
        p.gateOpenSec = 0.25;
        p.alignSettleStillSec = 0.0;
        assertEquals(0.25, new TimingModel(p).gateWaitSeconds(5.0), EPS);
    }

    /**
     * Situation: the settle credit from the live settings: Gate.STILL_SPEED_IN_PER_SEC below the ALIGN speed limit, or
     * STILL_TURN_DEG_PER_SEC below the ALIGN turn limit. Expected: a settled robot is not "still" for the gate, so no credit (0 s);
     * the shipped numbers give the whole ALIGN_SETTLE_SEC.
     */
    @Test
    public void theSettleCountsAsStillOnlyIfTheGateCallsASettledRobotStill() {
        double speed = BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC;
        double turn = BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC;
        try {
            assertEquals(AutoAimSettings.AutoShoot.ALIGN_SETTLE_SEC, TimingModel.alignSettleStillSecFromConstants(), EPS);
            BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC = AutoAimSettings.AutoShoot.ALIGN_SPEED_TOL_IN_S - 0.5;
            assertEquals(0.0, TimingModel.alignSettleStillSecFromConstants(), EPS);
            BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC = speed;
            BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC = AutoAimSettings.AutoShoot.ALIGN_OMEGA_TOL_DEG_S - 1.0;
            assertEquals(0.0, TimingModel.alignSettleStillSecFromConstants(), EPS);
            assertFalse("and no wait credit either", new TimingModel.Params().gateOpensInWait);
            BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC = turn;
            assertTrue("the shipped numbers: the wait counts", new TimingModel.Params().gateOpensInWait);
        } finally {
            BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC = speed;
            BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC = turn;
        }
    }

    /**
     * Situation: the robot waited still at its shooting pose with the flywheel pre-spinning (tip wait, camera wait), so the gate could
     * open there (user, 2026-12-09). Expected (OPEN 0.25 s, STILL 0.1 s, settle 0.2 s, fully pre-spun): no wait = 0.15 s as before;
     * 0.05 s of wait hides 0.05 s more (0.10 s); 0.15 s or more hides it all (0 s); the volley gets that much shorter. With the gate's
     * still limits below the ALIGN limits (gateOpensInWait false) the wait counts for nothing. A negative wait counts as 0.
     */
    @Test
    public void aStillWaitBeforeTheVolleyHidesTheGateOpening() {
        TimingModel.Params p = new TimingModel.Params();
        p.aimSpinUpSec = 2.0;
        p.aimAfterPreSpinSec = 1.0;
        p.gateOpenSec = 0.25;
        p.gateStillSec = 0.1;
        p.alignSettleStillSec = 0.2;
        p.gateOpensInWait = true;
        TimingModel m = new TimingModel(p);
        assertEquals("the on-time tip with no wait", 0.15, m.gateWaitSeconds(5.0, 0.0), EPS);
        assertEquals(m.gateWaitSeconds(5.0), m.gateWaitSeconds(5.0, 0.0), EPS);
        assertEquals(0.10, m.gateWaitSeconds(5.0, 0.05), EPS);
        assertEquals(0.0, m.gateWaitSeconds(5.0, 0.15), EPS);
        assertEquals(0.0, m.gateWaitSeconds(5.0, 3.0), EPS);
        assertEquals(0.15, m.gateWaitSeconds(5.0, -1.0), EPS);
        Step.Shoot four = (Step.Shoot) AutoRoute.builder("a").start(0, 0, 0).shootUp(4).build().step(1);
        assertEquals(m.shootSeconds(four, 4, 5.0) - 0.15, m.shootSeconds(four, 4, 5.0, 3.0), EPS);
        assertEquals("a timed volley keeps its time", 5.0, m.shootSeconds(four.withFixedSeconds(5.0), 4, 5.0, 3.0), EPS);
        p.gateOpensInWait = false;
        assertEquals("no credit when the aim could close it", 0.15, new TimingModel(p).gateWaitSeconds(5.0, 3.0), EPS);
        assertFalse("the copy keeps it", p.copy().gateOpensInWait);
    }

    /** Situation: an aim time after a pre-spin longer than the whole spin-up. Expected: the plan uses the spin-up time (never slower). */
    @Test
    public void anAimAfterPreSpinLongerThanTheSpinUpIsCappedAtTheSpinUp() {
        TimingModel.Params p = new TimingModel.Params();
        p.aimSpinUpSec = 2.0;
        p.aimAfterPreSpinSec = 3.0;
        TimingModel m = new TimingModel(p);
        assertEquals(2.0, m.aimSeconds(0.0), EPS);
        assertEquals(2.0, m.aimSeconds(10.0), EPS);
        assertEquals("the copy keeps it", 3.0, p.copy().aimAfterPreSpinSec, EPS);
    }

    @Test
    public void aVolleyThatStopsAtTheTipOnlyPaysForThePollenItFires() {
        // A camera-gated volley of 4 tips on the 3rd POLLEN and stops there.
        Step.Shoot four = (Step.Shoot) AutoRoute.builder("a").start(0, 0, 0).shootUp(4).build().step(1);
        assertEquals(BioBuzzConstants.Auto.AIM_SPINUP_SEC + 3 * BioBuzzConstants.Auto.TIME_PER_SHOT_SEC,
                model.shootSeconds(four, 3), EPS);
        assertEquals("all of them is the whole step", model.shootSeconds(four), model.shootSeconds(four, 4), EPS);
        // A timed volley is spread evenly over its POLLEN.
        Step.Shoot fixed = four.withFixedSeconds(8.0);
        assertEquals(6.0, model.shootSeconds(fixed, 3), EPS);
        assertEquals(8.0, model.shootSeconds(fixed, 4), EPS);
    }

    @Test
    public void intakeAndWaitCostTheirData() {
        Step.Intake in = (Step.Intake) AutoRoute.builder("a").start(0, 0, 0)
                .intake(IntakeSource.GARDEN, 5, 1.4, 9, 9.7, -90, 3.25, 4).build().step(1);
        Step.Wait w = (Step.Wait) AutoRoute.builder("a").start(0, 0, 0).waitSeconds(4.5).build().step(1);
        assertEquals(3.25, model.intakeSeconds(in), EPS);
        assertEquals(4.5, model.waitSeconds(w), EPS);
    }

    @Test
    public void distanceAfterFollowsTheSameSpeedProfileAsTheTravelTime() {
        for (double distance : new double[] {10.0, 100.0}) {      // 10 in is a triangle profile, 100 in has a cruise phase
            double total = model.translationSeconds(distance, 1.0);
            assertEquals("at rest at the start", 0.0, model.distanceAfter(distance, 1.0, 0.0), EPS);
            assertEquals("arrives exactly when the travel time is up", distance, model.distanceAfter(distance, 1.0, total), 1e-6);
            assertEquals("and stays there", distance, model.distanceAfter(distance, 1.0, total + 5.0), EPS);
            assertEquals("the profile is symmetric: half the distance at half the time", distance / 2.0,
                    model.distanceAfter(distance, 1.0, total / 2.0), 1e-6);
            double previous = -1.0;
            for (int i = 0; i <= 100; i++) {
                double d = model.distanceAfter(distance, 1.0, total * i / 100.0);
                assertTrue("never goes backwards: " + d + " after " + previous, d >= previous - 1e-9);
                previous = d;
            }
        }
        // The cruise phase moves at the cruise speed: 1 s in the middle of a long path is cruise-speed inches.
        double mid = model.translationSeconds(200, 1.0) / 2.0;
        assertEquals(v, model.distanceAfter(200, 1.0, mid + 0.5) - model.distanceAfter(200, 1.0, mid - 0.5), 1e-6);
        // Speeding up: after half the ramp time the robot has gone a/2 x t^2 in.
        double halfRamp = 0.5 * v / a;
        assertEquals(0.5 * a * halfRamp * halfRamp, model.distanceAfter(200, 1.0, halfRamp), 1e-9);
        // A slower leg is behind the faster one at the same moment.
        assertTrue(model.distanceAfter(100, 0.5, 2.0) < model.distanceAfter(100, 1.0, 2.0));
    }

    @Test
    public void aWaitForTipLastsUntilTheTipIsConfirmedButNeverBeyondItsGiveUpTimeOnTheRouteClock() {
        double settle = model.tipSettleSec();
        assertEquals("the settle time is the one the camera tracker uses", AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC, settle,
                0.0);
        assertTrue(settle > 0.0);
        // The tip is at 12 s: starting at 3 s the wait lasts until the camera has seen the cell steady for the settle time.
        assertEquals(9.0 + settle, model.waitForTipSeconds(3.0, 12.0, 30.0), EPS);
        assertEquals(12.0 + settle, model.confirmedAtSec(12.0), EPS);
        // A give-up time of 7 s (a point on the route clock) ends the wait after 4 s.
        assertEquals(4.0, model.waitForTipSeconds(3.0, 12.0, 7.0), EPS);
        // A give-up time inside the settle time cuts the wait too: the tip is not confirmed, so the volley is skipped.
        assertEquals(9.0 + settle / 2.0, model.waitForTipSeconds(3.0, 12.0, 12.0 + settle / 2.0), EPS);
        // A give-up time that has passed means no waiting, never a negative time.
        assertEquals(0.0, model.waitForTipSeconds(15.0, 20.0, 10.0), EPS);
        // A tip that came before the wait still costs the settle time: the robot starts a new steady count when the wait starts.
        assertEquals(settle, model.waitForTipSeconds(15.0, 12.0, 30.0), EPS);
        assertEquals(settle, model.waitForTipSeconds(12.0 + settle, 12.0, 30.0), EPS);
        assertEquals(settle, model.waitForTipSeconds(12.0 + settle / 2.0, 12.0, 30.0), EPS);
        // ... but never past the give-up time.
        assertEquals(settle / 2.0, model.waitForTipSeconds(15.0, 12.0, 15.0 + settle / 2.0), EPS);
        // No tip to wait for (NaN): the cell is UP already, so no waiting.
        assertEquals(0.0, model.waitForTipSeconds(3.0, Double.NaN, 30.0), EPS);
    }

    @Test
    public void aLongerSettleTimeMakesTheWaitLonger() {
        TimingModel.Params slow = new TimingModel.Params();
        slow.tipSettleSec = 2.0;
        assertEquals(11.0, new TimingModel(slow).waitForTipSeconds(3.0, 12.0, 30.0), EPS);
    }

    @Test
    public void theModelFollowsItsParameters() {
        TimingModel.Params fast = new TimingModel.Params();
        fast.cruiseInPerSec = v * 2;
        TimingModel faster = new TimingModel(fast);
        assertTrue(faster.translationSeconds(100, 1.0) < model.translationSeconds(100, 1.0));
        TimingModel.Params slowTurn = new TimingModel.Params();
        slowTurn.turnRateDegPerSec = 45;
        assertEquals(2.0, new TimingModel(slowTurn).turnSeconds(Math.toRadians(90)), EPS);
    }

    /** The real collect at FLOWER 1 (red wall). */
    private static FlowerCollectPlan collect() {
        return FlowerCollectPlan.plan(new AllianceField(new FieldModel(), Alliance.RED), 0);
    }

    /**
     * Situation: the shipped collect (shovel out 0.55 s, 6 in in and 6 in out at 0.25 of cruise, 1.5 s wait).
     * Expected: the parts add up, and the slow legs take longer than the same legs at full speed.
     */
    @Test
    public void aFlowerCollectIsShovelOutSlowInWaitAndSlowOut() {
        FlowerCollectPlan c = collect();
        TimingModel.Params p = new TimingModel.Params();
        double frac = BioBuzzConstants.Shovel.COLLECT_DRIVE_POWER;
        // seat, shovel out, drive in (no stop, plus the measured stall time), the wait (or the jogs if longer), the wiggles (at least
        // the measured time each), back out (no stop: the next drive starts at once)
        double expected = BioBuzzConstants.Shovel.COLLECT_SEAT_PLAN_SEC + BioBuzzConstants.Shovel.EXTEND_SEC
                + model.legTravelSeconds(c.driveIn, BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_POWER, false) + BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_PLAN_EXTRA_SEC
                + Math.max(BioBuzzConstants.Shovel.COLLECT_SEC, p.collectJogSec)
                + BioBuzzConstants.Shovel.COLLECT_WIGGLE_COUNT * Math.max(BioBuzzConstants.Shovel.COLLECT_WIGGLE_PLAN_SEC,
                        2.0 * model.legTravelSeconds(c.wiggleBack, frac, true))
                + model.legTravelSeconds(c.backOut, frac, true);
        assertEquals("wiggle length", BioBuzzConstants.Shovel.COLLECT_WIGGLE_IN, c.wiggleBack.length(), 1e-6);
        assertEquals(expected, model.collectSeconds(c, true), EPS);
        assertTrue(model.legSeconds(c.driveIn, frac) > model.legSeconds(c.driveIn, 1.0));
        assertTrue("holding the POLLEN on the way out is never faster", model.collectSeconds(c, true) >= model.collectSeconds(c, false) - EPS);
    }

    @Test
    public void theCollectTimesComeFromTheParameters() {
        TimingModel.Params longer = new TimingModel.Params();
        longer.shovelExtendSec = 1.0;
        longer.collectSec = 2.0;
        longer.collectSpeedFraction = 1.0;
        longer.collectInSpeedFraction = 1.0;
        longer.collectSeatSec = 0.5;
        longer.collectJogSec = 0.0;
        longer.collectWiggleCount = 1;
        longer.collectWiggleSec = 0.0;
        longer.collectDriveInExtraSec = 0.3;
        FlowerCollectPlan c = collect();
        TimingModel m = new TimingModel(longer);
        assertEquals(0.5 + 1.0 + m.legTravelSeconds(c.driveIn, 1.0, false) + 0.3 + 2.0 + 2.0 * m.legTravelSeconds(c.wiggleBack, 1.0, false)
                + m.legTravelSeconds(c.backOut, 1.0, false), m.collectSeconds(c, false), EPS);
        longer.collectWiggleSec = 9.0;
        assertEquals("one wiggle takes at least the measured time", 9.0, new TimingModel(longer).collectWiggleSeconds(c, false), EPS);
        assertEquals("copy() keeps them", m.collectSeconds(c, false), new TimingModel(longer.copy()).collectSeconds(c, false), EPS);
    }
}
