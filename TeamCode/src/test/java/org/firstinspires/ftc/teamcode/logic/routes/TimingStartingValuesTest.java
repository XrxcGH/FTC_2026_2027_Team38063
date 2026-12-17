package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.junit.Test;

/**
 * Tests the starting values of the route timing model and the time per shot worked out from the feeder power.
 * When a constant is measured, change its line here and its marker and PLACEHOLDERS entry in BioBuzzConstants.
 */
public class TimingStartingValuesTest {
    private static final double EPS = 1e-9;

    /** Situation: BioBuzzConstants.Auto. Expected: the starting values; the timing ones are unmeasured (ADD) placeholders, two are TUNE. */
    @Test
    public void theStartingValuesAreTheResearchedOnes() {
        assertEquals("0.92 x Pedro's 60.6 (2026-12-16)", 56.0, BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC, 0.0);
        assertEquals(130.0, BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2, 0.0);
        assertEquals(150.0, BioBuzzConstants.Auto.TURN_RATE_DEG_PER_SEC, 0.0);
        assertEquals("field legs (2026-12-16)", 0.2, BioBuzzConstants.Auto.SETTLE_SEC, 0.0);
        assertEquals(3.0, BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC, 0.0);
        assertEquals("the floor dwell does not change", 2.0, BioBuzzConstants.Auto.INTAKE_DWELL_FLOOR_SEC, 0.0);
        assertEquals("field spin-up 0.82-0.86 s (2026-12-16)", 1.1, BioBuzzConstants.Auto.AIM_SPINUP_SEC, 0.0);
        assertEquals("aim once the flywheel already spins (pre-spin)", 0.8, BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC, 0.0);
        assertEquals("measured 100% in AUTO (2026-12-15)", 1.0, BioBuzzConstants.Auto.PLAN_SHOT_SUCCESS, 0.0);
        assertEquals(5.5, BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC, 0.0);
        List<String> placeholders = Arrays.asList(BioBuzzConstants.PLACEHOLDERS);
        for (String name : new String[] {"Auto.CRUISE_SPEED_IN_PER_SEC", "Auto.ACCEL_IN_PER_SEC2", "Auto.TURN_RATE_DEG_PER_SEC",
                "Auto.INTAKE_DWELL_FLOOR_SEC", "Auto.INTAKE_DWELL_GARDEN_SEC", "Auto.TIME_PER_SHOT_SEC"}) {
            assertTrue(name + " is an unmeasured placeholder", placeholders.contains(name));
        }
        // measured on the field 2026-12-16: no longer placeholders
        for (String name : new String[] {"Auto.PLAN_SHOT_SUCCESS", "Auto.TIP_SETTLE_PLAN_SEC", "Auto.SETTLE_SEC", "Auto.AIM_SPINUP_SEC",
                "Auto.AIM_AFTER_PRESPIN_SEC"}) {
            assertFalse(name + " is a TUNE value, not a placeholder", placeholders.contains(name));
        }
    }

    /** Situation: a 100 in leg and a 90 degree turn. Expected: 100 / 56 + 56 / 130 = 2.22 s of driving and 0.6 s for the turn. */
    @Test
    public void aHundredInchLegAndANinetyDegreeTurnCostWhatTheResearchSaid() {
        TimingModel m = new TimingModel();
        assertEquals(100.0 / 56.0 + 56.0 / 130.0, m.translationSeconds(100.0, 1.0), EPS);
        assertEquals(2.22, m.translationSeconds(100.0, 1.0), 0.005);
        assertEquals(90.0 / 150.0, m.turnSeconds(Math.toRadians(90.0)), EPS);
    }

    /**
     * Situation: feeder power 0.3 (back to 0.3 on 2026-12-16, measured 0.69 s per POLLEN). Expected: 0.21 / 0.3 = 0.7 s between two
     * POLLEN, as the model and constant use.
     */
    @Test
    public void theTimePerShotAtTheShippedFeederPowerIsSevenTenthsOfASecond() {
        assertEquals(0.3, BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER, 0.0);
        assertEquals(0.7, BioBuzzConstants.Auto.TIME_PER_SHOT_SEC, EPS);
        assertEquals(BioBuzzConstants.Auto.timePerShotAt(BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER), BioBuzzConstants.Auto.TIME_PER_SHOT_SEC, 0.0);
        assertEquals(BioBuzzConstants.Auto.TIME_PER_SHOT_SEC, new TimingModel().timePerShotSec(), 0.0);
    }

    /** Situation: other feeder powers. Expected: 0.5 s at 0.42, 0.35 s at 0.6, and never under the 0.35 s floor (0.8 and full power). */
    @Test
    public void aFasterFeederShortensItDownToTheFloor() {
        assertEquals(0.5, BioBuzzConstants.Auto.timePerShotAt(0.42), EPS);
        assertEquals(0.35, BioBuzzConstants.Auto.timePerShotAt(0.6), EPS);
        assertEquals(0.35, BioBuzzConstants.Auto.timePerShotAt(0.8), EPS);
        assertEquals(0.35, BioBuzzConstants.Auto.timePerShotAt(1.0), EPS);
        assertEquals(0.35, BioBuzzConstants.Auto.TIME_PER_SHOT_MIN_SEC, 0.0);
        assertEquals(0.21, BioBuzzConstants.Auto.FEED_SEC_PER_POLLEN_AT_FULL_POWER, 0.0);
        double last = Double.POSITIVE_INFINITY;
        for (double power = 0.05; power <= 1.0001; power += 0.05) {
            double t = BioBuzzConstants.Auto.timePerShotAt(power);
            assertTrue("never under the floor at power " + power, t >= BioBuzzConstants.Auto.TIME_PER_SHOT_MIN_SEC);
            assertTrue("a stronger feeder is never slower at power " + power, t <= last);
            last = t;
        }
    }

    /** Situation: a feeder that is stopped or runs backward. Expected: no POLLEN leaves, so the time is infinite (no division by zero). */
    @Test
    public void aFeederThatDoesNotRunForwardNeverFeeds() {
        assertEquals(Double.POSITIVE_INFINITY, BioBuzzConstants.Auto.timePerShotAt(0.0), 0.0);
        assertEquals(Double.POSITIVE_INFINITY, BioBuzzConstants.Auto.timePerShotAt(-0.3), 0.0);
    }

    /** Situation: a volley of 4 with the model. Expected: aim and spin-up plus four derived feeds: 2.0 + 4 x 0.7 = 4.8 s. */
    @Test
    public void aVolleyOfFourCostsTheAimPlusFourDerivedFeeds() {
        Step.Shoot four = (Step.Shoot) AutoRoute.builder("a").start(0, 0, 0).shootUp(4).build().step(1);
        assertEquals(BioBuzzConstants.Auto.AIM_SPINUP_SEC + 4.0 * (BioBuzzConstants.Auto.FEED_SEC_PER_POLLEN_AT_FULL_POWER
                / BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER), new TimingModel().shootSeconds(four), EPS);
        assertEquals(3.9, new TimingModel().shootSeconds(four), EPS);
    }
}
