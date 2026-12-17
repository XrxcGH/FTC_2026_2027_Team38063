package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/**
 * Tests whether the spare POLLEN of a volley is kept or fired into a HIVE cell that is swinging down. POLLEN leave 0.75 s apart
 * (feeder power 0.4).
 * Inputs: flight {@code Auto.BALL_FLIGHT_SEC} 0.5 s, feeder stop {@code Auto.TIP_STOP_LATENCY_SEC} 0.85 s (to measure): spare is fired.
 */
public class TipStopLatencyTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double SHOT = BioBuzzConstants.Auto.TIME_PER_SHOT_SEC;
    private static final double FLIGHT = BioBuzzConstants.Auto.BALL_FLIGHT_SEC;
    private static final double LATENCY = BioBuzzConstants.Auto.TIP_STOP_LATENCY_SEC;

    private static AutoRoute standardVolley() {
        return AutoRoute.builder("standard").start(35, FRONT, -90).shootUp(4).build();
    }

    /**
     * Situation: POLLEN 0.75 s apart, flight 0.5 s, several stop latencies.
     * Expected: the j-th POLLEN after the tip launches if j x 0.75 is under 0.5 + latency, up to the spare (latency 0.25 s launches
     * none; 1.5 s launches 2, 2.5 s launches 3).
     */
    @Test
    public void thePollenLaunchedBeforeTheFeederStopsFollowTheTimes() {
        assertEquals(1, TipModel.launchedBeforeTheFeederStops(1, SHOT, FLIGHT, 0.85));
        assertEquals(1, TipModel.launchedBeforeTheFeederStops(3, SHOT, FLIGHT, 0.85));
        assertEquals(0, TipModel.launchedBeforeTheFeederStops(3, SHOT, FLIGHT, 0.2));
        assertEquals(0, TipModel.launchedBeforeTheFeederStops(3, SHOT, FLIGHT, 0.0));
        assertEquals(2, TipModel.launchedBeforeTheFeederStops(3, SHOT, FLIGHT, 1.5));
        assertEquals(3, TipModel.launchedBeforeTheFeederStops(3, SHOT, FLIGHT, 2.5));
        assertEquals("never more than the spare", 1, TipModel.launchedBeforeTheFeederStops(1, SHOT, FLIGHT, 1.5));
        assertEquals("no spare, nothing to launch", 0, TipModel.launchedBeforeTheFeederStops(0, SHOT, FLIGHT, 5.0));
        assertEquals("exactly the time between POLLEN minus the flight: the feeder is just in time", 0,
                TipModel.launchedBeforeTheFeederStops(1, SHOT, FLIGHT, SHOT - FLIGHT));
        assertEquals("a hair more is too late", 1, TipModel.launchedBeforeTheFeederStops(1, SHOT, FLIGHT, SHOT - FLIGHT + 0.01));
    }

    /**
     * Situation: the standard first volley (4 pre-loads at the UP cell), with the shipped numbers and with a feeder that stops in time.
     * Expected: shipped: all 4 leave (the 4th after the tip); fast feeder: only 3 leave, the 4th stays. The planned spare is 1 in both.
     */
    @Test
    public void theSpareIsSpentWithTheShippedNumbersAndKeptByAFeederThatStopsInTime() {
        RouteAnalysis.StepInfo real = RouteAnalysis.of(standardVolley()).step(1);
        assertEquals(1, real.tipSpare);
        assertEquals(1, real.firedAfterTip);
        assertEquals(4, real.pollenBefore - real.pollenAfter);
        assertEquals(0, real.pollenAfter);
        assertEquals(real.launchSec + BioBuzzConstants.Auto.AIM_SPINUP_SEC + 4 * SHOT, real.endSec(), 1e-9);
        RouteAnalysis.StepInfo fast = FastFeederRobot.analyze(standardVolley()).step(1);
        assertEquals(1, fast.tipSpare);
        assertEquals(0, fast.firedAfterTip);
        assertEquals(3, fast.pollenBefore - fast.pollenAfter);
        assertEquals(1, fast.pollenAfter);
        assertEquals(fast.launchSec + BioBuzzConstants.Auto.AIM_SPINUP_SEC + 3 * SHOT, fast.endSec(), 1e-9);
    }

    /**
     * Situation: stop latency varied around the break-even (time between POLLEN minus flight, 0.25 s).
     * Expected: at or below it the spare is kept, above it the spare is spent.
     */
    @Test
    public void theSpareFlipsExactlyAtTheTimeBetweenPollenMinusTheFlight() {
        double breakEven = SHOT - FLIGHT;
        for (double latency : new double[] {0.0, 0.2, breakEven}) {
            TimingModel timing = new TimingModel().withTipStopLatencySec(latency);
            RouteAnalysis.StepInfo s = RouteAnalysis.of(standardVolley(), new FieldModel(), timing).step(1);
            assertEquals("latency " + latency, 0, s.firedAfterTip);
            assertEquals("latency " + latency, s.launchSec + BioBuzzConstants.Auto.AIM_SPINUP_SEC + 3 * SHOT + FLIGHT, s.tipSec, 1e-9);
        }
        for (double latency : new double[] {breakEven + 0.01, 0.85, 1.2}) {
            TimingModel timing = new TimingModel().withTipStopLatencySec(latency);
            RouteAnalysis.StepInfo s = RouteAnalysis.of(standardVolley(), new FieldModel(), timing).step(1);
            assertEquals("latency " + latency, 1, s.firedAfterTip);
            assertEquals("latency " + latency, s.launchSec + BioBuzzConstants.Auto.AIM_SPINUP_SEC + 3 * SHOT + FLIGHT, s.tipSec, 1e-9);
        }
    }

    /**
     * Situation: a volley of exactly the 3 POLLEN that tip the cell (no spare).
     * Expected: nothing to spend, so no WARN of this kind (the planning-margin rule reports it).
     */
    @Test
    public void aVolleyWithNoSpareHasNothingToSpend() {
        RouteAnalysis.StepInfo exact = RouteAnalysis.of(AutoRoute.builder("exact").start(35, FRONT, -90).shootUp(3).build()).step(1);
        assertEquals(0, exact.tipSpare);
        assertEquals(0, exact.firedAfterTip);
        assertEquals(3, exact.pollenBefore - exact.pollenAfter);
        List<Issue> l = RouteValidator.check(AutoRoute.builder("exact").start(35, FRONT, -90).shootUp(3).build());
        for (Issue i : l) {
            assertFalse(i.toString(), i.message.contains("the camera cannot stop the feeder at once"));
        }
    }

    /**
     * Situation: the standard first volley, checked with the shipped numbers and with a feeder that stops in time.
     * Expected: one G417 WARN (air time, stop time, POLLEN spent and kept, two ways out); a fast feeder has no finding.
     */
    @Test
    public void theValidatorWarnsThatTheSpareIsProbablySpentAndSaysHowToKeepIt() {
        List<Issue> l = RouteValidator.check(standardVolley());
        assertEquals(l.toString(), 1, l.size());
        Issue w = l.get(0);
        assertEquals(Severity.WARN, w.severity);
        assertEquals(Rule.SHOOT_TARGET, w.rule);
        assertEquals("the volley", 1, w.stepIndex);
        assertTrue(w.message, w.message.contains("the camera cannot stop the feeder at once"));
        assertTrue(w.message, w.message.contains("in the air for 0.50 s"));
        assertTrue(w.message, w.message.contains("stops about 0.85 s after it lands (Auto.TIP_STOP_LATENCY_SEC)"));
        assertTrue(w.message, w.message.contains("the next POLLEN leaves 0.70 s after the last"));
        assertTrue(w.message, w.message.contains("the next 1 POLLEN will probably be launched into the cell while it swings down"));
        assertTrue(w.message, w.message.contains("the plan counts 4 fired and 0 of the spare kept"));
        assertTrue(w.message, w.message.contains("Fire only 3 to keep it for sure"));
        assertTrue(w.message, w.message.contains("with a latency under 0.20 s the spare stays in the robot"));
        assertTrue(w.message, w.message.contains("G417"));
        assertTrue(w.message, w.message.contains("QA12"));
        assertTrue(FastFeederRobot.check(standardVolley()).isEmpty());
    }

    /**
     * Situation: a TIMED volley (feeds for a fixed time).
     * Expected: it fires every POLLEN and keeps its own "TIMED" WARN, not the stop-latency one.
     */
    @Test
    public void aTimedVolleyKeepsItsOwnWarning() {
        AutoRoute timed = AutoRoute.builder("timed").start(35, FRONT, -90).shootUp(35, FRONT, -90, 4).launchSeconds(6.0).build();
        RouteAnalysis.StepInfo s = RouteAnalysis.of(timed).step(1);
        assertEquals(1, s.firedAfterTip);
        assertEquals(4, s.pollenBefore - s.pollenAfter);
        List<Issue> l = RouteValidator.check(timed);
        boolean timedWarn = false;
        for (Issue i : l) {
            assertFalse(i.toString(), i.message.contains("the camera cannot stop the feeder at once"));
            timedWarn |= i.message.contains("TIMED");
        }
        assertTrue(l.toString(), timedWarn);
    }

    /**
     * Situation: the constants.
     * Expected: the stop latency is a placeholder, longer than the break-even (the plan spends the spare); the flight is positive.
     */
    @Test
    public void theShippedNumbersAreTheDocumentedOnes() {
        assertTrue(Arrays.asList(BioBuzzConstants.PLACEHOLDERS).contains("Auto.TIP_STOP_LATENCY_SEC"));
        assertTrue(LATENCY > SHOT - FLIGHT);
        assertTrue(FLIGHT > 0.0);
    }
}
