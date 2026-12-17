package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Test;

/**
 * Tests the shooter logic: {@link ShotTable} (speed for a range), {@link Debounce} (ignores flicker), {@link FlywheelReady} (at speed?),
 * {@link ShotCounter} (counts a ball when the speed dips). tps = flywheel ticks/s; range = distance (in) from ball exit to aim point.
 */
public class ShooterLogicTest {
    /** Allowed rounding error when comparing decimals. */
    private static final double EPS = 1e-9;

    // ---------------------------------------------------------------- ShotTable

    /**
     * Situation: rows 30 in -> 1000 tps, 40 in -> 1200 tps, 50 in -> 1250 tps; ranges below, on, between and above them.
     * Expected: exact speed on a row, a straight-line blend between rows, the nearest row's speed outside (no extrapolation).
     */
    @Test
    public void tableInterpolatesLinearlyAndClampsOutsideItsRows() {
        ShotTable t = new ShotTable(new double[][]{{30, 1000}, {40, 1200}, {50, 1250}});
        assertEquals(1000, t.velocityAt(10), EPS);
        assertEquals(1000, t.velocityAt(30), EPS);
        assertEquals(1100, t.velocityAt(35), EPS);
        assertEquals(1200, t.velocityAt(40), EPS);
        assertEquals(1225, t.velocityAt(45), EPS);
        assertEquals(1250, t.velocityAt(500), EPS);
    }

    /**
     * Situation: a table covering 30 to 50 in, with a 1.5 in margin.
     * Expected: inRange is true from 30 to 50; with the margin only 31.5-48.5 counts; minRange and maxRange report 30 and 50.
     */
    @Test
    public void tableRangeChecksUseTheMarginAtBothEnds() {
        ShotTable t = new ShotTable(new double[][]{{30, 1000}, {50, 1250}});
        assertTrue(t.inRange(30));
        assertTrue(t.inRange(50));
        assertFalse(t.inRange(29.9));
        assertFalse(t.inRange(50.1));
        assertTrue(t.inRange(32, 1.5));
        assertFalse(t.inRange(30.5, 1.5));
        assertFalse(t.inRange(49, 1.5));
        assertEquals(30, t.minRange(), EPS);
        assertEquals(50, t.maxRange(), EPS);
    }

    /**
     * Situation: bad tables: empty, repeated range, ranges going down, speed 0, negative range, a row with three numbers.
     * Expected: each throws IllegalArgumentException (a typo in SHOT_TABLE must fail loudly at INIT).
     */
    @Test
    public void tableRejectsBadRows() {
        expectBad(new double[][]{});
        expectBad(new double[][]{{30, 1000}, {30, 1100}});
        expectBad(new double[][]{{40, 1000}, {30, 1100}});
        expectBad(new double[][]{{30, 0}});
        expectBad(new double[][]{{-1, 100}});
        expectBad(new double[][]{{30, 1000, 5}});
    }

    /** Fails unless building a ShotTable from these rows throws IllegalArgumentException. */
    private static void expectBad(double[][] rows) {
        try {
            new ShotTable(rows);
            fail("expected IllegalArgumentException");
        } catch (IllegalArgumentException expected) {
            // fine
        }
    }

    /** Situation: the real SHOT_TABLE. Expected: it builds, has at least 2 rows, and its smallest range is below its largest. */
    @Test
    public void theShippedConstantsFormAValidTable() {
        ShotTable t = ShotTable.fromConstants();
        assertTrue(t.rows() >= 2);
        assertTrue(t.minRange() < t.maxRange());
    }

    // ---------------------------------------------------------------- Debounce / FlywheelReady

    /**
     * Situation: Debounce needing 0.10 s of true to switch on and 0.03 s of false to switch off, fed a noisy signal.
     * Expected: a glitch restarts the timer; 0.10 s unbroken turns on; once on, one false sample is ignored, 0.03 s of false turns off.
     */
    @Test
    public void debounceNeedsAContinuousRunInEitherDirection() {
        Debounce d = new Debounce(0.10, 0.03);
        assertFalse(d.update(true, 0.00));
        assertFalse(d.update(true, 0.05));
        assertFalse(d.update(false, 0.06));   // glitch resets the rising timer
        assertFalse(d.update(true, 0.07));
        assertFalse(d.update(true, 0.16));    // only 0.09 s since 0.07
        assertTrue(d.update(true, 0.17));     // 0.10 s since 0.07: exactly enough
        assertTrue(d.update(false, 0.20));
        assertTrue(d.update(true, 0.21));     // a one-sample drop does not release it
        assertTrue(d.update(false, 0.30));
        assertFalse(d.update(false, 0.33));   // 0.03 s of false in a row: it releases
    }

    /**
     * Situation: FlywheelReady with a window of 5% each side of the target plus 20 tps slack, target 1000 tps.
     * Expected: window 930 to 1070 tps; passing through is not ready; staying 0.10 s is; a drop to 800 tps un-readies it in about 0.02 s.
     */
    @Test
    public void flywheelReadyUsesAWindowAndRisesSlowlyButFallsFast() {
        FlywheelReady r = new FlywheelReady(0.05, 0.05, 20, 0.10, 0.02);
        double target = 1000;
        assertEquals(930, r.lowerBound(target), EPS);
        assertEquals(1070, r.upperBound(target), EPS);
        double t = 0;
        // Passing through the window during spin-up is not ready.
        assertFalse(r.update(t += 0.02, true, target, 900));
        assertFalse(r.update(t += 0.02, true, target, 940));
        assertFalse(r.update(t += 0.02, true, target, 990));
        // Staying in the window long enough is.
        boolean ready = false;
        for (int i = 0; i < 10; i++) {
            ready = r.update(t += 0.02, true, target, 1000);
        }
        assertTrue(ready);
        // A dip below the window drops it quickly.
        r.update(t += 0.02, true, target, 800);
        assertFalse(r.update(t += 0.02, true, target, 800));
        // Not running means never ready.
        assertFalse(r.update(t += 0.02, false, target, 1000));
    }

    // ---------------------------------------------------------------- ShotCounter

    /**
     * Runs a scripted fake flywheel (spin-up to 1200 tps, first ball at 1.5 s, then one every 0.45 s) through the real FlywheelReady
     * and ShotCounter.
     *
     * @param dipDepthFrac one entry per ball: dip depth as a fraction of the target (0.12 = 12% drop)
     * @param feeding whether the feeder runs (the counter ignores dips while it is off)
     * @return the number of shots counted
     */
    private int playVolley(double[] dipDepthFrac, boolean feeding) {
        double target = 1200;
        FlywheelReady ready = new FlywheelReady(0.06, 0.06, 20, 0.10, 0.03);
        ShotCounter counter = new ShotCounter(0.05, 20, 0.15);
        double dt = 0.01;
        double t = 0;
        double v = 0;
        // Starts disarmed; arms only after the flywheel was at speed, so spin-up is never counted.
        counter.start(t);
        int ball = 0;
        double nextBallAt = 1.5;
        for (int step = 0; step < 600; step++) {
            t += dt;
            // Speed moves 8% of the way to the target each step (spin-up, and recovery after a dip).
            v += (target - v) * 0.08;
            if (ball < dipDepthFrac.length && t >= nextBallAt) {
                v = target * (1.0 - dipDepthFrac[ball]);
                ball++;
                nextBallAt = t + 0.45;
            }
            boolean atSpeed = ready.update(t, true, target, v);
            counter.update(t, feeding, atSpeed, target, v);
        }
        return counter.count();
    }

    /**
     * Situation: four balls 0.45 s apart, each dipping the flywheel 12%, feeder on.
     * Expected: exactly 4 shots (G407: at most 4 POLLEN).
     */
    @Test
    public void fourRealisticBallDipsAreCountedExactlyOnce() {
        assertEquals(4, playVolley(new double[]{0.12, 0.12, 0.12, 0.12}, true));
    }

    /**
     * Situation: (a) no balls, only spin-up; (b) two small wiggles of 2% and 3%; feeder on.
     * Expected: 0 shots both times (a counted dip must be deeper than 80 tps below the target).
     */
    @Test
    public void spinUpAndNoiseAreNeverCounted() {
        assertEquals(0, playVolley(new double[]{}, true));
        assertEquals(0, playVolley(new double[]{0.02, 0.03}, true));       // inside the noise band
    }

    /**
     * Situation: two big 15% dips while the feeder is NOT running.
     * Expected: 0 shots (only the feeder launches balls).
     */
    @Test
    public void dipsWhileTheFeederIsOffAreIgnored() {
        assertEquals(0, playVolley(new double[]{0.15, 0.15}, false));
    }

    /**
     * Situation: a counter with a 0.50 s refractory time (quiet period after a shot), target 1000 tps, 'at speed' always true.
     * Expected: a dip at 0.2 s is shot 1; a dip at 0.30 s is ignored; a dip at 0.90 s is shot 2. Total 2 (one ball counts once).
     */
    @Test
    public void aSecondDipInsideTheRefractoryWindowIsNotCounted() {
        double target = 1000;
        ShotCounter c = new ShotCounter(0.05, 20, 0.50);
        c.start(0);
        assertFalse(c.update(0.1, true, true, target, 1000));     // arms
        assertTrue(c.update(0.2, true, true, target, 900));       // shot 1
        assertFalse(c.update(0.25, true, true, target, 1000));    // still refractory, not re-armed
        assertFalse(c.update(0.30, true, true, target, 850));     // dip while disarmed
        assertFalse(c.update(0.80, true, true, target, 1000));    // re-arms now (refractory over)
        assertTrue(c.update(0.90, true, true, target, 900));      // shot 2
        assertEquals(2, c.count());
        assertEquals(0.0, c.secondsSinceLastShot(0.90), EPS);
    }

    /**
     * Situation: target 1000 tps, dip line 930 tps. One ball dips the flywheel to 900, then the speed stays at 920 (below the dip line)
     * while the at-speed flag stays true and the quiet time (0.15 s) passes. Then the speed climbs to 1000 and a second ball dips to 900.
     * Expected: the same ball is not counted twice (1 shot while the speed stays low); the counter re-arms only at 1000, so the
     * second ball is shot 2.
     */
    @Test
    public void staysDisarmedWhileSpeedStaysBelowTheDipLineAfterADip() {
        double target = 1000;
        ShotCounter c = new ShotCounter(0.05, 20, 0.15);
        c.start(0);
        assertFalse(c.update(0.1, true, true, target, 1000));     // arms
        assertTrue(c.update(0.2, true, true, target, 900));       // shot 1
        assertFalse(c.update(0.5, true, true, target, 920));      // quiet time over, speed still low: stays disarmed
        assertFalse(c.armed());
        assertFalse(c.update(0.6, true, true, target, 900));      // same ball, deeper dip: not a second shot
        assertFalse(c.update(1.0, true, true, target, 925));      // still low
        assertEquals(1, c.count());
        assertFalse(c.update(1.1, true, true, target, 1000));     // speed back above the dip line: re-arms
        assertTrue(c.armed());
        assertTrue(c.update(1.2, true, true, target, 900));       // next ball: shot 2
        assertEquals(2, c.count());
    }
    /**
     * Situation (review): target 1000 tps, dip line 930 tps, the at-speed flag true. Expected: a ball fed now can be counted only when
     * the counter is armed or would arm on this loop (speed at or above the dip line, quiet time over); at 925 tps (at speed, under the
     * dip line) it cannot, so the shooting sequence must not feed.
     */
    @Test
    public void aBallCanBeCountedOnlyAtOrAboveTheDipLine() {
        double target = 1000;
        ShotCounter c = new ShotCounter(0.05, 20, 0.15);
        c.start(0);
        assertFalse("at speed but under the dip line", c.canCount(0.1, true, target, 925));
        assertFalse("not at speed", c.canCount(0.1, false, target, 1000));
        assertTrue("would arm now", c.canCount(0.1, true, target, 935));
        assertFalse(c.update(0.1, true, true, target, 1000));     // arms
        assertTrue("armed", c.canCount(0.15, true, target, 925));
        assertTrue(c.update(0.2, true, true, target, 900));       // shot 1, disarmed
        assertFalse("inside the quiet time", c.canCount(0.3, true, target, 1000));
        assertTrue("quiet time over, back above the dip line", c.canCount(0.4, true, target, 1000));
    }

    /**
     * Situation (review): target 1000 tps, dip line 930 tps, at-speed window down to 920 tps (6 %, less 20). The flywheel settles at
     * 925 tps: at speed, under the dip line. Expected: the counter still arms (the bottom of the window is the arm line), a steady low
     * speed is never a ball, and a ball's dip counts once it is a full dip (70 tps) below the top speed since arming, even when the
     * feeder paused because the dip left the at-speed window first.
     */
    @Test
    public void aFlywheelAtSpeedUnderTheDipLineArmsAndCountsAFullDip() {
        double target = 1000;
        ShotCounter c = new ShotCounter(0.05, 20, 0.15, 0.06);
        c.start(0);
        assertEquals(920, c.armThreshold(target), EPS);
        assertTrue("at speed, under the dip line: can count", c.canCount(0.1, true, target, 925));
        assertFalse("under the window: cannot", c.canCount(0.1, true, target, 915));
        assertFalse(c.update(0.1, true, true, target, 925));      // arms at 925
        assertTrue(c.armed());
        assertFalse("steady low speed is not a ball", c.update(0.2, true, true, target, 924));
        assertFalse("small wiggle is not a ball", c.update(0.3, true, true, target, 900));
        assertFalse("window left, feeder paused", c.update(0.35, false, true, target, 870));
        assertTrue("full dip after the feed: shot 1", c.update(0.4, false, true, target, 850));
        assertEquals(1, c.count());
        // The old 3-number counter (arm line = dip line) still never arms there.
        ShotCounter old = new ShotCounter(0.05, 20, 0.15);
        old.start(0);
        assertFalse(old.canCount(0.1, true, target, 925));
    }

    /**
     * Situation: target 1000 tps, armed at speed; the feeder runs one loop at 0.2 s, then pauses (a one-loop refusal flicker); the
     * ball's dip (900 tps) comes 0.2 s after the feeder stopped, or 0.4 s after it.
     * Expected: 0.2 s after: counted (inside FEED_GRACE_SEC, 0.3 s). 0.4 s after: not counted (that dip is not from the feeder).
     */
    @Test
    public void aDipShortlyAfterAFeederPauseStillCounts() {
        double target = 1000;
        ShotCounter soon = new ShotCounter(0.05, 20, 0.15);
        soon.start(0);
        assertFalse(soon.update(0.1, false, true, target, 1000));   // arms
        assertFalse(soon.update(0.2, true, true, target, 1000));    // feeder runs one loop
        assertTrue("0.2 s after the feeder: counted", soon.update(0.4, false, true, target, 900));
        assertEquals(1, soon.count());

        ShotCounter late = new ShotCounter(0.05, 20, 0.15);
        late.start(0);
        assertFalse(late.update(0.1, false, true, target, 1000));
        assertFalse(late.update(0.2, true, true, target, 1000));
        assertFalse("0.4 s after the feeder: not counted", late.update(0.6, false, true, target, 900));
        assertEquals(0, late.count());
    }
}
