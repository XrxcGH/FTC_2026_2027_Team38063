package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/**
 * FLYWHEEL PRE-SPIN on the simulated robot: the flywheel spins up while the robot drives to its shooting pose and waits for the tip
 * (feeder off), so a TIP 2 volley ends sooner. The simulated heavier flywheel needs about Auto.AIM_SPINUP_SEC (2.0 s) to reach its
 * speed from a stop ({@link RouteWorld#HEAVY_FLYWHEEL_TAU_SEC}).
 */
public class PreSpinSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    private static final double IDLE = BioBuzzConstants.Shooter.FLYWHEEL_IDLE_TPS;
    /** A TIP 2 route with one volley: drive to the shooting pose, wait for the partner's tip, shoot 2, park (M^2, route 7). */
    private static final String TIP2 = PartnerTeamRoutes.M2;
    /** The POLLEN its volley fires. */
    private static final int VOLLEY = PartnerTeamRoutes.M2_VOLLEY;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /** One loop as the runner saw it: plan step (0-based), phase, flywheel command (ticks/s), feeder, measured speed before the loop. */
    private static final class Loop {
        final double t;
        final int step;
        final RouteExecutor.Phase phase;
        final double cmdTps;
        final boolean feeder;
        final double measuredTps;

        Loop(double t, int step, RouteExecutor.Phase phase, double cmdTps, boolean feeder, double measuredTps) {
            this.t = t;
            this.step = step;
            this.phase = phase;
            this.cmdTps = cmdTps;
            this.feeder = feeder;
            this.measuredTps = measuredTps;
        }
    }

    private static List<Loop> record(RouteWorld w, double maxSec) {
        List<Loop> loops = new ArrayList<Loop>();
        while (w.t < maxSec && !w.executor.finished()) {
            double measured = w.flyV;
            w.tick();
            RouteExecutor.Outputs o = w.lastOut;
            loops.add(new Loop(w.t, o.status.stepNumber - 1, o.status.phase, o.flywheelTps, o.feederOn, measured));
        }
        return loops;
    }

    private static AutoRoute tip2(Alliance a) {
        return RouteCatalog.byId(TIP2).forAlliance(a);
    }

    private static RouteWorld world(AutoRoute r, boolean preSpin, double tipAt) {
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.preSpin = preSpin;
        RouteWorld w = new RouteWorld(r.analyze(), cfg);
        w.partnerTipAt = tipAt;
        return w;
    }

    /** Index (0-based) of the first SHOOT step of the plan. */
    private static int firstShoot(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.Shoot) {
                return info.index;
            }
        }
        throw new AssertionError("no SHOOT step");
    }

    /** Route time (s) of the first loop of the SHOOT step {@code shoot}. */
    private static double volleyStart(List<Loop> loops, int shoot) {
        for (Loop l : loops) {
            if (l.step == shoot) {
                return l.t;
            }
        }
        throw new AssertionError("the volley never started");
    }

    /** Route time (s) of the first loop after the SHOOT step {@code shoot} is over. */
    private static double volleyEnd(List<Loop> loops, int shoot) {
        for (Loop l : loops) {
            if (l.step > shoot) {
                return l.t;
            }
        }
        throw new AssertionError("the volley never ended");
    }

    /**
     * Situation: the TIP 2 route, partner tips on time, both alliances.
     * Expected: the START loop and every step not right before the volley leave the flywheel idle; the wait spins it to exactly the
     * speed the volley then feeds at; the back-in to the shooting pose does NOT (the wait is long enough, and spinning up while the
     * robot backs in threw POLLEN into the flywheel, user 2026-12-05); nothing is fed during the pre-spin.
     */
    @Test
    public void thePreSpinRunsOnlyAfterPlayAndOnlyOnTheWaitRightBeforeTheVolley() {
        for (Alliance al : Alliance.values()) {
            AutoRoute r = tip2(al);
            RouteWorld w = world(r, true, r.partnerTipSec());
            RouteAnalysis plan = w.plan;
            List<Loop> loops = record(w, LIMIT + 1.0);
            String what = r.id() + "/" + al;
            assertEquals(what + ": the first loop is START", RouteExecutor.Phase.START, loops.get(0).phase);
            assertEquals(what + ": START leaves the flywheel idle (never before PLAY's first step)", IDLE, loops.get(0).cmdTps, 0.0);
            int shoot = firstShoot(plan);
            double feedTps = Double.NaN;
            for (Loop l : loops) {
                if (l.feeder && l.step == shoot) {
                    feedTps = l.cmdTps;
                    break;
                }
            }
            assertTrue(what + ": the volley fed", feedTps > IDLE);
            int driveLoops = 0;
            int waitLoops = 0;
            for (Loop l : loops) {
                if (l.phase == RouteExecutor.Phase.START || l.step >= shoot) {
                    if (l.step > shoot) {
                        assertEquals(what + ": idle after the volley, t = " + l.t, IDLE, l.cmdTps, 0.0);
                    }
                    continue;
                }
                assertTrue(what + ": no feeding before the volley, t = " + l.t, !l.feeder);
                if (plan.preSpinVolleyIndex(l.step) == shoot) {
                    assertEquals(what + ": the pre-spin speed is the volley's speed, t = " + l.t, feedTps, l.cmdTps, 1e-9);
                    if (plan.step(l.step).step instanceof Step.WaitForTip) {
                        waitLoops++;
                    } else {
                        driveLoops++;
                    }
                } else {
                    assertEquals(what + ": a step not right before the volley leaves it idle, step " + (l.step + 1) + ", t = " + l.t,
                            IDLE, l.cmdTps, 0.0);
                }
            }
            assertEquals(what + ": it did not pre-spin while it backed in", 0, driveLoops);
            assertTrue(what + ": and while it waited for the tip", waitLoops > 0);
            assertEquals(what + ": the volley fired", VOLLEY, w.shotsFired);
        }
    }

    /**
     * Situation: the same route, the partner never tips. Expected: the flywheel spins while the robot waits, and goes back to idle on
     * the very loop the wait gives up; it stays idle to the end and nothing is fed.
     */
    @Test
    public void whenTheWaitGivesUpTheFlywheelDropsToIdleAtOnce() {
        AutoRoute r = tip2(Alliance.RED);
        RouteWorld w = world(r, true, Double.POSITIVE_INFINITY);
        List<Loop> loops = record(w, LIMIT + 1.0);
        boolean waited = false;
        boolean spunWhileWaiting = false;
        boolean after = false;
        for (Loop l : loops) {
            if (l.phase == RouteExecutor.Phase.WAITING_FOR_TIP && !after) {
                waited = true;
                spunWhileWaiting |= l.cmdTps > IDLE;
                continue;
            }
            if (waited) {
                after = true;
                assertEquals("idle from the give-up on, t = " + l.t, IDLE, l.cmdTps, 0.0);
                assertTrue("nothing fed, t = " + l.t, !l.feeder);
            }
        }
        assertTrue("it waited", waited && after);
        assertTrue("it pre-spun while it waited", spunWhileWaiting);
        assertEquals("no POLLEN left the robot", 0, w.shotsFired);
        assertTrue("the run says why: " + w.executor.failures(), w.executor.failures().toString().contains("gave up waiting"));
    }

    /**
     * Situation: a pre-spun flywheel that never gets to speed (it reaches only half the commanded speed, like a weak battery).
     * Expected: the pre-spin does not open the gate: the feeder waits for the MEASURED speed, so not one POLLEN is fed.
     */
    @Test
    public void aPreSpunFlywheelThatIsNotAtSpeedIsNeverFed() {
        AutoRoute r = tip2(Alliance.RED);
        RouteWorld w = world(r, true, r.partnerTipSec());
        w.flyMaxFrac = 0.5;
        record(w, LIMIT + 1.0);
        assertEquals("no POLLEN fired from a slow flywheel", 0, w.shotsFired);
        assertEquals("the feeder never ran below speed", 0.0, w.feederBelowSpeedSec, 0.0);
    }

    /**
     * Situation: the TIP 2 route with the partner on time, with and without pre-spin, both alliances.
     * Expected: with pre-spin the flywheel is at speed when the volley starts and the volley ends about 1 s sooner (the plan's saving is
     * AIM_SPINUP_SEC - AIM_AFTER_PRESPIN_SEC = 1.0 s); every feed still saw the measured speed inside the at-speed window.
     */
    @Test
    public void aTip2VolleyEndsAboutOneSecondSoonerWithPreSpin() {
        double planSaving = BioBuzzConstants.Auto.AIM_SPINUP_SEC - BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC;
        double window = 1.0 - BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC;
        for (Alliance al : Alliance.values()) {
            AutoRoute r = tip2(al);
            RouteWorld on = world(r, true, r.partnerTipSec());
            RouteWorld off = world(r, false, r.partnerTipSec());
            int shoot = firstShoot(on.plan);
            List<Loop> withPreSpin = record(on, LIMIT + 1.0);
            List<Loop> without = record(off, LIMIT + 1.0);
            String what = r.id() + "/" + al;
            assertEquals(what, VOLLEY, on.shotsFired);
            assertEquals(what, VOLLEY, off.shotsFired);
            double saving = volleyEnd(without, shoot) - volleyEnd(withPreSpin, shoot);
            System.out.println(what + ": volley ends " + saving + " s sooner with pre-spin (plan " + planSaving + " s)");
            assertTrue(what + ": the volley ends at least about 1 s sooner, saved " + saving + " s", saving >= planSaving - 0.2);
            assertTrue(what + ": never more than the whole spin-up, saved " + saving + " s", saving <= BioBuzzConstants.Auto.AIM_SPINUP_SEC);
            double planned = on.plan.step(shoot).durationSec;
            double simulated = volleyEnd(withPreSpin, shoot) - volleyStart(withPreSpin, shoot);
            assertTrue(what + ": the pre-spun volley takes no longer than the plan says (" + planned + " s): " + simulated,
                    simulated <= planned + 0.1);
            double startSpeed = Double.NaN;
            double startSpeedOff = Double.NaN;
            for (Loop l : withPreSpin) {
                if (l.step == shoot) {
                    startSpeed = l.measuredTps;
                    break;
                }
            }
            for (Loop l : without) {
                if (l.step == shoot) {
                    startSpeedOff = l.measuredTps;
                    break;
                }
            }
            double target = Double.NaN;
            for (Loop l : withPreSpin) {
                if (l.feeder) {
                    // the first feed: the measured speed is inside the at-speed window (later loops see the dip of each shot)
                    target = l.cmdTps;
                    assertTrue(what + ": first fed at the measured speed, t = " + l.t + ": " + l.measuredTps,
                            l.measuredTps >= window * l.cmdTps - 1e-6);
                    break;
                }
            }
            assertTrue(what + ": with pre-spin the flywheel is at speed when the volley starts: " + startSpeed,
                    startSpeed >= window * target);
            assertTrue(what + ": without it the flywheel starts from a stop: " + startSpeedOff, startSpeedOff < 0.1 * target);
        }
    }
}
