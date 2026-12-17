package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * FLYWHEEL PRE-SPIN in the route plan ({@link RouteAnalysis#preSpinVolleyIndex}, {@link RouteAnalysis.StepInfo#preSpunSec}): which
 * steps spin the flywheel for the next volley, and how much time the volley saves.
 */
public class PreSpinPlanTest {
    // The plan's gate count: the part of Gate.OPEN_SEC not hidden behind the robot standing still before the feed.
    private static final TimingModel GATE = new TimingModel();
    private static final double EPS = 1e-9;
    private static final double SPIN_UP = BioBuzzConstants.Auto.AIM_SPINUP_SEC;
    private static final double AIM_AFTER = BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC;
    private static final double PER_SHOT = BioBuzzConstants.Auto.TIME_PER_SHOT_SEC;

    /** The plan of a catalog route, or of a removed route the tests keep. */
    private static RouteAnalysis plan(String id) {
        return RemovedRoutes.byId(id).analyze();
    }

    private static int first(RouteAnalysis a, Class<? extends Step> kind, int from) {
        for (int i = from; i < a.steps().size(); i++) {
            if (kind.isInstance(a.step(i).step)) {
                return i;
            }
        }
        throw new AssertionError("no " + kind.getSimpleName() + " from step " + from);
    }

    /** Situation: the first volley of a route, fired from the start (no time before it after PLAY). Expected: the full spin-up. */
    @Test
    public void theFirstVolleyFromTheStartCostsTheFullSpinUp() {
        RouteAnalysis a = plan(FlowerRoutes.FLOWER_COLLECT_PARK);
        RouteAnalysis.StepInfo shoot = a.step(first(a, Step.Shoot.class, 0));
        assertEquals("nothing spun before it", 0.0, shoot.preSpunSec, EPS);
        assertEquals(SPIN_UP + 4 * PER_SHOT, shoot.durationSec, EPS);
        assertEquals("START is never a pre-spin step", -1, a.preSpinVolleyIndex(0));
    }

    /**
     * Situation: a TIP 2 route (route 3): drive off the wall to the shooting pose, wait for the tip, shoot 4, then the FLOWER.
     * Expected: up to the first volley only the wait pre-spins (user, 2026-12-05: spinning up while the robot backs in threw POLLEN into
     * the flywheel); the wait is long enough to spin up, so the drive before it does not; the volley costs only the aim time, the part of
     * the gate opening the ALIGN settle cannot hide, and the shots. Its shooting pose is not aimed at the cell, so the camera turns the
     * robot after the wait: the gate closes again, and the wait counts for nothing.
     */
    @Test
    public void onATip2RouteOnlyTheWaitPreSpins() {
        RouteAnalysis a = plan(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK);
        int wait = first(a, Step.WaitForTip.class, 0);
        int shoot = first(a, Step.Shoot.class, 0);
        assertEquals("the wait is right before the volley", wait + 1, shoot);
        assertTrue("a drive ends at the shooting pose", a.step(wait - 1).step instanceof Step.Drive);
        for (int i = 0; i <= shoot; i++) {
            int expected = i == wait ? shoot : -1;
            assertEquals("step " + (i + 1) + " " + a.step(i).step.kind(), expected, a.preSpinVolleyIndex(i));
        }
        RouteAnalysis.StepInfo v = a.step(shoot);
        assertEquals("pre-spun for the wait only", a.step(wait).durationSec, v.preSpunSec, EPS);
        assertTrue("long enough to be at speed", v.preSpunSec >= SPIN_UP - AIM_AFTER);
        assertTrue("the camera turns it after the wait", a.timing().cameraTurnsAt(Math.toDegrees(RouteShotGeometry.aimError(v.shootPose,
                a.field().cell(v.targetSide)))));
        assertEquals("so no still wait", 0.0, v.stillWaitSec, EPS);
        assertEquals("aim after the pre-spin, the gate opening not hidden, 4 shots",
                AIM_AFTER + GATE.gateWaitSeconds(v.preSpunSec, v.stillWaitSec) + 4 * PER_SHOT, v.durationSec, EPS);
    }

    /**
     * Situation: route 2 with the partner's tip already seen when the robot gets to the shot (tip at 1.0 s): the drive to the shot is
     * followed by only the camera's short confirm wait (shorter than the spin-up).
     * Expected: that drive pre-spins too, so the volley still costs only the aim time, the gate opening not hidden, and the shots.
     * Only the wait counts as still (the drive moves); the pose is aimed at the cell, so the camera does not turn it after the wait.
     */
    @Test
    public void aDriveBeforeAShortWaitStillPreSpins() {
        RouteAnalysis a = RouteAnalysis.ofWithPartnerTipAt(RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK), 1.0);
        int wait = first(a, Step.WaitForTip.class, 0);
        int shoot = first(a, Step.Shoot.class, 0);
        assertTrue("the wait is shorter than the spin-up", a.step(wait).durationSec < SPIN_UP);
        if (a.step(wait).durationSec >= SPIN_UP - AIM_AFTER) {
            // 2026-12-16: the shortest wait (the camera's 0.5 s) already covers the 0.3 s left to spin up: the drive is not needed
            assertEquals(-1, a.preSpinVolleyIndex(wait - 1));
            assertEquals(shoot, a.preSpinVolleyIndex(wait));
            return;
        }
        assertEquals(shoot, a.preSpinVolleyIndex(wait - 1));
        assertEquals(shoot, a.preSpinVolleyIndex(wait));
        RouteAnalysis.StepInfo v = a.step(shoot);
        assertEquals(a.step(wait - 1).durationSec + a.step(wait).durationSec, v.preSpunSec, EPS);
        assertEquals("still for the wait only", a.step(wait).durationSec, v.stillWaitSec, EPS);
        assertEquals(AIM_AFTER + GATE.gateWaitSeconds(v.preSpunSec, v.stillWaitSec) + ((Step.Shoot) v.step).count() * PER_SHOT,
                v.durationSec, EPS);
    }

    /** Situation: the same route when the tip never comes. Expected: its volley is skipped, so the wait spins nothing. */
    @Test
    public void aVolleyThatIsSkippedIsNotPreSpun() {
        RouteAnalysis a = plan(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK).giveUpPlan();
        int wait = first(a, Step.WaitForTip.class, 0);
        assertTrue("the volley is skipped", a.step(wait + 1).skipped);
        assertEquals(-1, a.preSpinVolleyIndex(wait));
        assertEquals(-1, a.preSpinVolleyIndex(wait - 1));
    }

    /**
     * Situation: the second volley of a TIP 1 route (after the GARDEN): only the drive to its shooting pose spins the flywheel.
     * Expected: it gets that drive's time as pre-spin; the saving is capped at AIM_SPINUP_SEC - AIM_AFTER_PRESPIN_SEC.
     */
    @Test
    public void aSecondVolleyGetsTheDriveBeforeItAsPreSpinAndTheSavingIsCapped() {
        RouteAnalysis a = plan(RemovedRoutes.REAR_BANK);
        int firstShoot = first(a, Step.Shoot.class, 0);
        int second = first(a, Step.Shoot.class, firstShoot + 1);
        RouteAnalysis.StepInfo v = a.step(second);
        assertTrue("a drive is right before it", a.step(second - 1).step instanceof Step.Drive);
        assertEquals(second, a.preSpinVolleyIndex(second - 1));
        assertEquals(a.step(second - 1).durationSec, v.preSpunSec, EPS);
        assertEquals("no wait before it: the drive moves, so no still time", 0.0, v.stillWaitSec, EPS);
        // the bank volley fires the 4 GARDEN POLLEN (the wedges funnel the corner one in)
        int shots = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
        double expected = AIM_AFTER + Math.max(0.0, (SPIN_UP - AIM_AFTER) - v.preSpunSec) + GATE.gateWaitSeconds(v.preSpunSec)
                + shots * PER_SHOT;
        assertEquals(expected, v.durationSec, EPS);
        assertTrue("never less than the aim time plus the shots", v.durationSec >= AIM_AFTER + shots * PER_SHOT - EPS);
        assertTrue("never more than from a stop", v.durationSec <= SPIN_UP + shots * PER_SHOT + EPS);
    }

    /**
     * Situation: the gate may open while the robot waits still for the tip (user, 2026-12-09). Expected: a volley right after a
     * wait at its pose counts that wait as still time, and the gate wait is then shorter than with no wait (at least 0); the on-time
     * plan of a route with no wait (0 s) gets nothing extra; a volley that first drives to its pose, or whose pose is aimed so far off
     * that the camera turns the robot after the wait (that closes the gate), gets no credit. Route 2, M&Ms and M^2 get it.
     */
    @Test
    public void onlyARealStillWaitAtThePoseHidesTheGateOpening() {
        assertEquals("no wait: the same as before", GATE.gateWaitSeconds(5.0), GATE.gateWaitSeconds(5.0, 0.0), EPS);
        assertTrue(GATE.gateWaitSeconds(5.0) > 0.0);
        assertEquals("a long still wait hides it all", 0.0, GATE.gateWaitSeconds(5.0, 1.0), EPS);
        assertEquals("a short one hides that much", Math.max(0.0, GATE.gateWaitSeconds(5.0) - 0.05), GATE.gateWaitSeconds(5.0, 0.05), EPS);
        for (AutoRoute r : RouteCatalog.all()) {
            RouteAnalysis a = r.analyze();
            for (int i = 0; i < a.steps().size(); i++) {
                RouteAnalysis.StepInfo v = a.step(i);
                if (!(v.step instanceof Step.Shoot) || v.skipped) {
                    assertEquals(r.id() + " step " + (i + 1), 0.0, v.stillWaitSec, EPS);
                    assertFalse(r.id() + " step " + (i + 1), v.cameraTurnsAfterWait);
                    continue;
                }
                double waits = 0.0;
                for (int k = i - 1; k >= 0 && a.step(k).step instanceof Step.WaitForTip; k--) {
                    waits += a.step(k).durationSec;
                }
                boolean turns = a.timing().cameraTurnsAt(Math.toDegrees(RouteShotGeometry.aimError(v.shootPose, a.field().cell(v.targetSide))));
                // the runner keeps the gate closed in the wait before a volley the camera turns for (it would only close again)
                assertEquals(r.id() + " step " + (i + 1) + ": camera turn", turns, v.cameraTurnsAfterWait);
                boolean spunHere = v.approach == null && i > 0 && a.preSpinVolleyIndex(i - 1) == i && !turns;
                double expected = spunHere ? waits + v.confirmWaitSec : 0.0;
                assertEquals(r.id() + " step " + (i + 1), expected, v.stillWaitSec, EPS);
            }
        }
        for (String id : new String[] {FlowerRoutes.PARTNER_FLOWER_PARK, PartnerTeamRoutes.M_AND_MS, PartnerTeamRoutes.M2}) {
            RouteAnalysis a = plan(id);
            RouteAnalysis.StepInfo v = a.step(first(a, Step.Shoot.class, 0));
            assertEquals(id, a.step(v.index - 1).durationSec, v.stillWaitSec, EPS);
            assertTrue(id, v.stillWaitSec > 0.0);
            assertEquals(id, AIM_AFTER + GATE.gateWaitSeconds(v.preSpunSec, v.stillWaitSec) + ((Step.Shoot) v.step).count() * PER_SHOT,
                    v.durationSec, EPS);
        }
        TimingModel.Params p = new TimingModel.Params();
        p.aimedWithoutTurnDeg = 2.0;
        TimingModel m = new TimingModel(p);
        assertFalse(m.cameraTurnsAt(0.0));
        assertFalse(m.cameraTurnsAt(2.0));
        assertTrue(m.cameraTurnsAt(2.01));
        assertTrue("NaN: assume a turn", m.cameraTurnsAt(Double.NaN));
    }
}
