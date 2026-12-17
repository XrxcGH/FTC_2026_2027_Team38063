package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/**
 * Route 5 (WAIT, SHOOT 4, GARDEN, SHOOT 4, PARK) with no tip seen, on the simulated robot (realistic drive), RED and BLUE. No tip: it
 * skips the GARDEN and shoots its 4 pre-loads into the cell UP from the start, then parks. Dead camera, or that cell seen DOWN: no
 * shot (G417), it still parks. An early tip still runs the full plan.
 */
public class GardenNoTipSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    private static AutoRoute route(Alliance a) {
        return RouteCatalog.byId(PartnerTipRoutes.B6_GARDEN_TIP_PARK).forAlliance(a);
    }

    /** The cell UP at the start: AUDIENCE for RED, REAR for BLUE (the field turned half a turn). */
    private static Side startUp(Alliance a) {
        return a == Alliance.RED ? Side.AUDIENCE : Side.REAR;
    }

    /** Runs route 5 with the partner tip at {@code tipSec} (infinity = never). Checks what every run needs: finished, parked in time, no foul. */
    private static RouteWorld run(AutoRoute r, double tipSec, boolean cameraAlive, String what) {
        RouteWorld w = new RouteWorld(r.analyze());
        w.realisticDrive = true;
        w.partnerTipAt = tipSec;
        w.cameraAlive = cameraAlive;
        w.runUntilFinished(LIMIT + 1.0);
        checkEnd(w, what);
        return w;
    }

    /** Checks what every run needs: finished, parked in time, no foul. */
    private static void checkEnd(RouteWorld w, String what) {
        assertTrue(what + ": finished at " + w.t + " s: " + w.lastOut.status.line(), w.executor.finished());
        assertTrue(what + ": inside the AUTO limit, ended at " + w.t, w.t <= LIMIT + 2 * RouteWorld.DT);
        assertEquals(what + ": no clip of a wall, the HIVE or a FLOWER plate; first " + w.firstClip, 0, w.clipTicks);
        assertTrue(what + ": never more than 4 POLLEN held (G407)", w.maxHeld <= GameRules.POLLEN_CAPACITY);
        assertEquals(what + ": no POLLEN into a cell that faces down (G417)", 0, w.shotsAtDownCell);
        assertEquals(what + ": the runner's POLLEN count is the simulation's", w.balls, w.executor.pollenHeld());
        Pose2 p = w.pose();
        Footprint f = Footprint.of(p);
        assertNotNull(what + ": PARKED in the LOADING ZONE at " + p, f.clippedBounds(w.plan.field().ownLoadingZone()));
        Rect b = f.bounds();
        double m = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN - 0.5;      // half an inch for the simulated follower's stopping error
        double s = w.field.size();
        assertTrue(what + ": off every wall (LEAVE) at " + p, b.minX >= m && b.minY >= m && b.maxX <= s - m && b.maxY <= s - m);
    }

    private static boolean said(RouteWorld w, String text) {
        for (RouteExecutor.Event e : w.executor.events()) {
            if (e.text.contains(text)) {
                return true;
            }
        }
        return false;
    }

    /** Situation: the partner never tips. Expected: no GARDEN, 4 shots into the start UP cell, parked empty. */
    @Test
    public void noTipSkipsTheGardenAndShootsThePreloadsIntoTheStartUpCell() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = route(a);
            String what = r.id() + "/" + a + ", no tip";
            RouteWorld w = run(r, Double.POSITIVE_INFINITY, true, what);
            assertTrue(what + ": the give-up is recorded", w.executor.tipNeverConfirmed());
            assertEquals(what + ": no GARDEN POLLEN taken", 0, w.takenFromGarden);
            assertEquals(what + ": the 4 pre-loads fired", GameRules.PRELOAD_POLLEN, w.shotTimes.size());
            for (Side s : w.shotSides) {
                assertEquals(what + ": every shot at the start UP cell", startUp(a), s);
            }
            assertEquals(what + ": ends empty", 0, w.balls);
            assertTrue(what + ": the log says it took the no-tip plan", said(w, "no tip seen"));
            double giveUp = ((Step.WaitForTip) w.plan.lateBranchWait().step).giveUpSec();
            assertTrue(what + ": the first shot after the give-up", w.shotTimes.get(0) > giveUp);
        }
    }

    /** Situation: no camera at all (no tip can be seen). Expected: no shot on the start belief (G417), no GARDEN, parked holding 4. */
    @Test
    public void aDeadCameraFiresNothingAndStillParks() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = route(a);
            String what = r.id() + "/" + a + ", dead camera";
            RouteWorld w = run(r, Double.POSITIVE_INFINITY, false, what);
            assertEquals(what + ": no shot", 0, w.shotTimes.size());
            assertEquals(what + ": no GARDEN POLLEN taken", 0, w.takenFromGarden);
            assertEquals(what + ": still holds its 4", GameRules.PRELOAD_POLLEN, w.balls);
            boolean named = false;
            for (String fail : w.executor.failures()) {
                named |= fail.contains("cannot see whether");
            }
            assertTrue(what + ": the reason is shown: " + w.executor.failures(), named);
        }
    }

    /** Situation: the partner tips after our give-up time, so the start UP cell is DOWN when we get there. Expected: no shot, parked. */
    @Test
    public void theStartCellSeenDownFiresNothingAndStillParks() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = route(a);
            double giveUp = ((Step.WaitForTip) r.analyze().lateBranchWait().step).giveUpSec();
            double tip = giveUp + 1.0;
            String what = r.id() + "/" + a + ", tip at " + tip + " s (after the give-up)";
            RouteWorld w = run(r, tip, true, what);
            assertTrue(what + ": the give-up is recorded", w.executor.tipNeverConfirmed());
            assertEquals(what + ": no shot", 0, w.shotTimes.size());
            assertEquals(what + ": no GARDEN POLLEN taken", 0, w.takenFromGarden);
            assertEquals(what + ": still holds its 4", GameRules.PRELOAD_POLLEN, w.balls);
        }
    }

    /**
     * Situation: no tip; the no-tip volley starts, then the partner blocks the tags after 1 or 2 counted shots (no DOWN seen, no tip).
     * Both with the tracker guessing a tip from the lost tags and with it never guessing (it keeps the cell UP, so only the volley's
     * end-by time can stop it). Expected: no more shots while the tags are lost, and the robot still parks in time.
     */
    @Test
    public void tagsLostMidVolleyStillParks() {
        double shippedLostSec = AutoAimSettings.Tags.HIVE_LOST_SEC;
        try {
            for (boolean guess : new boolean[]{true, false}) {
                // 1000 s: the tracker never takes the lost tags for a tip
                AutoAimSettings.Tags.HIVE_LOST_SEC = guess ? shippedLostSec : 1000.0;
                for (Alliance a : Alliance.values()) {
                    for (int lostAfter = 1; lostAfter <= 2; lostAfter++) {
                        AutoRoute r = route(a);
                        String what = r.id() + "/" + a + ", no tip, tags lost after " + lostAfter + " shot(s), tip guess " + guess;
                        RouteWorld w = new RouteWorld(r.analyze());
                        w.realisticDrive = true;
                        while (w.t < LIMIT + 1.0 && !w.executor.finished() && w.shotTimes.size() < lostAfter) {
                            w.tick();
                        }
                        assertEquals(what + ": the volley started", lostAfter, w.shotTimes.size());
                        w.dropoutRate = 1.0;      // every camera frame from now on has no tags
                        w.runUntilFinished(LIMIT + 1.0);
                        checkEnd(w, what);
                        assertEquals(what + ": no shot while the tags are lost", lostAfter, w.shotTimes.size());
                        assertEquals(what + ": no GARDEN POLLEN taken", 0, w.takenFromGarden);
                    }
                }
            }
        } finally {
            AutoAimSettings.Tags.HIVE_LOST_SEC = shippedLostSec;
        }
    }

    /** Situation: the partner tips at the assumed time. Expected: the full plan as before: 8 shots at the rear cell, the GARDEN's 4. */
    @Test
    public void anEarlyTipStillRunsTheFullPlan() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = route(a);
            String what = r.id() + "/" + a + ", tip at " + r.partnerTipSec() + " s";
            RouteWorld w = run(r, r.partnerTipSec(), true, what);
            assertFalse(what + ": the full plan", w.executor.tookLateBranch());
            assertFalse(what + ": a tip was seen", w.executor.tipNeverConfirmed());
            assertEquals(what + ": both volleys", 2 * GameRules.PRELOAD_POLLEN, w.shotTimes.size());
            for (Side s : w.shotSides) {
                assertEquals(what + ": every shot at the cell the partner's tip brought up", startUp(a).opposite(), s);
            }
            assertTrue(what + ": the GARDEN's POLLEN taken", w.takenFromGarden > 0);
            assertFalse(what + ": the no-tip steps never ran", said(w, "no tip seen: the robot follows"));
        }
    }

    /** The plans: full and late unchanged; no tip: GARDEN skipped, the anchor volley runs and tips, parked in time. */
    @Test
    public void theNoTipPlanSkipsTheGardenAndShootsAtTheAnchor() {
        for (Alliance a : Alliance.values()) {
            RouteAnalysis full = route(a).analyze();
            RouteAnalysis g = full.giveUpPlan();
            String what = a + " give-up plan";
            int gardenShots = 0;
            for (RouteAnalysis.StepInfo info : g.steps()) {
                if (info.step instanceof Step.Intake) {
                    assertTrue(what + ": the GARDEN is skipped", info.skipped);
                }
                if (info.step instanceof Step.Shoot && !info.skipped) {
                    gardenShots++;
                    assertEquals(what + ": the volley at the start UP cell", startUp(a), info.targetSide);
                    assertTrue(what + ": it waits for the camera to see the cell UP", info.confirmWaitSec > 0.0);
                }
            }
            assertEquals(what + ": one volley", 1, gardenShots);
            assertEquals(what + ": 28 points (tip, LEAVE, PARK)", 28, g.points());
            assertTrue(what + ": parked", g.park());
            assertTrue(what + ": in the budget", g.totalSeconds() <= RouteAnalysis.timeBudgetSec());
            for (RouteAnalysis.StepInfo info : full.steps()) {
                if (info.step instanceof Step.Shoot && route(a).giveUpOnly(info.index)) {
                    assertTrue(a + " full plan: the no-tip volley is skipped", info.skipped);
                }
            }
        }
    }
}
