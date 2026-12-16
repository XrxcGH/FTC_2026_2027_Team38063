package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;

/**
 * THE GATE DURING THE TIP WAIT on the simulated robot (user, 2026-12-09: "Open during tip wait"). While the robot waits still for
 * the tip with the flywheel pre-spinning, the gate arm may already open; the volley after the wait goes on with it. The rules that
 * stay: open only while the robot stands still, the feeder only once the gate is fully open and the flywheel at speed, closed when
 * no volley follows.
 */
public class GateTipWaitSimTest {
    /** Routes whose shooting pose after the wait is not aimed at the cell (the camera turns the robot): 3 and 5 (WATER BEARS). */
    private static final String[] TURNED = {PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK, PartnerTeamRoutes.WATER_BEARS};
    /** Routes whose shooting pose after the wait is aimed at the cell (the camera does not turn the robot): 2, 6 (M&Ms) and 7 (M^2). */
    private static final String[] AIMED = {"partner_shoot_flower_park", PartnerTeamRoutes.M_AND_MS, PartnerTeamRoutes.M2};
    private static final double OPEN_SEC = BioBuzzConstants.Gate.OPEN_SEC;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /**
     * One loop: route time (s), phase, gate and feeder commands, flywheel command and the speed measured before the loop (tps), what
     * the runner measured (speed in/s, turn rate deg/s, odometry fault) and the drive command.
     */
    private static final class Loop {
        final double t;
        final RouteExecutor.Phase phase;
        final boolean gate;
        final boolean feeder;
        final double cmdTps;
        final double measuredTps;
        final double speedInS;
        final double turnDegS;
        final boolean fault;
        final DriveCommand drive;

        Loop(double t, RouteExecutor.Phase phase, boolean gate, boolean feeder, double cmdTps, double measuredTps,
             RouteExecutor.Inputs in, DriveCommand drive) {
            this.t = t;
            this.phase = phase;
            this.gate = gate;
            this.feeder = feeder;
            this.cmdTps = cmdTps;
            this.measuredTps = measuredTps;
            this.speedInS = in.speedInS;
            this.turnDegS = Math.toDegrees(Math.abs(in.omegaRadS));
            this.fault = in.odometryFault != null && !in.odometryFault.isEmpty();
            this.drive = drive;
        }

        /** True if the drive is told to move this loop: a path, or robot power that is not zero. */
        boolean driveMoves() {
            if (drive == null) {
                return false;
            }
            switch (drive.kind) {
                case LEG:
                case WAYPOINTS:
                    return true;
                case ROBOT:
                    return drive.forward != 0.0 || drive.strafe != 0.0 || drive.turn != 0.0;
                default:
                    return false;
            }
        }
    }

    private static Loop tick(RouteWorld w, List<Loop> loops) {
        double measured = w.flyV;
        w.tick();
        RouteExecutor.Outputs o = w.lastOut;
        Loop l = new Loop(w.t, o.status.phase, o.gateOpen, o.feederOn, o.flywheelTps, measured, w.lastIn, o.drive);
        loops.add(l);
        return l;
    }

    private static List<Loop> run(RouteWorld w, double maxSec) {
        List<Loop> loops = new ArrayList<Loop>();
        while (w.t < maxSec && !w.executor.finished()) {
            tick(w, loops);
        }
        return loops;
    }

    private static RouteWorld world(String id, Alliance al, double tipAt) {
        AutoRoute r = RouteCatalog.byId(id).forAlliance(al);
        RouteWorld w = new RouteWorld(r.analyze());
        w.partnerTipAt = tipAt;
        return w;
    }

    /** The partner tips on time. */
    private static RouteWorld onTime(String id, Alliance al) {
        return world(id, al, RouteCatalog.byId(id).forAlliance(al).partnerTipSec());
    }

    private static int volleySize(RouteWorld w) {
        int n = 0;
        for (RouteAnalysis.StepInfo info : w.plan.steps()) {
            if (info.step instanceof Step.Shoot) {
                n += info.pollenBefore - info.pollenAfter;
            }
        }
        return n;
    }

    private static int firstFeed(List<Loop> loops) {
        for (int i = 0; i < loops.size(); i++) {
            if (loops.get(i).feeder) {
                return i;
            }
        }
        return -1;
    }

    /**
     * Every loop with the feeder on: the gate has been open (one open run) for at least OPEN_SEC, and the first POLLEN is fed only
     * with the flywheel at speed. Also: the gate is never open while the robot drives a leg (DRIVING, TURNING, PARKING), and in
     * every phase, while it is open before its first POLLEN, the runner measured the robot still (Gate.STILL_*, capped at
     * AutoShoot.SHOT_MAX_*) and did not tell it to move (no path, no robot power). Loops with an odometry fault are left out of
     * that check: there the old at-speed rule applies.
     */
    private static void assertSafe(String what, List<Loop> loops) {
        double maxSpeed = Math.min(BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_SPEED_IN_S);
        double maxTurn = Math.min(BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_OMEGA_DEG_S);
        double openSince = Double.NaN;
        boolean firstFed = false;
        boolean fedThisOpening = false;   // a POLLEN went through since the gate opened: then it may stay open (speed dips, re-aim)
        for (Loop l : loops) {
            if (!l.gate) {
                openSince = Double.NaN;
                fedThisOpening = false;
            } else if (Double.isNaN(openSince)) {
                openSince = l.t;
            }
            if (l.gate && !fedThisOpening && !l.fault) {
                String at = " at " + l.t + " (" + l.phase + ")";
                assertTrue(what + ": gate open while moving " + l.speedInS + " in/s" + at, l.speedInS <= maxSpeed + 1e-9);
                assertTrue(what + ": gate open while turning " + l.turnDegS + " deg/s" + at, l.turnDegS <= maxTurn + 1e-9);
                assertFalse(what + ": gate open while the drive is told to move" + at, l.driveMoves());
            }
            fedThisOpening |= l.gate && l.feeder;
            if (l.feeder) {
                assertTrue(what + ": feeder with the gate closed at " + l.t, l.gate);
                assertTrue(what + ": feeder before the gate is fully open at " + l.t + " (open since " + openSince + ")",
                        l.t - openSince >= OPEN_SEC - 1e-9);
                if (!firstFed) {
                    firstFed = true;
                    double low = l.cmdTps * (1.0 - BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC) - BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS;
                    assertTrue(what + ": first POLLEN below speed: " + l.measuredTps + " of " + l.cmdTps, l.measuredTps >= low);
                }
            }
            boolean driving = l.phase == RouteExecutor.Phase.DRIVING || l.phase == RouteExecutor.Phase.TURNING
                    || l.phase == RouteExecutor.Phase.PARKING;
            assertFalse(what + ": gate open while driving at " + l.t + " (" + l.phase + ")", driving && l.gate);
        }
    }

    /**
     * Situation: routes 2, 6 (M&Ms) and 7 (M^2), the partner tips on time, both alliances: the robot waits still at its
     * shooting pose (aimed at the cell) with the flywheel pre-spinning. Expected: the gate opens during the wait; once open it stays
     * open into the volley (no close and reopen) until the first POLLEN; the feeder runs only once it is fully open and the flywheel at
     * speed; it is closed after the volley; the planned POLLEN are all fired.
     */
    @Test
    public void theGateOpensInAStillTipWaitAndStaysOpenIntoTheVolley() {
        for (String id : AIMED) {
            for (Alliance al : Alliance.values()) {
                assertOpensInTheWaitAndStaysOpen(id + " " + al, onTime(id, al));
            }
        }
    }

    private static void assertOpensInTheWaitAndStaysOpen(String what, RouteWorld w) {
        {
            List<Loop> loops = run(w, 30.0);
            assertSafe(what, loops);
            int feed = firstFeed(loops);
            assertTrue(what + ": the volley fed", feed >= 0);
            int opened = -1;
            for (int i = 0; i < feed; i++) {
                if (loops.get(i).gate && opened < 0) {
                    opened = i;
                }
            }
            assertTrue(what + ": the gate opened before the first POLLEN", opened >= 0);
            assertEquals(what + ": it opened during the tip wait", RouteExecutor.Phase.WAITING_FOR_TIP, loops.get(opened).phase);
            // The plan counts the opening as hidden in the wait plus the ALIGN settle: it must be fully open by then.
            int waitEnd = opened;
            while (waitEnd < loops.size() && (loops.get(waitEnd).phase == RouteExecutor.Phase.WAITING_FOR_TIP
                    || loops.get(waitEnd).phase == RouteExecutor.Phase.CONFIRMING_TIP)) {
                waitEnd++;
            }
            assertTrue(what + ": the wait ended", waitEnd < loops.size());
            double fullyOpen = loops.get(opened).t + OPEN_SEC;
            double creditEnd = loops.get(waitEnd).t + AutoAimSettings.AutoShoot.ALIGN_SETTLE_SEC;
            assertTrue(what + ": gate fully open at " + fullyOpen + " s, too late for the plan's credit (" + creditEnd + " s)",
                    fullyOpen <= creditEnd + 1e-9);
            for (int i = opened; i <= feed; i++) {
                assertTrue(what + ": closed again at " + loops.get(i).t + " (" + loops.get(i).phase + ")", loops.get(i).gate);
            }
            assertEquals(what, volleySize(w), w.shotsFired);
            assertFalse(what + ": closed at the end", w.lastOut.gateOpen);
            int lastFeeder = -1;
            for (int i = 0; i < loops.size(); i++) {
                if (loops.get(i).feeder) {
                    lastFeeder = i;
                }
            }
            boolean closedAfter = false;
            for (int i = lastFeeder + 1; i < loops.size(); i++) {
                if (loops.get(i).phase != RouteExecutor.Phase.SHOOTING) {
                    assertFalse(what + ": open after the volley at " + loops.get(i).t, loops.get(i).gate);
                    closedAfter = true;
                }
            }
            assertTrue(what, closedAfter);
        }
    }

    /**
     * Situation: routes 3 and 5 (WATER BEARS), whose shooting pose after the wait is not aimed at the cell (both alliances): the plan
     * knows the camera turns the robot after the wait. Expected: the gate stays closed in the tip wait and the camera wait (it would
     * only close again for the turn); it opens in the aim once the robot stood still, the feeder waits until it is fully open; all the
     * planned POLLEN fired. The plan gives these routes no credit for the wait.
     */
    @Test
    public void aPlannedCameraTurnAfterTheWaitKeepsTheGateClosedInTheWait() {
        for (String id : TURNED) {
            for (Alliance al : Alliance.values()) {
                RouteWorld w = onTime(id, al);
                RouteAnalysis.StepInfo shoot = null;
                for (RouteAnalysis.StepInfo info : w.plan.steps()) {
                    if (info.step instanceof Step.Shoot && shoot == null) {
                        shoot = info;
                    }
                }
                String what = id + " " + al;
                assertTrue(what + ": the plan knows the camera turns", shoot.cameraTurnsAfterWait);
                assertEquals(what + ": no credit in the plan", 0.0, shoot.stillWaitSec, 1e-9);
                List<Loop> loops = run(w, 30.0);
                assertSafe(what, loops);
                int feed = firstFeed(loops);
                assertTrue(what + ": the volley fed", feed >= 0);
                boolean waited = false;
                for (int i = 0; i < feed; i++) {
                    Loop l = loops.get(i);
                    boolean waiting = l.phase == RouteExecutor.Phase.WAITING_FOR_TIP || l.phase == RouteExecutor.Phase.CONFIRMING_TIP;
                    waited |= waiting;
                    assertFalse(what + ": open in the wait at " + l.t, waiting && l.gate);
                }
                assertTrue(what + ": the robot waited for the tip", waited);
                assertEquals(what + ": opened in the aim", RouteExecutor.Phase.SHOOTING, loops.get(feed).phase);
                assertEquals(what, volleySize(w), w.shotsFired);
            }
        }
    }

    /**
     * Situation: M^2: the gate is open in the tip wait and the robot is bumped (8 in/s for one loop). Expected: it closes that loop
     * and opens again only after the robot stood still again for Gate.STILL_SEC (the opening starts over); the volley still fires all
     * and never feeds before the gate is fully open.
     */
    @Test
    public void aMoveDuringTheWaitClosesTheGateAndTheOpeningStartsOver() {
        RouteWorld w = onTime(PartnerTeamRoutes.M2, Alliance.RED);
        List<Loop> loops = new ArrayList<Loop>();
        Loop l = null;
        while (w.t < 30.0 && (l == null || !(l.gate && l.phase == RouteExecutor.Phase.WAITING_FOR_TIP))) {
            l = tick(w, loops);
        }
        assertTrue("open in the wait", l.gate && l.phase == RouteExecutor.Phase.WAITING_FOR_TIP);
        w.vx = 8.0;                       // bumped: the runner measures 8 in/s this loop
        Loop bumped = tick(w, loops);
        assertEquals(RouteExecutor.Phase.WAITING_FOR_TIP, bumped.phase);
        assertFalse("moving: closed", bumped.gate);
        double bumpAt = bumped.t;
        while (w.t < 30.0 && !w.executor.finished()) {
            tick(w, loops);
        }
        assertSafe("bumped", loops);
        double reopened = Double.NaN;
        for (Loop k : loops) {
            if (k.t > bumpAt && k.gate) {
                reopened = k.t;
                break;
            }
        }
        assertTrue("opened again", !Double.isNaN(reopened));
        assertTrue("only after the still time again: " + (reopened - bumpAt), reopened - bumpAt >= BioBuzzConstants.Gate.STILL_SEC - 1e-9);
        assertEquals(volleySize(w), w.shotsFired);
    }

    /**
     * Situation: route 2 (aimed at the cell), the partner never tips: the robot waits with the flywheel pre-spinning, then gives
     * up. Expected: the gate opens in the still wait, closes on the loop the wait gives up, and stays closed for the rest of the
     * route (no volley); nothing is fed.
     */
    @Test
    public void aGiveUpWithoutAShotClosesTheGate() {
        RouteWorld w = world(AIMED[0], Alliance.BLUE, Double.POSITIVE_INFINITY);
        List<Loop> loops = run(w, 30.0);
        assertSafe("no tip", loops);
        boolean openInWait = false;
        int lastWait = -1;
        for (int i = 0; i < loops.size(); i++) {
            Loop l = loops.get(i);
            openInWait |= l.phase == RouteExecutor.Phase.WAITING_FOR_TIP && l.gate;
            if (l.phase == RouteExecutor.Phase.WAITING_FOR_TIP) {
                lastWait = i;
            }
            assertFalse("nothing fed", l.feeder);
        }
        assertTrue("it opened while the robot waited still", openInWait);
        assertTrue(w.executor.tipNeverConfirmed());
        for (int i = lastWait + 1; i < loops.size(); i++) {
            assertFalse("closed after the give-up at " + loops.get(i).t, loops.get(i).gate);
        }
        assertEquals(0, w.shotsFired);
    }

    /**
     * Situation: the Pinpoint reports a bad read every other loop (not enough in a row to stop the run). Expected: its speeds cannot
     * be trusted, so the gate never opens in the wait (and never in the aim); the volley still fires, the gate opening only in FEED once
     * at speed (the old rule), and the feeder waits until it is fully open.
     */
    @Test
    public void anOdometryFaultKeepsTheGateClosedInTheWait() {
        assertTrue("the test needs 2 bad loops in a row to be allowed", RouteExecutor.Config.fromConstants().odometryFaultLoops > 1);
        RouteWorld w = onTime(PartnerTeamRoutes.M2, Alliance.RED);
        w.badReadEvery = 2;
        List<Loop> loops = run(w, 30.0);
        assertSafe("bad reads", loops);
        for (Loop l : loops) {
            assertFalse("open in the wait at " + l.t, l.phase == RouteExecutor.Phase.WAITING_FOR_TIP && l.gate);
        }
        assertFalse("not stopped by the bad reads: " + w.executor.stoppedBy(), w.executor.stoppedBy().contains("odometry"));
        assertTrue("the volley still fired", w.shotsFired > 0);
    }

    /**
     * Situation: M^2: the gate is open in the tip wait, then the runner gets no speed reading (NaN) for 10 loops while the Pinpoint
     * still says READY. Expected: the gate closes on the first such loop and stays closed while the speed is unknown; once the speed
     * is back it opens again only after Gate.STILL_SEC still; the volley still fires all, safely.
     */
    @Test
    public void noSpeedReadingInTheWaitClosesTheGate() {
        RouteWorld w = onTime(PartnerTeamRoutes.M2, Alliance.RED);
        List<Loop> loops = new ArrayList<Loop>();
        Loop l = null;
        while (w.t < 30.0 && (l == null || !(l.gate && l.phase == RouteExecutor.Phase.WAITING_FOR_TIP))) {
            l = tick(w, loops);
        }
        assertTrue("open in the wait", l.gate && l.phase == RouteExecutor.Phase.WAITING_FOR_TIP);
        w.speedUnknown = true;
        for (int i = 0; i < 10; i++) {
            Loop k = tick(w, loops);
            assertEquals(RouteExecutor.Phase.WAITING_FOR_TIP, k.phase);
            assertFalse("no speed: closed at " + k.t, k.gate);
        }
        w.speedUnknown = false;
        double backAt = w.t;
        while (w.t < 30.0 && !w.executor.finished()) {
            tick(w, loops);
        }
        assertSafe("no speed", loops);
        for (Loop k : loops) {
            if (k.t > backAt && k.gate) {
                assertTrue("only after the still time again: " + (k.t - backAt), k.t - backAt >= BioBuzzConstants.Gate.STILL_SEC - 1e-9);
                break;
            }
        }
        assertEquals(volleySize(w), w.shotsFired);
    }
}
