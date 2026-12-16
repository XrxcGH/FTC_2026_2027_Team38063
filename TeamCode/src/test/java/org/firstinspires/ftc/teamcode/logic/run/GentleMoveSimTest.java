package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;
import org.firstinspires.ftc.teamcode.logic.routes.LegStop;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * POLLEN STAY AT THE INTAKE SIDE (user, 2026-12-05: on routes 13-24 the moves next to the FLOWER threw the POLLEN up into the
 * flywheel while it spun up). Routes 13-16 back off the rear wall with POLLEN (the stop of that move pushes them back); on 13-24
 * the legs up the corridor and to the shooting pose start front first (the start pushes them back). Every route, both
 * alliances, on the test robot: while it holds POLLEN, inside one move, the push toward the
 * robot's FRONT (the speed change along the path, robot frame, over 0.1 s) stays under the gentle limits: speeding up under
 * Auto.GENTLE_START_IN_PER_SEC2, slowing down under Auto.GENTLE_STOP_IN_PER_SEC2. Short moves too. A gentle stop has arrived
 * only below Run.ARRIVE_SPEED_GENTLE_IN_S. Not checked: a leg marked quick stop (it must clear a partner's way in time), the
 * volley's own step to a spot (a polyline from the shot solver, handed to the camera while still moving) and the FLOWER collect's
 * robot-power moves (the seating, the drive in, and the back-out with the 4 collected POLLEN held). The first tick of each move is skipped: the sim jumps the robot onto the path start there. So is a
 * gentle stop at or below its creep speed: that is Pedro's end brake, a tiny push.
 */
public class GentleMoveSimTest {
    /** Ticks in one window (0.1 s). */
    private static final int W = 5;
    /** A move this short (in) or less counts as a short move. */
    private static final double SHORT_IN = 12.0;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    @Test
    public void thePushTowardTheFrontStaysGentleWhilePollenAreHeld() {
        double start = Math.min(BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2, BioBuzzConstants.Auto.GENTLE_START_IN_PER_SEC2);
        double stop = Math.min(BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2, BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2);
        double arrive = AutoPlanning.Run.ARRIVE_SPEED_GENTLE_IN_S;
        List<String> bad = new ArrayList<String>();
        StringBuilder report = new StringBuilder();
        int shortMoves = 0;
        int gentleStops = 0;
        for (AutoRoute base : RouteCatalog.all()) {
            for (Alliance al : Alliance.values()) {
                AutoRoute r = base.forAlliance(al);
                RouteWorld w = new RouteWorld(r.analyze());
                w.partnerTipAt = r.partnerTipSec();
                Object[] key = new Object[W + 1];
                double[] speed = new double[W + 1];
                double worstUp = 0.0;
                double worstDown = 0.0;
                Object lastMove = null;
                LegMotion lastMotion = null;
                boolean lastShooting = false;
                double lastSpeed = 0.0;
                int k = 0;
                while (w.t < GameRules.AUTO_DURATION_SEC + 1.0 && !w.executor.finished()) {
                    w.tick();
                    DriveCommand c = w.lastOut.drive;
                    Object move = c.kind == DriveCommand.Kind.LEG ? c.leg : c.kind == DriveCommand.Kind.WAYPOINTS ? c.waypoints : null;
                    // a leg marked quick stop must clear a partner's way in time (M^2, its last POLLEN kept for TELEOP)
                    boolean quick = c.kind == DriveCommand.Kind.LEG && c.leg.stop() == LegStop.QUICK;
                    double v = Math.hypot(w.vx, w.vy);
                    // a gentle stop ends slowly: the speed when the move is handed on
                    if (move != lastMove && lastMotion != null && lastMotion.gentleStop && w.balls > 0 && !lastShooting) {
                        gentleStops++;
                        if (lastSpeed > arrive + 0.5) {
                            bad.add(String.format(Locale.ROOT, "%s %s: a gentle stop handed on at %.1f in/s (t %.2f)", r.id(), al, lastSpeed, w.t));
                        }
                    }
                    if (move != lastMove && c.kind == DriveCommand.Kind.LEG && c.leg.length() <= SHORT_IN && w.balls > 0) {
                        shortMoves++;
                    }
                    // the sim puts the robot onto the path start on a move's first tick (a jump, not a push): skip that tick
                    boolean firstTick = move != lastMove;
                    lastMove = move;
                    lastShooting = w.lastOut.status.phase == RouteExecutor.Phase.SHOOTING;
                    lastMotion = move == null ? null : c.motion;
                    lastSpeed = v;
                    int i = k % (W + 1);
                    key[i] = w.balls > 0 && !quick && w.lastOut.status.phase != RouteExecutor.Phase.SHOOTING && !firstTick ? move : null;
                    speed[i] = v;
                    k++;
                    if (k <= W || key[i] == null) {
                        continue;
                    }
                    boolean sameMove = true;
                    for (Object o : key) {
                        sameMove &= o == key[i];
                    }
                    // at or below the creep speed of a gentle stop: Pedro's end brake (a tiny push), not checked
                    boolean endBrake = c.motion != null && c.motion.gentleStop && v <= LegMotion.STOP_FLOOR_IN_S + 0.5;
                    if (!sameMove || v < 1e-6 || endBrake) {
                        continue;
                    }
                    int j = k % (W + 1);
                    double change = (speed[i] - speed[j]) / (W * RouteWorld.DT);
                    // + = toward the front: speeding up front first, or slowing down while backing
                    double front = change * Math.cos(Math.atan2(w.vy, w.vx) - w.heading);
                    if (front <= 0.0) {
                        continue;
                    }
                    String where = String.format(Locale.ROOT, "%s %s step %d %s t %.2f", r.id(), al, w.executor.stepIndex() + 1, w.lastOut.status.phase, w.t);
                    if (change > 0.0) {
                        worstUp = Math.max(worstUp, front);
                        if (front > start * 1.1 + 1.0) {
                            bad.add(String.format(Locale.ROOT, "%s: speeds up front first at %.0f in/s^2 (limit %.0f)", where, front, start));
                        }
                    } else {
                        worstDown = Math.max(worstDown, front);
                        if (front > stop * 1.1 + 1.0) {
                            bad.add(String.format(Locale.ROOT, "%s: stops a backing move at %.0f in/s^2 (limit %.0f)", where, front, stop));
                        }
                    }
                }
                report.append(String.format(Locale.ROOT, "%s %s: start push %.0f, stop push %.0f in/s^2%n", r.id(), al, worstUp, worstDown));
            }
        }
        System.out.print(report);
        assertTrue("some short moves with POLLEN are checked", shortMoves > 0);
        assertTrue("some gentle stops with POLLEN are checked", gentleStops > 0);
        assertTrue(String.join("\n", bad.subList(0, Math.min(bad.size(), 40))), bad.isEmpty());
    }
}
