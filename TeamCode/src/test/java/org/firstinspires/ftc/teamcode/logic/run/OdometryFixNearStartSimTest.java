package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Locale;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * The AprilTag odometry reset while shooting (user, 2026-12-17): none while the robot is still near its start (the odometry is the
 * exact start pose there), and once it has driven Run.ODOMETRY_FIX_LEAVE_START_IN (12 in) away, every later stop resets as before.
 * The camera here is 1 in off, and a reset moves only the odometry (the robot stays put, then the hold drives it by the error).
 */
public class OdometryFixNearStartSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    private static final String RESET = "odometry reset by the AprilTags";

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /** A world whose camera is 1 in off (field x away from the center line, or y), and whose reset moves only the odometry. */
    private static RouteWorld world(AutoRoute r, double biasX, double biasY, boolean realistic) {
        RouteWorld w = new RouteWorld(r.analyze());
        w.realOdometryReset = true;
        w.cameraBiasX = biasX;
        w.cameraBiasY = biasY;
        w.realisticDrive = realistic;
        w.partnerTipAt = r.partnerTipSec();
        return w;
    }

    /** Field x (in) away from the center line: -1 for RED (left half), +1 for BLUE. */
    private static double awayFromCenter(Alliance a) {
        return a == Alliance.RED ? -1.0 : 1.0;
    }

    /**
     * Situation: M^2 (route 9), both alliances, ideal and realistic drive, the partner tipping on time; the camera puts the robot 1 in
     * AWAY from the center line. Its tip wait is 1.7 in from the start, the right edge 0.5 in from the line.
     * Expected: no reset near the start, so the hold never pushes the robot over the line: on every tick the whole robot stays on our
     * side of the center line (G402). (Before the fix the reset moved the odometry 1 in and the hold drove the robot 0.5 in over.)
     */
    @Test
    public void m2NeverCrossesTheCenterLineWithA1InchCameraError() {
        for (Alliance a : Alliance.values()) {
            for (boolean realistic : new boolean[] {false, true}) {
                AutoRoute r = RouteCatalog.byId(PartnerTeamRoutes.M2).forAlliance(a);
                RouteWorld w = world(r, awayFromCenter(a), 0.0, realistic);
                double worst = Double.NEGATIVE_INFINITY;
                String at = "";
                while (w.t < LIMIT) {
                    w.tick();
                    Rect b = Footprint.of(w.pose()).bounds();
                    double past = w.plan.field().pastCenterLine(a == Alliance.RED ? b.maxX : b.minX);
                    if (past > worst) {
                        worst = past;
                        at = String.format(Locale.ROOT, "t=%.2f s step %d at %s", w.t, w.executor.stepIndex() + 1, w.pose());
                    }
                }
                String what = a + (realistic ? " realistic" : " ideal") + ": deepest " + String.format(Locale.ROOT, "%.2f", worst) + " in at " + at;
                System.out.println("M2 CENTER LINE, camera 1 in off: " + what);
                assertTrue(what + ": over the center line", worst <= 1e-6);    // the start itself is on the line (G304)
                for (RouteExecutor.Event e : w.executor.events()) {
                    assertFalse(what + ": " + e, e.text.startsWith(RESET));
                }
            }
        }
    }

    /**
     * Situation: route 1 (self tip), both alliances, the camera 1 in off along y. The first volley stands at the start, the second at
     * the rear cell after a long drive.
     * Expected: no reset at the first volley (step 2, at the start); the reset at the second volley (step 6) moves the odometry
     * about 1 in (at least 0.5 in), as before the fix.
     */
    @Test
    public void noResetAtTheStartButAtALaterStop() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RouteCatalog.byId("self_flower_collect_park").forAlliance(a);
            RouteWorld w = world(r, 0.0, -1.0, false);
            w.runUntilFinished(LIMIT);
            boolean later = false;
            for (RouteExecutor.Event e : w.executor.events()) {
                if (!e.text.startsWith(RESET)) {
                    continue;
                }
                assertTrue(a + ": a reset near the start: " + e, e.stepNumber > 2);
                later |= e.stepNumber == 6 && movedIn(e.text) >= 0.5;
            }
            assertTrue(a + ": the reset at the second volley (step 6), 1 in: " + w.executor.events(), later);
        }
    }

    /** Inches a reset event says the odometry moved ("... moved 1.1 in (x ..."). */
    private static double movedIn(String text) {
        int i = text.indexOf("moved ");
        return Double.parseDouble(text.substring(i + 6, text.indexOf(" in", i)));
    }

    /** Situation: the shipped number. Expected: 12 in (user, 2026-12-17), and the runner uses it. */
    @Test
    public void theShippedDistance() {
        assertTrue(AutoPlanning.Run.ODOMETRY_FIX_LEAVE_START_IN == 12.0);
        assertTrue(RouteExecutor.Config.fromConstants().odometryFixLeaveStartIn == 12.0);
    }
}
