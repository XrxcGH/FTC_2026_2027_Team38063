package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Locale;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerCollectPlan;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * The FLOWER seating ends 1.0 to 1.5 in off the collect spot after the shovel already started out (it starts within 1.5 in, the
 * collect needs 1 in). Audit 2026-12-17: the collect was skipped but the shovel stayed out into the next DRIVE.
 */
public class FlowerSeatOffSpotSimTest {
    /** The seating ends this far (in) past the spot, toward the FLOWER plate: between the 1.0 in limit and the 1.5 in early shovel-out. */
    private static final double OFF_IN = 1.3;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /**
     * Situation: route 1, both alliances, the side FLOWER collect (step 4). The moment the shovel starts out in the seating, the robot is
     * put 1.3 in past the spot toward the plate and cannot move (stuck), so the seating times out there.
     * Expected: one PROBLEM line that says the robot backs out and the shovel stows; the shovel is out only while the collect step backs
     * straight out (never in the next DRIVE); it stows once the front is CLEAR_BEFORE_STOW_IN from the plate; no POLLEN counted or taken.
     */
    @Test
    public void anEarlyShovelBacksOutAndStowsWhenTheSeatEndsOffTheSpot() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RouteCatalog.byId("self_flower_collect_park").forAlliance(a);
            RouteAnalysis plan = r.analyze();
            RouteWorld w = new RouteWorld(plan);
            int k = 3;                                       // step 4: the side FLOWER collect
            FlowerCollectPlan c = plan.step(k).collect;
            assertTrue(c != null);
            // the runner's spot (no trim shipped) moved OFF_IN toward the plate
            Pose2 spot = FlowerCollect.onLine(plan.field(), c.flower, c.spot, 0.0);
            Pose2 off = new Pose2(spot.x + OFF_IN * Math.cos(spot.heading), spot.y + OFF_IN * Math.sin(spot.heading), spot.heading);
            boolean placed = false;
            int failsBefore = 0;
            int failAt = -1;
            double failSec = Double.NaN;
            boolean stowedClear = false;
            String what = a.toString();
            while (w.t < GameRules.AUTO_DURATION_SEC && !w.executor.finished()) {
                w.tick();
                if (!placed && w.executor.stepIndex() == k && w.lastOut.shovelOut) {
                    // the early shovel-out began: the seating will end here, 1.3 in off
                    placed = true;
                    failsBefore = w.executor.failures().size();
                    w.x = off.x;
                    w.y = off.y;
                    w.heading = off.heading;
                    w.vx = 0.0;
                    w.vy = 0.0;
                    w.omega = 0.0;
                    w.frozen = true;
                    continue;
                }
                if (placed && failAt < 0 && w.executor.failures().size() > failsBefore) {
                    failAt = w.executor.failures().size();
                    failSec = w.t;
                    w.frozen = false;               // free again: it may back out now
                }
                if (failAt >= 0 && w.lastOut.shovelOut) {
                    assertEquals(String.format(Locale.ROOT, "%s t=%.2f: the shovel is out outside the collect step (%s)", what, w.t,
                            w.executor.phase()), k, w.executor.stepIndex());
                }
                if (failAt >= 0 && !stowedClear && !w.lastOut.shovelOut) {
                    stowedClear = true;
                    double gap = FlowerCollect.gapIn(plan.field(), c.flower, w.pose(), BioBuzzConstants.Robot.FRONT_EXTENT_IN,
                            FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN);
                    assertTrue(what + ": stowed only " + gap + " in from the plate", gap >= BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN - 0.5);
                }
                if (failAt >= 0 && w.executor.stepIndex() > k) {
                    break;
                }
            }
            assertTrue(what + ": the shovel never started out early", placed);
            assertTrue(what + ": the seating did not fail", failAt >= 0);
            String problem = w.executor.failures().get(failAt - 1);
            assertTrue(what + ": " + problem, problem.contains("not on the FLOWER collect spot after seating")
                    && problem.contains("backs straight out until clear, then the shovel stows"));
            assertTrue(what + ": the shovel never stowed", stowedClear);
            assertEquals(what + ": POLLEN counted", 0, w.executor.pollenHeld());
            assertEquals(what + ": POLLEN taken", 0, w.takenFromFlowers);
            assertFalse(what + ": failed at " + failSec, Double.isNaN(failSec));
        }
    }
}
