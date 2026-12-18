package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * The swap switch for AUTO (Positioning.POSE_FILTER): CURRENT resets the odometry at a shooting stop to the camera average (as
 * before); KINETIC resets it to Kinetic's filter at the same stop. Either way the comparison lines go to the hub log.
 */
public class KineticResetSimTest {
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    private static RouteWorld run(Alliance a, boolean kinetic, StringBuilder lines) {
        AutoRoute r = RouteCatalog.byId("self_flower_collect_park").forAlliance(a);
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.kineticResets = kinetic;
        RouteWorld w = new RouteWorld(r.analyze(), cfg);
        w.executor.useShadow(org.firstinspires.ftc.teamcode.dashboard.KineticFusedPose.shadow(w.plan.field().model()));
        w.realOdometryReset = true;
        w.cameraBiasY = -1.0;
        w.partnerTipAt = r.partnerTipSec();
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            for (String line : w.executor.poseCompareLines()) {
                lines.append(line).append('\n');
            }
        }
        return w;
    }

    /** Situation: no shadow given (tests, a failed start). Expected: no PoseCmp lines, and KINETIC falls back to the camera. */
    @Test
    public void withoutAShadowTheCameraResets() {
        AutoRoute r = RouteCatalog.byId("self_flower_collect_park").forAlliance(Alliance.RED);
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.kineticResets = true;
        RouteWorld w = new RouteWorld(r.analyze(), cfg);
        w.realOdometryReset = true;
        w.cameraBiasY = -1.0;
        w.partnerTipAt = r.partnerTipSec();
        boolean byTags = false;
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            assertTrue(w.executor.poseCompareLines().isEmpty());
        }
        for (RouteExecutor.Event e : w.executor.events()) {
            byTags |= e.text.startsWith("odometry reset by the AprilTags");
        }
        assertTrue("finished", w.executor.finished());
        assertTrue("reset by the camera", byTags);
    }

    /** Situation: the shipped switch. Expected: CURRENT until the hub logs show Kinetic is better. */
    @Test
    public void theShippedFilterIsOurs() {
        assertTrue(AutoAimSettings.Positioning.POSE_FILTER == AutoAimSettings.Positioning.PoseFilter.CURRENT);
        assertFalse(RouteExecutor.Config.fromConstants().kineticResets);
    }

    /**
     * Situation: route 1, both alliances, the camera 1 in off; once CURRENT, once KINETIC.
     * Expected: both finish; CURRENT resets by the AprilTags, KINETIC by the Kinetic filter (never both); RESET and FIX lines are
     * written for the comparison either way.
     */
    @Test
    public void eachSwitchResetsWithItsOwnFilter() {
        for (Alliance a : Alliance.values()) {
            for (boolean kinetic : new boolean[] {false, true}) {
                StringBuilder lines = new StringBuilder();
                RouteWorld w = run(a, kinetic, lines);
                String what = a + (kinetic ? " KINETIC" : " CURRENT");
                assertTrue(what + ": finished", w.executor.finished());
                boolean byTags = false;
                boolean byKinetic = false;
                for (RouteExecutor.Event e : w.executor.events()) {
                    byTags |= e.text.startsWith("odometry reset by the AprilTags");
                    byKinetic |= e.text.startsWith("odometry reset by the Kinetic filter");
                }
                assertTrue(what + ": reset by its own filter: " + w.executor.events(), kinetic ? byKinetic : byTags);
                assertFalse(what + ": never by the other one", kinetic ? byTags : byKinetic);
                String log = lines.toString();
                assertTrue(what + ": RESET line", log.contains("RESET where=auto filter=" + (kinetic ? "KINETIC" : "CURRENT")));
                assertTrue(what + ": FIX lines", log.contains("FIX tags="));
                assertTrue(what + ": START line", log.contains("START auto start"));
            }
        }
    }
}
