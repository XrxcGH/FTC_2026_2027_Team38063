package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.HiveFill;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.vision.HiveTracker;

/** The runner's own HIVE count ({@link RouteExecutor#hiveFill}) in a whole simulated AUTO, and what it hands to the TeleOp. */
public class HiveFillRunSimTest {

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /**
     * Situation: team_m2, RED and BLUE, on plan (realistic drive, the partner tips when planned). The partner's tip is seen, the
     * robot fires 2 POLLEN into the new UP cell, then the tracker guesses a tip it never confirms (a suspected tip), and later the
     * camera sees the first cell up again.
     * Expected: the undone guess does not wipe the count: it ends as the plan's (the last volley's cell, our POLLEN in it), and
     * the TeleOp gets that count.
     */
    @Test
    public void aGuessedTipThatIsUndoneKeepsTheCount() {
        for (Alliance a : Alliance.values()) {
            RouteAnalysis plan = RouteCatalog.byId("team_m2").forAlliance(a).analyze();
            RouteWorld w = new RouteWorld(plan, RouteExecutor.Config.fromConstants());
            w.realisticDrive = true;
            w.partnerTipAt = plan.route().partnerTipSec();
            HiveTracker tracker = w.executor.tracker();
            int changes = tracker.changeCount();
            Side guessed = null;
            boolean undone = false;
            while (w.t < 31.0 && !w.executor.finished()) {
                w.tick();
                if (tracker.changeCount() != changes) {
                    changes = tracker.changeCount();
                    undone |= guessed != null && tracker.upSide() != guessed;
                    guessed = tracker.confirmed() ? null : tracker.upSide();
                }
            }
            assertTrue(a + ": a guessed tip was undone (the case this test is for)", undone);
            RouteAnalysis.StepInfo last = null;
            for (RouteAnalysis.StepInfo s : plan.steps()) {
                if (s.step instanceof Step.Shoot && !s.skipped) {
                    last = s;
                }
            }
            HiveFill fill = w.executor.hiveFill();
            assertEquals(a + ": UP cell", last.targetSide, fill.upSide());
            assertEquals(a + ": our POLLEN in it", last.pollenInCellAfter, fill.pollenOurs());
            assertTrue(a + ": some POLLEN counted", fill.pollenOurs() > 0);
            long now = System.nanoTime();
            w.executor.saveForTeleOp(now);
            PoseStore.Snapshot snap = PoseStore.load(now, 1.0);
            assertNotNull(snap);
            assertEquals(a + ": handed over", last.pollenInCellAfter, snap.hivePollenOurs);
            assertEquals(a + ": handed over", last.targetSide, snap.hiveUpSide);
            PoseStore.clear();
        }
    }
}
