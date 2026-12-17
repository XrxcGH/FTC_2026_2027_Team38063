package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/**
 * Every catalog route on the realistic drive (RouteWorld.realisticDrive: speeds that lag, a pose a few loops old, small powers that do
 * nothing). The ideal drive cannot rock or loop, so slow precise moves (FLOWER seating and collect, GARDEN, camera steering) must also
 * pass here (robot reports 2026-12-09). Prints one line per route and alliance.
 */
public class RealisticDriveAuditTest {

    /**
     * Situation: each catalog route, RED and BLUE, on the realistic drive; a PARTNER route's partner tips when the route plans it.
     * Expected: it finishes with no problem line (no FLOWER collect skipped) and no clip, takes every FLOWER POLLEN the plan collects,
     * and a FLOWER collect stays on the FLOWER's center line (sideways spread under 1 in).
     */
    @Test
    public void everyRouteRunsCleanOnTheRealisticDrive() {
        List<String> bad = new ArrayList<String>();
        StringBuilder report = new StringBuilder();
        for (AutoRoute base : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = base.forAlliance(a);
                RouteAnalysis plan = r.analyze();
                RouteWorld w = new RouteWorld(plan);
                w.realisticDrive = true;
                if (!Double.isNaN(r.partnerTipSec())) {
                    w.partnerTipAt = r.partnerTipSec();       // the partner tips when the route plans it, so every step really runs
                }
                w.runUntilFinished(31.0);
                double spread = collectSpreadIn(w);
                String line = String.format(Locale.ROOT, "%-32s %-4s finished=%s problems=%s clip=%s collect spread %.2f in FLOWER POLLEN %d/%d",
                        r.id(), a, w.executor.finished(), w.executor.failures(), w.clipTicks > 0 ? w.firstClip : "-", spread,
                        w.takenFromFlowers, w.plannedFlowerPollen());
                report.append(line).append('\n');
                // routes 16-23 touched the rear wall 0.1 in here before their shooting pose moved 1.5 in off it (2026-12-09)
                boolean clipOk = w.clipTicks == 0;
                boolean ok = w.executor.finished() && clipOk && spread <= 1.0 && w.executor.failures().isEmpty()
                        && w.takenFromFlowers == w.plannedFlowerPollen();
                if (!ok) {
                    bad.add(line);
                }
            }
        }
        System.out.println(report);
        assertTrue("routes with trouble on the realistic drive:\n" + String.join("\n", bad), bad.isEmpty());
    }

    /** How far apart (in) the collect poses are sideways (along the wall): the shovel must go straight in and out. */
    private static double collectSpreadIn(RouteWorld w) {
        if (w.collectPoses.isEmpty()) {
            return 0.0;
        }
        // one FLOWER after another: a jump of more than 6 in between two loops starts a new FLOWER
        double worst = 0.0;
        Pose2 first = w.collectPoses.get(0);
        Pose2 prev = first;
        double low = 0.0;
        double high = 0.0;
        for (Pose2 p : w.collectPoses) {
            if (p.distanceTo(prev) > 6.0) {
                first = p;
                low = 0.0;
                high = 0.0;
            }
            double d = first.leftOf(p.x, p.y);
            low = Math.min(low, d);
            high = Math.max(high, d);
            worst = Math.max(worst, high - low);
            prev = p;
        }
        return worst;
    }
}
