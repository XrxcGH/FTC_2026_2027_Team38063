package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;

/** A GARDEN pick-up that no longer fits before the clock stops is skipped with ONE problem line (audit 2026-12-17). */
public class GardenLateSkipSimTest {
    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    /**
     * Situation: route 2 (self GARDEN bank), both alliances, the robot late: the AUTO clock stops at 14 s (the same to the runner as a
     * slow robot), the park guard off. It reaches the GARDEN holding 0 POLLEN.
     * Expected: the pick-up is skipped with one PROBLEM line ("only ... s left ... the pick-up is skipped"), and no false G407 line
     * that says the robot is full ("already holds 0 POLLEN").
     */
    @Test
    public void aLateGardenSkipGivesOneProblemLine() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RouteCatalog.byId("self_garden_bank_park").forAlliance(a);
            RouteAnalysis plan = r.analyze();
            RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
            cfg.parkGuardOn = false;
            cfg.clockStopSec = 14.0;
            RouteWorld w = new RouteWorld(plan, cfg);
            w.runUntilFinished(GameRules.AUTO_DURATION_SEC);
            List<String> garden = new ArrayList<String>();
            for (String f : w.executor.failures()) {
                if (f.contains("GARDEN pick-up") || f.contains("already holds")) {
                    garden.add(f);
                }
            }
            assertEquals(a + ": the GARDEN problem lines " + garden, 1, garden.size());
            assertTrue(a + ": " + garden, garden.get(0).contains("the pick-up is skipped so the robot still parks"));
        }
    }
}
