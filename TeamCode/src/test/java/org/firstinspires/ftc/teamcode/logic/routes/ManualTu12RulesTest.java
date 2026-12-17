package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/**
 * Tests two checks added after the TU12 manual review: G407 needs an empty robot at a FLOWER collect (it takes all 4 at once),
 * and G409 counts the OPPONENT's HIVE too (a hold inside its spill zone is a WARN, since their tip time is unknown).
 */
public class ManualTu12RulesTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    private static List<Issue> of(List<Issue> all, Rule rule, Severity severity) {
        List<Issue> out = new ArrayList<>();
        for (Issue i : all) {
            if (i.rule == rule && i.severity == severity) {
                out.add(i);
            }
        }
        return out;
    }

    /**
     * Situation: a robot collects the red-wall FLOWER still holding its 4 pre-loads (no volley before it), both alliances.
     * Expected: one G407 ERROR at the collect (a FLOWER holds 4 and the shovel takes them all: the robot must come empty).
     */
    @Test
    public void aFlowerCollectWhileHoldingPollenIsAG407Error() {
        for (Alliance al : Alliance.values()) {
            AutoRoute r = AutoRoute.builder("full_collect").start(35, FRONT, -90).intakeFlower(2.634, 47.281, 4).build().forAlliance(al);
            List<Issue> e = of(RouteValidator.check(r), Rule.CAPACITY_G407, Severity.ERROR);
            assertEquals(al + ": " + e, 1, e.size());
            RouteAnalysis.StepInfo step = r.analyze().step(e.get(0).stepIndex);
            assertEquals(IntakeSource.FLOWER, ((Step.Intake) step.step).source());
            assertEquals(GameRules.POLLEN_CAPACITY, step.pollenBefore);
            assertTrue(e.get(0).message, e.get(0).message.contains("Come empty"));
        }
    }

    /**
     * Situation: route 1 fires all 4 before its red-wall FLOWER collect; its rear FLOWER collect comes after the camera-gated rear
     * volley. Expected: only one G407 WARN, for the no-tip case (the rear volley is skipped, so the robot skips that collect).
     */
    @Test
    public void aFlowerCollectAfterTheVolleyHasOnlyTheNoTipG407Warn() {
        AutoRoute r = RouteCatalog.byId("self_flower_collect_park");
        List<Issue> w = of(RouteValidator.check(r), Rule.CAPACITY_G407, Severity.WARN);
        assertEquals(w.toString(), 1, w.size());
        assertTrue(w.get(0).message, w.get(0).message.startsWith("if the tip is never confirmed"));
    }

    /**
     * Situation: route 2 skips its volley if the partner's tip is never seen, so it still holds 4 at the FLOWER.
     * Expected: one G407 WARN that names the no-tip case (the robot skips that collect).
     */
    @Test
    public void theNoTipPlanSkipsTheFlowerCollectWithAG407Warn() {
        AutoRoute r = RouteCatalog.byId("partner_shoot_flower_park");
        List<Issue> w = of(RouteValidator.check(r), Rule.CAPACITY_G407, Severity.WARN);
        assertEquals(w.toString(), 1, w.size());
        assertTrue(w.get(0).message, w.get(0).message.startsWith("if the tip is never confirmed"));
    }

    /**
     * Situation: a robot waits at (61, 106), 3 in inside the opponent HIVE's rear spill zone, and then at (52, 106), clear of it.
     * Expected: one G409 WARN (not an ERROR) for the first, none for the second.
     */
    @Test
    public void aHoldInsideTheOpponentSpillZoneIsAWarn() {
        List<Issue> inside = RouteValidator.check(AutoRoute.builder("x").start(58, FRONT, -90)
                .driveConstant(30, 14.8, -90).driveReverseTangent(30, 106).driveConstant(61, 106, 90).waitSeconds(1.0).build());
        List<Issue> w = of(inside, Rule.SPILL_G409, Severity.WARN);
        assertFalse(inside.toString(), w.isEmpty());
        assertTrue(w.get(0).message, w.get(0).message.contains("OPPONENT"));
        assertTrue(of(inside, Rule.SPILL_G409, Severity.ERROR).isEmpty());

        List<Issue> clear = RouteValidator.check(AutoRoute.builder("x").start(58, FRONT, -90)
                .driveConstant(30, 14.8, -90).driveReverseTangent(30, 106).driveConstant(52, 106, 90).waitSeconds(1.0).build());
        assertTrue(clear.toString(), of(clear, Rule.SPILL_G409, Severity.WARN).isEmpty());
    }
}
