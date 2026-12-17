package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;

/**
 * {@link HiveFill} fed with each planned volley must tell the same story as the plan ({@link RouteAnalysis.StepInfo}): the same UP
 * cell, NECTAR and POLLEN before and after every volley, and a full cell on every planned tip. Every menu route, both alliances, and
 * the late and no-tip plans.
 */
public class HiveFillPlanAgreementTest {

    /**
     * Situation: every RouteCatalog route (RED and BLUE, full plan, late plan, no-tip plan) played step by step into a HiveFill:
     * a tip the plan shows flips it, each volley adds the POLLEN it fires.
     * Expected: the count agrees with pollenInCellBefore/After, nectarInCellBefore and the UP side at every step. The UP side after a
     * step comes from the tips alone (ours: the other cell comes up; the partner's at its planned time), not from the plan's answer.
     */
    @Test
    public void theCountAgreesWithThePlanForEveryMenuRoute() {
        List<String> checked = new ArrayList<String>();
        for (AutoRoute red : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                RouteAnalysis plan = red.forAlliance(a).analyze();
                check(plan, red.id() + " " + a);
                if (plan.latePlan() != null) {
                    check(plan.latePlan(), red.id() + " " + a + " late");
                }
                if (plan.giveUpPlan() != null) {
                    check(plan.giveUpPlan(), red.id() + " " + a + " no tip");
                }
                checked.add(red.id());
            }
        }
        assertTrue("checked " + checked.size(), checked.size() >= 2 * RouteCatalog.all().size());
    }

    /** Plays one plan into a HiveFill and checks it after every step. */
    private static void check(RouteAnalysis plan, String name) {
        HiveFill fill = HiveFill.start(plan.step(0).upSideBefore);
        int tips = 0;
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            String at = name + " step " + (info.index + 1) + " (" + info.step.kind() + ")";
            // the partner's tip may come between steps: the count only learns it from the tip (the camera, on the robot)
            fill.flipped(info.upSideBefore);
            if (info.step instanceof Step.Shoot && !info.skipped) {
                // the partner's tip may also come while the robot drives to its shooting pose: the UP cell at the first launch
                fill.flipped(info.targetWasUp ? info.targetSide : info.targetSide.opposite());
                assertEquals(at + ": NECTAR before", info.nectarInCellBefore, info.targetWasUp ? fill.nectar() : 0);
                assertEquals(at + ": our POLLEN before", info.pollenInCellBefore, info.targetWasUp ? fill.pollenOurs() : 0);
                int shots = info.pollenBefore - info.pollenAfter;     // POLLEN the plan fires
                if (info.tipped) {
                    assertEquals(at + ": POLLEN the tip needs", info.tipNeeded, Math.max(1, fill.stillNeeded()));
                }
                fill.fired(info.targetSide, shots);
                if (info.tipped) {
                    assertTrue(at + ": the plan tips the cell, so the count must say it is full: " + fill, fill.full());
                    fill.flipped(info.targetSide.opposite());     // our tip: the other cell comes up empty
                    tips++;
                }
            }
            // the partner's tip later in this step (after our volley, if any): the count learns it from the camera
            double from = info.step instanceof Step.Shoot && !info.skipped ? info.launchSec : info.startSec;
            for (RouteAnalysis.TipEvent e : plan.tipEvents()) {
                if (e.byPartner && e.timeSec > from && e.timeSec <= info.startSec + info.durationSec) {
                    fill.flipped(e.newUpSide);
                }
            }
            assertEquals(at + ": UP cell after", info.upSideAfter, fill.upSide());
            assertEquals(at + ": our POLLEN in the UP cell after", info.pollenInCellAfter, fill.pollenOurs());
        }
        int ownTips = 0;
        for (RouteAnalysis.TipEvent e : plan.tipEvents()) {
            ownTips += e.byPartner ? 0 : 1;
        }
        assertEquals(name + ": our tips", ownTips, tips);
    }

    /** Situation: the plain start cell. Expected: the same NECTAR as the plan starts with. */
    @Test
    public void theStartCellMatchesThePlansHive() {
        RouteAnalysis plan = RouteCatalog.all().get(0).analyze();
        Side up = plan.step(0).upSideBefore;
        assertEquals(TipModel.firstTipPollen(), HiveFill.start(up).stillNeeded());
    }
}
