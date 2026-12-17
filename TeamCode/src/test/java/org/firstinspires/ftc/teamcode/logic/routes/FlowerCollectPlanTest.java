package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;

/**
 * Pins the AUTO FLOWER collect (the shovel, same moves as the TeleOp assist): where it stands, how far it drives in and out, what the
 * plan takes, and the G407 come-empty rule.
 */
public class FlowerCollectPlanTest {
    private static final double EPS = 1e-9;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double PLATE = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN;
    private static final AllianceField RED = new AllianceField(new FieldModel(), Alliance.RED);
    private static final double[] RED_WALL_FLOWER = FieldGeometry.FLOWER_CENTERS_IN[0];

    /** Shoot the 4 pre-loads (the robot is empty), wait for the spill, collect the red-wall FLOWER. */
    private static AutoRoute.Builder emptyThenCollect() {
        return AutoRoute.builder("collect").start(35, FRONT, -90).shootUp(4).waitSeconds(5).intakeFlower(RED_WALL_FLOWER[0], RED_WALL_FLOWER[1], 4);
    }

    /**
     * Situation: the real collect at the red-wall FLOWER (standoff 6 in, drive in 6 in, clear 6 in, plate edge 5.033 in, front 8.639 in).
     * Expected: the spot is centered on the FLOWER, facing the wall, its center 19.672 in out; the drive in ends with the front at the plate
     * edge (gap 0); the back-out ends back at the spot.
     */
    @Test
    public void theRealCollectStandsCenteredEightInchesOffThePlate() {
        FlowerCollectPlan c = FlowerCollectPlan.plan(RED, 0);
        assertEquals(21.672, PLATE + BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN + FRONT, 1e-9);
        assertEquals(PLATE + BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN + FRONT, c.spot.x, EPS);
        assertEquals(RED_WALL_FLOWER[1], c.spot.y, EPS);
        assertEquals("front toward the wall", Math.PI, Math.abs(c.spot.heading), EPS);
        assertEquals(BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN, FlowerCollect.gapIn(RED, 0, c.spot, FRONT, PLATE), EPS);
        double collectedGap = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN - BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN;
        assertEquals(collectedGap, FlowerCollect.gapIn(RED, 0, c.collected, FRONT, PLATE), EPS);
        assertEquals(BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN, FlowerCollect.gapIn(RED, 0, c.clear, FRONT, PLATE), EPS);
        assertEquals(BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN, c.driveIn.length(), 1e-6);
        assertEquals(c.spot.heading, c.collected.heading, EPS);
        assertEquals("no turn on the way out", c.spot.heading, c.clear.heading, EPS);
    }

    /** Situation: the rear-wall FLOWER, RED and BLUE. Expected: the same depth from its own wall, facing it, centered on it. */
    @Test
    public void everyFlowerGetsTheSameCollectFromItsOwnWall() {
        for (Alliance al : Alliance.values()) {
            AllianceField f = new AllianceField(new FieldModel(), al);
            for (int i = 0; i < FieldGeometry.FLOWER_CENTERS_IN.length; i++) {
                FlowerCollectPlan c = FlowerCollectPlan.plan(f, i);
                assertEquals(al + " FLOWER " + (i + 1), PLATE + BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN + FRONT, FlowerCollect.depthIn(f, i, c.spot), EPS);
                assertEquals(al + " FLOWER " + (i + 1) + ": centered", 0.0, f.flowerLateral(i, new org.firstinspires.ftc.teamcode.logic.geometry.Point2(c.spot.x, c.spot.y)), EPS);
                assertEquals(0.0, org.firstinspires.ftc.teamcode.logic.geometry.Angles.distance(f.flowerFacingHeading(i), c.spot.heading), 1e-9);
            }
        }
    }

    /**
     * Situation: an empty robot collects the red-wall FLOWER.
     * Expected: it takes all 4, the step time is the move plus the collect time, the text says so, and no G407 or FLOWER finding.
     */
    @Test
    public void anEmptyRobotTakesAllFourAndTheStepIsClean() {
        AutoRoute r = emptyThenCollect().build();
        RouteAnalysis a = r.analyze();
        RouteAnalysis.StepInfo info = a.step(3);
        assertNotNull(info.collect);
        assertEquals(0, info.pollenBefore);
        assertEquals(GameRules.FLOWER_POLLEN, info.pollenAfter);
        assertEquals(new TimingModel().collectSeconds(info.collect, true), info.pickupSec, 1e-9);
        assertTrue(info.pickupText(), info.pickupText().startsWith("FLOWER collect: 4 POLLEN in about "));
        assertTrue(info.to.distanceTo(info.collect.clear) < EPS);
        for (Issue i : RouteValidator.check(r)) {
            assertFalse(i.toString(), i.severity == Severity.ERROR);
            assertFalse(i.toString(), i.rule == Rule.CAPACITY_G407 || i.rule == Rule.FLOWER_COLLECT || i.rule == Rule.FLOWER_KEEPOUT);
        }
    }

    /** Situation: the same FLOWER collected twice. Expected: the second takes nothing (the FLOWER is empty). */
    @Test
    public void anEmptiedFlowerGivesNothingTheSecondTime() {
        RouteAnalysis a = emptyThenCollect().shootUp(4).intakeFlower(RED_WALL_FLOWER[0], RED_WALL_FLOWER[1], 4).build().analyze();
        RouteAnalysis.StepInfo second = a.step(5);
        assertEquals(0, second.pollenBefore);
        assertEquals("nothing left", 0, second.pollenAfter);
    }

    /**
     * Situation: after the collect the next drive turns to face the audience wall and ends with the shovel tip past it. The shovel
     * swings in while that drive starts (Shovel.EXTEND_SEC). Expected: with the shipped 0.55 s the shovel is in long before the end
     * (no FLOWER_COLLECT error on that drive); a slow shovel (2 s) still swings at the end: an ERROR on the drive.
     */
    @Test
    public void theNextDriveIsCheckedWhileTheShovelSwingsIn() {
        Pose2 clear = FlowerCollectPlan.plan(RED, 0).clear;
        AutoRoute r = emptyThenCollect().driveLinear(clear.x, 12.5, -90).build();
        assertEquals(0, collectErrorsAt(RouteValidator.check(r), 4));
        double shipped = BioBuzzConstants.Shovel.EXTEND_SEC;
        try {
            BioBuzzConstants.Shovel.EXTEND_SEC = 2.0;
            List<Issue> l = RouteValidator.check(r);
            assertEquals(l.toString(), 1, collectErrorsAt(l, 4));
        } finally {
            BioBuzzConstants.Shovel.EXTEND_SEC = shipped;
        }
    }

    private static int collectErrorsAt(List<Issue> l, int stepIndex) {
        int n = 0;
        for (Issue i : l) {
            n += i.rule == Rule.FLOWER_COLLECT && i.severity == Severity.ERROR && i.stepIndex == stepIndex ? 1 : 0;
        }
        return n;
    }

    /**
     * Situation: a drive in 2 in longer than the standoff (Shovel.COLLECT_DRIVE_IN_MAX_IN = 8 in), so the front would end over the plate.
     * Expected: a FLOWER_COLLECT ERROR at the collect.
     */
    @Test
    public void aDriveInThatPutsTheFrontOverThePlateIsAnError() {
        double shipped = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN;
        try {
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN + 2.0;
            List<Issue> l = RouteValidator.check(emptyThenCollect().build());
            boolean error = false;
            for (Issue i : l) {
                error |= i.rule == Rule.FLOWER_COLLECT && i.severity == Severity.ERROR && i.stepIndex == 3;
            }
            assertTrue(l.toString(), error);
        } finally {
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = shipped;
        }
    }

    /**
     * Situation: wait for the partner's tip, shoot, collect the rear FLOWER.
     * Expected: on plan the collect takes 4; if the tip never comes the give-up plan still holds 4, skips the collect (no motion, no
     * POLLEN) and the checker WARNs G407 for that case.
     */
    @Test
    public void withNoTipTheCollectIsSkippedWithAWarn() {
        double[] rear = FieldGeometry.FLOWER_CENTERS_IN[1];
        Pose2 spot = FlowerCollectPlan.plan(RED, 1).spot;      // the volley stands on the collect spot
        AutoRoute r = AutoRoute.builder("tip_collect").start(spot.x, FieldGeometry.SIZE_IN - FRONT, 90).partnerTipsFirst().waitForTip(20.0)
                .shootUp(spot.x, spot.y, 90, 4).intakeFlower(rear[0], rear[1], 4).build();
        RouteAnalysis a = r.analyze();
        assertEquals(GameRules.FLOWER_POLLEN, a.step(3).pollenAfter);
        RouteAnalysis g = a.giveUpPlan();
        assertNotNull(g);
        RouteAnalysis.StepInfo skipped = g.step(3);
        assertTrue(skipped.skipped);
        assertEquals(skipped.pollenBefore, skipped.pollenAfter);
        assertEquals(0.0, skipped.durationSec, EPS);
        boolean warn = false;
        for (Issue i : RouteValidator.check(r)) {
            warn |= i.rule == Rule.CAPACITY_G407 && i.severity == Severity.WARN && i.stepIndex == 3
                    && i.message.startsWith("if the tip is never confirmed");
            assertFalse(i.toString(), i.rule == Rule.CAPACITY_G407 && i.severity == Severity.ERROR);
        }
        assertTrue(warn);
    }
}
