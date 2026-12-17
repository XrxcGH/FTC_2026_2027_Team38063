package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;

/**
 * The shovel AUTO left out in a FLOWER ({@link FlowerAssist#holdShovelFromAuto}) and the hand shovel: it stays out until the robot is
 * clear, with no time limit. FLOWER 0 is on the left wall at y = 47.3 in; facing the wall (180 deg), x = the distance from the wall.
 */
public class FlowerAssistAutoShovelTest {
    private static final double FLOWER_Y = 47.281;
    private final AllianceField field = new AllianceField(new FieldModel(), Alliance.RED);

    /** The robot center's x (in) with its front edge {@code gapIn} (in) from FLOWER 0's plate. */
    private static double xAtGap(double gapIn) {
        return FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN + gapIn + BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    }

    private static FlowerAssist.Outputs step(FlowerAssist a, double t, boolean held, Pose2 pose, boolean trusted) {
        FlowerAssist.Inputs in = new FlowerAssist.Inputs();
        in.nowSec = t;
        in.held = held;
        in.pose = pose;
        in.poseTrusted = trusted;
        return a.update(in);
    }

    /**
     * Situation: AUTO left the shovel out with the front 1 in from the plate; the drivers wait 10 s, then back out.
     * Expected: the shovel stays out the whole wait (no 3 s time limit), and stows once the front is clear (CLEAR_BEFORE_STOW_IN).
     */
    @Test
    public void autoShovelStaysOutUntilClearWithNoTimeLimit() {
        FlowerAssist.Config cfg = FlowerAssist.Config.fromConstants();
        FlowerAssist a = new FlowerAssist(field, cfg);
        Pose2 inFlower = Pose2.ofDegrees(xAtGap(1.0), FLOWER_Y, 180);
        a.holdShovelFromAuto(a.nearestFlower(inFlower));
        for (double t = 0.0; t < 10.0; t += 0.02) {
            FlowerAssist.Outputs o = step(a, t, false, inFlower, true);
            assertTrue("out at " + t + " s", o.shovelOut);
            assertTrue(a.waitingToStow());
        }
        FlowerAssist.Outputs o = step(a, 10.0, false, Pose2.ofDegrees(xAtGap(cfg.clearIn + 0.1), FLOWER_Y, 180), true);
        assertFalse("clear: stowed", o.shovelOut);
        assertFalse(a.waitingToStow());
    }

    /** Situation: no AUTO pose (FLOWER not known) and no field pose. Expected: out until the OpMode says clear (odometry). */
    @Test
    public void unknownFlowerWaitsForTheOpMode() {
        FlowerAssist a = new FlowerAssist(field, FlowerAssist.Config.fromConstants());
        a.holdShovelFromAuto(-1);
        for (double t = 0.0; t < 6.0; t += 0.02) {
            assertTrue(step(a, t, false, null, false).shovelOut);
        }
        a.clearOfFlower();
        assertFalse(step(a, 6.0, false, null, false).shovelOut);
    }

    /**
     * Situation: AUTO's shovel held out, no field pose; the driver taps LT (HAND) and lets go, then waits 6 s.
     * Expected: still out (the tap must not start the 3 s stow timer that would swing the shovel in inside the FLOWER).
     */
    @Test
    public void anLtTapDoesNotStartATimer() {
        FlowerAssist a = new FlowerAssist(field, FlowerAssist.Config.fromConstants());
        a.holdShovelFromAuto(-1);
        step(a, 0.0, false, null, false);
        step(a, 0.02, true, null, false);
        assertTrue(a.state() == FlowerAssist.State.HAND);
        for (double t = 0.04; t < 6.0; t += 0.02) {
            assertTrue("out at " + t + " s", step(a, t, false, null, false).shovelOut);
        }
    }

    /**
     * Situation: LT pressed with no field pose: HAND, the shovel out by hand. Then RT is pressed while LT is still held.
     * Expected: the hand shovel counts as out (BioBuzzRobot must not start auto-score and swing it in): HAND, then handOutNow().
     */
    @Test
    public void theHandShovelIsReportedOut() {
        FlowerAssist a = new FlowerAssist(field, FlowerAssist.Config.fromConstants());
        step(a, 0.0, false, null, false);
        FlowerAssist.Outputs o = step(a, 0.02, true, null, false);
        assertTrue(o.shovelOut);
        assertTrue(a.state() == FlowerAssist.State.HAND);
        assertFalse("not driving, not a wait to stow", a.driving() || a.waitingToStow());
        FlowerAssist.Inputs in = new FlowerAssist.Inputs();
        in.nowSec = 0.04;
        in.held = true;
        in.otherFeatureActive = true;          // RT
        o = a.update(in);
        assertTrue(o.shovelOut);
        assertTrue(a.handOutNow());
        assertFalse(step(a, 0.06, false, null, false).shovelOut);
        assertFalse(a.handOutNow());
    }
}
