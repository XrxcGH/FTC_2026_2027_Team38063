package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerPress;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerWiggleSequence;

/**
 * {@link FlowerSlide}: the power of one wiggle slide. It must agree with {@link FlowerWiggleSequence}: where the slide stops pushing
 * sideways, the sequence calls the slide done, and every error the sequence still waits on gets enough power to move the robot.
 */
public class FlowerSlideTest {
    private static final double TOL = BioBuzzConstants.Auto.FLOWER_WIGGLE_POSITION_TOLERANCE_IN;
    private static final double MIN = BioBuzzConstants.Auto.FLOWER_SLIDE_MIN_POWER;

    private static FlowerPress press() {
        return FlowerPress.plan(new AllianceField(new FieldModel(), Alliance.RED), 0, IntakeWheel.RIGHT, 1);
    }

    /** Pose offset from {@code target} by {@code ahead} in along its front and {@code left} in to its left, turned {@code turnDeg}. */
    private static Pose2 off(Pose2 target, double ahead, double left, double turnDeg) {
        double c = Math.cos(target.heading);
        double s = Math.sin(target.heading);
        return new Pose2(target.x + ahead * c - left * s, target.y + ahead * s + left * c, target.heading + Math.toRadians(turnDeg));
    }

    /**
     * Situation: poses around the pushed pose, off sideways, along the front and turned (the old 2D check could wait forever here).
     * Expected: whenever the sideways power is zero the sequence has arrived; whenever it has not, the sideways power is at least the
     * least slide power.
     */
    @Test
    public void theSlideStopsPushingSidewaysExactlyWhereTheSequenceCallsItDone() {
        FlowerPress p = press();
        for (double left = -1.0; left <= 1.0; left += 0.05) {
            for (double ahead = -1.0; ahead <= 1.0; ahead += 0.25) {
                for (double turn = -4.0; turn <= 4.0; turn += 2.0) {
                    Pose2 pose = off(p.pushed, -ahead, -left, -turn);
                    FlowerWiggleSequence seq = new FlowerWiggleSequence(p, 0.0);
                    boolean arrived = seq.update(0.0, pose).phase == FlowerWiggleSequence.Phase.HOLD_PUSH;
                    double strafe = FlowerSlide.power(pose, p.pushed, TOL)[1];
                    String where = String.format("left %.2f ahead %.2f turn %.0f", left, ahead, turn);
                    assertEquals(where, arrived, strafe == 0.0);
                    if (!arrived) {
                        assertTrue(where + " strafe " + strafe, Math.abs(strafe) >= MIN - 1e-12);
                    }
                }
            }
        }
    }

    /**
     * Situation: the robot is on the slide line sideways, but 0.6 in short of (then past) its wall line, or turned 3 degrees.
     * Expected: a gentle forward (back) push, per inch off and never more than {@code Auto.FLOWER_SLIDE_DEPTH_MAX_POWER}, well under the
     * least slide power (a push as strong as the slide made the robot loop like a figure 8); at least some turn back.
     */
    @Test
    public void errorsAlongTheFrontGetOnlyAGentlePushAndTheHeadingIsStillTurnedBack() {
        Pose2 target = press().start;
        // the OLD rule's own frozen numbers (FlowerSlide.OLD_DEPTH_*): the Auto settings now belong to FlowerSeat
        double kp = 0.15;
        double[] shortOf = FlowerSlide.power(off(target, -0.6, 0.0, 0.0), target, TOL);
        assertEquals("forward", kp * 0.6, shortOf[0], 1e-9);
        double[] past = FlowerSlide.power(off(target, 0.6, 0.0, 0.0), target, TOL);
        assertEquals("back", -kp * 0.6, past[0], 1e-9);
        double[] far = FlowerSlide.power(off(target, -5.0, 0.0, 0.0), target, TOL);
        assertEquals("capped", 0.15, far[0], 1e-9);
        assertTrue("well under the least slide power: " + far[0], far[0] < MIN);
        double[] turned = FlowerSlide.power(off(target, 0.0, 0.0, -3.0), target, TOL);
        assertTrue("turn back toward the target heading: " + turned[2], turned[2] >= 0.1 - 1e-12);
        assertEquals("no sideways power when only the heading is off", 0.0, turned[1], 0.0);
    }

    /**
     * Situation: the robot moves from 3 in short of to 3 in past its wall line, in 0.01 in steps, while sliding (1.5 in to go sideways).
     * Expected: the forward power changes smoothly (no jump at the 0.4 in tolerance: a jump there made the robot swing back and forth),
     * and it is always less than the sideways power, so each slide stays side to side.
     */
    @Test
    public void theWallLineHoldHasNoJumpAndNeverOutpushesTheSlide() {
        Pose2 target = press().pushed;
        double kp = BioBuzzConstants.Auto.FLOWER_SLIDE_DEPTH_KP_PER_IN;
        double step = 0.01;
        double before = FlowerSlide.power(off(target, -3.0, -1.5, 0.0), target, TOL)[0];
        for (double ahead = -3.0 + step; ahead <= 3.0; ahead += step) {
            double[] p = FlowerSlide.power(off(target, ahead, -1.5, 0.0), target, TOL);
            String where = String.format("%.2f in off the wall line", ahead);
            assertTrue(where + ": no jump, " + before + " to " + p[0], Math.abs(p[0] - before) <= kp * step + 1e-9);
            assertTrue(where + ": forward " + p[0] + " under strafe " + p[1], Math.abs(p[0]) < Math.abs(p[1]));
            before = p[0];
        }
    }

    /**
     * Situation: a straight drive in to the wiggle start, 0.6 in short of (then past) it.
     * Expected: there forward is the main move, so it keeps the least slide power: a small error still moves a real robot.
     */
    @Test
    public void theDriveInStillGetsTheLeastPowerForward() {
        Pose2 target = press().start;
        assertTrue(FlowerSlide.approachPower(off(target, -0.6, 0.0, 0.0), target, TOL)[0] >= MIN - 1e-12);
        assertTrue(FlowerSlide.approachPower(off(target, 0.6, 0.0, 0.0), target, TOL)[0] <= -MIN + 1e-12);
        assertEquals("sideways as in the wiggle", FlowerSlide.power(off(target, -2.0, 1.0, 0.0), target, TOL)[1],
                FlowerSlide.approachPower(off(target, -2.0, 1.0, 0.0), target, TOL)[1], 0.0);
    }
}
