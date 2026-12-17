package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/** BioBuzzRobot's small rules: RT / D-pad down after the shovel, the HIVE fill of a press, the sticks and the tag reset. */
public class BioBuzzAuditFixesTest {
    private static final double EPS = 1e-9;
    private static final AutoShootController.State IDLE = AutoShootController.State.IDLE;
    private static final AutoShootController.State FEED = AutoShootController.State.FEED;

    /**
     * Situation: RT held while the shovel is out (busy), then the shovel clears with RT still held, then RT let go and pressed again.
     * Expected: blocked until let go (no start by itself when busy ends); the new press is not blocked.
     */
    @Test
    public void heldThroughBusyNeedsANewPress() {
        boolean blocked = BioBuzzRobot.blockedUntilRelease(true, false, true);
        assertTrue(blocked);
        blocked = BioBuzzRobot.blockedUntilRelease(true, blocked, false);
        assertTrue("still held after busy ended: still blocked", blocked);
        blocked = BioBuzzRobot.blockedUntilRelease(false, blocked, false);
        assertFalse(blocked);
        assertFalse("a new press works", BioBuzzRobot.blockedUntilRelease(true, blocked, false));
        assertFalse("pressed when not busy: never blocked", BioBuzzRobot.blockedUntilRelease(true, false, false));
    }

    /** Situation: LT with no field pose: HAND, the shovel out by hand. Expected: busy (RT and park must not swing it in). */
    @Test
    public void theHandShovelIsBusy() {
        FlowerAssist a = new FlowerAssist(new AllianceField(new FieldModel(), Alliance.RED), FlowerAssist.Config.fromConstants());
        assertFalse(BioBuzzRobot.flowerBusy(a));
        FlowerAssist.Inputs in = new FlowerAssist.Inputs();
        in.nowSec = 0.0;
        a.update(in);
        in = new FlowerAssist.Inputs();
        in.nowSec = 0.02;
        in.held = true;
        a.update(in);
        assertEquals(FlowerAssist.State.HAND, a.state());
        assertTrue(BioBuzzRobot.flowerBusy(a));
        assertFalse(BioBuzzRobot.flowerBusy(null));
    }

    /**
     * Situation: an RT press fires 2 POLLEN, the camera sees the tip (the UP cell changes), 1 more is fired, then RT is let go.
     * Expected: only the 1 after the tip counts for the new UP cell (before the fix all 3 did).
     */
    @Test
    public void shotsBeforeATipDoNotCountForTheNewCell() {
        int[] p = BioBuzzRobot.pressShots(false, FEED, IDLE, 0, 0, 0);       // press starts
        p = BioBuzzRobot.pressShots(false, FEED, FEED, 2, p[0], p[1]);         // 2 shots into the old cell
        p = BioBuzzRobot.pressShots(true, FEED, FEED, 2, p[0], p[1]);          // the tip is seen
        p = BioBuzzRobot.pressShots(false, FEED, FEED, 3, p[0], p[1]);         // 1 more, at the new cell
        assertEquals("for the new cell", 1, p[0] - p[1]);
        p = BioBuzzRobot.pressShots(false, IDLE, FEED, 0, p[0], p[1]);         // let go: kept for the count
        assertEquals(1, p[0] - p[1]);
        p = BioBuzzRobot.pressShots(false, FEED, IDLE, 1, p[0], p[1]);         // a new press starts from 0
        assertArrayEquals(new int[]{1, 0}, p);
    }

    /** Situation: no dead zone (0) and a centered stick. Expected: 0, never 0/0 = NaN (NaN would reach the motors). */
    @Test
    public void noDeadZoneCenteredStickIsZero() {
        assertEquals(0.0, BioBuzzRobot.deadbandScale(0.0, 0.0), 0.0);
        assertEquals(1.0, BioBuzzRobot.deadbandScale(0.5, 0.0), EPS);
        assertEquals(0.0, BioBuzzRobot.deadbandScale(0.04, 0.05), 0.0);
        assertEquals(1.0, BioBuzzRobot.deadbandScale(1.0, 0.05) * 1.0, EPS);
    }

    /**
     * Situation: field-centric, the robot turned 45 deg from "stick up", full stick up and full turn.
     * Expected: the turn keeps its 0.3 share and the wheels never get more than full power (before: mixed first, turned after, the
     * sum was 1.29 and the wheels cut the turn to about 0.23).
     */
    @Test
    public void theTurnShareIsKeptAfterTheFieldCentricTurn() {
        double[] sticks = {1.0, 0.0, 1.0, 1.0};
        BioBuzzRobot.rotateToField(sticks, Math.toRadians(45.0));
        BioBuzzRobot.mixTurn(sticks, 0.3);
        assertEquals(0.3, sticks[2], EPS);
        assertEquals(1.0, Math.abs(sticks[0]) + Math.abs(sticks[1]) + Math.abs(sticks[2]), 1e-6);

        double[] oldOrder = {1.0, 0.0, 1.0, 1.0};
        BioBuzzRobot.mixTurn(oldOrder, 0.3);
        BioBuzzRobot.rotateToField(oldOrder, Math.toRadians(45.0));
        assertTrue("the old order asks for more than full power", Math.abs(oldOrder[0]) + Math.abs(oldOrder[1]) + Math.abs(oldOrder[2]) > 1.2);
    }

    /** Situation: field-centric is on and the Pinpoint is not READY. Expected: the Sticks line says robot-centric and why. */
    @Test
    public void sticksLineSaysPinpointNotReady() {
        String line = BioBuzzRobot.sticksLine(false, true, false, true, true, Button.DPAD_RIGHT, Button.BACK, Button.LEFT_BUMPER);
        assertTrue(line, line.startsWith("robot-centric"));
        assertTrue(line, line.contains("Pinpoint NOT READY"));
        assertFalse("robot-centric anyway: no Pinpoint note", BioBuzzRobot.sticksLine(false, false, false, true, true, Button.DPAD_RIGHT,
                Button.BACK, Button.LEFT_BUMPER).contains("Pinpoint"));
        assertTrue(BioBuzzRobot.sticksLine(false, true, false, true, false, Button.DPAD_RIGHT, Button.BACK, Button.LEFT_BUMPER)
                .startsWith("FIELD"));
    }

    /** Situation: auto-score holds a planned spot, a "stay here" spot, or the camera steers. Expected: a tag reset only when it keeps the robot still. */
    @Test
    public void tagResetOnlyWhenItKeepsTheRobotStill() {
        AutoShootController.Outputs out = new AutoShootController.Outputs();
        out.driveMode = AutoShootController.DriveMode.HOLD;
        out.holdInPlace = false;
        assertFalse("planned spot would move", BioBuzzRobot.tagResetKeepsHold(out));
        out.holdInPlace = true;
        assertTrue(BioBuzzRobot.tagResetKeepsHold(out));
        out.driveMode = AutoShootController.DriveMode.MANUAL;
        out.holdInPlace = false;
        assertTrue(BioBuzzRobot.tagResetKeepsHold(out));
        assertTrue(BioBuzzRobot.tagResetKeepsHold(null));
    }

    /**
     * Situation: AUTO left the shovel in a FLOWER; TeleOp starts with NONE (odometry set to 0, 0). The first read after PLAY is still
     * AUTO's old pose (60, 30), then odometry reads the new pose, then the robot backs out 1 in per loop.
     * Expected: the jump is not driving: the shovel counts as clear only after 8 in of real driving (before: at once, inside the FLOWER).
     */
    @Test
    public void aStaleFirstReadIsNotABackOut() {
        double need = BioBuzzRobot.autoShovelBackOutIn();
        double jump = BioBuzzRobot.AUTO_HOLD_JUMP_IN;
        Pose2 stale = new Pose2(60.0, 30.0, 0.0);
        Pose2 start = BioBuzzRobot.backOutStart(null, null, stale, jump);
        Pose2 last = stale;
        Pose2 now = new Pose2(0.0, 0.0, 0.0);
        start = BioBuzzRobot.backOutStart(start, last, now, jump);
        assertTrue("the jump is not a back-out", now.distanceTo(start) < need);
        last = now;
        int loops = 0;
        while (now.distanceTo(start) < need) {
            now = new Pose2(now.x - 1.0, 0.0, 0.0);          // backing out 1 in per loop
            start = BioBuzzRobot.backOutStart(start, last, now, jump);
            last = now;
            loops++;
        }
        assertEquals("clear after 8 in of driving", (int) Math.ceil(need), loops);
        assertEquals(null, BioBuzzRobot.backOutStart(null, null, null, jump));
    }

    /** Situation: the shipped collect (standoff 8, drive in 8, clear 8 in). Expected: 8 in back counts as clear of the FLOWER. */
    @Test
    public void autoShovelBackOutIsTheClearGap() {
        assertTrue(BioBuzzRobot.autoShovelBackOutIn() >= BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN - EPS);
        assertEquals(BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN
                + Math.max(0.0, BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN - BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN),
                BioBuzzRobot.autoShovelBackOutIn(), EPS);
    }
}
