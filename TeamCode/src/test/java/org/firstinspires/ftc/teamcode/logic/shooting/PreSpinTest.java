package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.junit.Test;

/**
 * BioBuzzRobot's TeleOp pre-spin ({@link PreSpin}): with RT up and nothing else using the flywheel, it spins to the shot-table speed
 * while the camera saw our UP cell lately within PRESPIN_MAX_RANGE_IN; a short gap keeps it for PRESPIN_HOLD_SEC; anything that uses
 * the flywheel stops it at once. Also the camera sighting it reads ({@link AutoShootController#upCellRangeSeenLately}) in a
 * {@link ShootWorld}, and that RT then starts with the wheel still fast.
 */
public class PreSpinTest {
    private static final ShotTable TABLE = ShotTable.fromConstants();

    /** The shipped settings (72 in, 0.5 s, on), so a change to them shows up here. */
    private static PreSpin.Config shipped() {
        return PreSpin.Config.fromConstants();
    }

    /** Situation: the constants. Expected: on, 72 in, 0.5 s hold, and the camera freshness limit the steering uses (0.25 s). */
    @Test
    public void theShippedSettingsAreTheTeamsChoice() {
        PreSpin.Config c = shipped();
        assertTrue(c.enabled);
        assertEquals(72.0, c.maxRangeIn, 0.0);
        assertEquals(0.5, c.holdSec, 0.0);
        assertEquals(AutoAimSettings.AutoShoot.PRESPIN_MAX_RANGE_IN, c.maxRangeIn, 0.0);
        assertEquals(0.25, BioBuzzConstants.CameraServo.MAX_FRAME_AGE_SEC, 0.0);
    }

    /**
     * Situation: nothing uses the flywheel; the camera sees the UP cell at 40, 55 and exactly 72 in.
     * Expected: the shot-table speed for that range (1125 today), and the range is kept for the screen.
     */
    @Test
    public void aCellSeenInRangeSpinsTheFlywheelToTheShotTableSpeed() {
        for (double range : new double[] {40.0, 55.0, 72.0}) {
            PreSpin p = new PreSpin(shipped(), TABLE);
            assertEquals("range " + range, TABLE.velocityAt(range), p.update(1.0, false, range), 0.0);
            assertEquals(1125.0, p.targetTps(), 0.0);
            assertTrue(p.active());
            assertEquals(range, p.rangeIn(), 0.0);
        }
    }

    /** Situation: the cell is farther than 72 in, or the camera has not seen it lately (NaN). Expected: no pre-spin (0). */
    @Test
    public void aCellTooFarOrNotSeenDoesNotSpin() {
        PreSpin p = new PreSpin(shipped(), TABLE);
        assertEquals(0.0, p.update(1.0, false, 72.01), 0.0);
        assertEquals(0.0, p.update(1.02, false, 120.0), 0.0);
        assertEquals(0.0, p.update(1.04, false, Double.NaN), 0.0);
        assertFalse(p.active());
        assertTrue(Double.isNaN(p.rangeIn()));
    }

    /**
     * Situation: pre-spinning, then the tags drop out (NaN) for a while.
     * Expected: the speed stays for up to 0.5 s after the last good sighting (no brake and restart for a short gap), then 0;
     * a new sighting inside the hold starts the hold again.
     */
    @Test
    public void aShortTagGapKeepsTheWheelAndALongOneBrakesIt() {
        PreSpin p = new PreSpin(shipped(), TABLE);
        p.update(10.0, false, 50.0);
        assertEquals(1125.0, p.update(10.02, false, Double.NaN), 0.0);
        assertEquals(1125.0, p.update(10.5, false, Double.NaN), 0.0);
        assertEquals(0.0, p.update(10.52, false, Double.NaN), 0.0);
        assertFalse(p.active());

        p.update(20.0, false, 50.0);
        p.update(20.4, false, Double.NaN);
        p.update(20.45, false, 50.0);                       // seen again: the hold starts over
        assertEquals(1125.0, p.update(20.9, false, Double.NaN), 0.0);
        assertEquals(0.0, p.update(20.96, false, Double.NaN), 0.0);
    }

    /** Situation: pre-spinning, then the robot drives away past 72 in. Expected: it keeps the speed for the hold, then brakes. */
    @Test
    public void drivingOutOfRangeBrakesAfterTheHold() {
        PreSpin p = new PreSpin(shipped(), TABLE);
        p.update(5.0, false, 70.0);
        assertEquals(1125.0, p.update(5.3, false, 75.0), 0.0);
        assertEquals(0.0, p.update(5.6, false, 75.0), 0.0);
    }

    /**
     * Situation: pre-spinning, then RT, the hand shoot button, a jam button, park assist, FLOWER assist or the auto-score takes the
     * flywheel (each alone).
     * Expected: 0 at once (no hold), and nothing is remembered: once it is free again a lost cell does not bring the old speed back.
     */
    @Test
    public void anythingThatUsesTheFlywheelStopsThePreSpinAtOnce() {
        for (int i = 0; i < 6; i++) {
            boolean[] f = new boolean[6];
            f[i] = true;
            boolean inUse = PreSpin.flywheelInUse(f[0], f[1], f[2], f[3], f[4], f[5]);
            assertTrue("flag " + i, inUse);
            PreSpin p = new PreSpin(shipped(), TABLE);
            p.update(1.0, false, 50.0);
            assertEquals("flag " + i, 0.0, p.update(1.02, inUse, 50.0), 0.0);
            assertFalse(p.active());
            assertEquals("flag " + i + ": no held speed afterwards", 0.0, p.update(1.04, false, Double.NaN), 0.0);
        }
        assertFalse(PreSpin.flywheelInUse(false, false, false, false, false, false));
    }

    /** Situation: PRESPIN_ENABLED off. Expected: never a pre-spin (the flywheel brakes whenever nothing shoots, as before). */
    @Test
    public void switchedOffItNeverSpins() {
        PreSpin.Config c = shipped();
        c.enabled = false;
        PreSpin p = new PreSpin(c, TABLE);
        assertEquals(0.0, p.update(1.0, false, 40.0), 0.0);
        assertFalse(p.active());
    }

    /** Situation: pre-spinning, then a loop error resets it. Expected: speed 0 and no hold: a lost cell does not bring it back. */
    @Test
    public void aResetForgetsTheHold() {
        PreSpin p = new PreSpin(shipped(), TABLE);
        p.update(1.0, false, 50.0);
        p.reset();
        assertFalse(p.active());
        assertEquals(0.0, p.update(1.02, false, Double.NaN), 0.0);
    }

    // ------------------------------------------------------------------------------------------- the camera sighting (ShootWorld)

    /** RED, off the TeleOp start place, facing so the camera sees the UP cell (as in FusedAutoAimTest). */
    private static Pose2 offTheAnchor() {
        return Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN + 3.0,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN + 5.0, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG + 5.0);
    }

    /** A fused-mode world as BioBuzzRobot sets it up, primed with one button-up loop. */
    private static ShootWorld fused() {
        ShootWorld s = new ShootWorld(Alliance.RED, offTheAnchor(), false);
        s.ctrlCfg.fused = true;
        s.ctrlCfg.cameraOnly = false;
        s.ctrlCfg.servoLeashTurnDeg = Double.POSITIVE_INFINITY;
        s.ctrlCfg.servoLeashMoveIn = Double.POSITIVE_INFINITY;
        s.ctrlCfg.visionTrim = false;
        s.step();
        return s;
    }

    /** Range (in) from the ball exit to the UP cell's aim point, from the TRUE pose. */
    private static double trueRange(ShootWorld s) {
        CellSpec cell = s.field.cell(s.alliance, s.trueUp);
        return ShotGeometry.rangeTo(s.pose(), s.ctrlCfg.launchForwardIn, s.ctrlCfg.launchLeftIn, cell.originX, cell.originY);
    }

    /**
     * Situation: button up (IDLE), the camera sees the UP cell; then the camera dies.
     * Expected: the sighting's range is about the true range while fresh (the controller itself still asks for no flywheel speed);
     * more than CameraServo.MAX_FRAME_AGE_SEC after the last view it is NaN.
     */
    @Test
    public void theControllerReportsAFreshSightingOfTheUpCellWhileIdle() {
        ShootWorld s = fused();
        for (int i = 0; i < 10; i++) {
            s.step();
        }
        assertEquals(AutoShootController.State.IDLE, s.controller.state());
        assertEquals("IDLE asks for no flywheel speed", 0.0, s.last.flywheelTargetTps, 0.0);
        double seen = s.controller.upCellRangeSeenLately(s.t);
        assertFalse("seen", Double.isNaN(seen));
        assertEquals(trueRange(s), seen, 2.0);
        assertTrue("well inside the pre-spin range", seen <= AutoAimSettings.AutoShoot.PRESPIN_MAX_RANGE_IN);

        s.cameraAlive = false;
        s.step();
        assertFalse("one loop without a view is still fresh", Double.isNaN(s.controller.upCellRangeSeenLately(s.t)));
        while (s.t < s.lastFrameAt + BioBuzzConstants.CameraServo.MAX_FRAME_AGE_SEC + 0.05) {
            s.step();
        }
        assertTrue("too old", Double.isNaN(s.controller.upCellRangeSeenLately(s.t)));
    }

    /**
     * Situation: the camera servo is switched off and the camera may only turn the robot (cameraSawCellLately would say no).
     * Expected: the sighting is still reported: the pre-spin needs only the camera's view.
     */
    @Test
    public void theSightingDoesNotNeedTheCameraServo() {
        ShootWorld s = new ShootWorld(Alliance.RED, offTheAnchor(), false);
        s.ctrlCfg.fused = true;
        s.ctrlCfg.cameraOnly = false;
        s.ctrlCfg.cameraServo = false;
        s.ctrlCfg.servoMove = false;
        for (int i = 0; i < 5; i++) {
            s.step();
        }
        assertFalse(Double.isNaN(s.controller.upCellRangeSeenLately(s.t)));
    }

    /**
     * Situation: pre-spinning in the world (the flywheel reaches its shot-table speed while IDLE), then RT is pressed.
     * Expected: on the press loop the auto-score already asks for the shot-table speed (never 0), so the fast wheel is kept.
     */
    @Test
    public void rtAfterAPreSpinKeepsTheFastWheel() {
        ShootWorld s = fused();
        PreSpin p = new PreSpin(shipped(), s.table);
        for (int i = 0; i < 100; i++) {
            s.step();
            double tps = p.update(s.t, false, s.controller.upCellRangeSeenLately(s.t));
            s.flyV = tps;                          // BioBuzzRobot holds the pre-spin speed (the world's flywheel ignores IDLE)
        }
        assertTrue(p.active());
        s.held = true;
        s.step();
        assertTrue("the auto-score is running: " + s.last.state, s.last.state != AutoShootController.State.IDLE);
        assertEquals("the same shot-table speed as the pre-spin", p.targetTps(), s.last.flywheelTargetTps, 0.0);
        assertTrue(s.last.flywheelTargetTps > 0.0);
    }
}
