package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Tests {@link ConstantsCheck#checkShovelCollect}: the collect gaps leave room for the swinging shovel, and the drive in never puts
 * the front over the FLOWER plate.
 */
public class ConstantsCheckShovelCollectTest {
    /** Situation: the CAD shovel and front. Expected: the smallest allowed gap (4.5 in) is more than the swing past the front (4.42 in). */
    @Test
    public void theSmallestGapClearsTheSwingingShovel() {
        double swingPastFront = BioBuzzConstants.Robot.SHOVEL_SWING_REACH_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        assertTrue("4.5 in must clear " + swingPastFront + " in", ConstantsCheck.COLLECT_SWING_GAP_MIN_IN >= swingPastFront);
    }

    /** Situation: the shipped settings. Expected: no error. */
    @Test
    public void theShippedSettingsPass() {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkShovelCollect(r);
        assertTrue(r.errors.toString(), r.errors.isEmpty());
    }

    /** Situation: the shovel goes out 3 in from the plate, or stows 2 in from it. Expected: an error for each (the shovel would hit the FLOWER). */
    @Test
    public void aGapSmallerThanTheSwingIsAnError() {
        double standoff = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN;
        double driveIn = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN;
        double clear = BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN;
        try {
            BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN = 3.0;
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = 3.0;
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(r);
            assertTrue(r.errors.toString(), r.errors.toString().contains("Shovel.COLLECT_STANDOFF_IN ("));
            BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN = standoff;
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = driveIn;
            BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN = 2.0;
            ConstantsCheck.Report stow = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(stow);
            assertTrue(stow.errors.toString(), stow.errors.toString().contains("Shovel.CLEAR_BEFORE_STOW_IN ("));
        } finally {
            BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN = standoff;
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = driveIn;
            BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN = clear;
        }
    }

    /**
     * Situation: the shovel may go out 1 in (or 2 in) off the spot and 4 deg turned. Expected: a 5.0 in gap is an error (1 in toward
     * the FLOWER leaves 4.0 in, less than the 4.42 in swing); 6.0 in passes with 1 in and fails with 2 in; turned 0 deg needs less.
     */
    @Test
    public void theGapMustHoldTheSwingPlusTheLineUpTolerance() {
        assertTrue(errorsFor(5.0, 1.0, 4.0).contains("COLLECT_STANDOFF_IN = 5.00 in is too small"));
        assertTrue(errorsFor(6.0, 1.0, 4.0).isEmpty());
        assertTrue(errorsFor(6.0, 2.0, 4.0).contains("FLOWER_LINEUP_TOL_IN = 2.00 in"));
        assertTrue(errorsFor(5.5, 1.0, 0.0).isEmpty());
    }

    private static String errorsFor(double standoffIn, double tolIn, double turnDeg) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkCollectSwingGap(r, standoffIn, tolIn, turnDeg);
        return r.errors.isEmpty() ? "" : r.errors.toString();
    }

    /** Situation: a drive in 2 in longer than the standoff. Expected: an error (the front would end over the plate); equal is fine. */
    @Test
    public void aDriveInLongerThanTheStandoffIsAnError() {
        double driveIn = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN;
        try {
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN + 2.0;
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(r);
            assertTrue(r.errors.toString(), r.errors.toString().contains("over the FLOWER plate"));
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN;
            ConstantsCheck.Report equal = new ConstantsCheck.Report();
            ConstantsCheck.checkShovelCollect(equal);
            assertFalse(equal.errors.toString(), equal.errors.toString().contains("over the FLOWER plate"));
        } finally {
            BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN = driveIn;
        }
    }
}
