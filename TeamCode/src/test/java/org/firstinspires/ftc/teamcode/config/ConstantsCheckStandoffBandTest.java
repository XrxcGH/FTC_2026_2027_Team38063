package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/**
 * Tests {@link ConstantsCheck#checkStandoffBand}: the route checker's standoff band must stay inside the shot table's ranges.
 */
public class ConstantsCheckStandoffBandTest {
    /** Situation: the shipped band and table. Expected: both 33 to 43 in (the ranges the user chose), cone 50 deg each side, no warning. */
    @Test
    public void theShippedBandIsTheMeasuredTable() {
        ShotTable table = ShotTable.fromConstants();
        assertEquals(33.0, AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN, 1e-9);
        assertEquals(43.0, AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN, 1e-9);
        assertEquals(50.0, AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG, 1e-9);
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkStandoffBand(r, AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN, AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN,
                table.minRange(), table.maxRange());
        assertTrue(r.warnings.toString(), r.warnings.isEmpty());
    }

    /** Situation: a band 1 in past either end of the table. Expected: one warning each, naming both constants. */
    @Test
    public void aBandPastTheTableIsAWarning() {
        ConstantsCheck.Report far = new ConstantsCheck.Report();
        ConstantsCheck.checkStandoffBand(far, 30.0, 44.0, 30.0, 43.0);
        assertEquals(far.warnings.toString(), 1, far.warnings.size());
        assertTrue(far.warnings.get(0), far.warnings.get(0).contains("SHOOT_STANDOFF_MAX_IN") && far.warnings.get(0).contains("SHOT_TABLE"));
        ConstantsCheck.Report near = new ConstantsCheck.Report();
        ConstantsCheck.checkStandoffBand(near, 29.0, 43.0, 30.0, 43.0);
        assertEquals(near.warnings.toString(), 1, near.warnings.size());
        assertTrue(near.errors.isEmpty());
    }

    /** Situation: the shipped nominal standoff, then 34 in (0.5 in under the 34.5 in range band). Expected: no warning, then one. */
    @Test
    public void theNominalStandoffIsInsideTheRobotsRangeBand() {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkNominalStandoff(r, AutoPlanning.Checker.SHOOT_STANDOFF_NOMINAL_IN, AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN,
                AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN, BioBuzzConstants.Shooter.RANGE_MARGIN_IN);
        assertTrue(r.warnings.toString(), r.warnings.isEmpty());
        ConstantsCheck.Report close = new ConstantsCheck.Report();
        ConstantsCheck.checkNominalStandoff(close, 34.0, 33.0, 43.0, 1.5);
        assertEquals(close.warnings.toString(), 1, close.warnings.size());
        assertTrue(close.warnings.get(0), close.warnings.get(0).contains("SHOOT_STANDOFF_NOMINAL_IN"));
    }
}
