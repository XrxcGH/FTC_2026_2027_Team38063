package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.ConstantsCheck;

/** The INIT checks of the live park margins, the park guard time factor and the LINEAR turn share. */
public class RunSettingsParkCheckTest {

    private static ConstantsCheck.Report margins(double guardSec, double lateVolleySec, double factor) {
        return margins(guardSec, lateVolleySec, lateVolleySec, factor);
    }

    /** guard spare, runner's late spare, the plans' tip-wait margin (s), guard time factor. */
    private static ConstantsCheck.Report margins(double guardSec, double runSec, double planSec, double factor) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        RunSettingsCheck.checkParkMargins(r, guardSec, runSec, planSec, factor);
        return r;
    }

    /** Situation: margins 0 to 2 s (0.2 s is the shipped run-time spare), factor 1 to 2. Expected: no error, no warning. */
    @Test
    public void marginsFromZeroToTwoSecondsAndFactorsFromOneToTwoPass() {
        for (double sec : new double[]{0.0, 0.3, 2.0}) {
            for (double factor : new double[]{1.0, 1.5, 2.0}) {
                ConstantsCheck.Report r = margins(sec, sec, factor);
                assertTrue(sec + " s, x" + factor + ": " + r.errors + r.warnings, r.errors.isEmpty() && r.warnings.isEmpty());
            }
        }
    }

    /** Situation: a negative or too big margin, a factor below 1. Expected: one error naming that setting. */
    @Test
    public void aMarginOutsideZeroToTwoOrAFactorBelowOneIsAnError() {
        assertTrue(margins(-0.1, 0.0, 1.0).errors.toString().contains("PARK_GUARD_MARGIN_SEC"));
        assertTrue(margins(0.0, 2.1, 0.0, 1.0).errors.toString().contains("LATE_VOLLEY_RUN_MARGIN_SEC"));
        assertTrue(margins(0.0, -0.1, 0.0, 1.0).errors.toString().contains("LATE_VOLLEY_RUN_MARGIN_SEC"));
        assertTrue(margins(0.0, 0.0, 2.1, 1.0).errors.toString().contains("LATE_VOLLEY_PARK_MARGIN_SEC"));
        assertTrue(margins(0.0, 0.0, 0.9).errors.toString().contains("PARK_GUARD_TIME_FACTOR"));
        assertTrue(margins(0.0, 0.0, Double.NaN).errors.toString().contains("PARK_GUARD_TIME_FACTOR"));
        assertEquals(1, margins(-0.1, 0.0, 1.0).errors.size());
    }

    /** Situation: the LINEAR turn share. Expected: 1 passes; 0.3 to below 1 is only a warning (routes checked at 1); outside, an error. */
    @Test
    public void aLinearTurnShareOtherThanOneIsAWarningAndOutsideItsRangeAnError() {
        ConstantsCheck.Report one = new ConstantsCheck.Report();
        RunSettingsCheck.checkLinearTurn(one, 1.0);
        assertTrue(one.errors.isEmpty() && one.warnings.isEmpty());
        ConstantsCheck.Report tried = new ConstantsCheck.Report();
        RunSettingsCheck.checkLinearTurn(tried, 0.65);
        assertTrue(tried.errors.toString(), tried.errors.isEmpty());
        assertEquals(1, tried.warnings.size());
        for (double bad : new double[]{0.29, 1.01}) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            RunSettingsCheck.checkLinearTurn(r, bad);
            assertTrue(bad + "", r.errors.toString().contains("LINEAR_TURN_DONE_SHARE"));
        }
    }
}
