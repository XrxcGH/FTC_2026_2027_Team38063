package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;

/**
 * Tests the Manual TeleOp rules: a jam button always works, shooting never runs with intaking, nothing held means nothing runs.
 */
public class ManualRulesTest {

    /** Situation: all 32 combinations of the five inputs. Expected: no combination breaks the priority rules. */
    @Test
    public void everyCombinationFollowsThePriorityRules() {
        for (int bits = 0; bits < 32; bits++) {
            boolean shootAsked = (bits & 1) != 0;
            boolean intakeAsked = (bits & 2) != 0;
            boolean indexerJam = (bits & 4) != 0;
            boolean shooterJam = (bits & 8) != 0;
            boolean rollerReverse = (bits & 16) != 0;
            ManualRules.Decision d = ManualRules.decide(shootAsked, intakeAsked, indexerJam, shooterJam, rollerReverse);
            String what = "shoot=" + shootAsked + " intake=" + intakeAsked + " indexerJam=" + indexerJam + " shooterJam=" + shooterJam
                    + " rollerReverse=" + rollerReverse;
            boolean clearing = indexerJam || shooterJam;
            assertEquals(what + ": the indexer reverse button always works", indexerJam, d.reverseIndexer);
            assertEquals(what + ": the shooter reverse button always works", shooterJam, d.reverseShooter);
            if (rollerReverse) {
                assertEquals(what + ": the roller reverse button always works", -1, d.rollerDirection);
            }
            assertEquals(what, shootAsked && !clearing, d.shoot);
            if (d.shoot || clearing) {
                assertTrue(what + ": nothing pulls in while shooting or clearing a jam", d.rollerDirection <= 0);
            }
            if (!intakeAsked && !rollerReverse) {
                assertEquals(what, 0, d.rollerDirection);
            }
        }
    }

    /** Situation: intake button and roller reverse held. Expected: the roller pushes out. */
    @Test
    public void theReverseButtonBeatsPullingIn() {
        ManualRules.Decision d = ManualRules.decide(false, true, false, false, true);
        assertEquals(-1, d.rollerDirection);
        assertTrue(d.pushingOut());
        assertFalse(d.pullingIn());
    }

    /** Situation: only the intake button held. Expected: the roller pulls POLLEN in (direction 1), nothing else runs. */
    @Test
    public void theIntakeButtonAlonePullsIn() {
        ManualRules.Decision d = ManualRules.decide(false, true, false, false, false);
        assertEquals(1, d.rollerDirection);
        assertTrue(d.pullingIn());
        assertFalse(d.pushingOut());
        assertFalse(d.shoot);
        assertFalse(d.reverseIndexer);
        assertFalse(d.reverseShooter);
    }

    /**
     * Situation: feeder gate (flywheel speed in ticks/s needed before feeding) at different shooting speeds.
     * Expected: normal speed gives MANUAL_MIN_TPS; at any trimmed speed the gate is the same share of it, always below it.
     */
    @Test
    public void theFeederGateFollowsTheShootingSpeed() {
        double min = BioBuzzConstants.Shooter.MANUAL_MIN_TPS;
        double normal = BioBuzzConstants.Shooter.MANUAL_TARGET_TPS;
        assertEquals("at the normal speed the gate is the tested one", min, ManualRules.feedThresholdTps(normal, min, normal), 1e-9);
        for (double speed = BioBuzzConstants.Shooter.MANUAL_SPEED_MIN_TPS; speed <= BioBuzzConstants.Shooter.MANUAL_SPEED_MAX_TPS; speed += 25.0) {
            double gate = ManualRules.feedThresholdTps(speed, min, normal);
            assertTrue("the gate (" + gate + ") must be below the shooting speed " + speed, gate < speed);
            assertEquals("the gate is the same share of the speed", min / normal, gate / speed, 1e-9);
        }
        assertTrue("a trimmed-up speed raises the gate", ManualRules.feedThresholdTps(1600.0, min, normal) > min);
        assertTrue("a trimmed-down speed lowers the gate", ManualRules.feedThresholdTps(800.0, min, normal) < min);
    }

    /** Situation: the Manual-only startup check with the shipped constants. Expected: no errors. */
    @Test
    public void theShippedManualSettingsPassTheManualOnlyCheck() {
        ConstantsCheck.Report report = ConstantsCheck.runManual();
        assertTrue(report.errors.toString(), report.ok());
    }

    /**
     * Situation: trigger threshold and jam powers, good and bad values.
     * Expected: shipped values pass; a threshold of 0, 1 or more, or below 0, and a jam power of zero or above the limit are reported.
     */
    @Test
    public void theTriggerThresholdAndJamPowersAreChecked() {
        ConstantsCheck.Report good = new ConstantsCheck.Report();
        ConstantsCheck.checkTriggerThreshold(good, BioBuzzConstants.Driving.TRIGGER_THRESHOLD);
        ConstantsCheck.checkJamPowers(good, BioBuzzConstants.Shooter.FEEDER_REVERSE_POWER, BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER,
                Controls.UNJAM_MAX_POWER);
        assertTrue(good.errors.toString(), good.errors.isEmpty());
        for (double bad : new double[]{0.0, 1.0, 1.5, -0.2}) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            ConstantsCheck.checkTriggerThreshold(r, bad);
            assertContains(r.errors.toString(), "TRIGGER_THRESHOLD");
        }
        ConstantsCheck.Report jam = new ConstantsCheck.Report();
        ConstantsCheck.checkJamPowers(jam, 0.0, 0.9, 0.5);
        assertContains(jam.errors.toString(), "FEEDER_REVERSE_POWER");
        assertContains(jam.errors.toString(), "FLYWHEEL_UNJAM_POWER");
    }

    /** Situation: shoot trigger and the intake reverse button held. Expected: it shoots and the intake pushes out. */
    @Test
    public void pushingOutWorksWhileShooting() {
        ManualRules.Decision d = ManualRules.decide(true, false, false, false, true);
        assertTrue(d.shoot);
        assertEquals(-1, d.rollerDirection);
    }

    /** Situation: nothing held. Expected: no shooting, intake or jam clearing (the flywheel is told to stop, so it brakes). */
    @Test
    public void whenNothingIsHeldNothingRuns() {
        ManualRules.Decision d = ManualRules.decide(false, false, false, false, false);
        assertFalse(d.shoot);
        assertEquals(0, d.rollerDirection);
        assertFalse(d.reverseIndexer);
        assertFalse(d.reverseShooter);
    }

    /** Situation: shoot trigger held, then released. Expected: shoot is true while held and false as soon as it is released. */
    @Test
    public void shootingStopsTheMomentTheTriggerIsReleased() {
        assertTrue(ManualRules.decide(true, false, false, false, false).shoot);
        assertFalse(ManualRules.decide(false, false, false, false, false).shoot);
    }

    /** Situation: shooting speed raised and lowered with the speed buttons. Expected: one step per press, inside the allowed range. */
    @Test
    public void theShootingSpeedStepsAndStaysInsideTheRange() {
        double step = BioBuzzConstants.Shooter.MANUAL_SPEED_STEP_TPS;
        double min = BioBuzzConstants.Shooter.MANUAL_SPEED_MIN_TPS;
        double max = BioBuzzConstants.Shooter.MANUAL_SPEED_MAX_TPS;
        assertEquals(1225.0, ManualRules.trimShootSpeed(1200.0, 1, 25.0, 800.0, 1600.0), 1e-9);
        assertEquals(1175.0, ManualRules.trimShootSpeed(1200.0, -1, 25.0, 800.0, 1600.0), 1e-9);
        assertEquals(1600.0, ManualRules.trimShootSpeed(1590.0, 1, 25.0, 800.0, 1600.0), 1e-9);
        assertEquals(800.0, ManualRules.trimShootSpeed(810.0, -1, 25.0, 800.0, 1600.0), 1e-9);
        double speed = BioBuzzConstants.Shooter.MANUAL_TARGET_TPS;
        for (int i = 0; i < 1000; i++) {
            speed = ManualRules.trimShootSpeed(speed, 1, step, min, max);
        }
        assertEquals("a thousand presses up stop at the maximum", max, speed, 1e-9);
        for (int i = 0; i < 1000; i++) {
            speed = ManualRules.trimShootSpeed(speed, -1, step, min, max);
        }
        assertEquals("a thousand presses down stop at the minimum", min, speed, 1e-9);
    }

    /** Situation: shipped Manual TeleOp and jam button settings. Expected: no startup-check error, ten different buttons. */
    @Test
    public void theShippedManualSettingsPassTheStartupCheck() {
        ConstantsCheck.Report report = ConstantsCheck.run();
        for (String error : report.errors) {
            assertFalse("unexpected manual-controls error: " + error, error.contains("Manual.") || error.contains("MANUAL_TARGET_TPS")
                    || error.contains("REVERSE_POWER") || error.contains("intake reverse button"));
        }
        Button[] all = {Controls.SLOW_MODE_BUTTON, Controls.SPEED_UP_BUTTON,
                Controls.SPEED_DOWN_BUTTON, Controls.SPEED_RESET_BUTTON,
                Controls.UNJAM_INDEXER_BUTTON, Controls.UNJAM_SHOOTER_BUTTON,
                Controls.REVERSE_INTAKE_BUTTON, Controls.SHOVEL_BUTTON,
                Controls.DRIVE_MODE_BUTTON, Controls.HEADING_RESET_BUTTON};
        for (int i = 0; i < all.length; i++) {
            for (int j = i + 1; j < all.length; j++) {
                assertNotEquals("two manual buttons are the same: " + all[i], all[i], all[j]);
            }
        }
    }

    /**
     * Situation: bad values (zero slow mode, reversed range, unreachable maximum, speed outside range, big step, same button twice).
     * Expected: each is reported by name.
     */
    @Test
    public void badManualSettingsAreReported() {
        Button[] twoSame = {Button.LEFT_BUMPER, Button.LEFT_BUMPER};
        String[] names = {"Controls.SLOW_MODE_BUTTON", "Controls.UNJAM_INDEXER_BUTTON"};

        ConstantsCheck.Report good = new ConstantsCheck.Report();
        ConstantsCheck.checkManualControls(good, true, 0.35, 25.0, 800.0, 1600.0, 1200.0, new Button[]{Button.LEFT_BUMPER, Button.B}, names);
        assertTrue(good.errors.toString(), good.errors.isEmpty());

        assertContains(errorsFor(0.0, 25.0, 800.0, 1600.0, 1200.0), "SLOW_MODE_SCALE");
        assertContains(errorsFor(0.35, 25.0, 1600.0, 800.0, 1200.0), "MANUAL_SPEED_MIN_TPS");
        assertContains(errorsFor(0.35, 25.0, 800.0, 2900.0, 1200.0), "MANUAL_SPEED_MAX_TPS");
        assertContains(errorsFor(0.35, 25.0, 800.0, 1600.0, 1700.0), "MANUAL_TARGET_TPS");
        assertContains(errorsFor(0.35, 900.0, 800.0, 1600.0, 1200.0), "MANUAL_SPEED_STEP_TPS");
        ConstantsCheck.Report same = new ConstantsCheck.Report();
        ConstantsCheck.checkManualControls(same, true, 0.35, 25.0, 800.0, 1600.0, 1200.0, twoSame, names);
        assertContains(same.errors.toString(), "two jobs on one button");
    }

    /**
     * Situation: the roller reverse power, good and bad.
     * Expected: the shipped value and 1.0 pass; zero, negative and above 1 are reported.
     */
    @Test
    public void theReversePowerMustBeBetweenZeroAndOne() {
        ConstantsCheck.Report good = new ConstantsCheck.Report();
        ConstantsCheck.checkReversePowers(good, BioBuzzConstants.IntakePower.ROLLER_REVERSE_POWER);
        ConstantsCheck.checkReversePowers(good, 1.0);
        assertTrue(good.errors.toString(), good.errors.isEmpty());
        for (double bad : new double[]{0.0, -0.5, 1.5}) {
            ConstantsCheck.Report r = new ConstantsCheck.Report();
            ConstantsCheck.checkReversePowers(r, bad);
            assertContains(r.errors.toString(), "ROLLER_REVERSE_POWER");
            assertEquals(1, r.errors.size());
        }
    }

    private static String errorsFor(double slow, double step, double min, double max, double normal) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkManualControls(r, true, slow, step, min, max, normal, new Button[]{Button.LEFT_BUMPER, Button.B},
                new String[]{"Controls.SLOW_MODE_BUTTON", "Controls.UNJAM_SHOOTER_BUTTON"});
        return r.errors.toString();
    }

    private static void assertContains(String text, String part) {
        assertTrue("expected '" + part + "' in: " + text, text.contains(part));
    }
}
