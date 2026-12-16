package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.util.List;

import org.firstinspires.ftc.teamcode.logic.shooting.ManualRules;
import org.junit.After;
import org.junit.Test;

/**
 * Rules between two settings (no Kinetic range can hold them). Kinetic accepts each value alone, so the pair must never stop
 * Manual TeleOp (runManual: a warning) or an auto (run: a warning). Only BioBuzzRobot (runBioBuzz) stops on a TeleOp setting.
 */
public class CrossFieldSettingsTest {
    // Shipped values, put back after every test.
    private static final double SPEED_MIN = BioBuzzConstants.Shooter.MANUAL_SPEED_MIN_TPS;
    private static final double SPEED_MAX = BioBuzzConstants.Shooter.MANUAL_SPEED_MAX_TPS;
    private static final double SPEED_STEP = BioBuzzConstants.Shooter.MANUAL_SPEED_STEP_TPS;
    private static final int TARGET = BioBuzzConstants.Shooter.MANUAL_TARGET_TPS;
    private static final int GATE = BioBuzzConstants.Shooter.MANUAL_MIN_TPS;
    private static final Button SPEED_UP = Controls.SPEED_UP_BUTTON;
    private static final Button SHOOT = Controls.SHOOT_BUTTON;
    private static final Button PARK = Controls.PARK_BUTTON;
    private static final Button UNJAM_INDEXER = Controls.UNJAM_INDEXER_BUTTON;
    private static final Button REVERSE_INTAKE = Controls.REVERSE_INTAKE_BUTTON;
    private static final Button DRIVE_MODE = Controls.DRIVE_MODE_BUTTON;
    private static final Button HEADING_RESET = Controls.HEADING_RESET_BUTTON;
    private static final Button ALLIANCE_RED = Controls.ALLIANCE_RED_BUTTON;
    private static final double PARK_OVERLAP = AutoAimSettings.Park.MIN_OVERLAP_IN;
    private static final double START_Y = AutoAimSettings.Positioning.DEFAULT_START_Y_IN;
    private static final double SEAT_TOL = BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN;
    private static final double SEAT_TOL_DEG = BioBuzzConstants.Auto.FLOWER_SEAT_HEADING_TOLERANCE_DEG;

    @After
    public void restore() {
        BioBuzzConstants.Shooter.MANUAL_SPEED_MIN_TPS = SPEED_MIN;
        BioBuzzConstants.Shooter.MANUAL_SPEED_MAX_TPS = SPEED_MAX;
        BioBuzzConstants.Shooter.MANUAL_SPEED_STEP_TPS = SPEED_STEP;
        BioBuzzConstants.Shooter.MANUAL_TARGET_TPS = TARGET;
        BioBuzzConstants.Shooter.MANUAL_MIN_TPS = GATE;
        Controls.SPEED_UP_BUTTON = SPEED_UP;
        Controls.SHOOT_BUTTON = SHOOT;
        Controls.PARK_BUTTON = PARK;
        Controls.UNJAM_INDEXER_BUTTON = UNJAM_INDEXER;
        Controls.REVERSE_INTAKE_BUTTON = REVERSE_INTAKE;
        Controls.DRIVE_MODE_BUTTON = DRIVE_MODE;
        Controls.HEADING_RESET_BUTTON = HEADING_RESET;
        Controls.ALLIANCE_RED_BUTTON = ALLIANCE_RED;
        AutoAimSettings.Park.MIN_OVERLAP_IN = PARK_OVERLAP;
        AutoAimSettings.Positioning.DEFAULT_START_Y_IN = START_Y;
        BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN = SEAT_TOL;
        BioBuzzConstants.Auto.FLOWER_SEAT_HEADING_TOLERANCE_DEG = SEAT_TOL_DEG;
    }

    private static boolean mentions(List<String> lines, String word) {
        for (String line : lines) {
            if (line.contains(word)) {
                return true;
            }
        }
        return false;
    }

    /** The Manual TeleOp case: no error in runManual() or run(), a warning naming {@code word}; BioBuzzRobot stops on it. */
    private static void onlyWarnsOutsideBioBuzzRobot(String word) {
        ConstantsCheck.Report manual = ConstantsCheck.runManual();
        assertTrue("Manual TeleOp would not start: " + manual.errors, manual.ok());
        assertTrue("no Manual TeleOp warning about " + word + ": " + manual.warnings, mentions(manual.warnings, word));
        onlyWarnsForAutos(word);
    }

    /** The auto case: no error in run(), a warning naming {@code word}; runBioBuzz() calls it an error. */
    private static void onlyWarnsForAutos(String word) {
        ConstantsCheck.Report auto = ConstantsCheck.run();
        assertTrue("the autos would not start: " + auto.errors, auto.ok());
        assertTrue("no auto warning about " + word + ": " + auto.warnings, mentions(auto.warnings, word));
        assertTrue("BioBuzzRobot should stop on " + word, mentions(ConstantsCheck.runBioBuzz().errors, word));
    }

    /** Situation: D-pad speed range upside down (min 1700 above max 1600). Expected: warnings only; the D-pad changes nothing. */
    @Test
    public void anUpsideDownSpeedRangeOnlyWarns() {
        BioBuzzConstants.Shooter.MANUAL_SPEED_MIN_TPS = 1700.0;
        onlyWarnsOutsideBioBuzzRobot("must be below Shooter.MANUAL_SPEED_MAX_TPS");
        assertEquals(1300.0, ManualRules.trimShootSpeed(1300.0, 1, 25.0, 1700.0, 1600.0), 0.0);
        assertEquals(1300.0, ManualRules.normalShootSpeed(1300.0, 1700.0, 1600.0), 0.0);
    }

    /** Situation: normal speed 2000 outside the D-pad range 800-1600. Expected: warnings only; Manual TeleOp shoots at 1600. */
    @Test
    public void aTargetOutsideTheSpeedRangeOnlyWarnsAndIsClamped() {
        BioBuzzConstants.Shooter.MANUAL_TARGET_TPS = 2000;
        onlyWarnsOutsideBioBuzzRobot("Shooter.MANUAL_TARGET_TPS (2000");
        assertEquals(1600.0, ManualRules.normalShootSpeed(2000.0, 800.0, 1600.0), 0.0);
        assertEquals(800.0, ManualRules.normalShootSpeed(100.0, 800.0, 1600.0), 0.0);
        assertEquals(1300.0, ManualRules.normalShootSpeed(1300.0, 800.0, 1600.0), 0.0);
    }

    /** Situation: step 1000 ticks/s, more than half the 800-1600 range. Expected: warnings only; a press still stays in the range. */
    @Test
    public void aStepLargerThanHalfTheRangeOnlyWarns() {
        BioBuzzConstants.Shooter.MANUAL_SPEED_STEP_TPS = 1000.0;
        onlyWarnsOutsideBioBuzzRobot("Shooter.MANUAL_SPEED_STEP_TPS (1000");
        assertEquals(1600.0, ManualRules.trimShootSpeed(1300.0, 1, 1000.0, 800.0, 1600.0), 0.0);
    }

    /** Situation: RT feed gate 1300 at target 1300 (the feeder would never run). Expected: warnings only (BioBuzzRobot: error). */
    @Test
    public void aFeedGateAtTheTargetOnlyWarns() {
        BioBuzzConstants.Shooter.MANUAL_MIN_TPS = 1300;
        onlyWarnsOutsideBioBuzzRobot("Shooter.MANUAL_MIN_TPS (1300");
    }

    /** Situation: D-pad up (speed up) also made the slow-mode button. Expected: warnings only. */
    @Test
    public void twoManualJobsOnOneButtonOnlyWarn() {
        Controls.SPEED_UP_BUTTON = Controls.SLOW_MODE_BUTTON;
        onlyWarnsOutsideBioBuzzRobot("two jobs on one button");
    }

    /** Situation: TeleOp-only pairs an auto never uses (buttons, park assist, default start). Expected: run() only warns. */
    @Test
    public void teleOpOnlyPairsNeverStopAnAuto() {
        Controls.SHOOT_BUTTON = Controls.DRIVE_MODE_BUTTON;
        onlyWarnsForAutos("Controls assigns the button");
        restore();
        Controls.PARK_BUTTON = Controls.INTAKE_BUTTON;
        onlyWarnsForAutos("Controls.PARK_BUTTON");
        restore();
        Controls.UNJAM_INDEXER_BUTTON = Controls.UNJAM_SHOOTER_BUTTON;
        onlyWarnsForAutos("are the same button");
        restore();
        Controls.REVERSE_INTAKE_BUTTON = Controls.HEADING_RESET_BUTTON;
        onlyWarnsForAutos("An intake reverse button");
        restore();
        AutoAimSettings.Park.MIN_OVERLAP_IN = 0.01;          // Kinetic allows it; less than PARK_MIN_OVERLAP_IN + ARRIVE_IN
        onlyWarnsForAutos("AutoAimSettings.Park.MIN_OVERLAP_IN");
        restore();
        AutoAimSettings.Positioning.DEFAULT_START_Y_IN = 0.0;  // center of rotation on the wall: the robot is through it
        onlyWarnsForAutos("DEFAULT_START_*");
    }

    /**
     * Situation (review): the drive-mode switch set back to its old default D-pad right, which is also the BLUE alliance button (and
     * the same for the heading zero and a reverse button). BioBuzzRobot reads the alliance buttons only at INIT and these only after
     * PLAY, so they never clash. Expected: BioBuzzRobot starts. Two jobs read at the same time (drive mode and shoot after PLAY;
     * an alliance and shoot at INIT) still stop it.
     */
    @Test
    public void anInitOnlyButtonMayShareAPlayOnlyButtonInBioBuzzRobot() {
        Controls.DRIVE_MODE_BUTTON = Controls.ALLIANCE_BLUE_BUTTON;
        ConstantsCheck.Report bio = ConstantsCheck.runBioBuzz();
        assertTrue("BioBuzzRobot would not start: " + bio.errors, bio.ok());
        restore();
        Controls.HEADING_RESET_BUTTON = Controls.ALLIANCE_BLUE_BUTTON;
        bio = ConstantsCheck.runBioBuzz();
        assertTrue("BioBuzzRobot would not start: " + bio.errors, bio.ok());
        restore();
        Controls.REVERSE_INTAKE_BUTTON = Controls.ALLIANCE_BLUE_BUTTON;
        bio = ConstantsCheck.runBioBuzz();
        assertTrue("BioBuzzRobot would not start: " + bio.errors, bio.ok());
        restore();
        Controls.DRIVE_MODE_BUTTON = Controls.SHOOT_BUTTON;
        assertTrue(mentions(ConstantsCheck.runBioBuzz().errors, "Controls assigns the button"));
        restore();
        Controls.ALLIANCE_RED_BUTTON = Controls.SHOOT_BUTTON;
        assertTrue(mentions(ConstantsCheck.runBioBuzz().errors, "Controls assigns the button"));
    }

    /** The BioBuzzRobot case for an auto-only pair: run() (autos) stops on it; runBioBuzz() starts with a warning. */
    private static void onlyWarnsInBioBuzzRobot(String word) {
        assertTrue("the autos should stop on " + word, mentions(ConstantsCheck.run().errors, word));
        ConstantsCheck.Report bio = ConstantsCheck.runBioBuzz();
        assertTrue("BioBuzzRobot would not start: " + bio.errors, bio.ok());
        assertTrue("no BioBuzzRobot warning about " + word + ": " + bio.warnings, mentions(bio.warnings, word));
    }

    /**
     * Situation: an AUTO FLOWER seating tolerance set to 0 (position, then heading). Expected: the autos stop; BioBuzzRobot never
     * seats on a collect spot, so it starts with a warning.
     */
    @Test
    public void anAutoOnlyPairOnlyWarnsInBioBuzzRobot() {
        BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN = 0.0;
        onlyWarnsInBioBuzzRobot("Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN (");
        restore();
        BioBuzzConstants.Auto.FLOWER_SEAT_HEADING_TOLERANCE_DEG = 0.0;
        onlyWarnsInBioBuzzRobot("Auto.FLOWER_SEAT_HEADING_TOLERANCE_DEG (");
    }

    /** Situation: each BioBuzzRobot stick flip set true or false on Kinetic. Expected: a plain switch, so BioBuzzRobot always starts. */
    @Test
    public void everyStickFlipKineticCanSaveStartsBioBuzzRobot() throws Exception {
        for (String name : new String[]{"BIOBUZZROBOT_FORWARD_REVERSED", "BIOBUZZROBOT_STRAFE_REVERSED", "BIOBUZZROBOT_TURN_REVERSED"}) {
            Field f = BioBuzzConstants.Driving.class.getField(name);
            assertEquals(name + " must be true / false", boolean.class, f.getType());
            boolean shipped = f.getBoolean(null);
            try {
                for (boolean value : new boolean[]{false, true}) {
                    f.setBoolean(null, value);
                    ConstantsCheck.Report bio = ConstantsCheck.runBioBuzz();
                    assertTrue(name + " = " + value + " stops BioBuzzRobot: " + bio.errors, bio.ok());
                }
            } finally {
                f.setBoolean(null, shipped);
            }
        }
    }

    /** Situation: the shipped settings. Expected: no Manual TeleOp warning, and the normal speed is MANUAL_TARGET_TPS itself. */
    @Test
    public void theShippedSettingsGiveNoManualWarning() {
        assertTrue(ConstantsCheck.runManual().warnings.toString(), ConstantsCheck.runManual().warnings.isEmpty());
        assertEquals(TARGET, ManualRules.normalShootSpeed(TARGET, SPEED_MIN, SPEED_MAX), 0.0);
    }
}
