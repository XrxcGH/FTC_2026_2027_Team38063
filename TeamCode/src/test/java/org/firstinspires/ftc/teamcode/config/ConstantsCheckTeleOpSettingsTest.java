package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The Manual TeleOp shovel rules and BioBuzzRobot's stick settings in {@link ConstantsCheck}. */
public class ConstantsCheckTeleOpSettingsTest {

    /**
     * Situation: on Kinetic EXTENDED_DEG = 80 while COLLECT_JOG_DEG = 90 (both inside their Kinetic ranges): a jog would stow the
     * shovel. Expected: BioBuzzRobot and the autos (they jog) refuse; Manual TeleOp (never jogs) still starts.
     */
    @Test
    public void aJogSettingNeverStopsManualTeleOp() {
        double out = BioBuzzConstants.Shovel.EXTENDED_DEG;
        double jog = BioBuzzConstants.Shovel.COLLECT_JOG_DEG;
        try {
            BioBuzzConstants.Shovel.EXTENDED_DEG = 80.0;
            BioBuzzConstants.Shovel.COLLECT_JOG_DEG = 90.0;
            ConstantsCheck.Report manual = ConstantsCheck.runManual();
            assertTrue(manual.errors.toString(), manual.ok());
            assertTrue(ConstantsCheck.runBioBuzz().errors.toString().contains("COLLECT_JOG_DEG"));
            assertTrue(ConstantsCheck.run().errors.toString().contains("COLLECT_JOG_DEG"));
        } finally {
            BioBuzzConstants.Shovel.EXTENDED_DEG = out;
            BioBuzzConstants.Shovel.COLLECT_JOG_DEG = jog;
        }
    }

    /**
     * Situation: STOP_SERVO_DEG + EXTENDED_DEG past the servo's 300 deg (a rule between two settings).
     * Expected: a warning for Manual TeleOp (it still starts), an error for BioBuzzRobot.
     */
    @Test
    public void pastTheServoRangeIsOnlyAWarningForManual() {
        double stop = BioBuzzConstants.Shovel.STOP_SERVO_DEG;
        double out = BioBuzzConstants.Shovel.EXTENDED_DEG;
        try {
            BioBuzzConstants.Shovel.EXTENDED_DEG = 180.0;
            BioBuzzConstants.Shovel.STOP_SERVO_DEG = BioBuzzConstants.Shovel.SERVO_RANGE_DEG - 180.0 + 5.0;     // 5 deg past the end
            assertTrue("each setting alone is allowed", BioBuzzConstants.Shovel.STOP_SERVO_DEG <= ConstantsCheck.SHOVEL_STOP_MAX_DEG);
            ConstantsCheck.Report manual = ConstantsCheck.runManual();
            assertTrue(manual.errors.toString(), manual.ok());
            assertTrue(manual.warnings.toString(), manual.warnings.toString().contains("past the servo"));
            assertTrue(ConstantsCheck.runBioBuzz().errors.toString().contains("past the servo"));
        } finally {
            BioBuzzConstants.Shovel.STOP_SERVO_DEG = stop;
            BioBuzzConstants.Shovel.EXTENDED_DEG = out;
        }
    }

    /** Situation: dead zone 0 (allowed), 1 or negative; kept turn share -0.1 or 1.5. Expected: only the bad ones are errors. */
    @Test
    public void stickSettings() {
        assertTrue(errors(0.0, 0.3).equals("[]"));
        assertTrue(errors(0.05, 0.0).equals("[]"));
        assertTrue(errors(0.05, 1.0).equals("[]"));
        assertTrue(errors(1.0, 0.3).contains("BIOBUZZROBOT_STICK_DEADBAND"));
        assertTrue(errors(-0.1, 0.3).contains("BIOBUZZROBOT_STICK_DEADBAND"));
        assertTrue(errors(0.05, -0.1).contains("BIOBUZZROBOT_TURN_WHILE_DRIVING"));
        assertTrue(errors(0.05, 1.5).contains("BIOBUZZROBOT_TURN_WHILE_DRIVING"));
        assertFalse(ConstantsCheck.runBioBuzz().errors.toString(), ConstantsCheck.runBioBuzz().errors.toString().contains("BIOBUZZROBOT_"));
    }

    private static String errors(double deadband, double turn) {
        ConstantsCheck.Report r = new ConstantsCheck.Report();
        ConstantsCheck.checkBioBuzzSticks(r, deadband, turn);
        return r.errors.toString();
    }
}
