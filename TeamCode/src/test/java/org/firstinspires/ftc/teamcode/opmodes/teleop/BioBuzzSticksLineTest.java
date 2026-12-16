package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.Button;

/** Tests the BioBuzzRobot "Sticks" line: it must say what the sticks really do. */
public class BioBuzzSticksLineTest {

    /** Situation: Pedro/Pinpoint failed, so the backup drive runs. Expected: robot-centric, no field-centric or View hint. */
    @Test
    public void legacyDriveSaysRobotCentric() {
        String line = BioBuzzRobot.sticksLine(true, true, false, false, Button.DPAD_RIGHT, Button.BACK, Button.LEFT_BUMPER);
        assertTrue(line, line.startsWith("robot-centric, LEGACY"));
        assertTrue(line, line.contains(Button.LEFT_BUMPER.label() + " slow"));
        assertFalse(line, line.contains("FIELD"));
        assertFalse(line, line.contains(Button.BACK.label()));
    }

    /** Situation: Pedro works, field-centric, heading not known. Expected: the short lines. */
    @Test
    public void pedroDriveLineIsUnchanged() {
        assertEquals("FIELD (" + Button.DPAD_RIGHT.label() + " robot)  hold " + Button.BACK.label() + " to set heading",
                BioBuzzRobot.sticksLine(false, true, false, false, Button.DPAD_RIGHT, Button.BACK, Button.LEFT_BUMPER));
        assertEquals("robot-centric (assist)",
                BioBuzzRobot.sticksLine(false, true, true, true, Button.DPAD_RIGHT, Button.BACK, Button.LEFT_BUMPER));
        assertEquals("robot (" + Button.DPAD_RIGHT.label() + " field)",
                BioBuzzRobot.sticksLine(false, false, false, true, Button.DPAD_RIGHT, Button.BACK, Button.LEFT_BUMPER));
    }
}
