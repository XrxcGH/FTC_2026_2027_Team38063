package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Driving and turning at once in BioBuzzRobot: the drive keeps its power, the turn gets what is left (at least its kept share). */
public class DriveFirstMixTest {
    private static final double EPS = 1e-9;

    @Test
    public void lessThanFullPowerIsUnchanged() {
        double[] m = BioBuzzRobot.driveFirst(0.5, 0.0, 0.4, 0.3);
        assertEquals(0.5, m[0], EPS);
        assertEquals(0.4, m[2], EPS);
    }

    @Test
    public void fullDriveAndFullTurnKeepsTheDrive() {
        double[] m = BioBuzzRobot.driveFirst(1.0, 0.0, -1.0, 0.3);
        assertEquals(0.7, m[0], EPS);      // was 0.5 with the even split
        assertEquals(-0.3, m[2], EPS);     // the kept share of the turn, its sign kept
    }

    @Test
    public void partDriveLeavesTheRestToTheTurn() {
        double[] m = BioBuzzRobot.driveFirst(0.6, 0.0, 1.0, 0.3);
        assertEquals(0.6, m[0], EPS);
        assertEquals(0.4, m[2], EPS);
    }

    @Test
    public void neverAsksMoreThanAWheelHas() {
        for (double f = -1; f <= 1; f += 0.25) {
            for (double s = -1; s <= 1; s += 0.25) {
                for (double t = -1; t <= 1; t += 0.25) {
                    double[] m = BioBuzzRobot.driveFirst(f, s, t, 0.3);
                    double sum = Math.abs(f) + Math.abs(s) + Math.abs(t);
                    assertTrue(Math.abs(m[0]) + Math.abs(m[1]) + Math.abs(m[2]) <= Math.max(1.0, sum) + EPS);
                    if (sum > 1.0) {
                        assertTrue(Math.abs(m[0]) + Math.abs(m[1]) + Math.abs(m[2]) <= 1.0 + EPS);
                    }
                }
            }
        }
    }

    @Test
    public void keptShareOneIsTheOldEvenSplit() {
        double[] m = BioBuzzRobot.driveFirst(1.0, 0.0, 1.0, 1.0);
        assertEquals(1.0, m[0], EPS);      // unchanged here; the wheels scale both to half
        assertEquals(1.0, m[2], EPS);
    }
}
