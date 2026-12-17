package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Tests {@link PoseStore}, which carries the robot's pose, alliance and HIVE belief from one OpMode to the next.
 * It keeps its data in {@code static} fields and takes the time in nanoseconds, so the tests use made-up times.
 */
public class PoseStoreTest {
    /** Nanoseconds in one second (the TeleOp feeds PoseStore {@code System.nanoTime()}). */
    private static final long SEC = 1_000_000_000L;

    /** Empties the static store after every test, so tests do not affect each other. */
    @After
    public void clean() {
        PoseStore.clear();
    }

    /**
     * Situation: saved at t = 100 s, loaded 30 s later, 400 s later, and at t = 50 s (before the save), with a 300 s age limit.
     * Expected: the 30 s load returns the same pose, alliance, up side and flag; the others (too old, clock went backwards) return null.
     */
    @Test
    public void aFreshSnapshotComesBackAndAnOldOneDoesNot() {
        Pose2 p = Pose2.ofDegrees(60, 20, -90);
        PoseStore.save(p, Alliance.RED, Side.REAR, true, 100 * SEC);
        PoseStore.Snapshot s = PoseStore.load(130 * SEC, 300.0);
        assertNotNull(s);
        // the very same Pose2 object, not a copy
        assertSame(p, s.pose);
        assertEquals(Alliance.RED, s.alliance);
        assertEquals(Side.REAR, s.hiveUpSide);
        assertTrue(s.hiveConfirmed);
        assertNull("older than the limit", PoseStore.load(500 * SEC, 300.0));
        assertNull("a clock that went backwards is never trusted", PoseStore.load(50 * SEC, 300.0));
    }

    /**
     * Situation: AUTO saves what the UP cell holds (3 NECTAR, 2 of our POLLEN); then an old-style save without it.
     * Expected: the first comes back with the fill; the second has none (-1), so the TeleOp shows "?".
     */
    @Test
    public void theHiveFillComesBackOnlyWhenSaved() {
        PoseStore.save(Pose2.ofDegrees(60, 20, -90), Alliance.RED, Side.AUDIENCE, true, 3, 2, 100 * SEC);
        PoseStore.Snapshot s = PoseStore.load(101 * SEC, 300.0);
        assertTrue(s.hasHiveFill());
        assertEquals(3, s.hiveNectar);
        assertEquals(2, s.hivePollenOurs);
        assertEquals(Side.AUDIENCE, s.hiveUpSide);
        PoseStore.save(Pose2.ofDegrees(60, 20, -90), Alliance.RED, Side.AUDIENCE, true, 200 * SEC);
        s = PoseStore.load(201 * SEC, 300.0);
        assertFalse(s.hasHiveFill());
        assertEquals(-1, s.hiveNectar);
        assertEquals(-1, s.hivePollenOurs);
    }

    /**
     * Situation: nothing saved; then a snapshot is saved and clear() is called.
     * Expected: load gives null both times (nothing carries over).
     */
    @Test
    public void nothingSavedAndClearBothGiveNull() {
        assertNull(PoseStore.load(1, 300.0));
        PoseStore.save(Pose2.ofDegrees(1, 2, 3), Alliance.BLUE, Side.AUDIENCE, false, 0);
        PoseStore.clear();
        assertNull(PoseStore.load(1, 300.0));
    }

    /**
     * Situation: a snapshot saved at t = 100 s; a TeleOp starts from it (markStartUsed); later a new save; then clear().
     * Expected: loadStart gives it before the TeleOp starts and null after (a restart must not start from it again), while load
     * still gives it (the alliance carries over). The next save is offered again; clear() forgets the mark.
     */
    @Test
    public void aStartPoseIsOfferedUntilATeleOpStartsFromIt() {
        Pose2 p = Pose2.ofDegrees(60, 20, -90);
        PoseStore.save(p, Alliance.RED, Side.AUDIENCE, true, 100 * SEC);
        assertSame(p, PoseStore.loadStart(105 * SEC, 30.0).pose);
        assertNull("too old", PoseStore.loadStart(140 * SEC, 30.0));
        PoseStore.markStartUsed();
        assertNull("used by a TeleOp", PoseStore.loadStart(106 * SEC, 30.0));
        assertSame("the alliance still carries over", p, PoseStore.load(106 * SEC, 300.0).pose);

        Pose2 q = Pose2.ofDegrees(30, 100, 0);
        PoseStore.save(q, Alliance.BLUE, Side.REAR, false, 200 * SEC);
        assertSame("a new save is offered again", q, PoseStore.loadStart(201 * SEC, 30.0).pose);
        PoseStore.markStartUsed();
        PoseStore.clear();
        PoseStore.save(p, Alliance.RED, Side.AUDIENCE, true, 300 * SEC);
        assertNotNull(PoseStore.loadStart(301 * SEC, 30.0));
    }
}
