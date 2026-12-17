package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

/** {@link PoseStore}'s note that AUTO left the shovel out in a FLOWER. */
public class PoseStoreShovelTest {
    private static final long S = 1_000_000_000L;

    @After
    public void clear() {
        PoseStore.clear();
    }

    /** Situation: AUTO stopped with the shovel out. Expected: a TeleOp 10 s later sees it; not after 40 s (limit 30 s). */
    @Test
    public void aFreshNoteIsSeen() {
        PoseStore.saveShovelOut(true, 100 * S);
        assertTrue(PoseStore.shovelLeftOut(110 * S, 30.0));
        assertFalse(PoseStore.shovelLeftOut(140 * S, 30.0));
        assertFalse("saved in the future", PoseStore.shovelLeftOut(90 * S, 30.0));
    }

    /** Situation: AUTO stopped with the shovel stowed, or a TeleOp already backed clear. Expected: no note. */
    @Test
    public void stowedOrClearedIsNoNote() {
        PoseStore.saveShovelOut(false, 100 * S);
        assertFalse(PoseStore.shovelLeftOut(101 * S, 30.0));
        PoseStore.saveShovelOut(true, 100 * S);
        PoseStore.clearShovelOut();
        assertFalse(PoseStore.shovelLeftOut(101 * S, 30.0));
    }

    /** Situation: a new pose is saved after the shovel note. Expected: the note stays (the pose save does not touch it). */
    @Test
    public void aPoseSaveKeepsTheNote() {
        PoseStore.saveShovelOut(true, 100 * S);
        PoseStore.save(null, org.firstinspires.ftc.teamcode.logic.field.Alliance.RED, null, false, 100 * S);
        assertTrue(PoseStore.shovelLeftOut(101 * S, 30.0));
    }
}
