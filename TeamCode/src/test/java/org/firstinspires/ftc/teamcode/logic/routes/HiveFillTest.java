package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Side;

/** Tests {@link HiveFill}: the whole-number count of what the UP cell holds (NECTAR + our POLLEN). */
public class HiveFillTest {

    /**
     * Situation: match start, AUDIENCE cell up.
     * Expected: 3 NECTAR = 5 POLLEN-equivalents, 3 POLLEN tip it; after 2 POLLEN, 1 more is needed; after 3 the count says "should have tipped".
     */
    @Test
    public void theStartCellHoldsThreeNectarAndThreePollenTipIt() {
        HiveFill f = HiveFill.start(Side.AUDIENCE);
        assertEquals(3, f.nectar());
        assertEquals(0, f.pollenOurs());
        assertEquals("5", f.equivalents());
        assertEquals(3, f.stillNeeded());
        f.fired(Side.AUDIENCE, 2);
        assertEquals(1, f.stillNeeded());
        assertEquals("~1 more to tip (ours)", f.text());
        assertFalse(f.full());
        f.fired(Side.AUDIENCE, 1);
        assertTrue(f.full());
        assertEquals(0, f.stillNeeded());
        assertEquals("~0 more: tip not seen (ours)", f.text());
    }

    /**
     * Situation: the HIVE tips (REAR comes up), then the same side is reported again.
     * Expected: the new cell is empty and needs 8; a second report of the same side changes nothing.
     */
    @Test
    public void afterATipTheNewCellIsEmptyAndNeedsEight() {
        HiveFill f = HiveFill.start(Side.AUDIENCE);
        f.fired(Side.AUDIENCE, 4);
        f.flipped(Side.REAR);
        assertEquals(Side.REAR, f.upSide());
        assertEquals(0, f.nectar());
        assertEquals(0, f.pollenOurs());
        assertEquals(8, f.stillNeeded());
        f.fired(Side.REAR, 3);
        f.flipped(Side.REAR);
        assertEquals("the same side again is not a tip", 3, f.pollenOurs());
        assertEquals(5, f.stillNeeded());
    }

    /** Situation: POLLEN fired at the DOWN cell. Expected: they do not count. */
    @Test
    public void shotsAtTheDownCellAreIgnored() {
        HiveFill f = HiveFill.start(Side.AUDIENCE);
        f.fired(Side.REAR, 4);
        f.fired(Side.AUDIENCE, 0);
        f.fired(Side.AUDIENCE, -2);
        assertEquals(0, f.pollenOurs());
        assertEquals(3, f.stillNeeded());
    }

    /** Situation: 1 NECTAR + 6 POLLEN. Expected: 5/3 + 6 = 7 2/3 POLLEN-equivalents, 1 more tips it. */
    @Test
    public void theTextShowsThirds() {
        HiveFill f = HiveFill.of(Side.REAR, 1, 6);
        assertEquals("7 2/3", f.equivalents());
        assertEquals(1, f.stillNeeded());
    }

    /**
     * Situation: TeleOp without an AUTO hand-off: the fill is unknown; then a tip is seen.
     * Expected: "?" before; after the tip the new cell is known to be empty (8 more).
     */
    @Test
    public void anUnknownFillShowsAQuestionMarkUntilATip() {
        HiveFill f = HiveFill.unknown(Side.AUDIENCE);
        assertFalse(f.known());
        assertEquals(-1, f.stillNeeded());
        assertEquals("? more to tip (ours)", f.text());
        assertEquals("?", f.equivalents());
        f.fired(Side.AUDIENCE, 2);
        assertFalse("shots do not make it known", f.known());
        f.flipped(Side.REAR);
        assertTrue(f.known());
        assertEquals("~8 more to tip (ours)", f.text());
    }
}
