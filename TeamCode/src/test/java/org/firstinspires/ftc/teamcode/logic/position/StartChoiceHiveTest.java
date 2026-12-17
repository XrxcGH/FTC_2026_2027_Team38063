package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/** The AUTO HIVE belief and fill reach the TeleOp whatever start pose is chosen ({@link StartChoice#autoSnapshotAnyOption}). */
public class StartChoiceHiveTest {
    private static final Pose2 AUTO = Pose2.ofDegrees(20.0, 100.0, 0.0);
    private static final Pose2 PLACE = Pose2.ofDegrees(58.9, 9.1, -90.0);
    private static final long SEC = 1_000_000_000L;
    private static final double MAX_AGE = AutoAimSettings.Positioning.START_CARRYOVER_MAX_AGE_SEC;

    @After
    public void clean() {
        PoseStore.clear();
    }

    /**
     * Situation: AUTO tipped the HIVE (REAR up, seen, 3 NECTAR + 2 POLLEN) but its last loop had a Pinpoint fault, so no pose.
     * Expected: no AUTO start option, but the HIVE snapshot is still there for the TeleOp.
     */
    @Test
    public void noAutoPoseStillHandsOverTheHive() {
        PoseStore.save(null, Alliance.RED, Side.REAR, true, 3, 2, 100 * SEC);
        StartChoice c = new StartChoice();
        c.refresh(101 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals(StartChoice.Option.NONE, c.option());
        assertNull(c.autoSnapshot());
        PoseStore.Snapshot s = c.autoSnapshotAnyOption();
        assertNotNull(s);
        assertEquals(Side.REAR, s.hiveUpSide);
        assertEquals(2, s.hivePollenOurs);
    }

    /** Situation: AUTO left a pose, the driver stepped to START PLACE, then NONE. Expected: the HIVE snapshot each time. */
    @Test
    public void anotherStartChoiceKeepsTheHive() {
        PoseStore.save(AUTO, Alliance.RED, Side.REAR, true, 3, 2, 100 * SEC);
        StartChoice c = new StartChoice();
        c.refresh(101 * SEC, MAX_AGE, Alliance.RED, PLACE);
        c.next();
        c.refresh(102 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals(StartChoice.Option.START_PLACE, c.option());
        assertNotNull(c.autoSnapshotAnyOption());
        c.next();
        c.refresh(103 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertEquals(StartChoice.Option.NONE, c.option());
        assertEquals(Side.REAR, c.autoSnapshotAnyOption().hiveUpSide);
    }

    /** Situation: the AUTO was BLUE, the TeleOp is RED. Expected: no HIVE snapshot (another alliance's HIVE). */
    @Test
    public void otherAllianceGetsNothing() {
        PoseStore.save(AUTO, Alliance.BLUE, Side.REAR, true, 3, 2, 100 * SEC);
        StartChoice c = new StartChoice();
        c.refresh(101 * SEC, MAX_AGE, Alliance.RED, PLACE);
        assertNull(c.autoSnapshotAnyOption());
    }
}
