package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/** Tests {@link ParkCue}: the TeleOp "PARK: leave in X s" line and its one rumble. */
public class ParkCueTest {
    private static final TimingModel TIMING = new TimingModel();

    private static ParkAssist assist(Alliance alliance) {
        FieldModel field = new FieldModel();
        ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        return new ParkAssist(alliance, field, planner, ParkAssist.Config.fromConstants());
    }

    /** A red robot on open floor near the field middle, south of the HIVE (in, deg). */
    private static final Pose2 ROBOT = Pose2.ofDegrees(40, 40, 90);

    /** Situation: the shipped settings. Expected: end game from 100 s, a 120 s TeleOp, lead 2 s, settle 0.3 s. */
    @Test
    public void theShippedNumbers() {
        assertEquals(100.0, BioBuzzConstants.Light.END_GAME_FROM_SEC, 1e-9);
        assertEquals(120.0, GameRules.TELEOP_DURATION_SEC, 1e-9);
        assertEquals(2.0, AutoAimSettings.Park.PARK_CUE_LEAD_SEC, 1e-9);
        assertEquals(0.3, AutoAimSettings.Park.PARK_CUE_SETTLE_SEC, 1e-9);
    }

    /**
     * Situation: a robot that can park, loops before 100 s, then on to the moment it must leave.
     * Expected: nothing before 100 s; from 100 s "leave in X s" with X = 120 - t - drive - 2; one rumble when X reaches 0, never again.
     */
    @Test
    public void nothingBeforeTheEndGameThenOneCueAtTheBoundary() {
        ParkAssist a = assist(Alliance.RED);
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        assertEquals("", cue.update(99.9, ROBOT, a));
        assertFalse(cue.rumbleNow());

        String line = cue.update(100.0, ROBOT, a);
        double drive = cue.driveSec();
        assertTrue("a road was found", drive > 0.0);
        double leaveAt = 120.0 - drive - 2.0;          // s after PLAY
        assertTrue("there is time left at 100 s", leaveAt > 100.0);
        assertTrue(line, line.startsWith("PARK: leave in "));
        assertEquals(leaveAt - 100.0, cue.leaveInSec(100.0), 1e-9);
        assertFalse(cue.rumbleNow());

        cue.update(leaveAt - 0.01, ROBOT, a);
        assertFalse("not yet", cue.rumbleNow());
        line = cue.update(leaveAt + 1e-6, ROBOT, a);
        assertTrue("the cue at 0", cue.rumbleNow());
        assertTrue(line, line.startsWith("PARK: leave NOW"));
        cue.update(leaveAt + 0.5, ROBOT, a);
        assertFalse("only one rumble", cue.rumbleNow());
        cue.update(leaveAt + 5.0, ROBOT, a);
        assertFalse("only one rumble", cue.rumbleNow());
    }

    /** Situation: the end game with no field pose. Expected: a line that says so, no rumble. */
    @Test
    public void noPoseNoTime() {
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        String line = cue.update(119.0, null, assist(Alliance.RED));
        assertTrue(line, line.contains("field position"));
        assertFalse(cue.rumbleNow());
    }

    /**
     * Situation: robots all over the field (every 24 in, four headings), both alliances.
     * Expected: the time over the road's waypoints is never shorter than one straight move to the spot; somewhere the road bends and
     * it is longer (a straight-line time would cue too late).
     */
    @Test
    public void theWaypointTimeIsNeverShorterThanTheStraightLine() {
        double settle = AutoAimSettings.Park.PARK_CUE_SETTLE_SEC;
        int bends = 0;
        for (Alliance alliance : Alliance.values()) {
            ParkAssist a = assist(alliance);
            for (int x = 12; x <= 132; x += 24) {
                for (int y = 12; y <= 132; y += 24) {
                    for (int h = 0; h < 360; h += 90) {
                        Pose2 robot = Pose2.ofDegrees(x, y, h);
                        ParkAssist.Plan plan = a.choose(robot);
                        if (plan == null) {
                            continue;
                        }
                        double road = ParkCue.driveSeconds(robot, plan, TIMING, settle);
                        double straight = TIMING.moveSeconds(robot, plan.pose) + settle;
                        assertTrue(robot + ": " + road + " s < " + straight + " s", road >= straight - 1e-9);
                        if (plan.waypoints.size() >= 2 && road > straight + 1e-6) {
                            bends++;
                        }
                    }
                }
            }
        }
        assertTrue("some road bends", bends > 0);
    }

    /**
     * Situation: from 100 s the robot moves 6 in, then (1 s later) 20 in away from where the road was searched.
     * Expected: the small move re-times the same road from the new pose (no new search); the big one searches a new road.
     */
    @Test
    public void theRoadIsSearchedAgainOnlyAfterABigMove() {
        ParkAssist a = assist(Alliance.RED);
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        double settle = AutoAimSettings.Park.PARK_CUE_SETTLE_SEC;
        ParkAssist.Plan first = a.choose(ROBOT);
        cue.update(100.0, ROBOT, a);
        Pose2 small = new Pose2(ROBOT.x + 6.0, ROBOT.y, ROBOT.heading);
        cue.update(100.1, small, a);
        assertEquals(ParkCue.driveSeconds(small, first, TIMING, settle), cue.driveSec(), 1e-9);
        Pose2 big = new Pose2(ROBOT.x + 20.0, ROBOT.y, ROBOT.heading);
        cue.update(100.5, big, a);
        assertEquals("not again within 1 s", ParkCue.driveSeconds(big, first, TIMING, settle), cue.driveSec(), 1e-9);
        cue.update(101.0, big, a);
        assertEquals("a new road from here", ParkCue.driveSeconds(big, a.choose(big), TIMING, settle), cue.driveSec(), 1e-9);
    }

    /** Situation: already on the park spot. Expected: about the settle time only. */
    @Test
    public void alreadyParkedIsJustTheSettle() {
        ParkAssist a = assist(Alliance.RED);
        ParkAssist.Plan plan = a.choose(ROBOT);
        assertNotNull(plan);
        Pose2 spot = plan.pose;
        ParkAssist.Plan here = a.choose(spot);
        assertNotNull(here);
        assertEquals(AutoAimSettings.Park.PARK_CUE_SETTLE_SEC, ParkCue.driveSeconds(spot, here, TIMING, AutoAimSettings.Park.PARK_CUE_SETTLE_SEC), 1e-6);
    }
}
