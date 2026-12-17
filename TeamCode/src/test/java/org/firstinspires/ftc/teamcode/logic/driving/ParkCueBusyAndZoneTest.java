package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/** {@link ParkCue} while an assist drives, when already parked, and with its smaller road search. */
public class ParkCueBusyAndZoneTest {
    private static final TimingModel TIMING = new TimingModel();
    private static final double SETTLE = AutoAimSettings.Park.PARK_CUE_SETTLE_SEC;
    /** A red robot on open floor near the field middle, south of the HIVE (in, deg). */
    private static final Pose2 ROBOT = Pose2.ofDegrees(40, 40, 90);

    private static ParkAssist assist(Alliance alliance, ParkAssist.Config cfg) {
        FieldModel field = new FieldModel();
        ScoringPlanner planner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        return new ParkAssist(alliance, field, planner, cfg);
    }

    /**
     * Situation: parked by hand in the LOADING ZONE (no button held) at 110 s, still there at 118 s.
     * Expected: "in the LOADING ZONE, stay" and never a rumble (before the fix: "leave NOW" and a rumble at about 117.7 s).
     */
    @Test
    public void alreadyParkedGetsNoLeaveNowAndNoRumble() {
        ParkAssist a = assist(Alliance.RED, ParkAssist.Config.fromConstants());
        ParkAssist.Plan plan = a.choose(ROBOT);
        assertNotNull(plan);
        Pose2 parked = plan.pose;
        assertTrue("the spot is deep in the zone", a.overlapIn(parked) >= AutoAimSettings.Park.MIN_OVERLAP_IN);
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        for (double t = 110.0; t <= 119.9; t += 0.05) {
            String line = cue.update(t, parked, a);
            assertFalse("no rumble at " + t + " s: " + line, cue.rumbleNow());
            assertTrue(line, line.contains("stay"));
        }
    }

    /**
     * Situation: a road found at 100 s; then RT is held (busy) while the robot moves 20 in, for more than 1 s.
     * Expected: no new road search while busy, but the last road is timed from where the robot is now (it was frozen before).
     */
    @Test
    public void whileBusyTheLastRoadIsTimedFromHere() {
        ParkAssist a = assist(Alliance.RED, ParkAssist.Config.fromConstants());
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        ParkAssist.Plan first = a.choose(ROBOT);
        cue.update(100.0, ROBOT, a, false);
        Pose2 moved = new Pose2(ROBOT.x + 20.0, ROBOT.y, ROBOT.heading);
        String line = cue.update(102.0, moved, a, true);
        assertEquals("same road, timed from here", ParkCue.driveSeconds(moved, first, TIMING, SETTLE), cue.driveSec(), 1e-9);
        assertTrue(line, line.startsWith("PARK: leave in "));
        cue.update(102.1, moved, a, false);
        assertEquals("a new road once free", ParkCue.driveSeconds(moved, a.choose(moved), TIMING, SETTLE), cue.driveSec(), 1e-9);
    }

    /**
     * Situation: RT held from before 100 s (busy) with a known field pose, no road found yet.
     * Expected: the line blames the assist, not the field position (the camera may see tags fine).
     */
    @Test
    public void busyFromTheStartSaysSo() {
        ParkAssist a = assist(Alliance.RED, ParkAssist.Config.fromConstants());
        ParkCue cue = new ParkCue(ParkCue.Config.fromConstants(), TIMING);
        String line = cue.update(105.0, ROBOT, a, true);
        assertTrue(line, line.contains("an assist is driving"));
        assertFalse(line, line.contains("field position"));
        assertTrue(cue.update(105.0, null, a, true).contains("field position"));
    }

    /**
     * Situation: robots all over the field (every 24 in, four headings), both alliances: the cue's smaller search against park
     * assist's full one. Expected: the same drive time within 0.05 s wherever both find a road, and a road wherever the full one does.
     */
    @Test
    public void theSmallerSearchGivesTheSameTime() {
        assertTrue(ParkCue.ROUTE_CHECKS < AutoAimSettings.Park.MAX_ROUTE_CHECKS);
        assertEquals(ParkCue.ROUTE_CHECKS, ParkCue.assistConfig().maxRouteChecks);
        for (Alliance alliance : Alliance.values()) {
            ParkAssist full = assist(alliance, ParkAssist.Config.fromConstants());
            ParkAssist small = assist(alliance, ParkCue.assistConfig());
            for (int x = 12; x <= 132; x += 24) {
                for (int y = 12; y <= 132; y += 24) {
                    for (int h = 0; h < 360; h += 90) {
                        Pose2 robot = Pose2.ofDegrees(x, y, h);
                        ParkAssist.Plan f = full.choose(robot);
                        if (f == null) {
                            continue;
                        }
                        ParkAssist.Plan s = small.choose(robot);
                        assertNotNull(alliance + " " + robot + ": no road with the smaller search", s);
                        assertEquals(alliance + " " + robot, ParkCue.driveSeconds(robot, f, TIMING, SETTLE),
                                ParkCue.driveSeconds(robot, s, TIMING, SETTLE), 0.05);
                    }
                }
            }
        }
    }
}
