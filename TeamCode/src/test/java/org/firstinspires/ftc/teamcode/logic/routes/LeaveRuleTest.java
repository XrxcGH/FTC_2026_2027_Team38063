package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/**
 * Tests the LEAVE rule (Q&amp;A QA21): touching ANY perimeter wall at the END of AUTO loses LEAVE (3), also in the LOADING ZONE.
 * End off the wall (the zone is 11.573 in deep) to keep PARK (5) and LEAVE. A POLLEN squeezed on the wall does not count (QA47).
 */
public class LeaveRuleTest {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double REAR = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    private static final double MARGIN = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN;
    /** y (in) of the middle of the red LOADING ZONE (y 94.6 to 117.3). */
    private static final double ZONE_Y = 106.0;

    /** Route that parks in the LOADING ZONE facing +x with the BACK edge {@code backEdgeOffWallIn} (in) off the red wall (0 = touching). */
    private static AutoRoute parkWithBackEdgeOffWall(double backEdgeOffWallIn) {
        double x = REAR + backEdgeOffWallIn;
        return AutoRoute.builder("park").start(FRONT, 70.2702, 180).driveLinear(x, ZONE_Y, 0).park(x, ZONE_Y, 0).build();
    }

    private static int count(List<Issue> issues, Rule rule, Severity severity) {
        int n = 0;
        for (Issue i : issues) {
            if (i.rule == rule && i.severity == severity) {
                n++;
            }
        }
        return n;
    }

    @Test
    public void aRobotParkedInTheZoneTouchingTheWallKeepsParkButLosesLeave() {
        for (Alliance alliance : Alliance.values()) {
            AutoRoute route = parkWithBackEdgeOffWall(0.0).forAlliance(alliance);
            RouteAnalysis a = route.analyze();
            assertTrue(alliance + ": the robot is in the LOADING ZONE", a.park());
            assertFalse(alliance + ": it touches the wall of the zone, so no LEAVE", a.leave());
            assertEquals("only the PARK is scored", GameRules.PARK_POINTS, a.points());
            assertEquals(0.0, a.endWallGapIn(), 1e-9);
            assertEquals(alliance == Alliance.RED ? "red wall (x = 0)" : "blue wall (x = " + String.format(Locale.ROOT, "%.1f", FieldGeometry.SIZE_IN) + ")",
                    a.endNearestWall());
        }
    }

    @Test
    public void theValidatorWarnsThatLeaveIsLostAndSaysHowToClaimBoth() {
        for (Alliance alliance : Alliance.values()) {
            List<Issue> l = RouteValidator.check(parkWithBackEdgeOffWall(0.0).forAlliance(alliance));
            assertEquals(alliance + ": " + l, 1, count(l, Rule.LEAVE_QA21, Severity.WARN));
            assertEquals("a WARN, not an ERROR: the PARK is still worth having", 0, count(l, Rule.LEAVE_QA21, Severity.ERROR));
            Issue issue = null;
            for (Issue i : l) {
                if (i.rule == Rule.LEAVE_QA21) {
                    issue = i;
                }
            }
            assertEquals("on the last step", 2, issue.stepIndex);
            assertTrue(issue.message, issue.message.contains("in the LOADING ZONE but only 0.0 in from the"));
            assertTrue(issue.message, issue.message.contains("PARK (5) still counts"));
            assertTrue(issue.message, issue.message.contains("loses its LEAVE (3"));
            assertTrue(issue.message, issue.message.contains("QA21"));
            assertTrue(issue.message, issue.message.contains("the one inside the LOADING ZONE too"));
            assertTrue(issue.message, issue.message.contains("end 1.5 in or more off every wall"));
            double zoneDepth = FieldGeometry.RED_LOADING_ZONE_X_MAX_IN - FieldGeometry.RED_LOADING_ZONE_X_MIN_IN;
            assertTrue(issue.message, issue.message.contains(String.format(java.util.Locale.ROOT, "the zone is %.1f in deep", zoneDepth)));
            assertTrue("the zone is 11.573 in deep, so 10.1 in of it can still be reached", issue.message.contains(
                    String.format(java.util.Locale.ROOT, "reaches %.1f in into it", FieldGeometry.RED_LOADING_ZONE_X_MAX_IN - MARGIN)));
        }
    }

    @Test
    public void aRobotParkedInTheZoneStandingOffTheWallClaimsBothAndGetsNoWarning() {
        for (Alliance alliance : Alliance.values()) {
            AutoRoute route = parkWithBackEdgeOffWall(MARGIN + 0.1).forAlliance(alliance);
            RouteAnalysis a = route.analyze();
            assertTrue(a.park());
            assertTrue("1.6 in off the wall is clear of it", a.leave());
            assertEquals(GameRules.LEAVE_POINTS + GameRules.PARK_POINTS, a.points());
            assertEquals(MARGIN + 0.1, a.endWallGapIn(), 1e-9);
            List<Issue> issues = RouteValidator.check(route);
            assertEquals(alliance + ": " + issues, 0, count(issues, Rule.LEAVE_QA21, Severity.WARN));
            assertTrue("it still overlaps the zone by a lot: " + a.parkOverlapIn(), a.parkOverlapIn() > AutoPlanning.Checker.PARK_MIN_OVERLAP_IN);
        }
    }

    @Test
    public void theMarginIsTheLineBetweenLosingAndKeepingLeave() {
        // just inside the margin (1.4 in off the wall) loses LEAVE, just outside (1.6 in) keeps it; the margin itself is not a touch
        assertFalse(parkWithBackEdgeOffWall(MARGIN - 0.1).analyze().leave());
        assertTrue(parkWithBackEdgeOffWall(MARGIN + 0.1).analyze().leave());
        assertEquals(1, count(RouteValidator.check(parkWithBackEdgeOffWall(MARGIN - 0.1)), Rule.LEAVE_QA21, Severity.WARN));
        assertEquals(0, count(RouteValidator.check(parkWithBackEdgeOffWall(MARGIN + 0.1)), Rule.LEAVE_QA21, Severity.WARN));
    }

    @Test
    public void everyWallCountsNotOnlyTheOneOfTheZone() {
        // audience wall: a robot ending with its front edge on it loses LEAVE
        AutoRoute audience = AutoRoute.builder("audience").start(35, FRONT, -90).waitSeconds(1).build();
        RouteAnalysis onAudienceWall = audience.analyze();
        assertFalse(onAudienceWall.leave());
        assertEquals("audience wall (y = 0)", onAudienceWall.endNearestWall());
        // not in the zone, so the PARK-loses-LEAVE WARN does not apply
        assertEquals(0, count(RouteValidator.check(audience), Rule.LEAVE_QA21, Severity.WARN));
        // a robot 2 in off the audience wall keeps LEAVE
        assertTrue(AutoRoute.builder("off").start(35, FRONT, -90).driveConstant(35, FRONT + 2.0, -90).build().analyze().leave());
    }

    @Test
    public void aPollenSqueezedBetweenTheRobotAndTheWallDoesNotCostLeave() {
        // GARDEN POLLEN lie along the audience wall (1.4 in off it): a robot 1.6 in off the wall over one is not touching, so LEAVE stays.
        double y = FRONT + MARGIN + 0.1;
        double x = BioBuzzConstants.Robot.LEFT_EXTENT_IN + MARGIN + 0.1;  // also off the red wall (next to the GARDEN corner)
        // the INTAKE backs out to its line-up pose, so a last straight DRIVE brings the robot back over the POLLEN
        AutoRoute withPollen = AutoRoute.builder("pollen").start(35, FRONT, -90).driveConstant(x, y, -90)
                .intakeGarden(5.7, 1.4, x, y, -90, 3).driveConstant(x, y, -90).build();
        AutoRoute without = AutoRoute.builder("without").start(35, FRONT, -90).driveConstant(x, y, -90).build();
        assertTrue("POLLEN between the robot and the wall do not make it touch the wall (QA47)", withPollen.analyze().leave());
        assertEquals("LEAVE depends on the robot's footprint only", without.analyze().leave(), withPollen.analyze().leave());
        assertEquals(without.analyze().endWallGapIn(), withPollen.analyze().endWallGapIn(), 1e-9);
        // the same robot 1.0 in off the wall is inside the margin whatever lies there
        double closer = FRONT + 1.0;
        AutoRoute tooClose = AutoRoute.builder("close").start(35, FRONT, -90).driveConstant(x, closer, -90)
                .intakeGarden(5.7, 1.4, x, closer, -90, 3).driveConstant(x, closer, -90).build();
        assertFalse(tooClose.analyze().leave());
    }

    @Test
    public void touchingAFlowerDoesNotCostLeaveBecauseItIsNotThePerimeterWall() {
        // face the red-wall FLOWER with the front edge on its plate: the robot is 5 in off the wall, so LEAVE stays
        AllianceField red = new AllianceField(new FieldModel(), Alliance.RED);
        Rect plate = red.flowerPlates().get(0);
        double x = plate.maxX + FRONT;
        AutoRoute route = AutoRoute.builder("flower").start(FRONT, 70.2702, 180).driveLinear(x, 48.0, 180).build();
        RouteAnalysis a = route.analyze();
        assertEquals("the front edge touches the plate", plate.maxX, Footprint.of(a.endPose()).bounds().minX, 1e-9);
        assertTrue(a.leave());
        assertTrue(a.endWallGapIn() > MARGIN);
    }

    @Test
    public void noRouteOfTheCatalogParksInTheZoneAndLosesItsLeave() {
        List<String> bad = new ArrayList<String>();
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance alliance : Alliance.values()) {
                RouteAnalysis a = r.forAlliance(alliance).analyze();
                if (a.park() && !a.leave()) {
                    bad.add(r.id() + " " + alliance);
                }
            }
        }
        assertTrue("these routes park touching a wall and so lose LEAVE (QA21): " + bad, bad.isEmpty());
    }

    @Test
    public void theParkNoteOfTheBasicRouteSaysWhyItKeepsLeave() {
        AutoRoute r = RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK);
        assertTrue(r.analyze().park() && r.analyze().leave());
        String note = r.step(r.size() - 1).note();
        assertTrue(note, note.contains("QA21"));
        // the real gap (in): 12.5 - 8.639 = 3.861 (wedge tips to the red wall, parked facing it), so the note says 3.9
        double gap = r.analyze().endWallGapIn();
        assertEquals(3.861, gap, 0.05);
        assertTrue("the note's number is the real gap: " + gap + " / " + note,
                note.contains(String.format(Locale.ROOT, "%.1f in off it so the LEAVE is kept", gap)));
    }
}
