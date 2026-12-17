package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/**
 * One test per validator rule: a tiny route that breaks only that rule, plus the matching legal route.
 * Each route is checked for RED and for its BLUE half turn; both must give the same findings.
 */
public class RouteValidatorTest {
    /** Distance (in) from the center of rotation to a wall its FRONT edge touches (8.639 in, the wedge tips); not centered: rear 8.228 in, sides 8.996 in. */
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double REAR = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    private static final double SIDE = BioBuzzConstants.Robot.LEFT_EXTENT_IN;

    private static List<Issue> validate(AutoRoute.Builder b) {
        return validate(b.build());
    }

    /**
     * Checks the route for RED and BLUE; both must give the same findings. Uses {@link FastFeederRobot} (feeder stops at once),
     * so the spare of a 4-POLLEN volley is kept ({@code TipStopLatencyTest} covers the real numbers).
     */
    private static List<Issue> validate(AutoRoute red) {
        List<Issue> r = FastFeederRobot.check(red);
        List<Issue> blue = FastFeederRobot.check(red.forAlliance(Alliance.BLUE));
        assertEquals("red and blue findings differ:\n" + r + "\n" + blue, signature(r), signature(blue));
        return r;
    }

    private static List<String> signature(List<Issue> issues) {
        List<String> out = new ArrayList<String>();
        for (Issue i : issues) {
            out.add(i.severity + "/" + i.rule + "/" + i.stepIndex);
        }
        return out;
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

    private static void assertClean(List<Issue> issues) {
        assertTrue("expected no issues but got " + issues, issues.isEmpty());
    }

    /** At least one issue, and every issue is of this rule and severity. */
    private static void assertOnly(List<Issue> issues, Rule rule, Severity severity) {
        assertTrue("expected a " + severity + " for " + rule + " but got " + issues, count(issues, rule, severity) >= 1);
        for (Issue i : issues) {
            assertTrue("unexpected extra finding: " + i + "\nall: " + issues, i.rule == rule && i.severity == severity);
        }
    }

    private static Issue first(List<Issue> issues, Rule rule) {
        for (Issue i : issues) {
            if (i.rule == rule) {
                return i;
            }
        }
        fail("no issue for " + rule + " in " + issues);
        return null;
    }

    /** The legal baseline: C1 start, shoot, left corridor, park in the LOADING ZONE. */
    private static AutoRoute.Builder base() {
        return RouteAnalysisTest.corridorPark();
    }

    @Test
    public void theLegalBaselineHasNoFindings() {
        assertClean(validate(base()));
    }

    // ---- START (G304) ----

    @Test
    public void theTeamStartsAreLegal() {
        // facing a wall, the FRONT edge on it: the center of rotation is 8.639 in from the wall
        assertClean(validate(AutoRoute.builder("b1").start(35.0, FRONT, -90).waitSeconds(1)));
        assertClean(validate(AutoRoute.builder("c1").start(58.0, FRONT, -90).waitSeconds(1)));
        assertClean(validate(AutoRoute.builder("a3").start(FRONT, 70.2702, 180).waitSeconds(1)));
        // the right edge 0.6 in short of the center line (SIDE_LINE_MARGIN_IN is 0.5)
        assertClean(validate(AutoRoute.builder("c6").start(61.096, FieldGeometry.SIZE_IN - FRONT, 90).waitSeconds(1)));
        // the BACK edge on the wall (the shooter side): 8.228 in; a SIDE on the wall: 8.996 in
        assertClean(validate(AutoRoute.builder("back").start(35.0, REAR, 90).waitSeconds(1)));
        assertClean(validate(AutoRoute.builder("side").start(35.0, SIDE, 0).waitSeconds(1)));
    }

    @Test
    public void aStartThroughTheWallIsAnErrorAndTheMessageSaysHowToPlaceTheRobot() {
        // facing the audience wall with the front edge (wedge tips, 8.639 in) 0.06 in off it: legal
        assertClean(validate(AutoRoute.builder("near").start(35.0, FRONT + 0.06, -90).waitSeconds(1)));
        // the center 8.1 in out: the front edge reaches 0.54 in through the wall: an ERROR that says how to fix it
        List<Issue> l = validate(AutoRoute.builder("through").start(35.0, 8.1, -90).waitSeconds(1));
        assertOnly(l, Rule.START_G304, Severity.ERROR);
        String m = first(l, Rule.START_G304).message;
        assertTrue(m, m.contains("sticks out of the field by 0.5 in"));
        assertTrue(m, m.contains("8.1 in from the wall at y = 0.0"));
        assertTrue(m, m.contains("reaches 8.6 in from the center"));
        assertTrue(m, m.contains("ON the wall"));
        // facing AWAY 9.6 in out, the back edge (8.228 in) does not poke through, but it is 1.4 in off the wall: a different finding (G304.C)
        List<Issue> away = validate(AutoRoute.builder("away").start(35.0, 9.6, 90).waitSeconds(1));
        assertOnly(away, Rule.START_G304, Severity.ERROR);
        assertTrue(first(away, Rule.START_G304).message, first(away, Rule.START_G304).message.contains("must touch"));
        assertClean(validate(AutoRoute.builder("away").start(35.0, REAR, 90).waitSeconds(1)));
        // a robot with a SIDE on the wall needs 8.996 in: 8.5 in sticks out by 0.5 in, and the message names the side edge
        List<Issue> side = validate(AutoRoute.builder("side").start(35.0, 8.5, 0).waitSeconds(1));
        String sideMessage = first(side, Rule.START_G304).message;
        assertTrue(side.toString(), sideMessage.contains(String.format(Locale.ROOT, "sticks out of the field by %.1f in", SIDE - 8.5)));
        assertTrue(sideMessage, sideMessage.contains(String.format(Locale.ROOT, "reaches %.1f in from the center", SIDE)));
    }

    @Test
    public void aStartReachingIntoTheOpponentHalfIsAnError() {
        List<Issue> l = validate(AutoRoute.builder("x").start(70, FRONT, -90).waitSeconds(1));
        assertEquals(1, count(l, Rule.START_G304, Severity.ERROR));
        assertEquals(0, count(l, Rule.SIDE_G402, Severity.ERROR));
        assertTrue(first(l, Rule.START_G304).message.contains("opponent half"));
        assertEquals(0, first(l, Rule.START_G304).stepIndex);
    }

    /**
     * Situation (review): a route that never drives (start, wait) with the right edge 0.18 in short of the center line.
     * Expected: a SIDE_G402 WARN on the START (legal there, G304.A) and an ERROR on step 2, the wait: the robot stays on the line.
     */
    @Test
    public void aStartInsideTheCenterLineMarginThatNeverDrivesOffIsAnError() {
        // x 61.496: the right edge (8.996 in out) 0.18 in from the center line
        List<Issue> l = validate(AutoRoute.builder("x").start(61.496, FieldGeometry.SIZE_IN - FRONT, 90).waitSeconds(5));
        assertEquals(1, count(l, Rule.SIDE_G402, Severity.ERROR));
        assertEquals(1, count(l, Rule.SIDE_G402, Severity.WARN));
        assertEquals(0, count(l, Rule.START_G304, Severity.ERROR));
        assertEquals(0, first(l, Rule.SIDE_G402).stepIndex);
        assertTrue(first(l, Rule.SIDE_G402).message, first(l, Rule.SIDE_G402).message.contains("START: the robot outline is only 0.2 in from the center line"));
        for (Issue i : l) {
            if (i.rule == Rule.SIDE_G402 && i.isError()) {
                assertEquals(1, i.stepIndex);
                assertTrue(i.message, i.message.contains("does not move it off the line"));
            }
        }
    }

    /**
     * Situation (M^2, user 2026-12-05): right edge ON the center line, then one move off it. Expected: only a WARN at the START (G304.A
     * allows touching the line from our side). A first move that ends inside the 0.5 in margin, one that comes closer to the line than
     * the start, or a second move inside the margin is an ERROR.
     */
    @Test
    public void aStartOnTheCenterLineIsAWarnWhenTheFirstMoveLeavesTheLine() {
        double y = FieldGeometry.SIZE_IN - FRONT;
        double onLine = FieldGeometry.CENTER_IN - SIDE;
        List<Issue> ok = validate(AutoRoute.builder("x").start(onLine, y, 90).driveConstant(onLine - 2.0, y - 6.0, 90));
        assertEquals(ok.toString(), 0, count(ok, Rule.SIDE_G402, Severity.ERROR));
        assertEquals(1, count(ok, Rule.SIDE_G402, Severity.WARN));
        assertTrue(first(ok, Rule.SIDE_G402).message, first(ok, Rule.SIDE_G402).message.contains("never over it"));
        // ends 0.3 in from the line: too close
        List<Issue> shortMove = validate(AutoRoute.builder("x").start(onLine, y, 90).driveConstant(onLine - 0.3, y - 6.0, 90));
        assertEquals(shortMove.toString(), 1, count(shortMove, Rule.SIDE_G402, Severity.ERROR));
        // turns so a front corner swings over the line before the robot has moved away
        List<Issue> swing = validate(AutoRoute.builder("x").start(onLine, y, 90).driveLinear(onLine - 1.0, y - 2.0, 60));
        assertTrue(swing.toString(), count(swing, Rule.SIDE_G402, Severity.ERROR) >= 1);
        // back into the margin on the second move
        List<Issue> back = validate(AutoRoute.builder("x").start(onLine, y, 90).driveConstant(onLine - 2.0, y - 6.0, 90)
                .driveConstant(onLine - 0.2, y - 12.0, 90));
        assertEquals(back.toString(), 1, count(back, Rule.SIDE_G402, Severity.ERROR));
        // over the line by less than the G304.A rounding tolerance: still an ERROR
        List<Issue> over = validate(AutoRoute.builder("x").start(onLine + 0.05, y, 90).driveConstant(onLine - 2.0, y - 6.0, 90));
        assertTrue(over.toString(), count(over, Rule.SIDE_G402, Severity.ERROR) + count(over, Rule.START_G304, Severity.ERROR) >= 1);
    }

    @Test
    public void aStartAwayFromEveryWallIsAnError() {
        List<Issue> l = validate(AutoRoute.builder("x").start(35, 20, -90).waitSeconds(1));
        assertOnly(l, Rule.START_G304, Severity.ERROR);
        assertTrue(first(l, Rule.START_G304).message.contains("touch a perimeter wall"));
    }

    @Test
    public void wallContactToleranceIsAboutThreeQuartersOfAnInch() {
        // the front edge 0.3 in off the wall passes, 0.7 passes, 1.0 fails
        assertClean(validate(AutoRoute.builder("x").start(35, FRONT + 0.3, -90).waitSeconds(1)));
        assertClean(validate(AutoRoute.builder("x").start(35, FRONT + 0.7, -90).waitSeconds(1)));
        assertOnly(validate(AutoRoute.builder("x").start(35, FRONT + 1.0, -90).waitSeconds(1)),
                Rule.START_G304, Severity.ERROR);
    }

    @Test
    public void aStartInTheOwnLoadingZoneIsAnError() {
        List<Issue> l = validate(AutoRoute.builder("x").start(FRONT, 108, 180).waitSeconds(1));
        assertEquals(l.toString(), 1, count(l, Rule.START_G304, Severity.ERROR));
        assertTrue(first(l, Rule.START_G304).message.contains("LOADING ZONE"));
        // the robot also stays in the zone touching the wall at the end: it keeps PARK but loses LEAVE (QA21), a WARN of its own
        assertEquals(l.toString(), 1, count(l, Rule.LEAVE_QA21, Severity.WARN));
        assertEquals(l.toString(), 2, l.size());
    }

    @Test
    public void aStartTouchingAFlowerIsAnError() {
        List<Issue> l = validate(AutoRoute.builder("x").start(FRONT, 48, 180).waitSeconds(1));
        assertOnly(l, Rule.START_G304, Severity.ERROR);
        assertTrue(first(l, Rule.START_G304).message.contains("FLOWER 1"));
    }

    @Test
    public void aStartOutsideTheFieldOrAttachedToTheHiveIsAnError() {
        List<Issue> outside = validate(AutoRoute.builder("x").start(-5, 70, 180).waitSeconds(1));
        assertTrue(first(outside, Rule.START_G304).message.contains("out of the field"));
        // the HIVE frame is in the middle of the field so no wall-touching start can reach it; the check still fires
        List<Issue> hive = validate(AutoRoute.builder("x").start(60, 70, 0).waitSeconds(1));
        boolean found = false;
        for (Issue i : hive) {
            found |= i.rule == Rule.START_G304 && i.message.contains("HIVE frame");
        }
        assertTrue(hive.toString(), found);
    }

    @Test
    public void aLegThatLeavesTheFieldIsAnError() {
        List<Issue> l = validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(30, -3, -90));
        assertOnly(l, Rule.FIELD_BOUNDS, Severity.ERROR);
        assertEquals(1, first(l, Rule.FIELD_BOUNDS).stepIndex);
    }

    @Test
    public void aStepMarkedWallContactGetsNoExtraRoomEither() {
        // a center 0.9 in too close puts the front edge 0.9 in through the wall: an ERROR even with wallContact (see WallSafetyTest)
        assertOnly(validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(30, FRONT - 0.9, -90)),
                Rule.FIELD_BOUNDS, Severity.ERROR);
        assertOnly(validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(30, FRONT - 0.9, -90).wallContact()),
                Rule.FIELD_BOUNDS, Severity.ERROR);
        // touching is fine
        assertClean(validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(30, FRONT, -90).wallContact()));
    }

    @Test
    public void turningInPlaceAgainstTheWallCountsToo() {
        // the old B1 hold: -90 -> -115 degrees with the front edge on the audience wall swings a corner through it:
        // 8.639 * cos 25 + 8.996 * sin 25 = 11.63 in toward the wall, 2.99 in more than the 8.639 in the wall allows
        List<Issue> l = validate(AutoRoute.builder("x").start(35, FRONT, -90).shootUp(35, FRONT, -115, 4));
        assertEquals(1, count(l, Rule.FIELD_BOUNDS, Severity.ERROR));
        assertEquals(1, first(l, Rule.FIELD_BOUNDS).stepIndex);
        double overshoot = FRONT * Math.cos(Math.toRadians(25)) + SIDE * Math.sin(Math.toRadians(25)) - FRONT;
        String message = first(l, Rule.FIELD_BOUNDS).message;
        assertTrue(message, message.contains(String.format(Locale.ROOT, "%.1f in", overshoot)));
    }

    @Test
    public void aLegThroughTheHiveFrameIsAnError() {
        // x 57.896: the right side edge (8.996 in out) ends at x 66.892, just short of the opponent REAR cell's spill zone
        List<Issue> l = validate(AutoRoute.builder("x").start(57.896, FRONT, -90).driveConstant(57.896, 118, -90));
        assertOnly(l, Rule.HIVE_KEEPOUT, Severity.ERROR);
        assertTrue(first(l, Rule.HIVE_KEEPOUT).message.contains("keep-out"));
    }

    @Test
    public void theHiveKeepOutIncludesTheMargin() {
        // facing -y in the left corridor the x reach is 8.996 in each side; the keep-out starts 3.0 in before the frame (x = 45.941),
        // at 42.941, so the center may be at most 42.941 - 8.996 = 33.945 in from the left wall
        double frameMinX = FieldGeometry.SIZE_IN / 2.0 - FieldGeometry.HIVE_FRAME_WIDTH_X_IN / 2.0;
        double limit = frameMinX - AutoPlanning.Checker.HIVE_KEEPOUT_MARGIN_IN - BioBuzzConstants.Robot.LEFT_EXTENT_IN;
        assertEquals(33.945, limit, 0.005);
        double startX = limit - 1.0;
        assertClean(validate(AutoRoute.builder("x").start(startX, FRONT, -90).driveConstant(limit - 0.07, 90, -90)));
        // 0.13 in past the limit is inside the margin
        assertOnly(validate(AutoRoute.builder("x").start(startX, FRONT, -90).driveConstant(limit + 0.13, 90, -90)),
                Rule.HIVE_KEEPOUT, Severity.ERROR);
        assertOnly(validate(AutoRoute.builder("x").start(startX, FRONT, -90).driveConstant(limit + 1.63, 90, -90)),
                Rule.HIVE_KEEPOUT, Severity.ERROR);
    }

    @Test
    public void aLegAlongTheWallThroughAFlowerPlateIsAnError() {
        // start A3, drive straight down the left wall past FLOWER 1 (y 45..51)
        List<Issue> l = validate(AutoRoute.builder("x").start(FRONT, 61.5, 180).driveConstant(FRONT, 30, 180));
        assertOnly(l, Rule.FLOWER_KEEPOUT, Severity.ERROR);
        assertTrue(first(l, Rule.FLOWER_KEEPOUT).message.contains("FLOWER 1"));
    }

    @Test
    public void noDriveMayEnterAFlowerPlateEvenJustBeforeItsIntake() {
        // a drive to (14.37, 48, 180) puts the front edge 4.6 in from the wall, inside the 4.75 in plate (plus its margin)
        AutoRoute.Builder plain = AutoRoute.builder("x").start(FRONT, 61.5, 180).driveConstant(FRONT + 4.6, 62, 180)
                .driveConstant(FRONT + 4.6, 48, 180);
        assertOnly(validate(plain), Rule.FLOWER_KEEPOUT, Severity.ERROR);

        // only the shovel's straight collect drive may come up to a plate; a DRIVE into it is an ERROR
        AutoRoute.Builder intake = AutoRoute.builder("x").start(FRONT, 61.5, 180).driveConstant(FRONT + 4.6, 62, 180)
                .driveConstant(FRONT + 4.6, 48, 180)
                .intakeFlower(2.4, 48, 4);
        List<Issue> l = validate(intake);
        boolean driveFlagged = false;
        for (Issue i : l) {
            driveFlagged |= i.rule == Rule.FLOWER_KEEPOUT && i.severity == Severity.ERROR && i.stepIndex == 2;
        }
        assertTrue("the DRIVE into the plate is an ERROR: " + l, driveFlagged);
    }

    // ---- sides (G402) ----

    @Test
    public void theRobotCenterMustStayOnTheOwnSide() {
        double mid = FieldGeometry.CENTER_IN;
        List<Issue> l = validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(mid + 3.0, FRONT, -90));
        assertOnly(l, Rule.SIDE_G402, Severity.ERROR);
        assertEquals(1, first(l, Rule.SIDE_G402).stepIndex);
        // the center exactly on the line: the body overhangs it, and in AUTO the WHOLE robot stays on its side (an ERROR too)
        List<Issue> onLine = validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(mid, FRONT, -90));
        assertOnly(onLine, Rule.SIDE_G402, Severity.ERROR);
        assertTrue(first(onLine, Rule.SIDE_G402).message.contains("outline"));
        // the whole robot SIDE_LINE_MARGIN_IN short of the line is fine; 0.1 in less is not
        double edge = mid - BioBuzzConstants.Robot.RIGHT_EXTENT_IN - AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
        assertEquals(0, count(validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(edge - 0.01, FRONT, -90)), Rule.SIDE_G402,
                Severity.ERROR));
        assertEquals(1, count(validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(edge + 0.1, FRONT, -90)), Rule.SIDE_G402,
                Severity.ERROR));
    }

    // ---- POLLEN (G407) ----

    @Test
    public void holdingMoreThanFourPollenIsAnError() {
        // 4 pre-loads + the 4 the GARDEN gives (the wedges reach the corner one too) = 8
        List<Issue> l = validate(AutoRoute.builder("x").start(35, FRONT, -90)
                .driveConstant(9, FRONT + 0.8, -90).wallContact()
                .intakeGarden(5.9, 1.4, 9, FRONT + 0.8, -90, 4));
        assertOnly(l, Rule.CAPACITY_G407, Severity.ERROR);
        assertTrue(first(l, Rule.CAPACITY_G407).message, first(l, Rule.CAPACITY_G407).message.contains("8 POLLEN"));
    }

    @Test
    public void firingPollenTheRobotDoesNotHoldIsAnError() {
        // (the REAR cell faces down at the start, so these volleys have other findings; this test ignores them)
        List<Issue> none = validate(AutoRoute.builder("x").start(58, FRONT, -90).shootSide(Side.REAR, 4).shootSide(Side.REAR, 1));
        assertEquals(1, count(none, Rule.CAPACITY_G407, Severity.ERROR));
        assertEquals(2, first(none, Rule.CAPACITY_G407).stepIndex);
        assertTrue(first(none, Rule.CAPACITY_G407).message.contains("holds none"));

        // (5 POLLEN are more than the 4 the robot holds, whatever the cell does)
        List<Issue> tooMany = validate(AutoRoute.builder("x").start(58, FRONT, -90).shootUp(5));
        assertEquals(1, count(tooMany, Rule.CAPACITY_G407, Severity.ERROR));
        assertTrue(first(tooMany, Rule.CAPACITY_G407).message.contains("only 4"));
    }

    @Test
    public void aFullCycleStaysWithinCapacity() {
        // shoot 4 (the HIVE tips on the 3rd and the 4th stays in the robot), take 3 from the GARDEN, shoot 4: never more than 4 held
        AutoRoute.Builder b = AutoRoute.builder("x").start(58, FRONT, -90)
                .shootUp(4)
                .driveConstant(9, 18, -90)
                .driveConstant(9, FRONT + 0.8, -90).wallContact()
                .intakeGarden(5.9, 1.4, 9, FRONT + 0.8, -90, 3)
                .shootUp(4);
        assertEquals(0, count(validate(b), Rule.CAPACITY_G407, Severity.ERROR));
    }

    @Test
    public void takingFromAnEmptySourceIsAWarning() {
        AutoRoute.Builder b = AutoRoute.builder("x").start(58, FRONT, -90)
                .shootUp(4)
                .driveConstant(9, FRONT + 0.8, -90).wallContact()
                .intakeGarden(5.9, 1.4, 9, FRONT + 0.8, -90, 4)
                .shootUp(4)
                .driveConstant(9, FRONT + 0.8, -90).wallContact()
                .intakeGarden(5.9, 1.4, 9, FRONT + 0.8, -90, 4);
        List<Issue> l = validate(b);
        assertEquals(1, count(l, Rule.SOURCE, Severity.WARN));
        assertTrue(first(l, Rule.SOURCE).message.contains("only 0 POLLEN are left"));
        assertEquals(0, count(l, Rule.SOURCE, Severity.ERROR));
    }

    @Test
    public void takingFromTheOtherAlliancesSourcesIsAnError() {
        // robot pose on the own side so that only the source is wrong: FLOWER 4 sits on the audience wall at x = 96 (blue's)
        List<Issue> flower = validate(AutoRoute.builder("x").start(58, FRONT, -90).shootUp(4)
                .driveConstant(70, 12, 0).intakeFlower(96, 2.4, 1));
        assertEquals(1, count(flower, Rule.SOURCE, Severity.ERROR));
        assertTrue(first(flower, Rule.SOURCE).message.contains("opposing side"));
        List<Issue> garden = validate(AutoRoute.builder("x").start(58, FRONT, -90).shootUp(4)
                .driveConstant(70, 12, 0).intakeGarden(135, 138, 70, 12, 0, 1));
        assertEquals(1, count(garden, Rule.SOURCE, Severity.ERROR));
    }

    @Test
    public void anIntakeWhoseTargetIsNearNoSourceIsAWarning() {
        List<Issue> l = validate(AutoRoute.builder("x").start(58, FRONT, -90).shootUp(4)
                .driveConstant(30, 30, 0).intakeFlower(60, 30, 1));
        assertEquals(1, count(l, Rule.SOURCE, Severity.WARN));
        assertTrue(first(l, Rule.SOURCE).message.contains("nothing to collect"));
    }

    @Test
    public void aFloorIntakeNeedsSomethingThatCouldHaveLandedThere() {
        AutoRoute.Builder before = AutoRoute.builder("x").start(58, FRONT, -90)
                .driveConstant(30, 30, 0).intakeFloor(34, 30, 30, 30, 0, 1);
        assertEquals("nothing was shot yet", 1, count(validate(before), Rule.SOURCE, Severity.WARN));
        AutoRoute.Builder after = AutoRoute.builder("x").start(58, FRONT, -90).shootUp(4)
                .driveConstant(30, 30, 0).intakeFloor(34, 30, 30, 30, 0, 1);
        assertEquals(0, count(validate(after), Rule.SOURCE, Severity.WARN));
    }

    // ---- time (G401) ----

    @Test
    public void theTimeLimitIsAnErrorBeyond30Seconds() {
        assertClean(validate(AutoRoute.builder("x").start(58, FRONT, -90).waitSeconds(20)));
        // no safety margin since 2026-12-16: up to 30 s is clean (the sims check the full run)
        assertClean(validate(AutoRoute.builder("x").start(58, FRONT, -90).waitSeconds(29.0)));
        assertClean(validate(AutoRoute.builder("x").start(58, FRONT, -90).waitSeconds(30.0)));
        List<Issue> over = validate(AutoRoute.builder("x").start(58, FRONT, -90).waitSeconds(31.0));
        assertOnly(over, Rule.TIME_G401, Severity.ERROR);
        assertEquals(-1, first(over, Rule.TIME_G401).stepIndex);
    }

    @Test
    public void endingInsideTheHiveFrameIsAnError() {
        List<Issue> l = validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(60, 70, 0));
        assertEquals(1, count(l, Rule.END_POSE, Severity.ERROR));
        assertEquals("the last step", 1, first(l, Rule.END_POSE).stepIndex);
        // getting there also crossed the keep-out
        assertTrue(count(l, Rule.HIVE_KEEPOUT, Severity.ERROR) >= 1);
    }

    @Test
    public void endingWithTheBodyOverTheCenterLineIsAnError() {
        AutoRoute.Builder b = AutoRoute.builder("x").start(58, FRONT, -90).shootUp(4)
                .driveConstant(30, 14.8, -90).driveReverseTangent(30, 110).driveConstant(66, 110, 0);
        List<Issue> l = validate(b);
        assertEquals(l.toString(), 1, count(l, Rule.SIDE_G402, Severity.ERROR));
        assertEquals("the last leg", 4, first(l, Rule.SIDE_G402).stepIndex);
        // the end pose is also inside the opponent HIVE's spill zone: that is the only other finding, a WARN
        for (Issue i : l) {
            assertTrue(i.toString(), i.rule == Rule.SIDE_G402 || (i.rule == Rule.SPILL_G409 && i.severity == Severity.WARN));
        }
    }

    @Test
    public void aShootFromThePoseTheSolverWouldChooseIsFine() {
        assertClean(validate(AutoRoute.builder("x").start(58, FRONT, -90).shootUp(4)));
        assertClean(validate(AutoRoute.builder("x").start(58, FRONT, -90).shootUp(58, FRONT, -90, 4)));
    }

    @Test
    public void aShootOutsideTheStandoffBandIsAWarning() {
        // the old B1 hold pose (with the 8.639 in wedge front) is 45.6 in from the cell (ball exit 5.381 in behind the center of rotation); it also swings through the wall
        List<Issue> far = validate(AutoRoute.builder("x").start(35, FRONT, -90).shootUp(35, FRONT, -115, 4));
        assertEquals(1, count(far, Rule.SHOOT_POSE, Severity.WARN));
        assertTrue(first(far, Rule.SHOOT_POSE).message.contains("standoff band"));
        assertTrue(first(far, Rule.SHOOT_POSE).message.contains("45.6"));
        // far too close to the HIVE
        double axis = FieldGeometry.RED_HIVE_AXIS_X_IN;
        List<Issue> near = validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(axis, 30, -90)
                .shootUp(axis, 30, -90, 4));
        assertEquals(1, count(near, Rule.SHOOT_POSE, Severity.WARN));
        assertEquals(0, count(near, Rule.SHOOT_POSE, Severity.ERROR));
    }

    /**
     * Situation: a shooting pose inside the 33-43 in standoff band but outside the range band the robot itself shoots from (34.5-41.5 in):
     * on the HIVE axis, 33.4 in from the rear cell (the old C1 pose was 32.8 in). Expected: one SHOOT_POSE WARN saying the volley first steps
     * to a spot of its own. The rear FLOWER shot (35.5 in) has no such WARN.
     */
    @Test
    public void aShootInsideTheStandoffBandButOutsideTheRobotsRangeBandIsAWarning() {
        Pose2 old = Pose2.ofDegrees(FieldGeometry.RED_HIVE_AXIS_X_IN, 126.0, 90.0);
        double startX = PartnerTipRoutes.REAR_WALL_START_X;
        double startY = PartnerTipRoutes.REAR_WALL_FRONT_ON_Y;
        List<Issue> l = validate(AutoRoute.builder("x").partnerTipsFirst().start(startX, startY, 90).driveConstant(startX, old.y, 90)
                .driveConstant(old.x, old.y, 90).waitForTip(19.0).shootUp(old.x, old.y, 90, 4));
        int band = 0;
        for (Issue i : l) {
            band += i.rule == Rule.SHOOT_POSE && i.message.contains("steps to a spot of its own") ? 1 : 0;
        }
        assertEquals(l.toString(), 1, band);
        Pose2 now = FlowerRoutes.REAR_FLOWER_SHOT;
        for (Issue i : validate(AutoRoute.builder("x").partnerTipsFirst().start(startX, startY, 90).driveConstant(startX, old.y, 90)
                .driveConstant(now.x, now.y, 90).waitForTip(19.0).shootUp(now.x, now.y, 90, 4))) {
            assertFalse(i.toString(), i.rule == Rule.SHOOT_POSE && i.message.contains("steps to a spot of its own"));
        }
    }

    @Test
    public void aShootWithTheBackTurnedAwayFromTheCellIsAWarning() {
        // C1 start has the back to the cell; turning around the front toward it
        double axis = FieldGeometry.RED_HIVE_AXIS_X_IN;
        List<Issue> l = validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(axis, 14, 90)
                .shootUp(axis, 14, 90, 4));
        boolean aim = false;
        for (Issue i : l) {
            aim |= i.rule == Rule.SHOOT_POSE && i.message.contains("deg away from the aim point");
        }
        assertTrue(l.toString(), aim);
    }

    @Test
    public void aShootFromTheWrongSideOfTheHiveIsAWarning() {
        // a robot at the rear wall (legal C6 start) cannot shoot the audience-side UP cell
        double rearY = FieldGeometry.SIZE_IN - FRONT;
        List<Issue> l = validate(AutoRoute.builder("x").start(61.5, rearY, 90).shootUp(61.5, rearY, 90, 4));
        boolean side = false;
        for (Issue i : l) {
            side |= i.rule == Rule.SHOOT_POSE && i.message.contains("wrong side");
        }
        assertTrue(l.toString(), side);
    }

    @Test
    public void shootingAtACellThatIsDownIsAWarningAndTheHiveStateFlipsAfterATip() {
        // at match start the red AUDIENCE cell is UP: a fixed REAR shot is at the DOWN cell
        List<Issue> down = validate(AutoRoute.builder("x").start(58, FRONT, -90).shootSide(Side.REAR, 4));
        assertEquals(1, count(down, Rule.SHOOT_TARGET, Severity.WARN));
        assertTrue(first(down, Rule.SHOOT_TARGET).message.contains("REAR"));
        // fixed AUDIENCE is right at the start...
        assertEquals(0, count(validate(AutoRoute.builder("x").start(58, FRONT, -90).shootSide(Side.AUDIENCE, 4)),
                Rule.SHOOT_TARGET, Severity.WARN));
        // ...but after the pre-loads tip the HIVE (3 staged NECTAR + 3 POLLEN) the REAR cell is UP and AUDIENCE is down;
        // 4 more into the empty REAR cell do not tip it
        AutoRoute.Builder afterTip = AutoRoute.builder("x").start(58, FRONT, -90)
                .shootUp(4)
                .driveConstant(9, FRONT + 0.8, -90).wallContact()
                .intakeGarden(5.9, 1.4, 9, FRONT + 0.8, -90, 4)
                .shootUp(4)
                .driveConstant(9, FRONT + 0.8, -90).wallContact()
                .intakeGarden(5.9, 1.4, 9, FRONT + 0.8, -90, 4)
                .shootSide(Side.AUDIENCE, 4);
        assertEquals(1, count(validate(afterTip), Rule.SHOOT_TARGET, Severity.WARN));
    }

    @Test
    public void aParkOutsideTheLoadingZoneIsAnError() {
        List<Issue> l = validate(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(30, 30, -90).park(30, 30, -90));
        assertOnly(l, Rule.PARK_ZONE, Severity.ERROR);
        assertEquals(2, first(l, Rule.PARK_ZONE).stepIndex);
    }

    @Test
    public void aShallowParkIsAWarningADeepOneIsFine() {
        // a shallow park: the robot at (12, 88.496, 0) reaches y 97.49 (8.996 in to the left), 2.9 in into the zone (which starts at y 94.58)
        AutoRoute.Builder shallow = AutoRoute.builder("x").start(33, FRONT + 0.5, -90)
                .driveReverseTangent(33, 50, -90).driveReverseTangent(28, 88.496, -90).driveReverseTangent(12, 88.496, 0).park(12, 88.496, 0);
        List<Issue> l = validate(shallow);
        assertOnly(l, Rule.PARK_ZONE, Severity.WARN);
        String message = first(l, Rule.PARK_ZONE).message;
        double overlap = 88.496 + SIDE - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
        assertTrue(message, message.contains(String.format(Locale.ROOT, "only %.1f in", overlap)));
        // 12 in deeper in y: 7.8 in overlap (back edge 3.77 in off the wall, zone 11.573 in deep in x)
        assertClean(validate(AutoRoute.builder("x").start(33, FRONT + 0.5, -90)
                .driveReverseTangent(33, 50, -90).driveReverseTangent(30, 90, -90).driveLinear(12, 108, 0).park(12, 108, 0)));
    }

    @Test
    public void anExplicitPoseFarFromWhereTheRobotIsWantsADriveFirst() {
        List<Issue> l = validate(AutoRoute.builder("x").start(58, FRONT, -90).shootUp(4)
                .intakeGarden(5.9, 1.4, 9, FRONT + 0.8, -90, 4));
        // (the shoot pose is AUTO: the solver drives, no warning; the intake pose is explicit and 50 in away)
        assertEquals(1, count(l, Rule.IMPLICIT_MOVE, Severity.WARN));
        assertEquals(2, first(l, Rule.IMPLICIT_MOVE).stepIndex);
        // with a DRIVE first the warning is gone
        assertEquals(0, count(validate(AutoRoute.builder("x").start(58, FRONT, -90).shootUp(4)
                .driveConstant(9, 18, -90).driveConstant(9, FRONT + 0.8, -90).wallContact()
                .intakeGarden(5.9, 1.4, 9, FRONT + 0.8, -90, 4)), Rule.IMPLICIT_MOVE, Severity.WARN));
    }

    // ---- NO TIP BRANCH (steps marked giveUpOnly) ----

    /**
     * A small route 5: the rear-wall start, the turned shot after a WAIT_FOR_TIP, down the corridor, then ONLY IF NO TIP IS SEEN a drive
     * to the anchor shot (1 in off the audience wall) and 4 at {@code noTipCell}, then the park. {@code detourY} (in, NaN = none): an extra
     * no-tip leg to that y first.
     */
    private static AutoRoute noTipRoute(double giveUpSec, Side noTipCell, double detourY) {
        return noTipRoute(giveUpSec, noTipCell, detourY, Double.NaN);
    }

    /** The same with a LATE branch: a tip seen after {@code switchSec} (s, NaN = no late branch) skips the turned shot. */
    private static AutoRoute noTipRoute(double giveUpSec, Side noTipCell, double detourY, double switchSec) {
        RouteAnalysis r5 = RouteCatalog.byId(PartnerTipRoutes.B6_GARDEN_TIP_PARK).analyze();
        Pose2 shot = r5.step(1).to;
        Pose2 park = r5.endPose();
        Pose2 s = PartnerTipRoutes.NO_TIP_SHOT;
        AutoRoute.Builder b = AutoRoute.builder("x").partnerTipsFirst()
                .start(PartnerTipRoutes.REAR_WALL_START_X, PartnerTipRoutes.REAR_WALL_FRONT_ON_Y, 90)
                .driveLinear(shot.x, shot.y, shot.headingDegrees()).waitForTip(giveUpSec);
        if (!Double.isNaN(switchSec)) {
            b.lateAfter(switchSec);
        }
        b.shootUp(shot.x, shot.y, shot.headingDegrees(), 4);
        if (!Double.isNaN(switchSec)) {
            b.fullPlanOnly();
        }
        b.driveLinear(26, SelfTipRoutes.GARDEN_EXIT_Y, -90).via(26, 110);
        if (!Double.isNaN(detourY)) {
            b.driveConstant(s.x, detourY, -90).giveUpOnly();
        }
        return b.driveConstant(s.x, s.y, -90).giveUpOnly()
                .shootSide(noTipCell, s.x, s.y, -90, 4).giveUpOnly()
                .driveConstant(26, SelfTipRoutes.GARDEN_EXIT_Y, -90)
                .driveLinear(park.x, park.y, park.headingDegrees())
                .park(park.x, park.y, park.headingDegrees()).build();
    }

    /** Issues whose message starts with the NO TIP BRANCH tag. */
    private static List<Issue> noTipBranch(List<Issue> issues) {
        List<Issue> out = new ArrayList<Issue>();
        for (Issue i : issues) {
            if (i.message.startsWith("NO TIP BRANCH")) {
                out.add(i);
            }
        }
        return out;
    }

    /** Situation: the no-tip volley at the cell UP from the start (AUDIENCE), give-up at 17.5 s. Expected: no findings. */
    @Test
    public void aNoTipVolleyAtTheStartUpCellIsClean() {
        assertClean(validate(noTipRoute(17.5, Side.AUDIENCE, Double.NaN)));
    }

    /** Situation: the no-tip volley aimed at the REAR cell, DOWN when no tip came. Expected: a SHOOT_TARGET ERROR in the NO TIP BRANCH. */
    @Test
    public void aNoTipVolleyAtACellThatIsDownIsAnError() {
        List<Issue> l = validate(noTipRoute(17.5, Side.REAR, Double.NaN));
        Issue down = null;
        for (Issue i : noTipBranch(l)) {
            down = i.rule == Rule.SHOOT_TARGET && i.isError() ? i : down;
        }
        assertTrue("expected a NO TIP BRANCH SHOOT_TARGET ERROR: " + l, down != null);
        assertEquals(l.toString(), 6, down.stepIndex);
        assertTrue(down.message, down.message.contains("would never fire"));
        assertFalse(RouteValidator.isRunnable(l));
    }

    /** Situation: a no-tip leg that ends 1 in through the audience wall. Expected: a FIELD_BOUNDS ERROR on that leg, in the NO TIP BRANCH. */
    @Test
    public void aNoTipLegThroughAWallIsAnError() {
        List<Issue> l = validate(noTipRoute(17.5, Side.AUDIENCE, PartnerTipRoutes.NO_TIP_SHOT.y - 2.0));
        boolean wall = false;
        for (Issue i : noTipBranch(l)) {
            wall |= i.rule == Rule.FIELD_BOUNDS && i.isError() && i.stepIndex == 5;
        }
        assertTrue("expected a NO TIP BRANCH FIELD_BOUNDS ERROR on step 6: " + l, wall);
        // the full plan skips that leg: every ERROR comes from the NO TIP BRANCH
        for (Issue i : l) {
            assertTrue(i.toString(), !i.isError() || i.message.startsWith("NO TIP BRANCH"));
        }
    }

    /**
     * Situation: a hand-set give-up later than the no-tip branch allows (its drive and volley must still end by 30 s), but early enough for
     * the full plan. Expected: one TIP_ASSUMPTION WARN on the wait that names the earlier give-up the robot really uses.
     */
    @Test
    public void aGiveUpTooLateForTheNoTipBranchIsAWarning() {
        AutoRoute draft = noTipRoute(17.5, Side.AUDIENCE, Double.NaN);
        RouteAnalysis a = FastFeederRobot.analyze(draft);
        RouteAnalysis.StepInfo wait = a.step(2);
        double branchLatest = a.giveUpBranchLatestSec(wait);
        double fullLatest = a.latestGiveUpSec(wait);
        assertTrue("the no-tip branch is longer than the full plan: " + branchLatest + " < " + fullLatest, branchLatest + 1.0 < fullLatest);
        double late = (branchLatest + fullLatest) / 2.0;
        List<Issue> l = validate(noTipRoute(late, Side.AUDIENCE, Double.NaN));
        assertOnly(l, Rule.TIP_ASSUMPTION, Severity.WARN);
        assertEquals(l.toString(), 1, l.size());
        Issue i = l.get(0);
        assertEquals(2, i.stepIndex);
        assertTrue(i.message, i.message.contains("NO TIP branch"));
        assertTrue(i.message, i.message.contains("so the robot gives up at " + RouteValidator.sec(branchLatest)));
    }

    /**
     * Situation: a LATE branch whose switch time is after the latest give-up the no-tip branch allows (the give-up 0.5 s after the switch).
     * Expected: a TIP_ASSUMPTION WARN on the wait that the late branch never runs.
     */
    @Test
    public void aSwitchTimeAfterTheNoTipBranchLatestGiveUpIsAWarning() {
        RouteAnalysis a = FastFeederRobot.analyze(noTipRoute(17.5, Side.AUDIENCE, Double.NaN));
        double branchLatest = a.giveUpBranchLatestSec(a.step(2));
        List<Issue> l = validate(noTipRoute(branchLatest + 1.0, Side.AUDIENCE, Double.NaN, branchLatest + 0.5));
        boolean never = false;
        for (Issue i : l) {
            never |= i.rule == Rule.TIP_ASSUMPTION && i.severity == Severity.WARN && i.stepIndex == 2
                    && i.message.contains("the latest give-up the NO TIP branch allows");
        }
        assertTrue("expected the switch-time WARN: " + l, never);
    }

    @Test
    public void issuesAreSortedByStepAndKnowTheirManualRule() {
        List<Issue> l = validate(AutoRoute.builder("x").start(35, FRONT, -90).shootUp(35, FRONT, -115, 4).waitSeconds(40));
        int previous = -2;
        for (Issue i : l) {
            int idx = i.stepIndex < 0 ? Integer.MAX_VALUE : i.stepIndex;
            assertTrue("sorted by step: " + l, idx >= previous);
            previous = idx;
            assertFalse(i.rule.manualRule().isEmpty());
            assertFalse(i.message.isEmpty());
        }
        assertEquals("the whole-route time issue comes last", -1, l.get(l.size() - 1).stepIndex);
        assertFalse(RouteValidator.isRunnable(l));
        assertTrue(RouteValidator.isRunnable(validate(base())));
        Issue bounds = first(l, Rule.FIELD_BOUNDS);
        assertEquals(2, bounds.stepNumber());
        assertTrue(bounds.toString(), bounds.toString().startsWith("ERROR step 2 [9.2]"));
    }
}
