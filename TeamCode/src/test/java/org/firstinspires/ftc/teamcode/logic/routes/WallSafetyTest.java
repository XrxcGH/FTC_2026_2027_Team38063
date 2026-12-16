package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/**
 * The robot may TOUCH a field wall but never clip into or past it. Each test is a tiny route checked for RED and its BLUE half turn.
 * Edges from the pose (spin point): front {@code F} 8.639 in (wedge tips), rear {@code B} 8.228 in, side {@code S} 8.996 in, far corner {@code R} 12.47 in.
 */
public class WallSafetyTest {
    private static final double F = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double B = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    private static final double S = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
    private static final double R = Math.hypot(F, S);
    private static final double TOL = AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN;
    private static final double SIZE = FieldGeometry.SIZE_IN;

    /** Validates for RED and BLUE, checks both give the same findings, returns the RED ones. */
    private static List<Issue> check(AutoRoute.Builder b) {
        AutoRoute red = b.build();
        List<Issue> r = RouteValidator.check(red);
        List<Issue> blue = RouteValidator.check(red.forAlliance(Alliance.BLUE));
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

    private static int wallErrors(List<Issue> issues) {
        int n = 0;
        for (Issue i : issues) {
            if (i.rule == Rule.FIELD_BOUNDS && i.severity == Severity.ERROR) {
                n++;
            }
        }
        return n;
    }

    private static Issue wallError(List<Issue> issues) {
        for (Issue i : issues) {
            if (i.rule == Rule.FIELD_BOUNDS) {
                return i;
            }
        }
        throw new AssertionError("no FIELD_BOUNDS finding in " + issues);
    }

    private static void assertNoWallError(String why, List<Issue> issues) {
        assertEquals(why + ": " + issues, 0, wallErrors(issues));
    }

    private static void assertWallError(String why, List<Issue> issues) {
        assertTrue(why + ": expected a wall ERROR but got " + issues, wallErrors(issues) >= 1);
    }

    private static String inches(double v) {
        return String.format(Locale.ROOT, "%.1f in", v);
    }

    // ---- 1. No wall allowance: wall-contact legs get no extra room ----

    @Test
    public void aLegMarkedWallContactMayTouchTheWallButNotPushIntoIt() {
        assertNoWallError("touching", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(30, F, -90).wallContact()));
        // 0.1 in of overlap is measurement noise (FIELD_BOUNDS_TOLERANCE_IN).
        assertNoWallError("within the tolerance", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(30, F - TOL, -90).wallContact()));
        // 0.9 in of overlap is an ERROR, marked or not.
        List<Issue> pushed = check(AutoRoute.builder("x").start(58, F, -90).driveConstant(30, F - 0.9, -90).wallContact());
        assertEquals(1, wallErrors(pushed));
        assertTrue(wallError(pushed).message, wallError(pushed).message.contains("0.9 in"));
        assertEquals(1, wallError(pushed).stepIndex);
        assertWallError("unmarked", check(AutoRoute.builder("x").start(58, F, -90).driveConstant(30, F - 0.9, -90)));
        assertWallError("0.2 in", check(AutoRoute.builder("x").start(58, F, -90).driveConstant(30, F - 0.2, -90)));
        // The same with the BACK edge to the wall: the pose may be only 8.228 in from it; 0.9 in less is an ERROR.
        assertNoWallError("back touching", check(AutoRoute.builder("x").start(58, B, 90).driveConstant(30, B, 90).wallContact()));
        assertWallError("back 0.9 in in", check(AutoRoute.builder("x").start(58, B, 90).driveConstant(30, B - 0.9, 90).wallContact()));
    }

    @Test
    public void theConstantThatAllowedItDoesNotExistAnyMore() {
        for (Class<?> group : new Class<?>[]{BioBuzzConstants.Auto.class, AutoPlanning.Checker.class}) {
            for (Field f : group.getFields()) {
                assertFalse("a wall allowance must not come back: " + f.getName(), f.getName().contains("WALL_CONTACT_ALLOWANCE"));
            }
        }
    }

    // ---- 2. Every wall ----

    @Test
    public void theAudienceAndRearWallsAreBothSolid() {
        assertNoWallError("touching", check(AutoRoute.builder("x").start(58, F, -90).driveConstant(30, F, -90)));
        assertWallError("0.5 in in", check(AutoRoute.builder("x").start(58, F, -90).driveConstant(30, F - 0.5, -90)));
        // Rear wall (blue: the audience wall): the legal C6 start, nudged sideways along the wall and then into it.
        assertNoWallError("touching", check(AutoRoute.builder("x").start(61.5, SIZE - F, 90).driveConstant(60.5, SIZE - F, 90)));
        assertWallError("0.5 in in", check(AutoRoute.builder("x").start(61.5, SIZE - F, 90).driveConstant(60.5, SIZE - F + 0.5, 90)));
        assertNoWallError("back touching", check(AutoRoute.builder("x").start(58, B, 90).driveConstant(30, B, 90)));
        assertWallError("back 0.5 in in", check(AutoRoute.builder("x").start(58, B, 90).driveConstant(30, B - 0.5, 90)));
        assertNoWallError("rear wall, back touching", check(AutoRoute.builder("x").start(61.5, SIZE - B, -90).driveConstant(60.5, SIZE - B, -90)));
        assertWallError("rear wall, back 0.5 in in", check(AutoRoute.builder("x").start(61.5, SIZE - B, -90).driveConstant(60.5, SIZE - B + 0.5, -90)));
    }

    @Test
    public void theLeftAndRightWallsAreBothSolid() {
        assertNoWallError("touching", check(AutoRoute.builder("x").start(F, 61.5, 180).driveConstant(F, 70, 180)));
        assertWallError("0.5 in in", check(AutoRoute.builder("x").start(F, 61.5, 180).driveConstant(F - 0.5, 70, 180)));
        assertNoWallError("back touching", check(AutoRoute.builder("x").start(B, 61.5, 0).driveConstant(B, 70, 0)));
        assertWallError("back 0.5 in in", check(AutoRoute.builder("x").start(B, 61.5, 0).driveConstant(B - 0.5, 70, 0)));
        assertNoWallError("side touching", check(AutoRoute.builder("x").start(S, 61.5, -90).driveConstant(S, 70, -90)));
        assertWallError("side 0.5 in in", check(AutoRoute.builder("x").start(S, 61.5, -90).driveConstant(S - 0.5, 70, -90)));
    }

    @Test
    public void aStartPokingIntoAWallIsAnErrorAndTouchingIsNot() {
        // 0.18 in farther out than the back edge needs; facing the wall, the front edge (1.7 in longer) pokes 1.5 in through it.
        double y = B + 0.18;
        List<Issue> in = check(AutoRoute.builder("x").start(35, y, -90).waitSeconds(1));
        assertEquals(1, in.size());
        assertEquals(Rule.START_G304, in.get(0).rule);
        assertTrue(in.get(0).message, in.get(0).message.contains(String.format(Locale.ROOT, "out of the field by %.1f in", F - y)));
        assertTrue(check(AutoRoute.builder("x").start(35, F, -90).waitSeconds(1)).isEmpty());
        // The SAME position facing away from the wall does not poke through: the back edge is 0.18 in off it, which counts as touching.
        List<Issue> away = check(AutoRoute.builder("x").start(35, y, 90).waitSeconds(1));
        assertTrue(away.toString(), away.isEmpty());
        // Farther out than the contact tolerance it only fails "must touch a wall".
        List<Issue> far = check(AutoRoute.builder("x").start(35, B + 1.0, 90).waitSeconds(1));
        assertEquals(far.toString(), 1, far.size());
        assertTrue(far.get(0).message, !far.get(0).message.contains("sticks out") && far.get(0).message.contains("must touch"));
        List<Issue> back = check(AutoRoute.builder("x").start(35, B - 0.3, 90).waitSeconds(1));
        assertEquals(1, back.size());
        assertTrue(back.get(0).message, back.get(0).message.contains("out of the field by 0.3 in"));
    }

    // ---- 3. The four corners ----

    @Test
    public void theAudienceLeftCornerAndItsOppositeCornerAreSolid() {
        // Slide along the audience wall into the corner: front edge on y = 0, left side on x = 0.
        assertNoWallError("touching both walls", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(S, F, -90)));
        assertWallError("0.5 in into the left wall", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(S - 0.5, F, -90)));
        assertWallError("0.5 in into the audience wall", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(S, F - 0.5, -90)));
        // A robot wedged in the corner cannot turn: its corner would go through the walls.
        List<Issue> turn = check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(S, F, -90).driveConstant(S, F, -80));
        assertWallError("turning in the corner", turn);
        assertEquals("only the turn (step 3), not the slide", 2, wallError(turn).stepIndex);
    }

    @Test
    public void theRearLeftCornerAndItsOppositeCornerAreSolid() {
        // Up the left wall into the corner: left side on x = 0, front on the rear wall y = SIZE (heading +y).
        assertNoWallError("touching both walls", check(AutoRoute.builder("x").start(S, 61.5, 90)
                .driveConstant(S, SIZE - F, 90)));
        assertWallError("0.5 in into the rear wall", check(AutoRoute.builder("x").start(S, 61.5, 90)
                .driveConstant(S, SIZE - F + 0.5, 90)));
        assertWallError("0.5 in into the left wall", check(AutoRoute.builder("x").start(S, 61.5, 90)
                .driveConstant(S - 0.5, SIZE - F, 90)));
        assertWallError("turning in the corner", check(AutoRoute.builder("x").start(S, 61.5, 90)
                .driveConstant(S, SIZE - F, 90).driveConstant(S, SIZE - F, 100)));
        // With the BACK edge in the corner (heading -y): the pose is only 8.228 in from the rear wall.
        assertNoWallError("back in the corner", check(AutoRoute.builder("x").start(S, 61.5, -90)
                .driveConstant(S, SIZE - B, -90)));
        assertWallError("back 0.5 in into the rear wall", check(AutoRoute.builder("x").start(S, 61.5, -90)
                .driveConstant(S, SIZE - B + 0.5, -90)));
    }

    // ---- 4. Turning in place: the corners of the rectangle, not a circle ----

    @Test
    public void turningInPlaceNextToTheWallPokesAFrontCornerThrough() {
        // Facing the audience wall, front edge 0.1 in off it (legal). Turn to 45 degrees: a front corner (12.47 in out) is 3.7 in through.
        List<Issue> l = check(AutoRoute.builder("x").start(58, F + 0.1, -90).driveConstant(58, F + 0.1, -45));
        assertEquals(1, wallErrors(l));
        assertEquals(1, wallError(l).stepIndex);
        assertTrue(wallError(l).message, wallError(l).message.contains(inches(R - (F + 0.1))));
    }

    @Test
    public void theSameTurnJustOutsideTheCircumscribedRadiusIsFine() {
        // R + 0.1 in is just more than the farthest corner (12.47 in): the corner stops 0.1 in short of the wall.
        double y = R + 0.1;
        assertNoWallError("R + 0.1 in", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(58, y, -90).driveConstant(58, y, -45)));
        assertNoWallError("and on to -90 -> -135", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(58, y, -90).driveConstant(58, y, -135)));
        // A wall 0.09 in too close is inside the 0.1 in noise tolerance; 0.3 in is not.
        double near = R - 0.09;
        assertNoWallError("inside the noise tolerance", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(58, near, -90).driveConstant(58, near, -45)));
        double tooNear = R - 0.3;
        assertWallError("0.3 in too close", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(58, tooNear, -90).driveConstant(58, tooNear, -45)));
    }

    @Test
    public void aTurnIsJudgedByTheRectangleNotByACircleAroundIt() {
        // Center 11.5 in from the wall. After a 10 degree turn the rectangle reaches only 10.07 in: clear. A 12.47 in circle would flag it.
        assertNoWallError("10 degrees at 11.5 in", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(58, 11.5, -90).driveConstant(58, 11.5, -100)));
        // 45 degrees reaches 12.47 in: 0.97 in through the wall.
        assertWallError("45 degrees at 11.5 in", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(58, 11.5, -90).driveConstant(58, 11.5, -45)));
    }

    @Test
    public void theBackOfTheRobotTurnsCloserToAWallThanTheFront() {
        // Back edge toward the wall (8.228 in): a 10 degree turn reaches 9.67 in; at 9.0 in out that is 0.67 in through the wall: ERROR.
        assertWallError("back, 10 degrees, 9.0 in out", check(AutoRoute.builder("x").start(58, B, 90)
                .driveConstant(58, 9.0, 90).driveConstant(58, 9.0, 100)));
        assertNoWallError("front, 10 degrees, 11.5 in out", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(58, 11.5, -90).driveConstant(58, 11.5, -100)));
        // 9.85 in out is enough for the back (9.67 in) but not for the front (10.07 in).
        assertNoWallError("back, 10 degrees, 9.85 in out", check(AutoRoute.builder("x").start(58, B, 90)
                .driveConstant(58, 9.85, 90).driveConstant(58, 9.85, 100)));
        assertWallError("front, 10 degrees, 9.85 in out", check(AutoRoute.builder("x").start(58, F, -90)
                .driveConstant(58, 9.85, -90).driveConstant(58, 9.85, -100)));
    }

    @Test
    public void aTurnWhileSlidingAlongAWallPokesACornerThroughToo() {
        // Slide along the audience wall with the front edge on it while the heading turns evenly from -90 to -45 degrees.
        List<Issue> bad = check(AutoRoute.builder("x").start(58, F, -90).driveLinear(30, F, -45));
        assertEquals(1, wallErrors(bad));
        // The corner already pokes through after the first couple of degrees, long before the end of the slide.
        Matcher first = Pattern.compile("first at \\((\\d+\\.\\d),").matcher(wallError(bad).message);
        assertTrue(wallError(bad).message, first.find());
        assertTrue("first violation near the start of the 28 in slide: " + wallError(bad).message,
                Double.parseDouble(first.group(1)) > 54.0);
        // The same slide R + 0.1 in out is clean, and so is a turn the other way.
        double y = R + 0.1;
        assertNoWallError("R + 0.1 in", check(AutoRoute.builder("x").start(58, F, -90).driveConstant(58, y, -90)
                .driveLinear(30, y, -45)));
        assertNoWallError("R + 0.1 in, other way", check(AutoRoute.builder("x").start(58, F, -90).driveConstant(58, y, -90)
                .driveLinear(30, y, -135)));
    }

    // ---- 5. Every kind of step ----

    @Test
    public void aGardenIntakeAtTheWallMayTouchItButNotPushIntoIt() {
        // Facing the audience wall, front edge on it, left side on the red wall: the pose is (S, F).
        AutoRoute.Builder touching = AutoRoute.builder("x").start(35, F, -90).shootUp(4)
                .driveConstant(S, 18, -90).driveConstant(S, F, -90).wallContact()
                .intakeGarden(5.9, 1.4, S, F, -90, 4);
        assertNoWallError("touching two walls", check(touching));
        AutoRoute.Builder pushing = AutoRoute.builder("x").start(35, F, -90).shootUp(4)
                .driveConstant(S, 18, -90).driveConstant(S, F - 0.9, -90).wallContact()
                .intakeGarden(5.9, 1.4, S, F - 0.9, -90, 4);
        List<Issue> l = check(pushing);
        assertWallError("pushing into the audience wall", l);
        assertEquals(3, wallError(l).stepIndex);
        // An intake with a pose of its own is judged on its own step.
        List<Issue> own = check(AutoRoute.builder("x").start(35, F, -90).shootUp(4)
                .driveConstant(S, 18, -90).intakeGarden(5.9, 1.4, S, F - 0.9, -90, 4));
        assertWallError("the intake pose is in the wall", own);
        assertEquals(3, wallError(own).stepIndex);
    }

    @Test
    public void aParkPoseThatPokesThroughTheWallIsAnError() {
        // Start 0.5 in off the wall (a robot on the wall cannot turn toward it).
        // PARK has the BACK edge toward the red wall: it needs 8.228 in, so 7.33 in is 0.9 in through.
        List<Issue> l = check(AutoRoute.builder("x").start(35, F + 0.5, -90)
                .driveReverseTangent(34, 50).driveReverseTangent(30, 90).driveLinear(12, 108, 0).park(B - 0.9, 108, 0));
        assertEquals(1, wallErrors(l));
        assertEquals("the PARK step", 4, wallError(l).stepIndex);
        assertNoWallError("the same park, touching", check(AutoRoute.builder("x").start(35, F + 0.5, -90)
                .driveReverseTangent(34, 50).driveReverseTangent(30, 90).driveLinear(12, 108, 0).park(B, 108, 0)));
    }

    @Test
    public void theEndPoseOfARouteIsCheckedToo() {
        // The route ends on a DRIVE whose last pose is 0.7 in through the left wall (back edge toward it).
        List<Issue> l = check(AutoRoute.builder("x").start(35, F + 0.5, -90)
                .driveReverseTangent(34, 50).driveReverseTangent(30, 90).driveConstant(B - 0.7, 108, 0));
        assertEquals(1, wallErrors(l));
        assertEquals(3, wallError(l).stepIndex);
        assertTrue(wallError(l).message, wallError(l).message.contains("0.7 in"));
    }

    @Test
    public void everyFindingNamesTheWallRuleAndHowFarThroughTheRobotWent() {
        List<Issue> l = check(AutoRoute.builder("x").start(58, F, -90).driveConstant(30, F - 0.9, -90));
        Issue i = wallError(l);
        assertEquals(Severity.ERROR, i.severity);
        assertTrue(i.message, i.message.contains("leaves the field by up to 0.9 in"));
        assertTrue(i.message, i.message.contains("cannot drive or turn through a wall"));
    }

    // ---- 6. Every wall and corner, facing every way: the real, off-center rectangle ----

    /** Robot corners at a pose (front-left, back-left, back-right, front-right), worked out here and not with Footprint. */
    private static double[][] corners(double x, double y, double headingDeg) {
        double h = Math.toRadians(headingDeg);
        double c = Math.cos(h);
        double s = Math.sin(h);
        double[][] local = {{F, S}, {-B, S}, {-B, -S}, {F, -S}};
        double[][] out = new double[4][2];
        for (int i = 0; i < 4; i++) {
            out[i][0] = x + local[i][0] * c - local[i][1] * s;
            out[i][1] = y + local[i][0] * s + local[i][1] * c;
        }
        return out;
    }

    private static double[] minMax(double x, double y, double headingDeg) {
        double[] r = {Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (double[] p : corners(x, y, headingDeg)) {
            r[0] = Math.min(r[0], p[0]);
            r[1] = Math.max(r[1], p[0]);
            r[2] = Math.min(r[2], p[1]);
            r[3] = Math.max(r[3], p[1]);
        }
        return r;
    }

    /**
     * Situation: the robot touching the red, audience and rear walls and two corners, facing 0, 90, 180 and -90 degrees (20 starts).
     * Expected: every touching start is legal; 0.3 in closer is a G304 ERROR; 0.2 in away is still legal (0.75 in contact tolerance).
     */
    @Test
    public void everyFacingAtEveryWallAndCornerTouchesAndOneBitCloserClips() {
        // Placements: the wall touched (red, audience, rear or a corner) and a free spot along it (clear of FLOWER plates, LOADING ZONE).
        double[][] placements = {
                // wallX (0 = red wall, NaN none), wallY (0 = audience wall, SIZE = rear wall, NaN none), freeX, freeY
                {0.0, Double.NaN, Double.NaN, 30.0},
                {Double.NaN, 0.0, 30.0, Double.NaN},
                {Double.NaN, SIZE, 30.0, Double.NaN},
                {0.0, 0.0, Double.NaN, Double.NaN},
                {0.0, SIZE, Double.NaN, Double.NaN}};
        int starts = 0;
        for (double[] p : placements) {
            for (int deg : new int[] {0, 90, 180, -90}) {
                // Footprint box around a pose at (0, 0): {minX, maxX, minY, maxY}; a corner can lead.
                double[] box = minMax(0.0, 0.0, deg);
                double x = Double.isNaN(p[0]) ? p[2] : -box[0];
                double y = Double.isNaN(p[1]) ? p[3] : (p[1] == 0.0 ? -box[2] : SIZE - box[3]);
                // The footprint, worked out independently, touches the walls it should.
                double[] mm = minMax(x, y, deg);
                if (!Double.isNaN(p[0])) {
                    assertEquals("red wall touched at " + deg, 0.0, mm[0], 1e-9);
                }
                if (!Double.isNaN(p[1])) {
                    assertEquals("audience/rear wall touched at " + deg, p[1], p[1] == 0.0 ? mm[2] : mm[3], 1e-9);
                }
                String where = "wall " + Arrays.toString(p) + " facing " + deg;
                List<Issue> touching = check(AutoRoute.builder("x").start(x, y, deg).waitSeconds(1));
                assertTrue(where + ": " + touching, touching.isEmpty());
                // 0.3 in closer to every wall it touches: a clip.
                double cx = Double.isNaN(p[0]) ? x : x - 0.3;
                double cy = Double.isNaN(p[1]) ? y : (p[1] == 0.0 ? y - 0.3 : y + 0.3);
                List<Issue> clip = check(AutoRoute.builder("x").start(cx, cy, deg).waitSeconds(1));
                assertEquals(where + ": " + clip, 1, clip.size());
                assertEquals(where, Rule.START_G304, clip.get(0).rule);
                assertTrue(where + ": " + clip.get(0).message, clip.get(0).message.contains("out of the field by 0.3 in"));
                // 0.2 in away from the wall (a hand-placed robot): still a legal start.
                double ax = Double.isNaN(p[0]) ? x : x + 0.2;
                double ay = Double.isNaN(p[1]) ? y : (p[1] == 0.0 ? y + 0.2 : y - 0.2);
                List<Issue> off = check(AutoRoute.builder("x").start(ax, ay, deg).waitSeconds(1));
                assertTrue(where + " 0.2 in off the wall: " + off, off.isEmpty());
                starts++;
            }
        }
        assertEquals(20, starts);
    }

    /**
     * Situation: a start 0.3 in too close to the audience wall with the front, back or a side edge to it.
     * Expected: the finding says that edge reaches 9.8, 8.0 or 8.8 in from the center of rotation ({@link BioBuzzConstants.Robot}).
     */
    @Test
    public void theStartFindingSaysHowFarTheCenterOfRotationMustBeFromTheWallForEachFacing() {
        double[][] cases = {{-90, F}, {90, B}, {0, S}, {180, S}};
        for (double[] c : cases) {
            List<Issue> l = check(AutoRoute.builder("x").start(35, c[1] - 0.3, c[0]).waitSeconds(1));
            String m = l.get(0).message;
            assertTrue("facing " + c[0] + ": " + m, m.contains("reaches " + inches(c[1]) + " from the center"));
            assertTrue("facing " + c[0] + ": " + m, m.contains("wall at y = 0.0"));
        }
    }
}
