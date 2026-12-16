package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.junit.Test;

/**
 * Tests the legal starts of rule G304 ({@link StartPoseSearch}) and their stretches of wall,
 * against an independent brute force using {@link Footprint} bounds.
 */
public class StartPoseSearchTest {
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final double CENTER = FieldGeometry.CENTER_IN;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double REAR = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    private static final double SIDE = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
    private static final double TOL = 1e-6;
    /** Overlap (in) the rule forgives (measurement noise); it applies to the center line as to a wall. */
    private static final double OVER = AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN;
    private static final FieldModel MODEL = new FieldModel();
    private static final AllianceField RED = new AllianceField(MODEL, Alliance.RED);
    private static final AllianceField BLUE = new AllianceField(MODEL, Alliance.BLUE);

    /** A coarse grid to keep the tests quick: 1 in, 15 degrees (the full grid is checked once, below). */
    private static final double COARSE_IN = 1.0;
    private static final double COARSE_DEG = 15.0;

    /** A text key that is equal for two poses at the same place and heading (heading by cosine and sine, so 180 and -180 agree). */
    private static String key(Pose2 p) {
        return String.format(Locale.ROOT, "%.5f/%.5f/%.5f/%.5f", p.x, p.y, Math.cos(p.heading), Math.sin(p.heading));
    }

    private static Set<String> keys(List<Pose2> poses) {
        Set<String> out = new HashSet<String>();
        for (Pose2 p : poses) {
            out.add(key(p));
        }
        return out;
    }

    /**
     * Situation: the robot pushed against the audience wall facing it, facing away and sideways.
     * Expected: 8.639 in from the wall front-first, 8.228 in back-first, 8.996 in sideways (not centered); the footprint touches, not passes.
     */
    @Test
    public void aSeatedRobotTouchesTheWallAtTheDistanceItsOwnEdgeNeeds() {
        assertEquals(FRONT, StartPoseSearch.seatedAt(Wall.AUDIENCE, 40.0, -90.0).y, TOL);
        assertEquals(REAR, StartPoseSearch.seatedAt(Wall.AUDIENCE, 40.0, 90.0).y, TOL);
        assertEquals(SIDE, StartPoseSearch.seatedAt(Wall.AUDIENCE, 40.0, 0.0).y, TOL);
        assertEquals(SIDE, StartPoseSearch.seatedAt(Wall.AUDIENCE, 40.0, 180.0).y, TOL);
        assertEquals(FRONT, StartPoseSearch.seatedAt(Wall.RED, 40.0, 180.0).x, TOL);
        assertEquals(SIZE - FRONT, StartPoseSearch.seatedAt(Wall.REAR, 40.0, 90.0).y, TOL);
        assertEquals(SIZE - FRONT, StartPoseSearch.seatedAt(Wall.BLUE, 100.0, 0.0).x, TOL);
        RobotShape shape = RobotShape.fromConstants();
        for (Wall wall : Wall.values()) {
            for (int deg = -180; deg < 180; deg += 15) {
                Pose2 p = StartPoseSearch.seatedAt(wall, 70.0, deg);
                Rect b = Footprint.of(p).bounds();
                assertEquals(wall + " " + deg + " touches", 0.0, wall.gapIn(b, SIZE), TOL);
                assertEquals(wall + " " + deg + " along", 70.0, wall.along(p), TOL);
                double distance = wall == Wall.RED ? p.x : wall == Wall.BLUE ? SIZE - p.x : wall == Wall.AUDIENCE ? p.y : SIZE - p.y;
                assertEquals(wall + " " + deg + " distance", shape.reachTowardIn(p.heading, wall.outwardRad()), distance, TOL);
            }
        }
        assertTrue("a robot turned 45 degrees needs more than any straight edge",
                StartPoseSearch.seatedAt(Wall.AUDIENCE, 40.0, 45.0).y > FRONT + 1.0);
    }

    /**
     * Situation: every start of the coarse list, both alliances.
     * Expected: legal and clear by {@link StartRules}, touching a wall of its OWN half exactly, listed once.
     */
    @Test
    public void everyListedStartIsLegalAndTouchesAnOwnWallExactly() {
        for (Alliance alliance : Alliance.values()) {
            List<Pose2> list = StartPoseSearch.legalStarts(alliance, COARSE_IN, COARSE_DEG);
            assertTrue(alliance + " has starts", list.size() > 1000);
            assertEquals("each start is listed once", list.size(), keys(list).size());
            for (Pose2 p : list) {
                AllianceField field = alliance == Alliance.RED ? RED : BLUE;
                assertTrue(alliance + " " + p + ": " + StartRules.check(field, p), StartRules.isLegalAndClear(field, p));
                Rect b = Footprint.of(p).bounds();
                boolean touchesOwn = false;
                for (Wall wall : Wall.values()) {
                    double gap = wall.gapIn(b, SIZE);
                    assertTrue(alliance + " " + p + " overlaps the " + wall + " by " + gap, gap > -TOL);
                    if (gap < TOL) {
                        touchesOwn |= Wall.own(alliance).contains(wall);
                    }
                }
                assertTrue(alliance + " " + p + " touches none of its own walls", touchesOwn);
            }
        }
    }

    /**
     * Situation: an independent brute force for red (every grid heading, every inch along the three own walls, plus corners).
     * Expected: every legal place is in the list, and nothing else.
     */
    @Test
    public void theListHoldsEverythingABruteForceFindsLegalAndNothingElse() {
        List<Pose2> list = StartPoseSearch.legalStarts(Alliance.RED, COARSE_IN, COARSE_DEG);
        Set<String> listed = keys(list);
        Set<String> expected = new HashSet<String>();
        for (int deg = -165; deg <= 180; deg += (int) COARSE_DEG) {
            double h = Math.toRadians(deg);
            Rect box = Footprint.of(new Pose2(0.0, 0.0, h)).bounds();
            for (int wall = 0; wall < 3; wall++) {            // 0 = red wall, 1 = audience wall, 2 = rear wall
                double lo = wall == 0 ? -box.minY : -box.minX;
                double hi = wall == 0 ? SIZE - box.maxY : SIZE - box.maxX;
                for (double along = Math.ceil(lo); along <= hi; along += 1.0) {
                    addIfLegal(expected, wall, along, box, h);
                }
                addIfLegal(expected, wall, lo, box, h);       // the corner places, which are not on the inch grid
                addIfLegal(expected, wall, hi, box, h);
            }
        }
        assertTrue("the brute force found something", expected.size() > 1000);
        Set<String> missing = new HashSet<String>(expected);
        missing.removeAll(listed);
        assertTrue("legal places the list misses (" + missing.size() + "): " + first(missing), missing.isEmpty());
        Set<String> extra = new HashSet<String>(listed);
        extra.removeAll(expected);
        assertTrue("places in the list that the brute force does not find (" + extra.size() + "): " + first(extra), extra.isEmpty());
    }

    private static void addIfLegal(Set<String> out, int wall, double along, Rect box, double h) {
        double x = wall == 0 ? -box.minX : along;
        double y = wall == 0 ? along : wall == 1 ? -box.minY : SIZE - box.maxY;
        Pose2 p = new Pose2(x, y, h);
        if (StartRules.isLegalAndClear(RED, p)) {
            out.add(key(p));
        }
    }

    private static String first(Set<String> keys) {
        return keys.isEmpty() ? "none" : keys.iterator().next();
    }

    /**
     * Situation: the full standard grid (0.25 in, 5 degrees) for red.
     * Expected: about 37 thousand starts, all 72 headings (0, 90, 180, -90 included), and the team's own starts.
     */
    @Test
    public void theStandardGridHasEveryHeadingAndTheTeamsOwnStarts() {
        List<Pose2> list = StartPoseSearch.legalStarts(Alliance.RED);
        assertTrue("size " + list.size(), list.size() > 30000);
        Set<String> headings = new HashSet<String>();
        for (Pose2 p : list) {
            headings.add(String.format(Locale.ROOT, "%.4f/%.4f", Math.cos(p.heading), Math.sin(p.heading)));
        }
        assertEquals(72, headings.size());
        Set<String> listed = keys(list);
        assertTrue("front on the audience wall in line with the HIVE", listed.contains(key(Pose2.ofDegrees(58.0, FRONT, -90))));
        assertTrue("front on the rear wall, the partner route's start", listed.contains(key(Pose2.ofDegrees(61.5, SIZE - FRONT, 90))));
        assertTrue("back on the red wall", listed.contains(key(Pose2.ofDegrees(REAR, 30.0, 0))));
        assertFalse("not on the FLOWER: the old A3 start", listed.contains(key(Pose2.ofDegrees(FRONT, 48.0, 180))));
        assertFalse("not in the LOADING ZONE", listed.contains(key(Pose2.ofDegrees(FRONT, 108.0, 180))));
        assertFalse("not through the wall: the old OpMode's 9.2 in", listed.contains(key(Pose2.ofDegrees(35.0, 9.2, -90))));
    }

    /**
     * Situation: the robot in the audience/red corner at 30 degrees, touching both walls with two corners.
     * Expected: it is in the list once (reached from both walls).
     */
    @Test
    public void aRobotTurnedInACornerIsListedOnce() {
        Rect box = Footprint.of(Pose2.ofDegrees(0.0, 0.0, 30.0)).bounds();
        Pose2 corner = new Pose2(-box.minX, -box.minY, Math.toRadians(30.0));
        assertTrue(StartRules.isLegalAndClear(RED, corner));
        int times = 0;
        for (Pose2 p : StartPoseSearch.legalStarts(Alliance.RED, COARSE_IN, COARSE_DEG)) {
            if (key(p).equals(key(corner))) {
                times++;
            }
        }
        assertEquals(1, times);
    }

    /** Situation: the blue list. Expected: the half turn of the red list about the field middle, place for place. */
    @Test
    public void theBlueStartsAreTheHalfTurnOfTheRedOnes() {
        Set<String> red = new HashSet<String>();
        for (Pose2 p : StartPoseSearch.legalStarts(Alliance.RED, COARSE_IN, COARSE_DEG)) {
            red.add(key(Alliance.BLUE.fromRed(p, SIZE)));
        }
        Set<String> blue = keys(StartPoseSearch.legalStarts(Alliance.BLUE, COARSE_IN, COARSE_DEG));
        assertEquals(red.size(), blue.size());
        assertTrue("blue misses a half-turned red start", blue.containsAll(red));
        assertTrue("blue has a start the red list does not", red.containsAll(blue));
    }

    /** Situation: a step of zero. Expected: an IllegalArgumentException (the search would never end). */
    @Test
    public void aStepThatCannotMoveOnIsRefused() {
        IllegalArgumentException step = assertThrows("a step of 0 in must be refused", IllegalArgumentException.class,
                () -> StartPoseSearch.legalStarts(Alliance.RED, 0.0, 5.0));
        assertTrue(step.getMessage(), step.getMessage().contains("positive"));
        IllegalArgumentException heading = assertThrows("a heading step of 0 must be refused", IllegalArgumentException.class,
                () -> StartPoseSearch.legalStarts(Alliance.RED, 0.25, 0.0));
        assertTrue(heading.getMessage(), heading.getMessage().contains("positive"));
    }

    private static void assertStretch(StartPoseSearch.Interval in, Wall wall, double from, double to) {
        assertEquals(in.toString(), wall, in.wall);
        assertEquals(in + " from", from, in.fromIn, 1e-4);
        assertEquals(in + " to", to, in.toIn, 1e-4);
    }

    /**
     * Situation: red, facing the red wall front-first (heading 180); the robot is 17.992 in wide along the wall.
     * Expected: three legal stretches: corner to FLOWER, FLOWER to LOADING ZONE, LOADING ZONE to corner; each end just clears its obstacle.
     */
    @Test
    public void facingTheRedWallTheRedWallHasThreeLegalStretches() {
        List<StartPoseSearch.Interval> all = StartPoseSearch.legalIntervals(Alliance.RED, 180.0);
        double flowerY = FieldGeometry.FLOWER_CENTERS_IN[0][1];
        double half = FieldGeometry.FLOWER_BRACKET_ALONG_WALL_IN / 2.0;
        int onRedWall = 0;
        for (StartPoseSearch.Interval in : all) {
            if (in.wall == Wall.RED) {
                onRedWall++;
            }
        }
        assertEquals(all.toString(), 3, onRedWall);
        assertStretch(all.get(0), Wall.RED, SIDE, flowerY - half - SIDE);
        assertStretch(all.get(1), Wall.RED, flowerY + half + SIDE, FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN - SIDE);
        assertStretch(all.get(2), Wall.RED, FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN + SIDE, SIZE - SIDE);
    }

    /**
     * Situation: red, facing the audience wall (heading -90) and the rear wall (heading 90).
     * Expected: audience wall legal from the corner to the center line; rear wall in two stretches around the FLOWER.
     */
    @Test
    public void facingTheAudienceWallAndTheRearWallTheStretchesAreTheOnesBetweenTheCornersTheCenterLineAndTheFlower() {
        List<StartPoseSearch.Interval> facingAudience = StartPoseSearch.legalIntervals(Alliance.RED, -90.0);
        StartPoseSearch.Interval audience = null;
        for (StartPoseSearch.Interval in : facingAudience) {
            if (in.wall == Wall.AUDIENCE) {
                assertTrue("one stretch on the audience wall", audience == null);
                audience = in;
            }
        }
        assertStretch(audience, Wall.AUDIENCE, SIDE, CENTER - SIDE + OVER);
        double flowerX = FieldGeometry.FLOWER_CENTERS_IN[1][0];
        double half = FieldGeometry.FLOWER_BRACKET_ALONG_WALL_IN / 2.0;
        int onRear = 0;
        for (StartPoseSearch.Interval in : StartPoseSearch.legalIntervals(Alliance.RED, 90.0)) {
            if (in.wall == Wall.REAR) {
                if (onRear == 0) {
                    assertStretch(in, Wall.REAR, SIDE, flowerX - half - SIDE);
                } else {
                    assertStretch(in, Wall.REAR, flowerX + half + SIDE, CENTER - SIDE + OVER);
                }
                onRear++;
            }
        }
        assertEquals(2, onRear);
    }

    /**
     * Situation: red stretches for several headings, blue for the half-turned headings.
     * Expected: each blue stretch is the half turn of a red one (walls swapped, x becomes field size minus x).
     */
    @Test
    public void blueStretchesAreTheHalfTurnOfRedOnes() {
        for (double deg : new double[] {180.0, -90.0, 90.0, 0.0, 35.0, -110.0}) {
            List<StartPoseSearch.Interval> red = StartPoseSearch.legalIntervals(Alliance.RED, deg);
            List<StartPoseSearch.Interval> blue = StartPoseSearch.legalIntervals(Alliance.BLUE, deg + 180.0);
            assertEquals(deg + ": " + red + " / " + blue, red.size(), blue.size());
            for (StartPoseSearch.Interval r : red) {
                Wall turned = r.wall == Wall.RED ? Wall.BLUE : r.wall == Wall.AUDIENCE ? Wall.REAR : Wall.AUDIENCE;
                boolean found = false;
                for (StartPoseSearch.Interval b : blue) {
                    found |= b.wall == turned && Math.abs(b.fromIn - (SIZE - r.toIn)) < 1e-6 && Math.abs(b.toIn - (SIZE - r.fromIn)) < 1e-6;
                }
                assertTrue(deg + ": no blue stretch is the half turn of " + r + " in " + blue, found);
            }
        }
    }

    /**
     * Situation: the stretches on the audience wall whatever the heading.
     * Expected: from 8.228 in (back edge toward the corner) to the center line minus 8.228 in; they contain every single-heading stretch.
     */
    @Test
    public void theLegalRegionWhateverTheHeadingContainsTheStretchOfEveryHeading() {
        List<StartPoseSearch.Interval> any = StartPoseSearch.legalIntervalsAnyHeading(Alliance.RED);
        StartPoseSearch.Interval audience = null;
        for (StartPoseSearch.Interval in : any) {
            if (in.wall == Wall.AUDIENCE) {
                assertTrue("the audience wall has no gap whatever the heading", audience == null);
                audience = in;
            }
        }
        assertStretch(audience, Wall.AUDIENCE, REAR, CENTER - REAR + OVER);
        for (double deg : new double[] {-90.0, 0.0, 35.0, 180.0}) {
            for (StartPoseSearch.Interval one : StartPoseSearch.legalIntervals(Alliance.RED, deg)) {
                boolean inside = false;
                for (StartPoseSearch.Interval in : any) {
                    inside |= in.wall == one.wall && in.fromIn <= one.fromIn + 1e-6 && in.toIn >= one.toIn - 1e-6;
                }
                assertTrue(deg + " degrees: " + one + " is not inside " + any, inside);
            }
        }
    }

    /**
     * Situation: the middle of a stretch, and points just inside and outside its ends.
     * Expected: inside is legal and clear, outside is not.
     */
    @Test
    public void theEndsOfAStretchAreTheEdgeOfTheRule() {
        for (StartPoseSearch.Interval in : StartPoseSearch.legalIntervals(Alliance.RED, 180.0)) {
            Pose2 inside = StartPoseSearch.seatedAt(in.wall, (in.fromIn + in.toIn) / 2.0, 180.0);
            assertTrue(in + " middle", StartRules.isLegalAndClear(RED, inside));
            Pose2 justInsideStart = StartPoseSearch.seatedAt(in.wall, in.fromIn + 0.01, 180.0);
            assertTrue(in + " just inside its start", StartRules.isLegalAndClear(RED, justInsideStart));
            Pose2 justInsideEnd = StartPoseSearch.seatedAt(in.wall, in.toIn - 0.01, 180.0);
            assertTrue(in + " just inside its end", StartRules.isLegalAndClear(RED, justInsideEnd));
        }
        // Outside: just past the FLOWER end of the first red-wall stretch.
        StartPoseSearch.Interval first = StartPoseSearch.legalIntervals(Alliance.RED, 180.0).get(0);
        assertFalse(StartRules.isLegalAndClear(RED, StartPoseSearch.seatedAt(first.wall, first.toIn + 0.02, 180.0)));
    }
}
