package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.junit.Test;

/**
 * Tests the words that tell a student where to put the robot ({@link StartPlacement}): exact sentences,
 * the same for the other alliance, and that following them gives back the start.
 */
public class StartPlacementTest {
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double REAR = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    private static final double SIDE = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
    /** Corner names in {@link Footprint#corner} order. */
    private static final String[] CORNER_NAMES = {"Front-left", "Back-left", "Back-right", "Front-right"};
    private static final Pattern STRAIGHT_ONE_WALL = Pattern.compile("^(Front|Back|Left side|Right side) on the (\\w+) wall\\. "
            + "(Front|Back|Left|Right) edge ([0-9.]+) in from the (\\w+) wall(?: \\(not on a tile mark: measure it\\))?\\. Facing the (\\w+) wall\\.$");
    private static final Pattern TURNED_CORNER =
            Pattern.compile("(Front-left|Back-left|Back-right|Front-right) corner on the (\\w+) wall, ([0-9.]+) in from the (\\w+) wall");

    /** A distance as the words write it: inches with one decimal. */
    private static String one(double inches) {
        return String.format(Locale.ROOT, "%.1f", inches);
    }

    /** The tape words end with this note when the start is not on a tile mark. */
    private static final String TAPE = StartPlacement.NOT_ON_TILES;

    private static String red(Pose2 p) {
        return StartPlacement.placementText(p, Alliance.RED);
    }

    /**
     * Situation: front on the audience wall, centered on tile C1, with an edge on a seam, and off the tile marks (x = 60.3 in).
     * Expected: tile words on the tile marks; off them the manual's tape words (edge distance from the red wall) and a note to measure.
     */
    @Test
    public void frontOnTheAudienceWall() {
        assertEquals("Front on the audience wall. Centered on tile C1. Facing the audience wall.", red(Pose2.ofDegrees(TileGrid.centerX(2), FRONT, -90)));
        assertEquals("Front on the audience wall. Right edge on the A1/B1 seam. Facing the audience wall.",
                red(Pose2.ofDegrees(TileGrid.seamIn(1) + SIDE, FRONT, -90)));
        assertEquals("Front on the audience wall. Right edge " + one(60.3 - SIDE) + " in from the red wall" + TAPE + ". Facing the audience wall.",
                red(Pose2.ofDegrees(60.3, FRONT, -90)));
        assertEquals("Front on the audience wall. Right edge " + one(35.0 - SIDE) + " in from the red wall" + TAPE + ". Facing the audience wall.",
                red(Pose2.ofDegrees(35.0, 9.2, -90)));
    }

    /** Situation: each side of the robot on a wall (audience, red or rear). Expected: the matching words. */
    @Test
    public void everySideCanBeOnTheWall() {
        assertEquals("Back on the audience wall. Left edge " + one(35.0 - SIDE) + " in from the red wall" + TAPE + ". Facing the rear wall.",
                red(Pose2.ofDegrees(35.0, REAR, 90)));
        assertEquals("Right side on the audience wall. Back edge " + one(35.0 - REAR) + " in from the red wall" + TAPE + ". Facing the blue wall.",
                red(Pose2.ofDegrees(35.0, SIDE, 0)));
        assertEquals("Left side on the audience wall. Front edge " + one(35.0 - FRONT) + " in from the red wall" + TAPE + ". Facing the red wall.",
                red(Pose2.ofDegrees(35.0, SIDE, 180)));
        assertEquals("Front on the red wall. Left edge " + one(70.27 - SIDE) + " in from the audience wall" + TAPE + ". Facing the red wall.",
                red(Pose2.ofDegrees(FRONT, 70.27, 180)));
        assertEquals("Front on the rear wall. Left edge " + one(61.5 - SIDE) + " in from the red wall" + TAPE + ". Facing the rear wall.",
                red(Pose2.ofDegrees(61.5, SIZE - FRONT, 90)));
    }

    /**
     * Situation: the same starts for BLUE (turned half a turn).
     * Expected: the same words with the walls turned the same way (red to blue, audience to rear); the numbers stay.
     */
    @Test
    public void theBlueWordsAreTheRedWordsTurnedHalfWayRound() {
        Pose2 start = Pose2.ofDegrees(60.3, FRONT, -90);
        assertEquals("Front on the rear wall. Right edge " + one(60.3 - SIDE) + " in from the blue wall" + TAPE + ". Facing the rear wall.",
                StartPlacement.placementText(Alliance.BLUE.fromRed(start, SIZE), Alliance.BLUE));
        // A start on the side wall is measured from the AUDIENCE wall for both alliances.
        Pose2 onSide = Pose2.ofDegrees(FRONT, 70.27, 180);
        assertEquals("Front on the blue wall. Right edge " + one(SIZE - 70.27 - SIDE) + " in from the audience wall" + TAPE + ". Facing the blue wall.",
                StartPlacement.placementText(Alliance.BLUE.fromRed(onSide, SIZE), Alliance.BLUE));
    }

    /** Situation: the robot straight in the audience/red corner. Expected: the corner tile and both walls are named, nothing to measure. */
    @Test
    public void aStraightRobotInACornerNamesBothWalls() {
        assertEquals("In the A1 corner: front on the red wall and left side on the audience wall. Facing the red wall.",
                red(Pose2.ofDegrees(FRONT, SIDE, 180)));
        assertEquals("In the A1 corner: back on the red wall and right side on the audience wall. Facing the blue wall.",
                red(Pose2.ofDegrees(REAR, SIDE, 0)));
    }

    /**
     * Situation: the robot turned 40 degrees clockwise from facing the audience wall, one corner on the wall at x about 35.
     * Expected: the corner name, its distance from the red wall and the clockwise turn.
     */
    @Test
    public void aTurnedRobotIsDescribedByItsCornerAndTheAngle() {
        double heading = Math.toRadians(-130.0);
        double[][] corners = {{FRONT, SIDE}, {-REAR, SIDE}, {-REAR, -SIDE}, {FRONT, -SIDE}};         // (forward, left), front-left first
        double bestY = Double.POSITIVE_INFINITY;
        int index = 0;
        for (int i = 0; i < 4; i++) {
            double y = corners[i][0] * Math.sin(heading) + corners[i][1] * Math.cos(heading);
            if (y < bestY) {
                bestY = y;
                index = i;
            }
        }
        double cornerX = 35.25 + corners[index][0] * Math.cos(heading) - corners[index][1] * Math.sin(heading);
        Pose2 start = new Pose2(35.25, -bestY, heading);
        assertEquals(CORNER_NAMES[index] + String.format(Locale.ROOT, " corner on the audience wall, %.1f in from the red wall."
                + " Turned 40 degrees clockwise (seen from above, as in the diagram) from facing the audience wall.", cornerX), red(start));
        // The other way (counter-clockwise), also with a heading that is not a whole number of degrees.
        assertTrue(red(Pose2.ofDegrees(40.0, 12.0, -65.0)).contains("Turned 25 degrees counter-clockwise"));
        assertTrue(red(Pose2.ofDegrees(40.0, 11.0, -77.5)).contains("Turned 12.5 degrees counter-clockwise"));
    }

    /** Situation: a robot turned 30 degrees in the audience/red corner. Expected: a sentence for each wall. */
    @Test
    public void aTurnedRobotInACornerGivesAFixForEachWall() {
        double heading = Math.toRadians(150.0);
        Rect box = Footprint.of(new Pose2(0.0, 0.0, heading)).bounds();
        String text = red(new Pose2(-box.minX, -box.minY, heading));
        assertTrue(text, text.contains("corner on the red wall,") && text.contains("corner on the audience wall,"));
        assertTrue(text, text.contains("in from the audience wall.") && text.contains("in from the red wall."));
        assertTrue(text, text.contains("Turned 30 degrees clockwise") && text.endsWith("from facing the red wall."));
    }

    /** Situation: a robot 10.9 in from the audience wall. Expected: the words say it is not a legal start and give the wall distance. */
    @Test
    public void aStartThatTouchesNoWallSaysSo() {
        // facing the audience wall, the front edge 10.9 in off it
        String text = red(Pose2.ofDegrees(35.0, FRONT + 10.9, -90));
        assertEquals("This is not a legal start: the robot touches no wall (rule G304.C)."
                + " Its nearest edge is 10.9 in from the audience wall.", text);
    }

    /**
     * Situation: a robot 0.8 and then 2 degrees off straight at the audience wall.
     * Expected: 0.8 counts as straight (tolerance 1 degree); 2 is described as a turn.
     */
    @Test
    public void straightMeansWithinTheTolerance() {
        assertTrue(red(Pose2.ofDegrees(60.0, FRONT, -90.8)).endsWith("Facing the audience wall."));
        // turned 2 degrees, a front corner reaches 8.639 cos 2 + 8.996 sin 2 = 8.95 in toward the wall: at 8.9 in it touches it
        assertFalse(red(Pose2.ofDegrees(60.0, 8.9, -92.0)).contains("Facing the audience wall."));
        assertTrue(red(Pose2.ofDegrees(60.0, 8.9, -92.0)).contains("Turned 2 degrees clockwise"));
    }

    /** Situation: a RED route and its BLUE version. Expected: the words describe the route's start pose in the route's own alliance. */
    @Test
    public void aRouteGetsTheWordsOfItsStart() {
        AutoRoute route = AutoRoute.builder("x").start(60.3, FRONT, -90).waitSeconds(1).build();
        assertEquals(red(route.startPose()), StartPlacement.placementText(route));
        AutoRoute blue = route.forAlliance(Alliance.BLUE);
        assertEquals(StartPlacement.placementText(blue.startPose(), Alliance.BLUE), StartPlacement.placementText(blue));
        assertTrue(StartPlacement.placementText(blue).contains("blue wall"));
    }

    /** Situation: every catalog route, both alliances. Expected: words for each; printed so the team can read them. */
    @Test
    public void everyRouteOfTheCatalogHasWords() {
        StringBuilder all = new StringBuilder("\nWHERE TO PUT THE ROBOT, route by route\n");
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                String text = StartPlacement.placementText(r.forAlliance(a));
                assertFalse(r.id() + " " + a, text.isEmpty());
                all.append(String.format(Locale.ROOT, "  %-26s %-4s %s%n", r.id(), a, text));
            }
        }
        System.out.println(all);
    }

    /** The wall with this plain name ("red", "audience", ...). */
    private static Wall wallNamed(String name) {
        for (Wall w : Wall.values()) {
            if (w.plainName().equals(name + " wall")) {
                return w;
            }
        }
        throw new AssertionError("no wall " + name);
    }

    /**
     * Situation: every legal coarse-grid start straight at one wall.
     * Expected: following the words (side on the wall, edge distance from the other wall, facing) lands on the start, within 0.05 in.
     */
    @Test
    public void followingTheWordsPutsTheRobotOnTheStart() {
        int checked = 0;
        for (Alliance alliance : Alliance.values()) {
            for (Pose2 p : StartPoseSearch.legalStarts(alliance, 1.0, 90.0)) {
                String text = StartPlacement.placementText(p, alliance);
                Matcher m = STRAIGHT_ONE_WALL.matcher(text);
                if (!m.matches()) {
                    continue;               // a corner start: nothing to measure
                }
                double facing = Angles.normalize(wallNamed(m.group(6)).outwardRad());
                double along = Double.parseDouble(m.group(4));
                double extent = edgeExtent(m.group(3));
                // The edge is 'along' inches from the reference wall (red, blue or audience); the pose point is 'extent' further in.
                double alongCoordinate = m.group(5).equals("blue") ? SIZE - along - extent : along + extent;
                Pose2 rebuilt = StartPoseSearch.seatedAt(wallNamed(m.group(2)), alongCoordinate, facing, SIZE);
                assertEquals(text + " -> x", p.x, rebuilt.x, 0.06);
                assertEquals(text + " -> y", p.y, rebuilt.y, 0.06);
                assertEquals(text + " -> heading", 0.0, Math.abs(Angles.error(p.heading, rebuilt.heading)), 1e-6);
                checked++;
            }
        }
        assertTrue("checked " + checked + " starts", checked > 100);
    }

    /**
     * Situation: every catalog start but M^2 (no room for a mark), both alliances.
     * Expected: tile words only (no tape, no turn); the tile mark they name is where the robot is: "Centered on tile C1" puts the
     * middle of the robot's outline on the middle of C1 along the wall, "edge on the A6/B6 seam" puts an edge on that seam with the
     * robot inside the tile named last, and "In the A6 corner" puts the robot inside A6.
     */
    @Test
    public void followingTheTileWordsPutsEveryCatalogStartOnItsTileMark() {
        Pattern centered = Pattern.compile("Centered on tile ([A-F][1-6])[.]");
        Pattern seam = Pattern.compile("edge on the ([A-F][1-6])/([A-F][1-6]) seam[.]");
        Pattern corner = Pattern.compile("^In the ([A-F][1-6]) corner: ");
        double tol = StartPlacement.TILE_TOLERANCE_IN;
        for (AutoRoute red : RouteCatalog.all()) {
            if (red.id().equals(PartnerTeamRoutes.M2)) {
                continue;       // squeezed between the rear FLOWER bracket and the 0.5 in line margin: measured, not on a mark
            }
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                String text = StartPlacement.placementText(r);
                String what = r.id() + " " + a + ": " + text;
                assertFalse(what, text.contains(TAPE) || text.contains("Turned"));
                Rect box = Footprint.of(r.startPose()).bounds();
                Matcher m;
                if ((m = centered.matcher(text)).find()) {
                    Rect tile = TileGrid.tile(m.group(1));
                    boolean alongX = onAudienceOrRearWall(text);
                    double mid = alongX ? (box.minX + box.maxX) / 2.0 : (box.minY + box.maxY) / 2.0;
                    double tileMid = alongX ? (tile.minX + tile.maxX) / 2.0 : (tile.minY + tile.maxY) / 2.0;
                    assertEquals(what, tileMid, mid, tol);
                } else if ((m = seam.matcher(text)).find()) {
                    Rect inTile = TileGrid.tile(m.group(2));
                    Rect other = TileGrid.tile(m.group(1));
                    boolean alongX = inTile.minY == other.minY;
                    double seamAt = alongX ? Math.max(inTile.minX, other.minX) : Math.max(inTile.minY, other.minY);
                    double lo = alongX ? box.minX : box.minY;
                    double hi = alongX ? box.maxX : box.maxY;
                    assertTrue(what, Math.abs(lo - seamAt) <= tol || Math.abs(hi - seamAt) <= tol);
                    assertTrue(what + " inside the tile named last", lo >= (alongX ? inTile.minX : inTile.minY) - tol
                            && hi <= (alongX ? inTile.maxX : inTile.maxY) + tol);
                } else {
                    assertTrue(what, (m = corner.matcher(text)).find());
                    Rect tile = TileGrid.tile(m.group(1));
                    assertTrue(what + " inside the corner tile", box.minX >= tile.minX - tol && box.maxX <= tile.maxX + tol
                            && box.minY >= tile.minY - tol && box.maxY <= tile.maxY + tol);
                }
            }
        }
    }

    /** True if the first sentence puts the robot on the audience or the rear wall (the tiles then run along x). */
    private static boolean onAudienceOrRearWall(String text) {
        String first = text.substring(0, text.indexOf('.'));
        return first.endsWith("audience wall") || first.endsWith("rear wall");
    }

    /** Distance (in) from the pose point to the named edge of the robot. */
    private static double edgeExtent(String edge) {
        switch (edge) {
            case "Front":
                return FRONT;
            case "Back":
                return REAR;
            case "Left":
                return SIDE;
            default:
                return BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
        }
    }

    /** Situation: the corner a turned start names. Expected: it is a real corner of the outline, touching the wall. */
    @Test
    public void theCornerNamedIsTheOneOnTheWall() {
        int checked = 0;
        for (Pose2 p : StartPoseSearch.legalStarts(Alliance.RED, 4.0, 15.0)) {
            String text = StartPlacement.placementText(p, Alliance.RED);
            if (!text.contains("Turned")) {
                continue;
            }
            Matcher m = TURNED_CORNER.matcher(text);
            assertTrue(text, m.find());
            Point2 c = Footprint.of(p).corner(Arrays.asList(CORNER_NAMES).indexOf(m.group(1)));
            // 'On the wall' means within the touching tolerance.
            double gap = wallNamed(m.group(2)).gapIn(new Rect(c.x, c.x, c.y, c.y), SIZE);
            assertTrue(text + " gap " + gap, gap > -1e-6 && gap <= AutoPlanning.Checker.START_WALL_CONTACT_TOLERANCE_IN);
            checked++;
        }
        assertTrue("checked " + checked, checked > 50);
    }
}
