package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.junit.Test;

/** Footprint, shot geometry and the alliance-specific zones. */
public class GeometryTest {
    private static final double EPS = 1e-6;
    /** Front, rear and side extents (in) of the robot outline around its center of rotation (the pose); NOT centered on the pose. */
    private static final double F = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double B = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    private static final double S = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
    /** CAD: center of rotation to the back of the frame channel (in); the back bumper (B) is 0.197 in farther. */
    private static final double FRAME_BACK_IN = 8.031;
    private final FieldModel model = new FieldModel();

    @Test
    public void footprintBoundsFollowTheHeading() {
        Rect facingX = Footprint.of(Pose2.ofDegrees(50, 50, 0)).bounds();
        assertEquals("rear edge (back bumper) 8.228 behind the pose", 50 - B, facingX.minX, EPS);
        assertEquals("front edge 8.639 ahead of it", 50 + F, facingX.maxX, EPS);
        assertEquals(50 - S, facingX.minY, EPS);
        assertEquals(50 + S, facingX.maxY, EPS);
        Rect facingDown = Footprint.of(Pose2.ofDegrees(35, F, -90)).bounds();
        assertEquals("front edge ON the audience wall", 0.0, facingDown.minY, EPS);
        assertEquals("rear edge 16.867 in from it", F + B, facingDown.maxY, EPS);
        assertEquals(35 - S, facingDown.minX, EPS);
        Rect facingUp = Footprint.of(Pose2.ofDegrees(35, B, 90)).bounds();
        assertEquals(0.0, facingUp.minY, EPS);
        assertEquals(B + F, facingUp.maxY, EPS);
        // 45 degrees: the corners worked out by hand, a front corner reaches farthest
        Rect diagonal = Footprint.of(Pose2.ofDegrees(50, 50, 45)).bounds();
        double c = Math.sqrt(0.5);
        assertEquals(50 - c * (B + S), diagonal.minX, EPS);       // the rear-left corner (-B, +S): x = -B c - S c
        assertEquals(50 + c * (F + S), diagonal.maxX, EPS);       // the front-right corner (F, -S): x = F c + S c
    }

    @Test
    public void theFrontLeftCornerIsAheadAndToTheLeftOfTheRobot() {
        Footprint fp = Footprint.of(Pose2.ofDegrees(0, 0, 90));
        // heading +y: front is +y (8.639 in), left is -x (8.996 in)
        assertEquals(-S, fp.corner(0).x, EPS);
        assertEquals(F, fp.corner(0).y, EPS);
        // back-right corner: 8.228 in behind, 8.996 in to the right
        assertEquals(S, fp.corner(2).x, EPS);
        assertEquals(-B, fp.corner(2).y, EPS);
    }

    @Test
    public void touchingEdgesDoNotOverlapButPenetrationDoes() {
        Rect wall = new Rect(0, 100, -10, 0);
        // robot standing exactly on the line y = 0 with its front edge
        assertFalse(Footprint.of(Pose2.ofDegrees(35, F, -90)).overlaps(wall));
        assertTrue(Footprint.of(Pose2.ofDegrees(35, F - 0.01, -90)).overlaps(wall));
        // with its back edge: the pose may be closer
        assertFalse(Footprint.of(Pose2.ofDegrees(35, B, 90)).overlaps(wall));
        assertTrue(Footprint.of(Pose2.ofDegrees(35, B - 0.01, 90)).overlaps(wall));
        assertFalse(Footprint.of(Pose2.ofDegrees(35, 50, -90)).overlaps(wall));
    }

    @Test
    public void aRotatedCornerThatPokesIntoABoxIsDetectedEvenIfTheBoundingBoxesOverlapAnyway() {
        // box in the upper right; a 45 degree robot whose bounding box overlaps the box but whose body does not
        Rect box = new Rect(60, 70, 60, 70);
        Pose2 p = Pose2.ofDegrees(48, 48, 45);
        Footprint fp = Footprint.of(p);
        assertTrue("premise: the bounding boxes overlap", fp.bounds().maxX > box.minX && fp.bounds().maxY > box.minY);
        assertFalse("but the rotated body stays clear of the corner", fp.overlaps(box));
        // the front edge of a 45 degree robot at (56, 56) lies along x + y = 112 + 8.639 sqrt 2 = 124.2, past the box corner at 120
        assertTrue(Footprint.of(Pose2.ofDegrees(56, 56, 45)).overlaps(box));
        // while at (52, 52) the same edge (x + y = 104 + 12.2 = 116.2) stops short of the corner
        assertFalse(Footprint.of(Pose2.ofDegrees(52, 52, 45)).overlaps(box));
    }

    @Test
    public void overshootAndInsideRectAreMeasuredFromTheBoundingBox() {
        Rect field = new Rect(0, FieldGeometry.SIZE_IN, 0, FieldGeometry.SIZE_IN);
        Footprint out = Footprint.of(Pose2.ofDegrees(35, 9.2, -115));
        // heading -115 at y = 9.2: the rotated robot reaches 8.639 * cos 25 + 8.996 * sin 25 = 11.63 in toward the audience wall,
        // so 2.43 in through it
        double reach = F * Math.cos(Math.toRadians(25)) + S * Math.sin(Math.toRadians(25));
        assertEquals(reach - 9.2, out.overshootOutside(field), EPS);
        assertFalse(out.insideRect(field, 0.1));
        assertFalse(out.insideRect(field, reach - 9.2 - 0.1));
        assertTrue(out.insideRect(field, reach - 9.2 + 0.1));
        assertTrue(Footprint.of(Pose2.ofDegrees(FieldGeometry.CENTER_IN, FieldGeometry.CENTER_IN, 33)).insideRect(field, 0));
    }

    @Test
    public void clippedBoundsGivesTheOverlapWithARectangle() {
        Rect zone = new Rect(0, 11, 96, 120);
        // parked at (12, 90, 0) the robot spans x 3.77..21.74 and y 81.00..99.00,
        // so 7.23 in of it is inside the zone in x (0..11) and 3.00 in in y (96..120)
        Rect c = Footprint.of(Pose2.ofDegrees(12, 90, 0)).clippedBounds(zone);
        assertNotNull(c);
        assertEquals(11.0 - (12.0 - B), c.maxX - c.minX, EPS);
        assertEquals(7.228, c.maxX - c.minX, EPS);
        assertEquals(90.0 + S - 96.0, c.maxY - c.minY, EPS);
        assertNull(Footprint.of(Pose2.ofDegrees(60, 60, 0)).clippedBounds(zone));
        // merely touching -> null (the rear edge on the zone's far side)
        assertNull(Footprint.of(Pose2.ofDegrees(11 + B, 108, 0)).clippedBounds(zone));
    }

    @Test
    public void clippingARotatedFootprintIsSmallerThanItsBoundingBox() {
        // at (16, 91.5, 135) only a corner reaches the zone (front edge along y = x + 75.5 + F sqrt 2 = x + 87.7);
        // it cuts a triangle F sqrt 2 - 9.5 = 2.72 in wide and 2.72 in high
        Rect zone = new Rect(0, 11, 96, 120);
        Footprint fp = Footprint.of(Pose2.ofDegrees(16, 91.5, 135));
        assertTrue(fp.overlaps(zone));
        Rect clipped = fp.clippedBounds(zone);
        assertNotNull(clipped);
        assertEquals(2.72, clipped.maxX - clipped.minX, 0.01);
        assertEquals(2.72, clipped.maxY - clipped.minY, 0.01);
    }

    @Test
    public void theLaunchPointIsAtTheBackOfTheRobot() {
        // front edge (wedge tips) on the audience wall: the position is 8.639 in from it
        Point2 l = RouteShotGeometry.launchPoint(Pose2.ofDegrees(58, F, -90));
        // back of the robot faces +y at heading -90: the launch point is 5.381 in toward +y, 2.65 in in front of the frame back, 2.85 in in front of the back bumper
        double behind = -BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;
        assertEquals("a hair right of the center line (facing -90 the robot's left is +x)", 58.0 + BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN, l.x, EPS);
        assertEquals(F + behind, l.y, EPS);
        assertEquals("the ball leaves 2.65 in in front of the frame back", F + FRAME_BACK_IN - 2.65, l.y, 0.01);
        assertEquals("and 2.85 in in front of the back bumper (the rear edge)", BioBuzzConstants.Robot.LENGTH_IN - 2.85, l.y, 0.01);
        assertTrue("on the robot", behind < B);
    }

    @Test
    public void theAudienceWallStartIsInsideTheStandoffBandAndAimedAtTheUpCell() {
        CellSpec aud = model.cell(Alliance.RED, Side.AUDIENCE);
        Pose2 start = Pose2.ofDegrees(58, F, -90);
        double d = RouteShotGeometry.standoff(start, aud);
        // the robot stands 0.076 in off the HIVE axis (x 58 against 57.924)
        double exitX = 58.0 + BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN;
        double exitY = F - BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;
        assertEquals(Math.hypot(exitX - aud.originX, aud.originY - exitY), d, EPS);
        assertEquals("40.14 in: the anchor start, 1.14 in past the preferred range", AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN + 1.14, d, 0.05);
        assertTrue(d >= AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN && d <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
        assertEquals(Math.toDegrees(Math.atan2(Math.abs(exitX - aud.originX), aud.originY - exitY)), Math.toDegrees(RouteShotGeometry.aimError(start, aud)), 1e-6);
        assertTrue(RouteShotGeometry.onOpeningSide(start, aud));
    }

    @Test
    public void aTurnedWallPoseIsAimedAtTheCellButFartherThanTheStandoffBand() {
        CellSpec aud = model.cell(Alliance.RED, Side.AUDIENCE);
        Pose2 turned = Pose2.ofDegrees(35, F, -115);
        // the back of the robot is turned toward the cell (heading -115), so the ball exit is 5.381 in out along that direction
        Point2 exit = RouteShotGeometry.launchPoint(turned);
        assertEquals(Math.hypot(aud.originX - exit.x, aud.originY - exit.y), RouteShotGeometry.standoff(turned, aud), EPS);
        assertTrue(RouteShotGeometry.standoff(turned, aud) > AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
        assertTrue(Math.toDegrees(RouteShotGeometry.aimError(turned, aud)) < 5.0);
    }

    @Test
    public void nominalPoseIsOnTheHiveAxisAtTheNominalStandoffWithTheBackToTheCell() {
        for (Alliance a : Alliance.values()) {
            for (Side s : Side.values()) {
                CellSpec cell = model.cell(a, s);
                Pose2 p = RouteShotGeometry.nominalPose(cell);
                assertEquals(AutoPlanning.Checker.SHOOT_STANDOFF_NOMINAL_IN, RouteShotGeometry.standoff(p, cell), EPS);
                assertEquals(0.0, RouteShotGeometry.aimError(p, cell), EPS);
                assertTrue(RouteShotGeometry.onOpeningSide(p, cell));
                assertEquals(cell.axisX, RouteShotGeometry.launchPoint(p).x, EPS);
                assertEquals(cell.facingHeading, p.heading, EPS);
            }
        }
        // red audience cell: heading -90; the ball leaves a hair right of the robot's middle (toward -x),
        // so the middle is that hair to +x of the axis
        Pose2 red = RouteShotGeometry.nominalPose(model.cell(Alliance.RED, Side.AUDIENCE));
        assertEquals(FieldGeometry.RED_HIVE_AXIS_X_IN - BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN, red.x, EPS);
        assertEquals(model.cell(Alliance.RED, Side.AUDIENCE).originY - AutoPlanning.Checker.SHOOT_STANDOFF_NOMINAL_IN
                + BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, red.y, 1e-6);
        assertEquals(-90.0, red.headingDegrees(), EPS);
    }

    @Test
    public void theBlueNominalPoseIsTheHalfTurnOfTheRedPoseOnTheOppositeSide() {
        Pose2 blueAudience = RouteShotGeometry.nominalPose(model.cell(Alliance.BLUE, Side.AUDIENCE));
        Pose2 redRear = RouteShotGeometry.nominalPose(model.cell(Alliance.RED, Side.REAR));
        Pose2 expected = Alliance.BLUE.fromRed(redRear, FieldGeometry.SIZE_IN);
        assertEquals(expected.x, blueAudience.x, EPS);
        assertEquals(expected.y, blueAudience.y, EPS);
    }

    @Test
    public void zonesOfTheTwoAlliancesAreHalfTurnImages() {
        AllianceField red = new AllianceField(model, Alliance.RED);
        AllianceField blue = new AllianceField(model, Alliance.BLUE);
        double size = FieldGeometry.SIZE_IN;
        Rect lzRed = red.ownLoadingZone();
        assertEquals(0.0, lzRed.minX, EPS);
        assertEquals(FieldGeometry.RED_LOADING_ZONE_X_MAX_IN, lzRed.maxX, EPS);
        assertEquals("the CAD tape: 94.584 to 117.274", 94.584, lzRed.minY, EPS);
        assertEquals(117.274, lzRed.maxY, EPS);
        Rect lzBlue = blue.ownLoadingZone();
        assertEquals(size - FieldGeometry.RED_LOADING_ZONE_X_MAX_IN, lzBlue.minX, EPS);
        assertEquals(size, lzBlue.maxX, EPS);
        assertEquals(size - 117.274, lzBlue.minY, EPS);
        assertEquals(size - 94.584, lzBlue.maxY, EPS);
        assertEquals("the blue robot's view of the red zone is the same rectangle", lzRed.minX,
                blue.loadingZone(Alliance.RED).minX, EPS);
        Rect gBlue = blue.ownGarden();
        assertEquals(size - 23.264, gBlue.minX, EPS);
        assertEquals(size - 2.574, gBlue.minY, EPS);
    }

    @Test
    public void gardenPollenLiesAlongTheWallInsideTheGarden() {
        AllianceField red = new AllianceField(model, Alliance.RED);
        List<Point2> red4 = red.gardenPollen(Alliance.RED);
        assertEquals(4, red4.size());
        for (Point2 p : red4) {
            assertTrue(red.ownGarden().contains(p.x, p.y));
        }
        AllianceField blue = new AllianceField(model, Alliance.BLUE);
        for (Point2 p : blue.gardenPollen(Alliance.BLUE)) {
            assertTrue(blue.ownGarden().contains(p.x, p.y));
        }
    }

    @Test
    public void sidesAndFlowers() {
        AllianceField red = new AllianceField(model, Alliance.RED);
        AllianceField blue = new AllianceField(model, Alliance.BLUE);
        double mid = FieldGeometry.CENTER_IN;
        assertTrue(red.isOwnSide(mid));
        assertFalse(red.isOwnSide(mid + 0.5));
        assertTrue(blue.isOwnSide(mid));
        assertFalse(blue.isOwnSide(mid - 0.5));
        assertEquals(2.0, red.pastCenterLine(mid + 2.0), EPS);
        assertEquals(2.0, blue.pastCenterLine(mid - 2.0), EPS);
        // FLOWERS 1 and 2 are red's, 3 and 4 are blue's
        assertTrue(red.isOwnFlower(0));
        assertTrue(red.isOwnFlower(1));
        assertFalse(red.isOwnFlower(2));
        assertFalse(red.isOwnFlower(3));
        assertFalse(blue.isOwnFlower(0));
        assertTrue(blue.isOwnFlower(2));
        assertEquals(0, red.nearestFlower(new Point2(6, 50)));
        assertEquals(-1, red.nearestFlower(new Point2(60, 30)));
        assertEquals(Alliance.RED, red.nearestGarden(new Point2(6, 8)));
        assertEquals(Alliance.BLUE, red.nearestGarden(new Point2(135, 138)));
        assertNull(red.nearestGarden(new Point2(mid, mid)));
    }

    @Test
    public void cellPlansMatchTheMeasuredFootprints() {
        AllianceField red = new AllianceField(model, Alliance.RED);
        // CAD hull of the red audience UP cell: x 47.39 to 68.45 (21.06 wide, axis 57.924), y 50.61 to 69.05
        Rect up = red.cellPlan(Alliance.RED, Side.AUDIENCE, true);
        assertEquals(47.394, up.minX, EPS);
        assertEquals(68.454, up.maxX, EPS);
        assertEquals(50.614, up.minY, 0.001);
        assertEquals(69.054, up.maxY, 0.001);
        // the red rear cell DOWN overhangs the frame: y 73.39 to 95.80
        Rect down = red.cellPlan(Alliance.RED, Side.REAR, false);
        assertEquals(73.394, down.minY, 0.001);
        assertEquals(95.804, down.maxY, 0.001);
        // blue UP cell is the rear one at match start: the half turn of the red audience UP cell
        double size = FieldGeometry.SIZE_IN;
        Rect blueUp = red.cellPlan(Alliance.BLUE, model.initialUpSide(Alliance.BLUE), true);
        assertEquals(size - 68.454, blueUp.minX, EPS);
        assertEquals(size - 47.394, blueUp.maxX, EPS);
        assertEquals(size - 69.054, blueUp.minY, 0.001);
        assertEquals(size - 50.614, blueUp.maxY, 0.001);
    }
}
