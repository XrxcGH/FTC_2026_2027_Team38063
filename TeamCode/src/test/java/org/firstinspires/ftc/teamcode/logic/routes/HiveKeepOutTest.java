package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/**
 * Tests the HIVE keep-out: the frame's floor footprint plus a margin, checked edge by edge and corner by corner. A footprint is enough:
 * the robot is about 15 in tall, the lowest cell point 30.6 in up. Reach from the pose: front 8.639 in, back 8.228 in, side 8.996 in.
 */
public class HiveKeepOutTest {
    private static final double MARGIN = AutoPlanning.Checker.HIVE_KEEPOUT_MARGIN_IN;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double REAR = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    private static final double SIDE = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
    private static final RobotShape ROBOT = RobotShape.fromConstants();
    private static final double EPS = 1e-9;

    private final AllianceField red = new AllianceField(new FieldModel(), Alliance.RED);
    private final Rect frame = red.hiveFrame();
    private final Rect keepOut = red.hiveKeepOut();

    private static boolean touchesOrOverlaps(Pose2 pose, Rect r) {
        return Footprint.of(pose).overlaps(r);
    }

    @Test
    public void theFrameFootprintIsTheManualsSizeAroundTheFieldCenter() {
        double mid = FieldGeometry.CENTER_IN;
        assertEquals(mid - 49.466 / 2.0, frame.minX, 1e-9);
        assertEquals(mid + 49.466 / 2.0, frame.maxX, 1e-9);
        assertEquals(mid - 38.944 / 2.0, frame.minY, 1e-9);
        assertEquals(mid + 38.944 / 2.0, frame.maxY, 1e-9);
    }

    @Test
    public void theKeepOutIsTheFrameGrownByTheMarginOnEverySide() {
        assertEquals(frame.minX - MARGIN, keepOut.minX, EPS);
        assertEquals(frame.maxX + MARGIN, keepOut.maxX, EPS);
        assertEquals(frame.minY - MARGIN, keepOut.minY, EPS);
        assertEquals(frame.maxY + MARGIN, keepOut.maxY, EPS);
        assertTrue("a real margin", MARGIN >= 1.0);
        // every corner and edge point of the frame is strictly inside the keep-out
        double[][] corners = {{frame.minX, frame.minY}, {frame.maxX, frame.minY}, {frame.maxX, frame.maxY}, {frame.minX, frame.maxY}};
        for (double[] c : corners) {
            assertTrue(keepOut.containsStrictly(c[0], c[1]));
        }
        for (double t = 0.0; t <= 1.0; t += 0.05) {
            assertTrue(keepOut.containsStrictly(frame.minX + t * (frame.maxX - frame.minX), frame.minY));
            assertTrue(keepOut.containsStrictly(frame.minX + t * (frame.maxX - frame.minX), frame.maxY));
            assertTrue(keepOut.containsStrictly(frame.minX, frame.minY + t * (frame.maxY - frame.minY)));
            assertTrue(keepOut.containsStrictly(frame.maxX, frame.minY + t * (frame.maxY - frame.minY)));
        }
    }

    @Test
    public void theKeepOutCoversTheFramesMeasuredEnvelopeWithRoomToSpare() {
        // CAD: the low parts of the frame span x 45.934 to 95.434, y 51.194 to 90.154 (wall-corner frame),
        // at most 0.027 in beyond the foot bars; the field is good to about +/- 1 in
        double[] measured = {45.934, 95.434, 51.194, 90.154};
        double fieldTolerance = 1.0;
        assertTrue(keepOut.minX <= measured[0] - fieldTolerance);
        assertTrue(keepOut.maxX >= measured[1] + fieldTolerance);
        assertTrue(keepOut.minY <= measured[2] - fieldTolerance);
        assertTrue(keepOut.maxY >= measured[3] + fieldTolerance);
        double worstOverhang = Math.max(Math.max(frame.minX - measured[0], measured[1] - frame.maxX),
                Math.max(frame.minY - measured[2], measured[3] - frame.maxY));
        assertEquals("the CAD's worst overhang of the low parts beyond the foot bars", 0.027, worstOverhang, 0.002);
        assertTrue(MARGIN >= worstOverhang + fieldTolerance);
    }

    @Test
    public void bothAlliancesSeeTheSameKeepOutBecauseTheFrameIsSymmetricAboutTheFieldCenter() {
        Rect blue = new AllianceField(new FieldModel(), Alliance.BLUE).hiveKeepOut();
        assertEquals(keepOut.minX, blue.minX, EPS);
        assertEquals(keepOut.maxX, blue.maxX, EPS);
        assertEquals(keepOut.minY, blue.minY, EPS);
        assertEquals(keepOut.maxY, blue.maxY, EPS);
    }

    @Test
    public void eachEdgeOfTheKeepOutStopsTheRobot() {
        double mid = FieldGeometry.CENTER_IN;
        // heading 0 faces +x, 90 faces +y; the center may come as close as the reach of the side that faces the edge
        Object[][] approaches = {
                // name, direction from the robot toward the frame (radians), and the way to move toward it (dx, dy)
                {"left edge", 0.0, 1.0, 0.0},
                {"right edge", Math.PI, -1.0, 0.0},
                {"audience edge", Math.PI / 2.0, 0.0, 1.0},
                {"rear edge", -Math.PI / 2.0, 0.0, -1.0},
        };
        for (Object[] a : approaches) {
            double dir = (Double) a[1];
            double dx = (Double) a[2];
            double dy = (Double) a[3];
            for (double heading : new double[] {0, 90, 180, -90}) {
                double reach = ROBOT.reachTowardIn(Math.toRadians(heading), dir);
                double x = dx > 0 ? keepOut.minX - reach : dx < 0 ? keepOut.maxX + reach : mid;
                double y = dy > 0 ? keepOut.minY - reach : dy < 0 ? keepOut.maxY + reach : mid;
                assertFalse(a[0] + " touching at heading " + heading, touchesOrOverlaps(Pose2.ofDegrees(x, y, heading), keepOut));
                assertTrue(a[0] + " 0.05 in closer at heading " + heading,
                        touchesOrOverlaps(Pose2.ofDegrees(x + 0.05 * dx, y + 0.05 * dy, heading), keepOut));
                assertEquals(a[0] + " gap", 0.0, Footprint.of(Pose2.ofDegrees(x, y, heading)).signedGap(keepOut), 1e-9);
            }
        }
    }

    @Test
    public void eachEdgeIsAlsoCaughtByTheValidatorOnALeg() {
        // left edge (blue: right edge): drive exactly to the limit, then 0.1 in past it
        // (facing -90 the +x side is a side edge, 8.996 in from the center)
        double leftLimit = keepOut.minX - SIDE;  // 33.95 in
        double startX = leftLimit - 1.0;
        assertEquals(0, hiveErrors(AutoRoute.builder("x").start(startX, FRONT, -90).driveConstant(leftLimit, 90, -90)));
        assertEquals(1, hiveErrors(AutoRoute.builder("x").start(startX, FRONT, -90).driveConstant(leftLimit + 0.1, 90, -90)));
        // audience edge (blue: rear edge): approach from the audience side; facing -90 the BACK of the robot leads, 8.228 in from the center
        double audienceLimit = keepOut.minY - REAR;  // 39.97 in
        assertEquals(0, hiveErrors(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(58, audienceLimit, -90)));
        assertEquals(1, hiveErrors(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(58, audienceLimit + 0.1, -90)));
    }

    @Test
    public void eachCornerOfTheKeepOutStopsTheRobot() {
        double[][] corners = {
                {keepOut.minX, keepOut.minY, -1, -1}, {keepOut.maxX, keepOut.minY, 1, -1},
                {keepOut.maxX, keepOut.maxY, 1, 1}, {keepOut.minX, keepOut.maxY, -1, 1}};
        for (double[] c : corners) {
            // robot facing +x with its own corner on the keep-out corner (front toward +x, back toward -x)
            double x = c[0] + c[2] * (c[2] < 0 ? FRONT : REAR);
            double y = c[1] + c[3] * SIDE;
            Pose2 touching = Pose2.ofDegrees(x, y, 0);
            assertFalse("corner touching", touchesOrOverlaps(touching, keepOut));
            assertEquals("corner to corner", 0.0, Footprint.of(touching).signedGap(keepOut), 1e-9);
            assertTrue("0.05 in further in", touchesOrOverlaps(Pose2.ofDegrees(x - 0.05 * c[2], y - 0.05 * c[3], 0), keepOut));
            // pulled back along the diagonal, the gap is the corner-to-corner distance
            double back = 2.0;
            assertEquals(back * Math.sqrt(2.0), Footprint.of(Pose2.ofDegrees(x + back * c[2], y + back * c[3], 0)).signedGap(keepOut), 1e-9);
            // a robot turned 45 degrees (a diamond) meets the corner with the middle of a flat side
            double reach = ROBOT.reachTowardIn(Math.toRadians(45.0), Math.atan2(-c[3], -c[2]));
            double diagX = c[0] + c[2] * reach / Math.sqrt(2.0);
            double diagY = c[1] + c[3] * reach / Math.sqrt(2.0);
            Pose2 diamond = Pose2.ofDegrees(diagX, diagY, 45.0);
            assertEquals("diamond side touching the corner", 0.0, Footprint.of(diamond).signedGap(keepOut), 1e-9);
            assertFalse(touchesOrOverlaps(diamond, keepOut));
            assertTrue("0.05 in further in", touchesOrOverlaps(
                    Pose2.ofDegrees(diagX - 0.05 * c[2], diagY - 0.05 * c[3], 45.0), keepOut));
        }
    }

    @Test
    public void theCornersAreCaughtByTheValidatorToo() {
        // facing -90: the robot's +x side is a side edge (8.996 in), its +y side the BACK (8.228 in), its -y side the FRONT (8.639 in)
        double lx = keepOut.minX - SIDE;
        double startX = lx - 1.0;  // starts one inch clear of the limit, on the red-wall side
        double nearY = keepOut.minY - REAR;            // audience-side corner of the left edge
        assertEquals("corner to corner is touching", 0, hiveErrors(AutoRoute.builder("x").start(startX, FRONT, -90).driveConstant(lx, nearY, -90)));
        assertEquals("0.15 in into the corner", 1, hiveErrors(AutoRoute.builder("x").start(startX, FRONT, -90).driveConstant(lx + 0.15, nearY + 0.15, -90)));
        double farY = keepOut.maxY + FRONT;            // rear-side corner of the left edge
        assertEquals("corner to corner is touching", 0, hiveErrors(AutoRoute.builder("x").start(startX, FRONT, -90).driveConstant(lx, farY, -90)));
        assertEquals("0.15 in into the corner", 1, hiveErrors(AutoRoute.builder("x").start(startX, FRONT, -90).driveConstant(lx + 0.15, farY - 0.15, -90)));
    }

    @Test
    public void everyPoseWithItsCenterInsideTheFrameIsInsideTheKeepOut() {
        for (double x = frame.minX; x <= frame.maxX + EPS; x += 1.0) {
            for (double y = frame.minY; y <= frame.maxY + EPS; y += 1.0) {
                for (double heading = 0; heading < 360; heading += 45) {
                    assertTrue("(" + x + ", " + y + ") at " + heading, touchesOrOverlaps(Pose2.ofDegrees(x, y, heading), keepOut));
                }
            }
        }
    }

    @Test
    public void theOpenWindowUnderTheCrossbarIsNotAPath() {
        // x = 57.924 is the red HIVE axis: a robot about 15 in tall fits under the crossbar (the lane is 40 in wide), but a leg through it,
        // or through the gap between the two HIVEs (x = 70.674), is an ERROR unless the step says allowUnderHive (see HiveLaneTest).
        for (double x : new double[] {FieldGeometry.RED_HIVE_AXIS_X_IN, 61.0, 66.0}) {
            List<Issue> l = RouteValidator.check(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(x, 100, -90).build());
            assertTrue("x = " + x + ": " + l, errorCount(l, Rule.HIVE_KEEPOUT) >= 1);
        }
    }

    @Test
    public void routesMayNeitherEndNorStartInsideTheKeepOutRegionOfTheFrame() {
        List<Issue> l = RouteValidator.check(AutoRoute.builder("x").start(58, FRONT, -90).driveConstant(60, 70, 0).build());
        assertTrue(l.toString(), errorCount(l, Rule.END_POSE) == 1);
    }

    @Test
    public void aDownCellHangsOverTheFrameButOnlyHighAboveTheRobot() {
        double lowestCellPointIn = 30.652;  // the rim of a DOWN cell, the lowest point of any cell
        assertTrue("the tallest part of the robot is far below the lowest cell",
                BioBuzzConstants.Robot.HEIGHT_IN + 10.0 < lowestCellPointIn);
        assertTrue("and so is the camera", BioBuzzConstants.Vision.CAMERA_HEIGHT_IN + 10.0 < lowestCellPointIn);
        // the red rear DOWN cell reaches y 95.80, past the frame (90.15) and keep-out (93.15),
        // but is 35.5 in or more above the floor: not solid
        Rect down = red.cellPlan(Alliance.RED, Side.REAR, false);
        assertEquals(95.804, down.maxY, 1e-9);
        assertTrue(down.maxY > keepOut.maxY);
        assertEquals("the overhang past the frame is the 5.66 in of the CAD", 5.658, down.maxY - frame.maxY, 0.01);
        // the UP cell (lowest point about 44 in) also pokes out of the frame by 0.59 in: not solid either
        Rect up = red.cellPlan(Alliance.RED, Side.AUDIENCE, true);
        assertTrue(up.minY < frame.minY);
        assertTrue(up.minY > keepOut.minY);
    }

    /** Number of ERRORs of the given rule. */
    private static int errorCount(List<Issue> issues, Rule rule) {
        int n = 0;
        for (Issue i : issues) {
            if (i.rule == rule && i.severity == Severity.ERROR) {
                n++;
            }
        }
        return n;
    }

    /** HIVE keep-out ERRORs for the route, for RED and for its BLUE half turn (they must agree). */
    private static int hiveErrors(AutoRoute.Builder b) {
        AutoRoute route = b.build();
        int redErrors = errorCount(RouteValidator.check(route), Rule.HIVE_KEEPOUT);
        int blueErrors = errorCount(RouteValidator.check(route.forAlliance(Alliance.BLUE)), Rule.HIVE_KEEPOUT);
        assertEquals("red and blue agree", redErrors, blueErrors);
        return redErrors;
    }
}
