package org.firstinspires.ftc.teamcode.logic.geometry;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.List;
import java.util.Random;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * Tests the {@link Footprint} shapes: the perimeter (front = wedge tips), the chassis (front = frame), the two corner wedges and
 * the extended shovel. Forward/left are measured from the pose (spin) point.
 */
public class FootprintShapesTest {
    private static final double EPS = 1e-9;
    private static final double FRAME = BioBuzzConstants.Robot.FRAME_FRONT_IN;
    private static final double INNER = BioBuzzConstants.Robot.WEDGE_INNER_SIDE_IN;
    private static final double OUTER = BioBuzzConstants.Robot.WEDGE_OUTER_SIDE_IN;

    /** Robot-frame (forward, left) of corner i of a footprint at a pose. */
    private static double[] local(Footprint fp, int i) {
        Pose2 p = fp.pose();
        return new double[] {p.forwardOf(fp.corner(i).x, fp.corner(i).y), p.leftOf(fp.corner(i).x, fp.corner(i).y)};
    }

    /** The reach of a footprint in the robot frame: {minForward, maxForward, minLeft, maxLeft}. */
    private static double[] extents(Footprint fp) {
        double[] e = {Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        for (int i = 0; i < 4; i++) {
            double[] c = local(fp, i);
            e[0] = Math.min(e[0], c[0]);
            e[1] = Math.max(e[1], c[0]);
            e[2] = Math.min(e[2], c[1]);
            e[3] = Math.max(e[3], c[1]);
        }
        return e;
    }

    // ---- Perimeter ----

    /** Situation: the perimeter at a turned pose. Expected: its robot-frame reach is the four extents, which add up to length and width. */
    @Test
    public void thePerimeterIsBuiltFromTheFourExtentsAndTheExtentsAddUpToTheRobotSize() {
        double[] e = extents(Footprint.of(Pose2.ofDegrees(40, 50, 33)));
        assertEquals(-Footprint.rearExtentIn(), e[0], EPS);
        assertEquals(Footprint.frontExtentIn(), e[1], EPS);
        assertEquals(-Footprint.rightExtentIn(), e[2], EPS);
        assertEquals(Footprint.leftExtentIn(), e[3], EPS);
        assertEquals(BioBuzzConstants.Robot.LENGTH_IN, Footprint.frontExtentIn() + Footprint.rearExtentIn(), 0.005);
        assertEquals(BioBuzzConstants.Robot.WIDTH_IN, Footprint.leftExtentIn() + Footprint.rightExtentIn(), 0.005);
    }

    /** Situation: the perimeter, chassis and both wedges at one pose. Expected: no corner is beyond the circumscribed radius. */
    @Test
    public void theCircumscribedRadiusIsTheFarthestCornerFromThePoseAndHoldsForEveryPart() {
        Pose2 p = Pose2.ofDegrees(20, 20, 71);
        double far = 0.0;
        for (int i = 0; i < 4; i++) {
            far = Math.max(far, Footprint.of(p).corner(i).distanceTo(new Point2(p.x, p.y)));
        }
        assertEquals(far, Footprint.circumscribedRadiusIn(), EPS);
        // The pose point is NOT the middle: the farthest corner is a FRONT one, hypot(front, side) = 12.47 in (centered: 12.38 in).
        double side = Math.max(Footprint.leftExtentIn(), Footprint.rightExtentIn());
        assertTrue("the front is the long end", Footprint.frontExtentIn() > Footprint.rearExtentIn());
        assertEquals(Math.hypot(Footprint.frontExtentIn(), side), far, EPS);
        assertEquals(12.472, far, 0.001);
        assertTrue(far > Math.hypot(BioBuzzConstants.Robot.LENGTH_IN / 2.0, BioBuzzConstants.Robot.WIDTH_IN / 2.0) + 0.05);
        Footprint body = Footprint.chassis(p);
        for (int i = 0; i < 4; i++) {
            assertTrue(body.corner(i).distanceTo(new Point2(p.x, p.y)) <= Footprint.circumscribedRadiusIn() + EPS);
        }
        for (ConvexPolygon wedge : Footprint.wedges(p)) {
            for (int i = 0; i < wedge.size(); i++) {
                assertTrue(wedge.corner(i).distanceTo(new Point2(p.x, p.y)) <= Footprint.circumscribedRadiusIn() + EPS);
            }
        }
    }

    // ---- Chassis ----

    /** Situation: perimeter and chassis at the same pose. Expected: only the front edge moves, back to the frame (7.087 in). */
    @Test
    public void theChassisIsThePerimeterWithItsFrontAtTheFrame() {
        double[] whole = extents(Footprint.of(Pose2.ofDegrees(30, 40, 25)));
        double[] body = extents(Footprint.chassis(Pose2.ofDegrees(30, 40, 25)));
        assertEquals("front edge at the frame", FRAME, body[1], EPS);
        assertEquals("1.552 in behind the wedge tips", 1.552, whole[1] - body[1], EPS);
        assertEquals("back edge unchanged", whole[0], body[0], EPS);
        assertEquals("left edge unchanged", whole[3], body[3], EPS);
        assertEquals("right edge unchanged", whole[2], body[2], EPS);
    }

    // ---- Wedges ----

    /** Robot-frame (forward, left) of corner i of a wedge at a pose. */
    private static double[] local(Pose2 p, ConvexPolygon poly, int i) {
        return new double[] {p.forwardOf(poly.corner(i).x, poly.corner(i).y), p.leftOf(poly.corner(i).x, poly.corner(i).y)};
    }

    /**
     * Situation: both wedges facing +x. Expected: the left one is the CAD triangle (7.087, 5.197), (8.639, 8.583), (7.087, 8.583);
     * the right one is its mirror image.
     */
    @Test
    public void theLeftWedgeIsTheCadTriangleAndTheRightOneIsItsMirrorImage() {
        Pose2 p = Pose2.ofDegrees(30, 40, 0); // facing +x: forward = +x, left = +y
        List<ConvexPolygon> both = Footprint.wedges(p);
        assertEquals(2, both.size());
        double[][] want = {{FRAME, INNER}, {Footprint.frontExtentIn(), OUTER}, {FRAME, OUTER}};
        for (int side = 0; side < 2; side++) {
            ConvexPolygon w = both.get(side);
            assertEquals(3, w.size());
            double sign = side == 0 ? 1.0 : -1.0;
            for (double[] corner : want) {
                boolean found = false;
                for (int i = 0; i < 3; i++) {
                    double[] c = local(p, w, i);
                    found |= Math.abs(c[0] - corner[0]) < EPS && Math.abs(c[1] - sign * corner[1]) < EPS;
                }
                assertTrue((side == 0 ? "left" : "right") + " wedge has corner " + corner[0] + ", " + sign * corner[1], found);
            }
        }
        // a triangle 1.552 in deep and 3.386 in wide
        assertEquals(0.5 * 1.552 * 3.386, both.get(0).area(), 1e-6);
        // in field terms at heading 0 the left wedge is on the +y side
        assertTrue(both.get(0).bounds().minY > 40 && both.get(1).bounds().maxY < 40);
    }

    /** Situation: both wedges at every 7 deg of heading. Expected: every wedge corner is inside the perimeter, in front of the frame. */
    @Test
    public void theWedgesFitInsideThePerimeterInFrontOfTheFrameAtEveryHeading() {
        for (int deg = -180; deg < 180; deg += 7) {
            Pose2 p = Pose2.ofDegrees(60, 70, deg);
            Rect b = Footprint.of(p).bounds();
            Rect box = new Rect(b.minX - 1e-6, b.maxX + 1e-6, b.minY - 1e-6, b.maxY + 1e-6);
            for (ConvexPolygon w : Footprint.wedges(p)) {
                for (int i = 0; i < w.size(); i++) {
                    double[] c = local(p, w, i);
                    assertTrue("in front of the frame, not past the tips", c[0] >= FRAME - EPS && c[0] <= Footprint.frontExtentIn() + EPS);
                    assertTrue("inside left/right", c[1] <= Footprint.leftExtentIn() + EPS && c[1] >= -Footprint.rightExtentIn() - EPS);
                    assertTrue("inside the perimeter's bounding box", box.contains(w.corner(i).x, w.corner(i).y));
                }
            }
        }
    }

    /** Situation: a box at the middle of the front edge. Expected: no wedge is there (the intake is); the perimeter covers it. */
    @Test
    public void theMiddleOfTheFrontIsOpenBetweenTheWedges() {
        Pose2 origin = Pose2.ofDegrees(0, 0, 0);
        ConvexPolygon middleOfTheFront = ConvexPolygon.of(new Rect(FRAME, Footprint.frontExtentIn(), -INNER + 0.01, INNER - 0.01));
        for (ConvexPolygon w : Footprint.wedges(origin)) {
            assertTrue("the wedge stays clear of the middle", w.signedGap(middleOfTheFront) >= 0.0);
        }
        assertTrue("the perimeter covers the middle too", Footprint.of(origin).signedGap(middleOfTheFront) < 0.0);
        assertTrue("the chassis ends at the frame, just behind it", Footprint.chassis(origin).signedGap(middleOfTheFront) >= -EPS);
    }

    // ---- Shovel ----

    /** Situation: the shovel out and swinging at a pose facing +x. Expected: frame front to 12.425 (13.06 swinging) in, +-6.60 in wide. */
    @Test
    public void theShovelReachesFromTheFramePastTheWedgeTips() {
        Pose2 p = Pose2.ofDegrees(30, 40, 25);
        double[] out = extents(Footprint.shovelOut(p));
        assertEquals(FRAME, out[0], EPS);
        assertEquals(BioBuzzConstants.Robot.SHOVEL_EXTENDED_REACH_IN, out[1], EPS);
        assertEquals(-BioBuzzConstants.Robot.SHOVEL_HALF_WIDTH_IN, out[2], EPS);
        assertEquals(BioBuzzConstants.Robot.SHOVEL_HALF_WIDTH_IN, out[3], EPS);
        assertEquals("3.786 in past the wedge tips", 3.786, out[1] - Footprint.frontExtentIn(), EPS);
        assertEquals(BioBuzzConstants.Robot.SHOVEL_SWING_REACH_IN, extents(Footprint.shovelSwing(p))[1], EPS);
    }

    // ---- Off-center shapes ----

    /** Situation: robot facing a wall 20 in away. Expected: the perimeter gap is 20 - front; the chassis gap is 1.552 in more. */
    @Test
    public void theChassisMeasuresItsOwnGapToAWallNotThePerimetersGap() {
        // Facing the wall (y < 0), pose point 20 in away.
        Rect wall = new Rect(-50, 200, -10, 0);
        Pose2 p = Pose2.ofDegrees(70, 20, -90);
        double front = 20.0 - Footprint.frontExtentIn();
        assertEquals(front, Footprint.of(p).signedGap(wall), EPS);
        assertEquals(20.0 - FRAME, Footprint.chassis(p).signedGap(wall), EPS);
        assertEquals("the shovel reaches 3.786 in past the tips", front - 3.786, Footprint.shovelOut(p).signedGap(wall), EPS);
    }

    /** Situation: 600 random shovels near random boxes. Expected: apart = brute-force distance (0.03 in); overlapping = negative. */
    @Test
    public void theSignedGapOfAnOffCenterShapeIsTheTrueDistanceWhenApartAndTheDepthWhenOverlapping() {
        Random rnd = new Random(42);
        int apart = 0;
        int overlapping = 0;
        for (int k = 0; k < 600; k++) {
            Pose2 p = new Pose2(50 + rnd.nextGaussian() * 15, 50 + rnd.nextGaussian() * 15, rnd.nextDouble() * 6.2 - 3.1);
            Footprint shovel = Footprint.shovelOut(p);  // off center: all of it in front of the pose point
            double mid = (FRAME + BioBuzzConstants.Robot.SHOVEL_EXTENDED_REACH_IN) / 2.0;
            Rect box = Rect.centered(p.fieldX(mid, 0.0) + rnd.nextGaussian() * 6, p.fieldY(mid, 0.0) + rnd.nextGaussian() * 6,
                    1 + rnd.nextDouble() * 12, 1 + rnd.nextDouble() * 12);
            double gap = shovel.signedGap(box);
            if (shovel.overlaps(box)) {
                overlapping++;
                assertTrue("overlapping shapes have a negative gap: " + gap, gap < 0.0);
            } else {
                apart++;
                assertTrue(gap >= 0.0);
                double brute = Double.POSITIVE_INFINITY;
                for (int i = 0; i < 4; i++) {
                    Point2 a = shovel.corner(i);
                    Point2 b = shovel.corner((i + 1) % 4);
                    for (int s = 0; s <= 400; s++) {
                        double t = s / 400.0;
                        double x = a.x + (b.x - a.x) * t;
                        double y = a.y + (b.y - a.y) * t;
                        double dx = Math.max(Math.max(box.minX - x, 0.0), x - box.maxX);
                        double dy = Math.max(Math.max(box.minY - y, 0.0), y - box.maxY);
                        brute = Math.min(brute, Math.hypot(dx, dy));
                    }
                }
                assertEquals("true distance", brute, gap, 0.03);
                assertTrue("never larger than the true distance", gap <= brute + 1e-9);
            }
        }
        assertTrue("the random poses covered both cases: " + apart + " apart, " + overlapping + " overlapping",
                apart > 50 && overlapping > 50);
    }

    /**
     * Situation: robot facing a FLOWER-like slab, wedge tips 0.2 in off it, then the extended shovel.
     * Expected: the wedges and the chassis stay off it; the shovel reaches over it.
     */
    @Test
    public void theShovelReachesOverAPlateWhileTheWedgesAndTheChassisStayOff() {
        // A 5 in deep slab along the wall x = 0, wider than the robot, robot facing the wall (heading 180) in its middle.
        Rect plate = new Rect(0, 5.0, 30, 56);
        Pose2 p = Pose2.ofDegrees(5.0 + 0.2 + Footprint.frontExtentIn(), 43, 180);
        for (ConvexPolygon w : Footprint.wedges(p)) {
            assertEquals("a wedge tip is 0.2 in off the slab", 0.2, w.signedGap(ConvexPolygon.of(plate)), 1e-9);
        }
        assertFalse("the chassis stays off it", Footprint.chassis(p).overlaps(plate));
        assertTrue("the shovel reaches over it", Footprint.shovelOut(p).overlaps(plate));
    }
}
