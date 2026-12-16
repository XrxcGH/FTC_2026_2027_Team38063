package org.firstinspires.ftc.teamcode.logic.render;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayInputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

import javax.xml.parsers.DocumentBuilderFactory;

import org.junit.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;
import org.w3c.dom.NodeList;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * Tests the robot drawn in route diagrams: two tones (body and corner wedges) at the start and at every INTAKE, SHOOT and PARK pose,
 * the FLOWER collect (the robot where it collects, straight in/out arrows, the dashed shovel box), and an amber outline for a robot that
 * breaks a rule (an ERROR at its step).
 */
public class RouteSvgFootprintTest {
    private static final double S = AutoPlanning.Diagram.RENDER_FIELD_SCALE_PX_PER_IN;
    private static final double CANVAS = AutoPlanning.Diagram.RENDER_CANVAS_PX;
    private static final double FIELD_PX = FieldGeometry.SIZE_IN * S;
    private static final double X0 = (CANVAS - FIELD_PX) / 2.0;
    private static final double Y_BOTTOM = AutoPlanning.Diagram.RENDER_FIELD_TOP_PX + FIELD_PX;
    private static final String AMBER = "#f9a825";

    // ---- DOM helpers (same style as RouteSvgRendererTest) --------------------------------------------

    private static Document parse(String svg) throws Exception {
        DocumentBuilderFactory f = DocumentBuilderFactory.newInstance();
        f.setNamespaceAware(true);
        return f.newDocumentBuilder().parse(new ByteArrayInputStream(svg.getBytes(StandardCharsets.UTF_8)));
    }

    private static List<Element> all(Node root, String tag) {
        List<Element> out = new ArrayList<Element>();
        NodeList nl = root instanceof Document ? ((Document) root).getElementsByTagName(tag) : ((Element) root).getElementsByTagName(tag);
        for (int i = 0; i < nl.getLength(); i++) {
            out.add((Element) nl.item(i));
        }
        return out;
    }

    private static boolean hasClass(Element e, String cls) {
        for (String c : e.getAttribute("class").split("\\s+")) {
            if (c.equals(cls)) {
                return true;
            }
        }
        return false;
    }

    private static List<Element> withClass(Node root, String tag, String cls) {
        List<Element> out = new ArrayList<Element>();
        for (Element e : all(root, tag)) {
            if (hasClass(e, cls)) {
                out.add(e);
            }
        }
        return out;
    }

    private static Element byId(Document d, String id) {
        for (Element e : all(d, "*")) {
            if (id.equals(e.getAttribute("id"))) {
                return e;
            }
        }
        return null;
    }

    private static double[] polygonBounds(Element polygon) {
        double minX = Double.MAX_VALUE;
        double maxX = -Double.MAX_VALUE;
        double minY = Double.MAX_VALUE;
        double maxY = -Double.MAX_VALUE;
        for (String p : polygon.getAttribute("points").trim().split("\\s+")) {
            String[] xy = p.split(",");
            minX = Math.min(minX, Double.parseDouble(xy[0]));
            maxX = Math.max(maxX, Double.parseDouble(xy[0]));
            minY = Math.min(minY, Double.parseDouble(xy[1]));
            maxY = Math.max(maxY, Double.parseDouble(xy[1]));
        }
        return new double[] {minX, maxX, minY, maxY};
    }

    private static double num(Element e, String attr) {
        return Double.parseDouble(e.getAttribute(attr));
    }

    private static double px(double fieldX) {
        return X0 + fieldX * S;
    }

    private static double py(double fieldY) {
        return Y_BOTTOM - fieldY * S;
    }

    // ---- the two tones -----------------------------------------------------------------------------

    /** Pixel bounds {minX, maxX, minY, maxY} of a field polygon. */
    private static double[] pxBounds(ConvexPolygon poly) {
        double[] b = {Double.MAX_VALUE, -Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE};
        for (int i = 0; i < poly.size(); i++) {
            b[0] = Math.min(b[0], px(poly.corner(i).x));
            b[1] = Math.max(b[1], px(poly.corner(i).x));
            b[2] = Math.min(b[2], py(poly.corner(i).y));
            b[3] = Math.max(b[3], py(poly.corner(i).y));
        }
        return b;
    }

    /** The drawn wedges of a footprint group match {@link Footprint#wedges} at the pose (LEFT first). */
    private static void assertWedgesAt(Element group, Pose2 pose) {
        List<Element> wedges = withClass(group, "polygon", "wedge");
        assertEquals(2, wedges.size());
        List<ConvexPolygon> want = Footprint.wedges(pose);
        for (Element wedge : wedges) {
            ConvexPolygon w = want.get("LEFT".equals(wedge.getAttribute("data-side")) ? 0 : 1);
            double[] got = polygonBounds(wedge);
            double[] exp = pxBounds(w);
            for (int i = 0; i < 4; i++) {
                assertEquals(wedge.getAttribute("data-side") + " wedge bound " + i, exp[i], got[i], 0.05);
            }
        }
    }

    @Test
    public void everyFootprintHasABodyAndTwoWedges() throws Exception {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                Document d = parse(RouteSvgRenderer.renderDebug(r, a));
                Element route = byId(d, "route");
                int footprints = 0;
                for (int i = 0; i < r.size(); i++) {
                    StepKind k = r.step(i).kind();
                    footprints += k == StepKind.START || k == StepKind.SHOOT || k == StepKind.INTAKE || k == StepKind.PARK ? 1 : 0;
                }
                if (r.step(r.size() - 1).kind() == StepKind.DRIVE) {
                    footprints++;       // the end outline
                }
                assertEquals(r.id(), footprints, withClass(route, "polygon", "chassis").size());
                assertEquals(r.id(), 2 * footprints, withClass(route, "polygon", "wedge").size());
                assertTrue(r.id(), withClass(route, "circle", "wheel").isEmpty());
            }
        }
    }

    @Test
    public void theBodyAndTheWedgesAreToScaleAndInTwoDifferentTones() throws Exception {
        AutoRoute r = RemovedRoutes.byId("red_c1");                       // starts at (58, 9.2) facing -90: the front is toward the bottom
        Document d = parse(RouteSvgRenderer.renderDebug(r, Alliance.RED));
        Element start = byId(d, "start-footprint");
        Element chassis = withClass(start, "polygon", "chassis").get(0);
        double[] b = polygonBounds(chassis);
        double wedgeDepth = BioBuzzConstants.Robot.FRONT_EXTENT_IN - BioBuzzConstants.Robot.FRAME_FRONT_IN;     // 1.552 in
        double length = BioBuzzConstants.Robot.LENGTH_IN - wedgeDepth;
        assertEquals("the body is as wide as the robot", BioBuzzConstants.Robot.WIDTH_IN * S, b[1] - b[0], 0.05);
        assertEquals("and shorter than it by the wedges", length * S, b[3] - b[2], 0.05);
        // facing -y the front is the picture's bottom: the body's lower edge (the frame) is the wedge depth above the outline's
        double[] outline = polygonBounds(withClass(start, "polygon", "outline").get(0));
        assertEquals(wedgeDepth * S, outline[3] - b[3], 0.05);
        assertEquals("the back edge is shared", outline[2], b[2], 0.05);

        assertWedgesAt(start, r.startPose());
        List<Element> wedges = withClass(start, "polygon", "wedge");
        // the two wedge tips are 2 x 8.583 in apart, side to side
        double[] left = polygonBounds(wedges.get(0));
        double[] right = polygonBounds(wedges.get(1));
        assertEquals(2.0 * BioBuzzConstants.Robot.WEDGE_OUTER_SIDE_IN * S, Math.max(left[1], right[1]) - Math.min(left[0], right[0]), 0.05);
        assertEquals(AutoPlanning.Diagram.RENDER_INK_RED, chassis.getAttribute("fill"));
        assertFalse(AutoPlanning.Diagram.RENDER_INK_RED.equals(wedges.get(0).getAttribute("fill")));
        assertEquals(wedges.get(0).getAttribute("fill"), wedges.get(1).getAttribute("fill"));
    }

    @Test
    public void theBlueDrawingIsTheSameRobotTurnedHalfAWay() throws Exception {
        AutoRoute r = RemovedRoutes.byId("red_b1");
        Document d = parse(RouteSvgRenderer.renderDebug(r, Alliance.BLUE));
        Pose2 blue = Alliance.BLUE.fromRed(r.startPose(), FieldGeometry.SIZE_IN);
        assertWedgesAt(byId(d, "start-footprint"), blue);
    }

    /**
     * Situation: every catalog route with a FLOWER collect (RED).
     * Expected: each collect draws one shovel box, the extended shovel where the robot has driven in; no other step draws one.
     */
    @Test
    public void aFlowerCollectDrawsTheExtendedShovelWhereTheRobotHasDrivenIn() throws Exception {
        int collects = 0;
        for (AutoRoute r : RouteCatalog.all()) {
            RouteAnalysis a = RouteAnalysis.of(r);
            Document d = parse(RouteSvgRenderer.renderDebug(r, r.alliance()));
            int inRoute = 0;
            for (RouteAnalysis.StepInfo info : a.steps()) {
                if (info.collect == null) {
                    continue;
                }
                inRoute++;
                Element group = null;
                for (Element g : withClass(byId(d, "route"), "g", "intake")) {
                    if (Integer.toString(info.index + 1).equals(g.getAttribute("data-step"))) {
                        group = g;
                    }
                }
                assertNotNull(r.id() + " step " + (info.index + 1), group);
                List<Element> shovel = withClass(group, "polygon", "shovel");
                assertEquals(r.id(), 1, shovel.size());
                double[] got = polygonBounds(shovel.get(0));
                double[] exp = pxBounds(Footprint.shovelOut(info.collect.collected).asPolygon());
                for (int i = 0; i < 4; i++) {
                    assertEquals(r.id() + " shovel bound " + i, exp[i], got[i], 0.05);
                }
            }
            assertEquals(r.id(), inRoute, withClass(byId(d, "route"), "polygon", "shovel").size());
            collects += inRoute;
        }
        assertTrue("the catalog has FLOWER collects", collects > 0);
    }

    @Test
    public void theHeadingArrowStillEndsAtTheFrontOfTheRobot() throws Exception {
        Document d = parse(RouteSvgRenderer.renderDebug(RemovedRoutes.byId("red_b1"), Alliance.RED));     // faces -90: down the picture
        Element arrow = withClass(byId(d, "start-footprint"), "line", "heading-arrow").get(0);
        double[] outline = polygonBounds(withClass(byId(d, "start-footprint"), "polygon", "outline").get(0));
        double tip = num(arrow, "y2");
        assertTrue("the arrow ends inside the outline, short of the front edge", tip < outline[3] && tip > (outline[2] + outline[3]) / 2.0);
    }

    // ---- a robot that breaks a rule is drawn in the warning colour --------------------------------------------

    @Test
    public void aFootprintAtAStepWithAnErrorIsOutlinedInAmberAndOthersAreNot() throws Exception {
        // the second volley fires 4 POLLEN the robot does not hold (ERROR at step 3); the first is fine
        AutoRoute r = AutoRoute.builder("bad").startTile("B1").start(35, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(4).shootUp(4).build();
        List<Issue> issues = RouteValidator.check(r);
        boolean errorAtStep3 = false;
        for (Issue i : issues) {
            errorAtStep3 |= i.isError() && i.stepIndex == 2;
        }
        assertTrue("the test route must have an ERROR at step 3: " + issues, errorAtStep3);
        Document d = parse(RouteSvgRenderer.renderDebug(r, Alliance.RED));
        List<Element> shoots = withClass(byId(d, "route"), "g", "shoot-pose");
        assertEquals(2, shoots.size());
        Element first = withClass(shoots.get(0), "polygon", "outline").get(0);
        Element second = withClass(shoots.get(1), "polygon", "outline").get(0);
        assertFalse(hasClass(first, "error"));
        assertEquals(AutoPlanning.Diagram.RENDER_INK_RED, first.getAttribute("stroke"));
        assertTrue(hasClass(second, "error"));
        assertEquals(AMBER, second.getAttribute("stroke"));
        assertEquals(AMBER, second.getAttribute("fill"));
    }

    @Test
    public void aWarningAloneDoesNotChangeTheOutline() throws Exception {
        // wait for the partner's tip, shoot, collect the rear FLOWER: if the tip never comes the robot still holds its POLLEN and
        // skips the collect, which is only a WARN at the INTAKE (step 4)
        // the volley stands on the collect spot, so the collect needs no move first
        Pose2 spot = org.firstinspires.ftc.teamcode.logic.routes.FlowerCollectPlan.plan(
                new org.firstinspires.ftc.teamcode.logic.routes.AllianceField(new FieldModel(), Alliance.RED), 1).spot;
        AutoRoute r = AutoRoute.builder("warn").start(spot.x, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90).partnerTipsFirst()
                .waitForTip(20.0).shootUp(spot.x, spot.y, 90, 4)
                .intakeFlower(FieldGeometry.FLOWER_CENTERS_IN[1][0], FieldGeometry.FLOWER_CENTERS_IN[1][1], 4).build();
        boolean warnAtIntake = false;
        for (Issue i : RouteValidator.check(r)) {
            if (i.stepIndex == 3) {
                assertFalse("only a WARN at the INTAKE: " + i, i.isError());
                warnAtIntake = true;
            }
        }
        assertTrue(warnAtIntake);
        Document d = parse(RouteSvgRenderer.renderDebug(r, Alliance.RED));
        Element intake = withClass(byId(d, "route"), "g", "intake").get(0);
        assertFalse(hasClass(withClass(intake, "polygon", "outline").get(0), "error"));
    }

    @Test
    public void everyAmberOutlineInTheCatalogMatchesAnErrorAtThatStep() throws Exception {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute own = r.forAlliance(a);
                List<Issue> issues = RouteValidator.check(own);
                int expected = 0;
                for (int i = 0; i < own.size(); i++) {
                    StepKind k = own.step(i).kind();
                    boolean hasRobot = k == StepKind.START || k == StepKind.SHOOT || k == StepKind.INTAKE || k == StepKind.PARK
                            || (k == StepKind.DRIVE && i == own.size() - 1);
                    boolean error = false;
                    for (Issue is : issues) {
                        error |= is.isError() && is.stepIndex == i;
                    }
                    expected += hasRobot && error ? 1 : 0;
                }
                Document d = parse(RouteSvgRenderer.renderDebug(r, a));
                assertEquals(r.id() + " " + a, expected, withClass(byId(d, "route"), "polygon", "error").size());
            }
        }
    }

    @Test
    public void theTwoDemonstrationRoutesAreDrawnWithoutAnyAmberRobot() throws Exception {
        for (String id : new String[] {"wall_shoot_park", "self_garden3_no_park"}) {
            for (Alliance a : Alliance.values()) {
                Document d = parse(RouteSvgRenderer.renderDebug(RemovedRoutes.byId(id), a));
                assertEquals(id + " " + a, 0, withClass(byId(d, "route"), "polygon", "error").size());
            }
        }
    }
}
