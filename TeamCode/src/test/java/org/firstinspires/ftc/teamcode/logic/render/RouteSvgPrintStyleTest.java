package org.firstinspires.ftc.teamcode.logic.render;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayInputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import javax.xml.parsers.DocumentBuilderFactory;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.junit.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;
import org.w3c.dom.NodeList;

/**
 * The print style of the auto diagrams (docs/autos and the drive team booklet): nothing clips or overlaps, the step numbers sit
 * clear of each other, the labels and the robots, no programmer text is printed, the legend shows only what is drawn, and the
 * numbered step list matches the numbers on the field. Checked for every route of the catalog, RED and BLUE.
 */
public class RouteSvgPrintStyleTest {
    /** Rendered once: every catalog route for both alliances, full print picture and field-only picture. */
    private static final Map<String, Document> PRINT = new HashMap<String, Document>();
    private static final Map<String, Document> FIELD = new HashMap<String, Document>();
    private static final Map<String, String> PRINT_TEXT = new HashMap<String, String>();

    static {
        try {
            for (AutoRoute r : RouteCatalog.all()) {
                for (Alliance a : Alliance.values()) {
                    String svg = RouteSvgRenderer.render(r, a);
                    PRINT_TEXT.put(key(r, a), svg);
                    PRINT.put(key(r, a), parse(svg));
                    FIELD.put(key(r, a), parse(RouteSvgRenderer.renderField(r, a)));
                }
            }
        } catch (Exception e) {
            throw new IllegalStateException(e);
        }
    }

    private static String key(AutoRoute r, Alliance a) {
        return RouteCatalog.menuNumber(r.id()) + " " + r.id() + " " + a;
    }

    // ---- DOM helpers -------------------------------------------------------------------------------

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

    private static double num(Element e, String attr) {
        return Double.parseDouble(e.getAttribute(attr));
    }

    /** An attribute of the element or, if it has none, of the nearest parent that has it. */
    private static String inherited(Element e, String attr) {
        Node n = e;
        while (n instanceof Element) {
            String v = ((Element) n).getAttribute(attr);
            if (!v.isEmpty()) {
                return v;
            }
            n = n.getParentNode();
        }
        return "";
    }

    private static double[] viewBox(Document d) {
        String[] p = d.getDocumentElement().getAttribute("viewBox").trim().split("\\s+");
        double x = Double.parseDouble(p[0]);
        double y = Double.parseDouble(p[1]);
        return new double[] {x, y, x + Double.parseDouble(p[2]), y + Double.parseDouble(p[3])};
    }

    /** A text and the estimated box of its ink {x0, y0, x1, y1} (each line of a multi-line text separately). */
    private static final class TextBox {
        final Element element;
        final String text;
        final double[] box;

        TextBox(Element element, String text, double[] box) {
            this.element = element;
            this.text = text;
            this.box = box;
        }

        @Override
        public String toString() {
            return String.format(Locale.ROOT, "'%s' [%.1f, %.1f, %.1f, %.1f]", text, box[0], box[1], box[2], box[3]);
        }
    }

    private static final Pattern ROTATE = Pattern.compile("rotate\\(\\s*([-0-9.]+)\\s+([-0-9.]+)\\s+([-0-9.]+)\\s*\\)");

    /** The box of one line of text, estimated from its font size, weight, anchor, letter spacing and rotation. */
    private static double[] lineBox(Element owner, String text, double x, double y) {
        double size = Double.parseDouble(inherited(owner, "font-size"));
        boolean bold = "bold".equals(inherited(owner, "font-weight")) || !withBold(owner).isEmpty();
        String spacingText = inherited(owner, "letter-spacing");
        double spacing = spacingText.isEmpty() ? 0.0 : Double.parseDouble(spacingText);
        double wd = TextMetrics.width(text, size, bold, spacing);
        String anchor = inherited(owner, "text-anchor");
        double left = "middle".equals(anchor) ? x - wd / 2.0 : "end".equals(anchor) ? x - wd : x;
        double[] b = {left, y - TextMetrics.ascent(size), left + wd, y + TextMetrics.descent(size)};
        Matcher m = ROTATE.matcher(inherited(owner, "transform"));
        if (m.find()) {
            double angle = Math.toRadians(Double.parseDouble(m.group(1)));
            double cx = Double.parseDouble(m.group(2));
            double cy = Double.parseDouble(m.group(3));
            double[] out = {Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
            for (double[] c : new double[][] {{b[0], b[1]}, {b[2], b[1]}, {b[2], b[3]}, {b[0], b[3]}}) {
                double dx = c[0] - cx;
                double dy = c[1] - cy;
                double rx = cx + dx * Math.cos(angle) - dy * Math.sin(angle);
                double ry = cy + dx * Math.sin(angle) + dy * Math.cos(angle);
                out[0] = Math.min(out[0], rx);
                out[1] = Math.min(out[1], ry);
                out[2] = Math.max(out[2], rx);
                out[3] = Math.max(out[3], ry);
            }
            return out;
        }
        return b;
    }

    private static List<Element> withBold(Element text) {
        List<Element> out = new ArrayList<Element>();
        for (Element t : all(text, "tspan")) {
            if ("bold".equals(t.getAttribute("font-weight"))) {
                out.add(t);
            }
        }
        return out;
    }

    /** Every text line of the picture with its box. A tspan with its own x and y is a line of its own. */
    private static List<TextBox> texts(Document d) {
        List<TextBox> out = new ArrayList<TextBox>();
        for (Element t : all(d, "text")) {
            if (hasClass(t, "label-halo")) {
                continue;   // the white outline under a label, not a text of its own
            }
            List<Element> placed = new ArrayList<Element>();
            for (Element span : all(t, "tspan")) {
                if (!span.getAttribute("x").isEmpty() && !span.getAttribute("y").isEmpty()) {
                    placed.add(span);
                }
            }
            if (placed.isEmpty()) {
                out.add(new TextBox(t, t.getTextContent(), lineBox(t, t.getTextContent(), num(t, "x"), num(t, "y"))));
            } else {
                for (Element span : placed) {
                    out.add(new TextBox(t, span.getTextContent(), lineBox(t, span.getTextContent(), num(span, "x"), num(span, "y"))));
                }
            }
        }
        return out;
    }

    private static boolean overlap(double[] a, double[] b, double pad) {
        return a[0] < b[2] + pad && a[2] > b[0] - pad && a[1] < b[3] + pad && a[3] > b[1] - pad;
    }

    private static double[][] polygon(Element e) {
        String[] pts = e.getAttribute("points").trim().split("\\s+");
        double[][] out = new double[pts.length][];
        for (int i = 0; i < pts.length; i++) {
            String[] xy = pts[i].split(",");
            out[i] = new double[] {Double.parseDouble(xy[0]), Double.parseDouble(xy[1])};
        }
        return out;
    }

    /** The robot outlines drawn on the field (every pose of the route that has a robot). */
    private static List<double[][]> robots(Document d) {
        List<double[][]> out = new ArrayList<double[][]>();
        for (Element p : all(byId(d, "route"), "polygon")) {
            if (hasClass(p, "outline") || hasClass(p, "pushed-outline")) {
                out.add(polygon(p));
            }
        }
        return out;
    }

    private static double segmentDistance(double x, double y, double[] p, double[] q) {
        double dx = q[0] - p[0];
        double dy = q[1] - p[1];
        double l2 = dx * dx + dy * dy;
        double t = l2 < 1e-12 ? 0.0 : Math.max(0.0, Math.min(1.0, ((x - p[0]) * dx + (y - p[1]) * dy) / l2));
        return Math.hypot(x - (p[0] + t * dx), y - (p[1] + t * dy));
    }

    /** Distance from a point to a convex polygon (0 inside). */
    private static double distanceToPolygon(double x, double y, double[][] poly) {
        boolean inside = true;
        double sign = 0.0;
        double best = Double.MAX_VALUE;
        for (int i = 0; i < poly.length; i++) {
            double[] p = poly[i];
            double[] q = poly[(i + 1) % poly.length];
            double cross = (q[0] - p[0]) * (y - p[1]) - (q[1] - p[1]) * (x - p[0]);
            if (sign == 0.0) {
                sign = Math.signum(cross);
            } else if (Math.signum(cross) != 0.0 && Math.signum(cross) != sign) {
                inside = false;
            }
            best = Math.min(best, segmentDistance(x, y, p, q));
        }
        return inside ? 0.0 : best;
    }

    /** True if a box and a convex polygon overlap: a box corner in the polygon, a polygon corner in the box, or crossing edges. */
    private static boolean boxHitsPolygon(double[] b, double[][] poly) {
        double[][] corners = {{b[0], b[1]}, {b[2], b[1]}, {b[2], b[3]}, {b[0], b[3]}};
        for (double[] c : corners) {
            if (distanceToPolygon(c[0], c[1], poly) == 0.0) {
                return true;
            }
        }
        for (double[] v : poly) {
            if (v[0] > b[0] && v[0] < b[2] && v[1] > b[1] && v[1] < b[3]) {
                return true;
            }
        }
        for (int i = 0; i < poly.length; i++) {
            double[] p = poly[i];
            double[] q = poly[(i + 1) % poly.length];
            for (int k = 0; k <= 40; k++) {
                double x = p[0] + (q[0] - p[0]) * k / 40.0;
                double y = p[1] + (q[1] - p[1]) * k / 40.0;
                if (x > b[0] && x < b[2] && y > b[1] && y < b[3]) {
                    return true;
                }
            }
        }
        return false;
    }

    private static double distanceToBox(double x, double y, double[] b) {
        double dx = Math.max(Math.max(b[0] - x, 0.0), x - b[2]);
        double dy = Math.max(Math.max(b[1] - y, 0.0), y - b[3]);
        return Math.hypot(dx, dy);
    }

    private static double[] fieldRect(Document d) {
        Element border = byId(d, "field-border");
        double x = num(border, "x");
        double y = num(border, "y");
        return new double[] {x, y, x + num(border, "width"), y + num(border, "height")};
    }

    private static List<Element> badges(Document d) {
        return withClass(byId(d, "badges"), "g", "badge");
    }

    /** The step number circle of a badge (its first circle; the leader dot comes after it). */
    private static Element badgeCircle(Element badge) {
        return all(badge, "circle").get(0);
    }

    private static Map<String, Map<String, Document>> both() {
        Map<String, Map<String, Document>> out = new HashMap<String, Map<String, Document>>();
        out.put("print", PRINT);
        out.put("field", FIELD);
        return out;
    }

    private static void check(List<String> problems, String message, boolean ok) {
        if (!ok) {
            problems.add(message);
        }
    }

    private static void checkNot(List<String> problems, String message, boolean bad) {
        check(problems, message, !bad);
    }

    private static String join(List<String> lines) {
        StringBuilder sb = new StringBuilder();
        for (String l : lines) {
            sb.append(l).append('\n');
        }
        return sb.toString();
    }

    // ---- nothing clips -----------------------------------------------------------------------------

    /** Situation: every print and field-only picture. Expected: every text line is inside the viewBox, with a little room. */
    @Test
    public void everyTextIsInsideThePicture() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                double[] vb = viewBox(e.getValue());
                for (TextBox t : texts(e.getValue())) {
                    check(problems, style.getKey() + " " + e.getKey() + ": " + t + " is outside the picture " + vb[0] + " " + vb[1] + " " + vb[2] + " " + vb[3],
                            t.box[0] >= vb[0] + 1 && t.box[1] >= vb[1] + 1 && t.box[2] <= vb[2] - 1 && t.box[3] <= vb[3] - 1);
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** Situation: every print picture. Expected: no two text lines overlap (boxes estimated from the font size and the letters). */
    @Test
    public void noTwoTextsOverlap() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Document> e : PRINT.entrySet()) {
            List<TextBox> texts = texts(e.getValue());
            for (int i = 0; i < texts.size(); i++) {
                for (int j = i + 1; j < texts.size(); j++) {
                    checkNot(problems, e.getKey() + ": " + texts.get(i) + " overlaps " + texts.get(j), overlap(texts.get(i).box, texts.get(j).box, 0.5));
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /**
     * Situation: the labels of the field (FLOWER, GARDEN, LOADING ZONE, HIVE, the cells, the walls and tiles).
     * Expected: none crosses a robot outline or a dashed pick-up ring, and each is wholly inside the field or wholly outside it
     * (never across the border).
     */
    @Test
    public void fieldLabelsCrossNoRobotAndNotTheBorder() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Document> e : PRINT.entrySet()) {
            Document d = e.getValue();
            double[] field = fieldRect(d);
            List<double[][]> robots = robots(d);
            List<double[]> rings = rings(d);
            for (TextBox t : texts(d)) {
                if (byId(d, "badges") != null && isInside(t.element, byId(d, "badges"))) {
                    continue;
                }
                boolean inside = t.box[0] >= field[0] + 1.5 && t.box[2] <= field[2] - 1.5 && t.box[1] >= field[1] + 1.5 && t.box[3] <= field[3] - 1.5;
                boolean outside = !overlap(t.box, field, 1.5);
                check(problems, e.getKey() + ": " + t + " crosses the field border", inside || outside);
                if (inside) {
                    // FLOWER, GARDEN and LOADING ZONE keep one place and are drawn over the robots with a white outline
                    for (double[][] robot : hasHalo(t.element) ? new ArrayList<double[][]>() : robots) {
                        checkNot(problems, e.getKey() + ": " + t + " crosses a robot outline", boxHitsPolygon(t.box, robot));
                    }
                    for (double[] ring : hasHalo(t.element) ? new ArrayList<double[]>() : rings) {   // rings stop at the walls
                        checkNot(problems, e.getKey() + ": " + t + " is crossed by a pick-up ring", ringCrossesBox(ring, t.box));
                    }
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** Every dashed pick-up ring as {cx, cy, r} (a full circle, or a path cut at the walls that keeps its centre and size). */
    private static List<double[]> rings(Document d) {
        List<double[]> out = new ArrayList<double[]>();
        for (Element c : withClass(d, "circle", "intake-ring")) {
            out.add(new double[] {num(c, "cx"), num(c, "cy"), num(c, "r")});
        }
        for (Element p : withClass(d, "path", "intake-ring")) {
            out.add(new double[] {num(p, "data-cx"), num(p, "data-cy"), num(p, "data-r")});
        }
        return out;
    }

    /** True if the ring's line runs through the box. */
    private static boolean ringCrossesBox(double[] ring, double[] b) {
        double near = distanceToBox(ring[0], ring[1], b);
        double far = 0.0;
        for (double x : new double[] {b[0], b[2]}) {
            for (double y : new double[] {b[1], b[3]}) {
                far = Math.max(far, Math.hypot(x - ring[0], y - ring[1]));
            }
        }
        return near < ring[2] && far > ring[2];
    }

    /** True if the text has a small white box behind it, so it reads over a robot. */
    private static boolean hasHalo(Element t) {
        Node parent = t.getParentNode();
        return parent instanceof Element && hasClass((Element) parent, "label-backed") && !withClass(parent, "rect", "label-back").isEmpty();
    }

    private static boolean isInside(Node node, Element ancestor) {
        for (Node n = node; n != null; n = n.getParentNode()) {
            if (n == ancestor) {
                return true;
            }
        }
        return false;
    }

    // ---- step numbers ------------------------------------------------------------------------------

    /**
     * Situation: the numbered circles of every print and field-only picture.
     * Expected: each is wholly inside the field, at least a circle's width plus a gap from every other, clear of every text
     * (but its own number) and of every robot outline.
     */
    @Test
    public void stepNumbersAreInsideTheFieldApartAndClearOfLabelsAndRobots() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                Document d = e.getValue();
                String who = style.getKey() + " " + e.getKey();
                double[] field = fieldRect(d);
                List<Element> badges = badges(d);
                List<TextBox> texts = texts(d);
                List<double[][]> robots = robots(d);
                for (int i = 0; i < badges.size(); i++) {
                    Element c = badgeCircle(badges.get(i));
                    double x = num(c, "cx");
                    double y = num(c, "cy");
                    double r = num(c, "r");
                    check(problems, who + ": step " + (i + 1) + " is clipped by the field edge",
                            x - r >= field[0] + 2 && x + r <= field[2] - 2 && y - r >= field[1] + 2 && y + r <= field[3] - 2);
                    for (int j = i + 1; j < badges.size(); j++) {
                        Element o = badgeCircle(badges.get(j));
                        double gap = Math.hypot(x - num(o, "cx"), y - num(o, "cy"));
                        check(problems, who + ": steps " + (i + 1) + " and " + (j + 1) + " are " + gap + " px apart", gap >= 2 * r + 3);
                    }
                    for (TextBox t : texts) {
                        if (isInside(t.element, badges.get(i))) {
                            continue;
                        }
                        check(problems, who + ": step " + (i + 1) + " covers " + t, distanceToBox(x, y, t.box) >= r + 1);
                    }
                    for (double[][] robot : robots) {
                        check(problems, who + ": step " + (i + 1) + " covers a robot", distanceToPolygon(x, y, robot) >= r + 1);
                    }
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /**
     * Situation: the leader lines from the step numbers to their points, in every print and field-only picture.
     * Expected: no two leaders cross, no number sits on another number's leader, and none is longer than about 1 in on paper (160 px).
     */
    @Test
    public void leaderLinesNeverCrossOrRunUnderANumber() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                String who = style.getKey() + " " + e.getKey();
                List<Element> badges = badges(e.getValue());
                for (int i = 0; i < badges.size(); i++) {
                    double[] p = leader(badges.get(i));
                    Element c = badgeCircle(badges.get(i));
                    if (p != null) {
                        check(problems, who + ": step " + (i + 1) + " leader is " + Math.hypot(p[2] - p[0], p[3] - p[1]) + " px",
                                Math.hypot(p[2] - p[0], p[3] - p[1]) < 160.0);
                    }
                    for (int j = 0; j < badges.size(); j++) {
                        double[] q = leader(badges.get(j));
                        if (j == i || q == null) {
                            continue;
                        }
                        check(problems, who + ": step " + (i + 1) + " sits on the leader of step " + (j + 1),
                                segmentDistance(num(c, "cx"), num(c, "cy"), new double[] {q[0], q[1]}, new double[] {q[2], q[3]}) >= num(c, "r"));
                        if (p != null && j > i) {
                            check(problems, who + ": leaders of steps " + (i + 1) + " and " + (j + 1) + " cross", !segmentsCross(p, q));
                        }
                    }
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** The leader line of a badge {x1, y1, x2, y2}, or null if it has none. */
    private static double[] leader(Element badge) {
        List<Element> l = withClass(badge, "line", "leader");
        return l.isEmpty() ? null : new double[] {num(l.get(0), "x1"), num(l.get(0), "y1"), num(l.get(0), "x2"), num(l.get(0), "y2")};
    }

    /** True if two segments {x1, y1, x2, y2} cross (touching ends do not count). */
    private static boolean segmentsCross(double[] p, double[] q) {
        double d1 = (q[2] - q[0]) * (p[1] - q[1]) - (q[3] - q[1]) * (p[0] - q[0]);
        double d2 = (q[2] - q[0]) * (p[3] - q[1]) - (q[3] - q[1]) * (p[2] - q[0]);
        double d3 = (p[2] - p[0]) * (q[1] - p[1]) - (p[3] - p[1]) * (q[0] - p[0]);
        double d4 = (p[2] - p[0]) * (q[3] - p[1]) - (p[3] - p[1]) * (q[2] - p[0]);
        return d1 * d2 < 0 && d3 * d4 < 0;
    }

    /** Situation: every print picture. Expected: the step list has items 1..N, the field has numbers 1..N, the same N as the route. */
    @Test
    public void theStepListNumbersMatchTheNumbersOnTheField() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                Document d = PRINT.get(key(r, a));
                List<Element> items = withClass(byId(d, "steps"), "g", "step-item");
                List<Element> badges = badges(d);
                assertEquals(key(r, a), r.size(), items.size());
                assertEquals(key(r, a), r.size(), badges.size());
                for (int i = 0; i < r.size(); i++) {
                    String n = Integer.toString(i + 1);
                    assertEquals(n, items.get(i).getAttribute("data-step"));
                    assertEquals(n, badges.get(i).getAttribute("data-step"));
                    assertEquals(n, withClass(items.get(i), "text", "step-number").get(0).getTextContent());
                    assertEquals(n, all(badges.get(i), "text").get(0).getTextContent());
                    assertEquals(badges.get(i).getAttribute("data-kind"), items.get(i).getAttribute("data-kind"));
                    StringBuilder words = new StringBuilder();
                    for (Element t : withClass(items.get(i), "text", "step-text")) {
                        words.append(t.getTextContent()).append(' ');
                    }
                    assertTrue(key(r, a) + " step " + n + ": " + words, words.toString().trim().endsWith(" s)"));
                }
                // the partner line, only for a route that needs the partner's tip
                Element partner = byId(d, "partner-note");
                RouteAnalysis analysis = r.forAlliance(a).analyze();
                assertEquals(key(r, a), analysis.partnerTipAssumed(), partner != null);
                if (partner != null && !Double.isInfinite(analysis.latestPartnerTipSec())) {
                    assertTrue(partner.getTextContent(), partner.getTextContent().replaceAll("\\s+", " ").contains("Partner's tip must be COMPLETE by "));
                }
            }
        }
    }

    // ---- no programmer text ------------------------------------------------------------------------

    private static final Pattern RULE_CODE = Pattern.compile("\\b(G|QA)\\d{2,3}\\b");

    /**
     * Situation: every print picture.
     * Expected: no findings, no amber, no rule codes, no validator or timing caveats, no start strips, no opponent hatching
     * text, no route ids, no step labels on the field (the numbered list says it all).
     */
    @Test
    public void thePrintStyleShowsNoProgrammerText() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                String svg = PRINT_TEXT.get(key(r, a));
                Document d = PRINT.get(key(r, a));
                String who = key(r, a);
                assertFalse(who + ": amber", svg.toLowerCase(Locale.ROOT).contains("#f9a825"));
                for (String cls : new String[] {"issue-mark", "issue-line", "start-band", "start-band-label", "step-label", "wiggle-label", "clock"}) {
                    assertTrue(who + ": " + cls, withClass(d, "*", cls).isEmpty());
                }
                for (String id : new String[] {"subtitle", "footer", "footer-metrics", "footer-pollen", "opponent-label", "opponent-side", "issue-marks",
                        "start-bands", "step-labels"}) {
                    assertNull(who + ": #" + id, byId(d, id));
                }
                for (TextBox t : texts(d)) {
                    String text = t.text;
                    for (String word : new String[] {"WARN", "ERROR", "Validator", "validator", "placeholder", "finding", "solver", "nominal", r.id()}) {
                        assertFalse(who + ": '" + text + "' says " + word, text.contains(word));
                    }
                    assertFalse(who + ": '" + text + "' has a rule code", RULE_CODE.matcher(text).find());
                }
                assertFalse(who + ": desc", RULE_CODE.matcher(byId(d, "svg-desc").getTextContent()).find());
            }
        }
    }

    // ---- words drawn once, readable sizes ----------------------------------------------------------

    /**
     * Situation: every print and field-only picture (the user: copied PDF text read "UUPP aafftteerr").
     * Expected: no field word is drawn twice (no white text outline under a copy of it) and no text has a stroke.
     */
    @Test
    public void everyFieldWordIsDrawnOnce() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                Document d = e.getValue();
                String who = style.getKey() + " " + e.getKey();
                Set<String> seen = new LinkedHashSet<String>();
                for (String group : new String[] {"field", "structures", "route"}) {
                    for (Element t : all(byId(d, group), "text")) {
                        if (isInside(t, byId(d, "badges"))) {
                            continue;     // step numbers: one per step
                        }
                        check(problems, who + ": '" + t.getTextContent() + "' is drawn twice", seen.add(t.getTextContent()));
                    }
                }
                for (Element t : all(d, "text")) {
                    check(problems, who + ": '" + t.getTextContent() + "' has an outline", t.getAttribute("stroke").isEmpty()
                            && t.getAttribute("paint-order").isEmpty() && !hasClass(t, "label-halo"));
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** Smallest width (in) of a field picture in the booklet (DriveTeamBooklet.MIN_FIELD_WIDTH_IN). */
    private static final double BOOKLET_MIN_FIELD_WIDTH_IN = 4.65;

    /**
     * Situation: the field-only pictures at their smallest booklet size. Expected: every map word (tiles, walls, alliance areas,
     * "UP after the tip") prints at 9 pt or more; step numbers are checked by {@link #twoDigitStepNumbersFitTheSameCircle}.
     */
    @Test
    public void fieldWordsPrintAtNinePointsOrMore() {
        double ptPerPx = BOOKLET_MIN_FIELD_WIDTH_IN * 72.0 / RouteSvgRenderer.FIELD_VIEW_WIDTH_PX;
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Document> e : FIELD.entrySet()) {
            for (Element t : all(e.getValue(), "text")) {
                if (isInside(t, byId(e.getValue(), "badges"))) {
                    continue;
                }
                double pt = Double.parseDouble(inherited(t, "font-size")) * ptPerPx;
                check(problems, e.getKey() + ": '" + t.getTextContent() + "' prints at " + String.format(Locale.ROOT, "%.2f", pt) + " pt", pt >= 9.0);
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** Situation: steps 10 and up on the map. Expected: the same circle as steps 1-9, smaller digits that stay well inside it. */
    @Test
    public void twoDigitStepNumbersFitTheSameCircle() {
        int twoDigits = 0;
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                List<Element> badges = badges(e.getValue());
                double r = num(badgeCircle(badges.get(0)), "r");
                double oneDigitSize = num(all(badges.get(0), "text").get(0), "font-size");
                for (Element b : badges) {
                    Element t = all(b, "text").get(0);
                    double size = num(t, "font-size");
                    assertEquals(e.getKey(), r, num(badgeCircle(b), "r"), 1e-9);
                    if (t.getTextContent().length() > 1) {
                        twoDigits++;
                        assertTrue(e.getKey() + ": " + t.getTextContent(), size < oneDigitSize);
                    }
                    double wd = TextMetrics.width(t.getTextContent(), size, true);
                    assertTrue(e.getKey() + ": '" + t.getTextContent() + "' is " + wd + " px in a " + 2 * r + " px circle", wd <= 0.8 * 2 * r);
                }
            }
        }
        assertTrue("some route has 10 or more steps", twoDigits > 0);
    }

    // ---- only if no tip ---------------------------------------------------------------------------

    /**
     * Situation: the steps only for "no tip seen" (route 5: the anchor volley), every print and field-only picture.
     * Expected: their shot line is light gray and dashed like the legend's "Only if no tip", every other shot line is the shot blue;
     * and the no-tip run's own legs from its shot spot on (route 5: back to the corridor, then to the zone) are drawn gray and dashed,
     * with no numbers of their own, only on such a route.
     */
    @Test
    public void noTipStepsAreDrawnGrayIncludingTheShotAndTheLegOut() {
        List<String> problems = new ArrayList<String>();
        int noTipShots = 0;
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (AutoRoute r : RouteCatalog.all()) {
                int lastNoTip = -1;
                for (int i = 0; i < r.size(); i++) {
                    lastNoTip = r.giveUpOnly(i) ? i : lastNoTip;
                }
                for (Alliance a : Alliance.values()) {
                    Document d = style.getValue().get(key(r, a));
                    String who = style.getKey() + " " + key(r, a);
                    for (Element g : withClass(byId(d, "route"), "g", "shoot-pose")) {
                        boolean noTip = r.giveUpOnly(Integer.parseInt(g.getAttribute("data-step")) - 1);
                        for (Element line : withClass(g, "line", "shot")) {
                            noTipShots += noTip ? 1 : 0;
                            check(problems, who + ": shot of step " + g.getAttribute("data-step") + " is " + line.getAttribute("stroke"),
                                    line.getAttribute("stroke").equals(noTip ? RouteSvgRenderer.P_NO_TIP : RouteSvgRenderer.P_SHOT)
                                            && hasClass(line, "no-tip") == noTip);
                        }
                    }
                    // the no-tip run's own legs after its volley: the first right after it, then only later steps, no numbers of their own
                    List<Element> legOut = withClass(byId(d, "route"), "g", "no-tip-leg");
                    check(problems, who + ": " + legOut.size() + " no-tip legs out", lastNoTip >= 0 ? !legOut.isEmpty() : legOut.isEmpty());
                    check(problems, who + ": the first no-tip leg out is not step " + (lastNoTip + 2),
                            legOut.isEmpty() || legOut.get(0).getAttribute("data-step").equals(Integer.toString(lastNoTip + 2)));
                    int prev = lastNoTip + 1;
                    for (Element g : legOut) {
                        int step = Integer.parseInt(g.getAttribute("data-step"));
                        check(problems, who + ": no-tip leg out is step " + step + " after step " + prev, step > prev && step <= r.size());
                        prev = step;
                        check(problems, who + ": a number on no-tip leg " + step, all(g, "text").isEmpty() && all(g, "circle").isEmpty());
                        for (Element p : all(g, "path")) {
                            check(problems, who + ": no-tip leg out is " + p.getAttribute("stroke"), p.getAttribute("stroke").equals(RouteSvgRenderer.P_NO_TIP)
                                    && !p.getAttribute("stroke-dasharray").isEmpty());
                        }
                    }
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
        assertTrue("some route has a no-tip volley", noTipShots > 0);
    }

    // ---- the enlarged inset ------------------------------------------------------------------------

    /** The box {x0, y0, x1, y1} of a rect. */
    private static double[] rect(Element r) {
        return new double[] {num(r, "x"), num(r, "y"), num(r, "x") + num(r, "width"), num(r, "y") + num(r, "height")};
    }

    /**
     * Situation: routes 3, 7 and 8 (8 or more step points by the shot spot, the user: "eight to ten badges ... inside about one tile"),
     * routes 4 and 5 (5 step points at the start corner, where the corridor legs leave), RED and BLUE, print and field-only.
     * Expected: an inset on just those routes, with a frame inside the field, a box on the area it enlarges, the numbers of those steps
     * inside the frame (the others outside it), two thin light gray lines from the box's corners to the frame's matching corners (no
     * number on them), and a "x2" tag in the frame with a white box behind it. The enlarged picture has no words, ids or classes.
     */
    @Test
    public void crowdedShotSpotsGetAnEnlargedInset() {
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (AutoRoute r : RouteCatalog.all()) {
                int menu = RouteCatalog.menuNumber(r.id());
                for (Alliance a : Alliance.values()) {
                    Document d = style.getValue().get(key(r, a));
                    String who = style.getKey() + " " + key(r, a);
                    Element inset = byId(d, "inset");
                    boolean crowded = menu == 3 || menu == 4 || menu == 5 || menu == 7 || menu == 8;
                    check(problems, who + (crowded ? ": no inset" : ": an inset it does not need"), (inset != null) == crowded);
                    if (inset == null) {
                        continue;
                    }
                    Set<String> steps = new LinkedHashSet<String>(java.util.Arrays.asList(inset.getAttribute("data-steps").split(" ")));
                    check(problems, who + ": only " + steps + " in the inset", steps.size() >= 5);
                    double[] frame = rect(withClass(inset, "rect", "inset-frame").get(0));
                    double[] area = rect(withClass(inset, "rect", "inset-area").get(0));
                    double[] field = fieldRect(d);
                    check(problems, who + ": inset outside the field", frame[0] >= field[0] && frame[2] <= field[2] && frame[1] >= field[1] && frame[3] <= field[3]);
                    check(problems, who + ": inset on its own area", !overlap(frame, area, 0.0));
                    check(problems, who + ": inset is about 2x", Math.abs((frame[2] - frame[0]) / (area[2] - area[0]) - 2.0) < 0.01);
                    Element art = withClass(inset, "g", "inset-art").get(0);
                    check(problems, who + ": words in the inset", all(art, "text").isEmpty());
                    for (Element e : all(art, "*")) {
                        check(problems, who + ": id or class in the inset", e.getAttribute("id").isEmpty() && e.getAttribute("class").isEmpty());
                    }
                    // the two links: corner of the area to the same corner of the frame, light gray, solid
                    List<Element> links = withClass(inset, "line", "inset-link");
                    check(problems, who + ": " + links.size() + " link lines", links.size() == 2);
                    List<double[][]> linkEnds = new ArrayList<double[][]>();
                    for (Element l : links) {
                        double[] p = {num(l, "x1"), num(l, "y1")};
                        double[] q = {num(l, "x2"), num(l, "y2")};
                        linkEnds.add(new double[][] {p, q});
                        boolean matching = false;
                        for (int k = 0; k < 4; k++) {
                            double ax = k == 1 || k == 2 ? area[2] : area[0];
                            double ay = k >= 2 ? area[3] : area[1];
                            double fx = k == 1 || k == 2 ? frame[2] : frame[0];
                            double fy = k >= 2 ? frame[3] : frame[1];
                            matching |= Math.hypot(p[0] - ax, p[1] - ay) < 0.1 && Math.hypot(q[0] - fx, q[1] - fy) < 0.1;
                        }
                        check(problems, who + ": a link line not corner to matching corner", matching);
                        check(problems, who + ": link line is " + l.getAttribute("stroke"),
                                l.getAttribute("stroke").equals(RouteSvgRenderer.P_NO_TIP) && l.getAttribute("stroke-dasharray").isEmpty());
                    }
                    // the "x2" tag: inside the frame, on a white box without an outline
                    List<Element> tags = withClass(inset, "g", "inset-tag");
                    check(problems, who + ": " + tags.size() + " x2 tags", tags.size() == 1);
                    for (Element g : tags) {
                        Element t = all(g, "text").get(0);
                        Element back = withClass(g, "rect", "label-back").get(0);
                        double[] tb = rect(back);
                        check(problems, who + ": the tag says '" + t.getTextContent() + "'", t.getTextContent().equals("\u00d72"));
                        check(problems, who + ": the tag's box is not white or has an outline",
                                back.getAttribute("fill").equals("#ffffff") && back.getAttribute("stroke").isEmpty());
                        check(problems, who + ": the tag is outside the frame", tb[0] >= frame[0] && tb[2] <= frame[2] && tb[1] >= frame[1] && tb[3] <= frame[3]);
                        double wd = TextMetrics.width(t.getTextContent(), num(t, "font-size"), true);
                        check(problems, who + ": the tag's box is narrower than its text", tb[2] - tb[0] >= wd);
                    }
                    for (Element b : badges(d)) {
                        Element c = badgeCircle(b);
                        double[] box = {num(c, "cx") - num(c, "r"), num(c, "cy") - num(c, "r"), num(c, "cx") + num(c, "r"), num(c, "cy") + num(c, "r")};
                        boolean in = box[0] >= frame[0] && box[2] <= frame[2] && box[1] >= frame[1] && box[3] <= frame[3];
                        boolean step = steps.contains(b.getAttribute("data-step"));
                        check(problems, who + ": step " + b.getAttribute("data-step") + (step ? " is not in the inset" : " is on the inset"),
                                step ? in : !overlap(box, frame, 1.0));
                        for (double[][] l : linkEnds) {
                            check(problems, who + ": a link line runs under step " + b.getAttribute("data-step"),
                                    segmentDistance(num(c, "cx"), num(c, "cy"), l[0], l[1]) > num(c, "r"));
                        }
                        for (Element g : tags) {
                            check(problems, who + ": step " + b.getAttribute("data-step") + " is on the x2 tag",
                                    !overlap(box, rect(withClass(g, "rect", "label-back").get(0)), 0.0));
                        }
                    }
                }
            }
        }
        assertTrue(problems.size() + " problems:\n" + join(problems), problems.isEmpty());
    }

    /** Situation: route 6 (two steps: leave and park). Expected: no inset (nothing crowded). */
    @Test
    public void aRouteWithFewStepsHasNoInset() {
        for (AutoRoute r : RouteCatalog.all()) {
            if (r.size() < 6) {
                for (Alliance a : Alliance.values()) {
                    assertNull(key(r, a), byId(FIELD.get(key(r, a)), "inset"));
                    assertNull(key(r, a), byId(PRINT.get(key(r, a)), "inset"));
                }
            }
        }
    }

    // ---- header and legend -------------------------------------------------------------------------

    /** Situation: every print picture. Expected: one title line "Route N - menu name" and one info line with the facts. */
    @Test
    public void theHeaderIsOneTitleLineAndOneInfoLine() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                Document d = PRINT.get(key(r, a));
                assertEquals("Route " + RouteCatalog.menuNumber(r.id()) + " \u00b7 " + RouteStepList.printName(RouteMenuNames.of(r)),
                        byId(d, "title").getTextContent());
                String info = byId(d, "info").getTextContent();
                RouteStepList steps = RouteStepList.of(r, a);
                for (String part : new String[] {a + " alliance", "Start tile " + steps.startTile(a), "Ends: " + steps.ending(), "s of 30 s",
                        steps.points() + " AUTO points"}) {
                    assertTrue(key(r, a) + ": " + info + " lacks " + part, info.contains(part));
                }
            }
        }
    }

    /** The legend icon each drawing shows, from what the route group holds. */
    private static Set<String> drawnSymbols(Document d) {
        Element route = byId(d, "route");
        Set<String> out = new LinkedHashSet<String>();
        out.add("badge");
        out.add("robot");
        out.add("front");
        if (!withClass(route, "g", "drive-leg").isEmpty()) {
            out.add("drive");
        }
        if (!withClass(route, "path", "gentle").isEmpty()) {
            out.add("gentle");
        }
        if (!withClass(route, "path", "no-tip").isEmpty()) {
            out.add("notip");
        }
        if (!withClass(route, "polyline", "control-handle").isEmpty()) {
            out.add("handle");
        }
        if (!withClass(route, "g", "heading-preview").isEmpty()) {
            out.add("heading");
        }
        // a short move: an approach leg, or the step to the spot the shot planner picks
        if (!withClass(route, "g", "approach").isEmpty() || !withClass(route, "line", "step-to-shot").isEmpty()) {
            out.add("approach");
        }
        if (!withClass(route, "line", "shot").isEmpty()) {
            out.add("shoot");
        }
        for (Element in : withClass(route, "g", "intake")) {
            out.add("FLOWER".equals(in.getAttribute("data-source")) ? "flower" : "intake");
        }
        if (!withClass(route, "g", "park-outline").isEmpty()) {
            out.add("park");
        }
        if (!withClass(route, "g", "end-outline").isEmpty()) {
            out.add("end");
        }
        out.add("up");
        out.add("down");
        return out;
    }

    /** Situation: every print picture and the legend alone. Expected: the legend lists exactly the symbols the diagram draws. */
    @Test
    public void theLegendListsOnlyTheSymbolsTheDiagramUses() throws Exception {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                Document d = PRINT.get(key(r, a));
                Set<String> legend = new LinkedHashSet<String>();
                for (Element item : withClass(byId(d, "legend"), "g", "legend-item")) {
                    legend.add(item.getAttribute("data-icon"));
                }
                assertEquals(key(r, a), new java.util.TreeSet<String>(drawnSymbols(d)), new java.util.TreeSet<String>(legend));
                Document alone = parse(RouteSvgRenderer.renderLegend(r, a, new TimingModel(), 700.0));
                Set<String> aloneIcons = new LinkedHashSet<String>();
                for (Element item : withClass(alone, "g", "legend-item")) {
                    aloneIcons.add(item.getAttribute("data-icon"));
                }
                assertEquals(legend, aloneIcons);
                double[] vb = viewBox(alone);
                for (TextBox t : texts(alone)) {
                    assertTrue(key(r, a) + " legend alone: " + t, t.box[0] >= vb[0] && t.box[2] <= vb[2] && t.box[1] >= vb[1] && t.box[3] <= vb[3]);
                }
            }
        }
    }

    /**
     * Situation: every print and field-only picture. Expected: a robot outline only at the start and where the route ends (PARK, or
     * the last DRIVE); none at a shot spot or a pick-up (no on-the-way robot, no shovel box), so start and shot spots stay readable.
     */
    @Test
    public void robotsAreDrawnOnlyAtTheStartAndTheEnd() {
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (AutoRoute r : RouteCatalog.all()) {
                for (Alliance a : Alliance.values()) {
                    Document d = style.getValue().get(key(r, a));
                    String who = style.getKey() + " " + key(r, a);
                    int parks = 0;
                    for (int i = 0; i < r.size(); i++) {
                        parks += r.step(i).kind() == StepKind.PARK ? 1 : 0;
                    }
                    int ends = parks + (r.step(r.size() - 1).kind() == StepKind.DRIVE ? 1 : 0);
                    assertEquals(who, 1 + ends, robots(d).size());
                    assertEquals(who, 1, withClass(byId(d, "start-footprint"), "polygon", "outline").size());
                    for (String group : new String[] {"shoot-pose", "intake"}) {
                        for (Element g : withClass(byId(d, "route"), "g", group)) {
                            assertTrue(who + ": robot at " + group + " step " + g.getAttribute("data-step"), withClass(g, "polygon", "outline").isEmpty());
                        }
                    }
                    assertTrue(who + ": shovel box", withClass(byId(d, "route"), "polygon", "shovel").isEmpty());
                }
            }
        }
    }

    /** Situation: the wall and alliance area labels. Expected: letter spacing 0.04 em or less, so "WALL" never prints as "WAL L". */
    @Test
    public void wallAndAreaLabelsAreTrackedLightly() {
        for (Map.Entry<String, Map<String, Document>> style : both().entrySet()) {
            for (Map.Entry<String, Document> e : style.getValue().entrySet()) {
                int labels = 0;
                for (String cls : new String[] {"wall-label", "area-label"}) {
                    for (Element t : withClass(e.getValue(), "text", cls)) {
                        labels++;
                        String spacing = inherited(t, "letter-spacing");
                        double em = spacing.isEmpty() ? 0.0 : Double.parseDouble(spacing) / Double.parseDouble(inherited(t, "font-size"));
                        assertTrue(style.getKey() + " " + e.getKey() + ": '" + t.getTextContent() + "' spacing " + spacing, em <= 0.04 + 1e-9);
                    }
                }
                assertEquals(style.getKey() + " " + e.getKey() + ": REAR WALL, AUDIENCE and both ALLIANCE AREAs", 4, labels);
            }
        }
    }

    /** Situation: the field-only picture for the booklet. Expected: no title, legend or step list; the documented viewBox size. */
    @Test
    public void theFieldOnlyPictureIsJustTheField() {
        for (Map.Entry<String, Document> e : FIELD.entrySet()) {
            Document d = e.getValue();
            assertNull(byId(d, "title"));
            assertNull(byId(d, "legend"));
            assertNull(byId(d, "steps"));
            assertNotNull(byId(d, "badges"));
            double[] vb = viewBox(d);
            assertEquals(RouteSvgRenderer.FIELD_VIEW_WIDTH_PX, vb[2] - vb[0], 0.01);
            assertEquals(RouteSvgRenderer.FIELD_VIEW_HEIGHT_PX, vb[3] - vb[1], 0.01);
            double[] field = fieldRect(d);
            assertTrue(e.getKey(), field[0] > vb[0] && field[2] < vb[2] && field[1] > vb[1] && field[3] < vb[3]);
        }
    }

    /** Situation: the same route in RED and BLUE. Expected: the same step numbers on both, so one step list serves a page with both. */
    @Test
    public void redAndBlueHaveTheSameStepsSoOneListServesBoth() {
        for (AutoRoute r : RouteCatalog.all()) {
            RouteStepList red = RouteStepList.of(r, Alliance.RED);
            RouteStepList blue = RouteStepList.of(r, Alliance.BLUE);
            RouteStepList shared = RouteStepList.forBoth(r, new TimingModel());
            assertEquals(red.lines().size(), blue.lines().size());
            for (int i = 1; i < red.lines().size(); i++) {
                // one alliance's list names only its own tiles; the shared list adds "(BLUE: F1)" after a RED tile or wall
                assertEquals(r.id() + " step " + (i + 1), sameWords(red.lines().get(i).fullText()), sameWords(blue.lines().get(i).fullText()));
                assertEquals(sameWords(red.lines().get(i).fullText()), sameWords(shared.lines().get(i).fullText()));
                assertEquals(red.lines().get(i).fullText(), shared.lines().get(i).fullText().replaceAll(" \\(BLUE: [^)]*\\)", ""));
            }
            String start = shared.lines().get(0).text;
            assertTrue(start, start.startsWith("Start ") && start.contains("(BLUE: "));
            assertTrue(start, start.contains(red.startTile(Alliance.RED)) && start.contains(red.startTile(Alliance.BLUE)));
            // the full placing words are on the place line, once per page
            String place = shared.placeText();
            assertTrue(place, place.contains("RED") && place.contains("BLUE"));
            assertFalse("one sentence: no capital after the semicolon: " + place, place.matches(".*; [A-Z][a-z].*"));
        }
    }

    /** Step words with the tile names and the end wall names (rear, audience) left out. */
    private static String sameWords(String text) {
        return text.replaceAll(" \\(BLUE: [^)]*\\)", "").replaceAll("\\b[A-F][1-6]\\b", "T").replaceAll("\\b(rear|audience)\\b", "end");
    }

    private static final Pattern NUMBERS_IN_PARENS = Pattern.compile("\\(\\s*-?\\d+\\.\\d+\\s*,");

    /**
     * Situation: every step of every route, on the list for both pictures and for each alliance (the user: "the numbered steps should be
     * shorter and can be incomplete sentences"). Expected: a short fragment (48 characters at most, one line in the booklet column).
     */
    @Test
    public void theStepWordsAreShortFragments() {
        for (AutoRoute r : RouteCatalog.all()) {
            java.util.List<RouteStepList> lists = java.util.Arrays.asList(RouteStepList.forBoth(r, new TimingModel()),
                    RouteStepList.of(r, Alliance.RED), RouteStepList.of(r, Alliance.BLUE));
            for (RouteStepList list : lists) {
                for (RouteStepList.Line line : list.lines()) {
                    assertTrue(r.id() + ": \"" + line.text + "\" is longer than 48", line.text.length() <= 48);
                    assertFalse(r.id() + ": a fragment has no end period: " + line.text, line.text.endsWith("."));
                }
            }
        }
    }

    /** Situation: every step of every route. Expected: plain words: no step kind in capitals, no coordinates, no degrees, no ids. */
    @Test
    public void theStepWordsArePlain() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (RouteStepList.Line line : RouteStepList.of(r, Alliance.RED).lines()) {
                String t = line.fullText();
                for (String kind : new String[] {"DRIVE ", "INTAKE ", "SHOOT ", "WAIT_FOR_TIP", "PARK at", "START at", " deg", "constant", "linear", "curve("}) {
                    assertFalse(r.id() + ": " + t, t.contains(kind));
                }
                assertFalse(r.id() + ": " + t, NUMBERS_IN_PARENS.matcher(t).find());
                assertFalse(r.id() + ": " + t, RULE_CODE.matcher(t).find());
                assertTrue(r.id() + ": " + t, Character.isUpperCase(t.charAt(0)));
            }
        }
    }
}
