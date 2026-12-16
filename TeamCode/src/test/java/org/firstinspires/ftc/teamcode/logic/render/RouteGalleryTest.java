package org.firstinspires.ftc.teamcode.logic.render;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import javax.xml.parsers.DocumentBuilderFactory;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FirstTip;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;
import org.w3c.dom.NodeList;

/** The gallery page, its files and the command line tool. */
public class RouteGalleryTest {
    @Rule
    public TemporaryFolder temp = new TemporaryFolder();

    // ---- helpers -----------------------------------------------------------------------------------

    private static Document parse(String xml) throws Exception {
        DocumentBuilderFactory f = DocumentBuilderFactory.newInstance();
        f.setNamespaceAware(true);
        return f.newDocumentBuilder().parse(new ByteArrayInputStream(xml.getBytes(StandardCharsets.UTF_8)));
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

    private static Element section(Document page, String routeId) {
        for (Element s : withClass(page, "section", "route")) {
            if (routeId.equals(s.getAttribute("id"))) {
                return s;
            }
        }
        fail("no section for " + routeId);
        return null;
    }

    private static String rowValue(Element section, String name) {
        for (Element tr : all(section, "tr")) {
            List<Element> th = all(tr, "th");
            if (!th.isEmpty() && th.get(0).getTextContent().equals(name)) {
                return all(tr, "td").get(0).getTextContent();
            }
        }
        fail("no row '" + name + "'");
        return null;
    }

    private static AutoRoute simple(String id, String title) {
        return AutoRoute.builder(id).title(title).description("d").startTile("C1").start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).waitSeconds(1).build();
    }

    // ---- the set of files --------------------------------------------------------------------------

    @Test
    public void theGalleryIsAnIndexPlusARedAndABlueSvgPerRoute() {
        Map<String, String> files = RouteGallery.build(RouteCatalog.all());
        assertEquals(1 + 2 * RouteCatalog.all().size(), files.size());
        assertEquals("index.html first", "index.html", files.keySet().iterator().next());
        for (AutoRoute r : RouteCatalog.all()) {
            int n = RouteCatalog.menuNumber(r.id());
            String nn = String.format(java.util.Locale.ROOT, "%02d_", n);
            assertTrue(files.containsKey(nn + r.id() + "_red.svg"));
            assertTrue(files.containsKey(nn + r.id() + "_blue.svg"));
            assertEquals(nn + r.id() + "_blue.svg", RouteGallery.svgFileName(n, r, Alliance.BLUE));
        }
    }

    /** Situation: the gallery files sorted by name. Expected: the diagrams come in menu order (Route 1 first), RED and BLUE together. */
    @Test
    public void theSvgFileNamesSortInMenuOrder() {
        List<String> sorted = new ArrayList<String>(RouteGallery.build(RouteCatalog.all()).keySet());
        sorted.remove(RouteGallery.INDEX_FILE);
        Collections.sort(sorted);
        assertEquals(2 * RouteCatalog.all().size(), sorted.size());
        for (int i = 0; i < sorted.size(); i++) {
            AutoRoute r = RouteCatalog.all().get(i / 2);
            assertTrue(sorted.get(i), sorted.get(i).startsWith(String.format(Locale.ROOT, "%02d_%s_", i / 2 + 1, r.id())));
        }
        assertEquals("01_" + FlowerRoutes.FLOWER_COLLECT_PARK + "_blue.svg", sorted.get(0));
    }

    /** The gallery file name of a catalog route: its menu number, id and alliance. */
    private static String svg(AutoRoute r, Alliance a) {
        return RouteGallery.svgFileName(RouteCatalog.menuNumber(r.id()), r, a);
    }

    /** Text as written in HTML or SVG ("&" as "&amp;"). */
    private static String xml(String text) {
        return text.replace("&", "&amp;");
    }

    /** Situation: each diagram and its section on the page. Expected: the heading says "Route N: <menu name>", the full title is shown too. */
    @Test
    public void theHeadingsShowTheMenuNumberAndName() {
        Map<String, String> files = RouteGallery.buildDebug(RouteCatalog.all());
        String page = files.get(RouteGallery.INDEX_FILE);
        for (AutoRoute r : RouteCatalog.all()) {
            int n = RouteCatalog.menuNumber(r.id());
            String heading = "Route " + n + ": " + org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames.of(r);
            // the page and the picture are HTML/SVG: "&" (M&Ms) is written "&amp;"
            assertTrue(r.id(), page.contains("<h2>" + xml(heading) + "</h2>"));
            String svg = files.get(RouteGallery.svgFileName(n, r, Alliance.RED));
            assertTrue(r.id(), svg.contains(xml(heading + " | " + r.title())));
        }
    }

    /** Situation: the print gallery (docs/autos). Expected: each diagram is the renderer's print picture with the route's menu number. */
    @Test
    public void theSvgFilesAreTheRenderersPrintPictures() {
        Map<String, String> files = RouteGallery.build(RouteCatalog.all());
        for (AutoRoute r : RouteCatalog.all()) {
            int n = RouteCatalog.menuNumber(r.id());
            for (Alliance a : Alliance.values()) {
                String svg = files.get(RouteGallery.svgFileName(n, r, a));
                assertEquals(r.id() + " " + a, RouteSvgRenderer.render(r, a, new TimingModel(), n), svg);
                assertTrue(r.id() + " " + a, svg.contains("data-style=\"print\""));
            }
        }
    }

    /** Situation: the programmer gallery ({@code --debug}). Expected: each diagram is the debug picture with the validator's findings. */
    @Test
    public void theDebugSvgFilesAreTheRenderersOutputWithTheValidatorsFindings() {
        Map<String, String> files = RouteGallery.buildDebug(RouteCatalog.all());
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                assertEquals(r.id() + " " + a, RouteSvgRenderer.renderDebug(r, a, new RouteValidator().validate(r.forAlliance(a)), new TimingModel(),
                        AutoPlanning.Diagram.RENDER_GALLERY_SHOWS_START_BANDS), files.get(RouteGallery.svgFileName(RouteCatalog.menuNumber(r.id()), r, a)));
            }
        }
    }

    @Test
    public void routeIdsThatCannotBeFileNamesOrRepeatAreRejected() {
        for (String bad : new String[] {"a/b", "a b", "..", "a.svg", "a:b", "a*b"}) {
            try {
                RouteGallery.build(Collections.singletonList(simple(bad, "x")));
                fail("id '" + bad + "' must be rejected");
            } catch (IllegalArgumentException expected) {
                assertTrue(expected.getMessage(), expected.getMessage().contains("file name"));
            }
        }
        try {
            RouteGallery.build(Arrays.asList(simple("same", "one"), simple("same", "two")));
            fail("duplicate ids must be rejected");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage(), expected.getMessage().contains("same"));
        }
    }

    @Test
    public void buildingTwiceGivesIdenticalFiles() {
        assertEquals(RouteGallery.build(RouteCatalog.all()), RouteGallery.build(RouteCatalog.all()));
    }

    // ---- the page ----------------------------------------------------------------------------------

    @Test
    public void theIndexIsWellFormedAndHasOneSectionAndOneSummaryRowPerRoute() throws Exception {
        String html = RouteGallery.debugIndexHtml(RouteCatalog.all());
        Document page = parse(html);
        assertEquals("html", page.getDocumentElement().getLocalName());
        assertEquals("en", page.getDocumentElement().getAttribute("lang"));
        assertEquals("BIOBUZZ autonomous routes", all(page, "title").get(0).getTextContent());
        assertEquals(RouteCatalog.all().size(), withClass(page, "section", "route").size());
        List<Element> rows = withClass(page, "tr", "summary-row");
        assertEquals(RouteCatalog.all().size(), rows.size());
        for (int i = 0; i < rows.size(); i++) {
            AutoRoute r = RouteCatalog.all().get(i);
            assertEquals("same order as the catalog", r.id(), rows.get(i).getAttribute("data-route"));
            assertEquals("the summary links to the section", "#" + r.id(), all(rows.get(i), "a").get(0).getAttribute("href"));
            assertNotNull(section(page, r.id()));
        }
        for (int i = 0; i < html.length(); i++) {
            assertTrue("plain ASCII, got " + (int) html.charAt(i), html.charAt(i) < 128);
        }
    }

    @Test
    public void everySectionShowsTheRedAndTheBlueDiagramInOnePair() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(RouteCatalog.all()));
        for (AutoRoute r : RouteCatalog.all()) {
            Element s = section(page, r.id());
            List<Element> pair = withClass(s, "div", "pair");
            assertEquals(1, pair.size());
            List<Element> imgs = all(pair.get(0), "img");
            assertEquals(2, imgs.size());
            assertEquals(svg(r, Alliance.RED), imgs.get(0).getAttribute("src"));
            assertEquals(svg(r, Alliance.BLUE), imgs.get(1).getAttribute("src"));
            assertEquals(SvgWriter.n(AutoPlanning.Diagram.RENDER_CANVAS_PX), imgs.get(0).getAttribute("width"));
            assertEquals(SvgWriter.n(AutoPlanning.Diagram.RENDER_CANVAS_PX), imgs.get(0).getAttribute("height"));
            for (Element img : imgs) {
                assertTrue("alt text names the route and the alliance: " + img.getAttribute("alt"),
                        img.getAttribute("alt").contains(r.title()) && img.getAttribute("alt").contains("alliance"));
            }
            assertEquals(svg(r, Alliance.RED), all(pair.get(0), "a").get(0).getAttribute("href"));
        }
    }

    @Test
    public void theMetadataTableStatesTheNumbersOfTheRoute() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndRemoved()));
        Element garden = section(page, RemovedRoutes.GARDEN_THREE);
        assertEquals("RED C1, BLUE D6", rowValue(garden, "Start tile"));
        assertEquals(String.format(Locale.ROOT, "(%.1f, %.1f) in, heading -90 deg", TileGrid.centerX(2), BioBuzzConstants.Robot.FRONT_EXTENT_IN), rowValue(garden, "Start pose, RED"));
        assertEquals(String.format(Locale.ROOT, "(%.1f, %.1f) in, heading 90 deg", FieldGeometry.SIZE_IN - TileGrid.centerX(2),
                FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN), rowValue(garden, "Start pose, BLUE"));
        assertEquals("5", rowValue(garden, "Steps"));
        assertTrue(rowValue(garden, "Estimated time"), rowValue(garden, "Estimated time").contains("placeholder"));
        assertEquals("23 = LEAVE 3 + PARK 0 + our HIVE TIP 20", rowValue(garden, "Our AUTO points"));
        assertEquals("the camera stops the feeder only after the 4th is launched: 4 fired, 0 kept + 3 taken = 3 at the end",
                "hold 4 at the start, +3 taken, -4 fired, 3 at the end (balance -1)", rowValue(garden, "POLLEN"));
        assertEquals("1 (the first needs 3 POLLEN into the UP cell, each later one 8; 1 POLLEN to spare)",
                rowValue(garden, "Our HIVE TIPs"));
        assertEquals("the one WARN: the spare is probably spent", "1 WARN", rowValue(garden, "Validator"));
        Element c1 = section(page, "red_c1");
        // red_c1 keeps its real findings: 3 ERRORs (the HIVE, 2 over the line; its old start y 9.2 is legal with the 8.639 in front) and 1 WARN
        int c1Errors = 0;
        int c1Warns = 0;
        for (Issue i : RouteValidator.check(RemovedRoutes.redC1())) {
            if (i.isError()) {
                c1Errors++;
            } else {
                c1Warns++;
            }
        }
        assertEquals("3 ERROR, 1 WARN", c1Errors + " ERROR, " + c1Warns + " WARN");
        assertEquals("3 ERROR, 1 WARN", rowValue(c1, "Validator"));
        assertTrue(rowValue(c1, "Ends"), rowValue(c1, "Ends").startsWith("LEAVE yes, PARK yes"));
    }

    // ---- who shoots the first tip, and the tip arithmetic ------------------------------------------------

    /** A partner route that waits at the rear wall for the partner's tip and then fires 4 POLLEN at the rear cell. */
    private static AutoRoute partnerRoute() {
        return AutoRoute.builder("partner_rear").title("Partner tips first").description("d").startTile("C6")
                .start(61.0, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90).partnerTipsFirst().waitForTip(20).shootUp(61.0, 130.0, 90, 4).build();
    }

    /** The catalog plus the routes removed on 2026-12-04 (two refused ones, a solver-posed volley), for tests that need those cases. */
    private static List<AutoRoute> catalogAndRemoved() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>(RouteCatalog.all());
        routes.add(RemovedRoutes.redB1());
        routes.add(RemovedRoutes.redC1());
        routes.add(RemovedRoutes.wallShootPark());
        routes.add(RemovedRoutes.byId(RemovedRoutes.GARDEN_THREE));
        return routes;
    }

    /** The catalog plus a test partner route and a plain one-volley SELF route (the catalog has none since 2026-12-16). */
    private static List<AutoRoute> catalogAndPartner() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>(RouteCatalog.all());
        routes.add(partnerRoute());
        routes.add(RemovedRoutes.byId(RemovedRoutes.GARDEN_THREE));
        return routes;
    }

    @Test
    public void everyRouteShowsItsFirstTipAssumptionInTheSummaryAndInItsOwnSection() throws Exception {
        List<AutoRoute> routes = catalogAndPartner();
        Document page = parse(RouteGallery.debugIndexHtml(routes));
        List<Element> rows = withClass(page, "tr", "summary-row");
        assertEquals(routes.size(), rows.size());
        for (int i = 0; i < routes.size(); i++) {
            AutoRoute r = routes.get(i);
            assertEquals(r.id(), r.firstTipSummary(), rowValue(section(page, r.id()), "First tip"));
            assertTrue(r.id() + " summary row: " + rows.get(i).getTextContent(), rows.get(i).getTextContent().contains(r.firstTipSummary()));
        }
        assertEquals("we shoot the first tip", rowValue(section(page, RemovedRoutes.GARDEN_THREE), "First tip"));
        assertEquals("partner tips first, assumed at 12.0 s", rowValue(section(page, "partner_rear"), "First tip"));
    }

    @Test
    public void aPartnerRoutesPointsAreOursAndThePartnersTipIsShownSeparately() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndPartner()));
        Element partner = section(page, "partner_rear");
        // the robot ends off the rear wall (LEAVE 3) and tips nothing itself
        assertEquals("3 = LEAVE 3 + PARK 0 + our HIVE TIP 0", rowValue(partner, "Our AUTO points"));
        assertEquals("+20 for the alliance at 12.0 s: an assumption, shown here and NOT counted in our points",
                rowValue(partner, "Assumed partner tip"));
        assertEquals("0", rowValue(partner, "Our HIVE TIPs"));
        assertFalse(section(page, RemovedRoutes.GARDEN_THREE).getTextContent().contains("Assumed partner tip"));
        // if our own volley tips first, the row says the partner is not needed
        AutoRoute early = AutoRoute.builder("early").title("Early").description("d").startTile("C1").start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90)
                .partnerTipsFirst().shootUp(4).build();
        String voided = rowValue(section(parse(RouteGallery.debugIndexHtml(Collections.singletonList(early))), "early"), "Assumed partner tip");
        assertTrue(voided, voided.startsWith("none:"));
    }

    @Test
    public void everyPartnerRouteShowsTheLatestPartnerTipThatStillWorksAndOtherRoutesDoNot() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndPartner()));
        Element partner = section(page, "partner_rear");
        String slack = rowValue(partner, "Latest partner tip that works");
        // the wait gives up at 20 s and the camera needs the settle time after the tip: 19.5 s, 7.5 s of slack
        assertTrue(slack, slack.startsWith("19.5 s is the latest partner tip the route can still use (the real limit: tell the partner 19.2 s at the"
                + " latest, a little sooner for the camera's frame timing), 7.5 s of slack after the assumed 12.0 s."));
        assertTrue(slack, slack.contains("skips the volleys that need the tip"));
        boolean inSummary = false;
        for (Element row : withClass(page, "tr", "summary-row")) {
            if (row.getAttribute("data-route").equals("partner_rear")) {
                inSummary = row.getTextContent().contains("latest tip that works: 19.5 s");
            }
        }
        assertTrue("the summary row of the partner route carries the latest tip", inSummary);
        assertFalse(section(page, RemovedRoutes.GARDEN_THREE).getTextContent().contains("Latest partner tip"));
        // partner routes: this test's own and the catalog's partnerTipsFirst() routes
        Set<String> partnerIds = new HashSet<String>();
        partnerIds.add("partner_rear");
        for (AutoRoute r : RouteCatalog.all()) {
            if (r.firstTip() == FirstTip.PARTNER) {
                partnerIds.add(r.id());
            }
        }
        for (Element row : withClass(page, "tr", "summary-row")) {
            if (!partnerIds.contains(row.getAttribute("data-route"))) {
                assertFalse(row.getTextContent(), row.getTextContent().contains("latest tip that works"));
            }
        }
    }

    @Test
    public void everyPartnerRouteOfTheCatalogShowsItsSlackInTheGallery() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(RouteCatalog.all()));
        for (AutoRoute r : RouteCatalog.all()) {
            boolean hasRow = section(page, r.id()).getTextContent().contains("Latest partner tip that works");
            assertEquals(r.id(), r.firstTip() == FirstTip.PARTNER, hasRow);
        }
    }

    @Test
    public void theSlackTextSaysWhenARouteHasLittleOrNoSlackOrDoesNotDependOnThePartner() throws Exception {
        AutoRoute tight = AutoRoute.builder("tight").title("t").description("d").startTile("C6").start(61.0, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90)
                .partnerTipsFirst().waitForTip(13).shootUp(61.0, 130.0, 90, 4).build();
        AutoRoute broken = AutoRoute.builder("broken").title("t").description("d").startTile("C6").start(61.0, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90)
                .partnerTipsFirst().waitForTip(10).shootUp(61.0, 130.0, 90, 4).build();
        AutoRoute free = AutoRoute.builder("free").title("t").description("d").startTile("C6").start(61.0, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90)
                .partnerTipsFirst().driveConstant(61.0, 120, 90).build();
        Document page = parse(RouteGallery.debugIndexHtml(Arrays.asList(tight, broken, free)));
        String tightText = rowValue(section(page, "tight"), "Latest partner tip that works");
        assertTrue(tightText, tightText.contains("0.5 s of slack"));
        assertTrue(tightText, tightText.contains("less than 3.0 s"));
        String brokenText = rowValue(section(page, "broken"), "Latest partner tip that works");
        assertTrue(brokenText, brokenText.contains("2.5 s BEFORE the assumed 12.0 s"));
        assertTrue(brokenText, brokenText.contains("does not work with the assumed tip time"));
        String freeText = rowValue(section(page, "free"), "Latest partner tip that works");
        assertTrue(freeText, freeText.startsWith("any time"));
    }

    @Test
    public void aWaitForTipStepSaysThatTheCameraDecidesAndHowLateItMayGiveUp() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndPartner()));
        List<Element> notes = withClass(section(page, "partner_rear"), "div", "waitnote");
        assertEquals(1, notes.size());
        String text = notes.get(0).getTextContent();
        assertTrue(text, text.contains("after the camera has SEEN the HIVE tipped, never at a time"));
        assertTrue(text, text.contains("stops waiting at 20.0 s on the route clock"));
        assertTrue(text, text.contains("may wait until"));
        assertEquals(0, withClass(section(page, RemovedRoutes.GARDEN_THREE), "div", "waitnote").size());
    }

    @Test
    public void theTipArithmeticIsWorkedOutInPlainWordsPerVolley() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndPartner()));
        // the rule, once at the top of the page (FIRST's figures)
        String rule = "";
        for (Element p : all(page, "p")) {
            if (p.getTextContent().contains("A HIVE cell tips when")) {
                rule = p.getTextContent();
            }
        }
        assertTrue("the rule is explained on the page: " + rule, rule.contains("A HIVE cell tips when its POLLEN plus 5/3 POLLEN for every NECTAR add up to 8 POLLEN-equivalents"));
        assertTrue(rule, rule.contains("the FIRST tip needs only 3 POLLEN"));
        assertTrue(rule, rule.contains("each LATER tip needs 8 POLLEN"));
        assertTrue(rule, rule.contains("our pre-loads are the first tip: 3 of the 4 tip it"));
        assertTrue(rule, rule.contains("the partner's launches count for it"));
        assertTrue(rule, rule.contains("SEEN the tipped cell steady for 0.5 s, never because a time has passed"));
        assertFalse("the old team figure is gone", rule.contains("5 NECTAR, or 8 POLLEN"));
        // our pre-loads are the first tip: 3 NECTAR + the 3rd POLLEN, the 4th is the spare
        List<Element> garden = withClass(section(page, RemovedRoutes.GARDEN_THREE), "li", "tipline");
        assertEquals(1, garden.size());
        assertEquals("Step 2: the UP cell holds 3 NECTAR and 0 POLLEN of ours; this volley fires up to 4: 3 NECTAR x 5/3 + 3 POLLEN = 8 POLLEN-equivalents,"
                + " the 8 that tip a cell, so the HIVE tips on POLLEN 3 of the 4 and the camera stops the volley, but only about 0.85 s after the tip, so the next 1 POLLEN"
                + " is probably launched into the cell while it swings down and is spent; none stays in the robot as a spare (the spare makes the tip"
                + " reliable; it is not a POLLEN to carry on).",
                garden.get(0).getTextContent());
        // partner routes: the partner's tip, then our volley into the empty cell that came up
        List<Element> partner = withClass(section(page, "partner_rear"), "li", "tipline");
        assertEquals(2, partner.size());
        String partnerTip = partner.get(0).getTextContent();
        assertTrue(partnerTip, partnerTip.contains("partner's assumed tip at 12.0 s"));
        assertTrue(partnerTip, partnerTip.contains("the REAR cell comes up with no NECTAR"));
        assertTrue(partnerTip, partnerTip.contains("our robot needs 8 POLLEN there for the next tip (plan 8: no spare for an empty cell)"));
        assertTrue(partnerTip, partnerTip.contains("The robot sees it confirmed 0.5 s after the tip, at 12.5 s."));
        assertTrue(partner.get(1).getTextContent(), partner.get(1).getTextContent().contains("0 NECTAR and 0 POLLEN"));
        assertTrue(partner.get(1).getTextContent(), partner.get(1).getTextContent().contains("0 NECTAR x 5/3 + 4 POLLEN = 4 POLLEN-equivalents, short of the 8 that tip a cell, so no tip yet"));
        assertTrue(withClass(section(page, "red_leave_park"), "li", "tipline").get(0).getTextContent().contains("launches no POLLEN"));
        // two POLLEN do not tip the first HIVE (3 NECTAR + 2 POLLEN = 7 POLLEN-equivalents, one short)
        AutoRoute two = AutoRoute.builder("two").title("Two").description("d").startTile("C1").start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(2).build();
        String text = withClass(section(parse(RouteGallery.debugIndexHtml(Collections.singletonList(two))), "two"), "li", "tipline").get(0)
                .getTextContent();
        assertTrue(text, text.contains("3 NECTAR x 5/3 + 2 POLLEN = 7 POLLEN-equivalents, short of the 8 that tip a cell, so no tip yet (1 more POLLEN"));
    }

    @Test
    public void theTimedVolleysOfTheOldOpModesAreWorkedOutAsOnesThatCannotStop() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndRemoved()));
        String b1 = withClass(section(page, "red_b1"), "li", "tipline").get(0).getTextContent();
        assertTrue(b1, b1.contains("so the HIVE tips on POLLEN 3 of the 4; this volley is TIMED and cannot stop, so the last 1 goes into a cell that is already tipping down."));
        assertFalse(b1, b1.contains("stays in the robot"));
        // a camera-gated volley stops only after the camera has seen the tip, so the spare is probably spent
        String wall = withClass(section(page, "wall_shoot_park"), "li", "tipline").get(0).getTextContent();
        assertTrue(wall, wall.contains("the camera stops the volley, but only about 0.85 s after the tip, so the next 1 POLLEN is probably launched into the cell while it swings down"));
        assertFalse(wall, wall.contains("stays in the robot as the spare"));
    }

    @Test
    public void theSpareOfEveryRouteIsSaidInWordsAndNoSpareIsSaidLoudly() throws Exception {
        AutoRoute exact = AutoRoute.builder("exact").title("Exact").description("d").startTile("C1")
                .start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(3).build();
        AutoRoute none = AutoRoute.builder("none").title("None").description("d").startTile("C1")
                .start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(2).build();
        Document page = parse(RouteGallery.debugIndexHtml(Arrays.asList(exact, none)));
        String tight = rowValue(section(page, "exact"), "Our HIVE TIPs");
        assertTrue(tight, tight.contains("NO spare: exactly the minimum into a cell with NECTAR, which may not tip"));
        // the validator warns too (planning-margin rule)
        String findings = section(page, "exact").getTextContent();
        assertTrue(findings, findings.contains("plan a spare POLLEN for a cell that holds NECTAR"));
        assertTrue(findings, findings.contains("Plan 4 POLLEN"));
        assertEquals("0", rowValue(section(page, "none"), "Our HIVE TIPs"));
        Document catalog = parse(RouteGallery.debugIndexHtml(catalogAndRemoved()));
        assertTrue(rowValue(section(catalog, "wall_shoot_park"), "Our HIVE TIPs").contains("1 POLLEN to spare"));
    }

    @Test
    public void theEndsRowSaysWhyLeaveIsLostWhenTheRobotParksTouchingTheWall() throws Exception {
        // QA21: a robot that parks in the LOADING ZONE touching the wall keeps its PARK but loses its LEAVE
        double rear = BioBuzzConstants.Robot.REAR_EXTENT_IN;
        AutoRoute touching = AutoRoute.builder("touching").title("T").description("d").startTile("A3").start(BioBuzzConstants.Robot.FRONT_EXTENT_IN, 70.2702, 180)
                .driveLinear(rear, 106.0, 0).park(rear, 106.0, 0).build();
        AutoRoute off = AutoRoute.builder("off").title("O").description("d").startTile("A3").start(BioBuzzConstants.Robot.FRONT_EXTENT_IN, 70.2702, 180)
                .driveLinear(rear + 2.0, 106.0, 0).park(rear + 2.0, 106.0, 0).build();
        Document page = parse(RouteGallery.debugIndexHtml(Arrays.asList(touching, off)));
        String lost = rowValue(section(page, "touching"), "Ends");
        assertTrue(lost, lost.startsWith("LEAVE no (the robot ends 0.00 in from the red wall (x = 0)"));
        assertTrue(lost, lost.contains("touching any wall loses it, the one in the LOADING ZONE too: QA21"));
        assertTrue(lost, lost.contains("PARK yes"));
        assertEquals("5 = LEAVE 0 + PARK 5 + our HIVE TIP 0", rowValue(section(page, "touching"), "Our AUTO points"));
        // the same park 2 in off the wall keeps both, and says nothing about QA21
        String kept = rowValue(section(page, "off"), "Ends");
        assertTrue(kept, kept.startsWith("LEAVE yes, PARK yes"));
        assertFalse(kept, kept.contains("QA21"));
        assertEquals("8 = LEAVE 3 + PARK 5 + our HIVE TIP 0", rowValue(section(page, "off"), "Our AUTO points"));
        assertTrue(section(page, "touching").getTextContent().contains("LEAVE needs the robot off every wall at the end"));
    }

    @Test
    public void aRouteThatDependsOnATipSaysWhatItDoesWhenTheTipIsNeverConfirmed() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndPartner()));
        String text = rowValue(section(page, "partner_rear"), "If the tip is never confirmed");
        // the wait gives up at 20 s, the volley is left out, the robot stays put: no LEAVE, no PARK
        assertTrue(text, text.startsWith("the robot waits until 20.0 s, leaves 1 volley out (no camera, no shot) and carries on: it ends at "));
        assertTrue(text, text.contains("after 20.0 s with LEAVE no, PARK no: 0 points"));
        assertFalse(section(page, RemovedRoutes.GARDEN_THREE).getTextContent().contains("If the tip is never confirmed"));
        assertFalse(section(page, "red_leave_park").getTextContent().contains("If the tip is never confirmed"));
        // a safe drive off the wall after the volley keeps LEAVE and says so
        AutoRoute safe = AutoRoute.builder("safe").title("Safe").description("d").startTile("C6")
                .start(61.0, FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90).partnerTipsFirst().waitForTip(20)
                .shootUp(61.0, 130.0, 90, 4).driveConstant(61.0, 112.0, 90).build();
        String kept = rowValue(section(parse(RouteGallery.debugIndexHtml(Collections.singletonList(safe))), "safe"), "If the tip is never confirmed");
        assertTrue(kept, kept.contains("with LEAVE yes, PARK no: 3 points"));
    }

    @Test
    public void aVolleyThatWaitsForTheCameraToConfirmOurOwnTipSaysSo() throws Exception {
        // two volleys from one pose: the second goes into the cell that came up with OUR tip and waits for the camera to see it steady
        AutoRoute two = AutoRoute.builder("two").title("Two").description("d").startTile("C1").start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90)
                .shootUp(58, 30, -90, 3).shootSide(Side.REAR, 58, 30, -90, 2).build();
        Document page = parse(RouteGallery.debugIndexHtml(Collections.singletonList(two)));
        List<Element> notes = withClass(section(page, "two"), "div", "confirmnote");
        assertEquals(1, notes.size());
        // the tip lands 0.5 s after the 3rd POLLEN leaves and is confirmed 0.5 s later: the robot waits 1.0 s
        assertTrue(notes.get(0).getTextContent(), notes.get(0).getTextContent().contains("stands here for 1.0 s until its camera has seen the cell that came up with its own tip steady"));
        assertTrue(notes.get(0).getTextContent(), notes.get(0).getTextContent().contains("never because a time has passed"));
        assertEquals(0, withClass(section(parse(RouteGallery.debugIndexHtml(catalogAndPartner())), RemovedRoutes.GARDEN_THREE), "div", "confirmnote").size());
    }

    @Test
    public void everyStepIsListedWithItsNote() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(RouteCatalog.all()));
        for (AutoRoute r : RouteCatalog.all()) {
            List<Element> steps = withClass(section(page, r.id()), "li", "step");
            assertEquals(r.id(), r.size(), steps.size());
            for (int i = 0; i < steps.size(); i++) {
                assertEquals(r.step(i).kind().name(), steps.get(i).getAttribute("data-kind"));
                if (!r.step(i).note().isEmpty()) {
                    assertTrue(r.id() + " step " + (i + 1), steps.get(i).getTextContent().contains(r.step(i).note()));
                }
            }
        }
    }

    @Test
    public void findingsAreListedWithTheirSeverityAndCleanRoutesSayOk() throws Exception {
        Document page = parse(RouteGallery.debugIndexHtml(catalogAndRemoved()));
        Element b1 = section(page, "red_b1");
        List<Element> issues = withClass(b1, "li", "issue");
        // its old start y 9.2 is more than the 8.639 in to the front edge (wedge tips): the start itself is legal now
        assertEquals("4 ERRORs and 2 WARNs (one WARN is the timed volley's 4th POLLEN)", 6, issues.size());
        int errors = 0;
        for (Element i : issues) {
            errors += i.getAttribute("data-severity").equals("ERROR") ? 1 : 0;
            assertTrue(i.getTextContent(), i.getTextContent().contains("step "));
        }
        assertEquals(4, errors);
        assertTrue("one shared list when red and blue agree", b1.getTextContent().contains("Same for RED and BLUE."));
        // wall_shoot_park has no ERROR; its one finding is the WARN that the spare is probably spent
        Element demo = section(page, "wall_shoot_park");
        assertEquals(0, withClass(demo, "li", "ok").size());
        assertEquals(1, withClass(demo, "li", "issue").size());
        assertEquals("WARN", withClass(demo, "li", "issue").get(0).getAttribute("data-severity"));
        AutoRoute clean = AutoRoute.builder("clean").title("Clean").description("d").startTile("B1").start(30, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90)
                .driveConstant(30, 60, -90).build();
        Element ok = section(parse(RouteGallery.debugIndexHtml(Collections.singletonList(clean))), "clean");
        assertEquals(1, withClass(ok, "li", "ok").size());
        assertEquals(0, withClass(ok, "li", "error").size());
    }

    @Test
    public void thePageIsSelfContainedAndFollowsTheReadersColourScheme() throws Exception {
        String html = RouteGallery.debugIndexHtml(RouteCatalog.all());
        assertTrue(html.contains("@media (prefers-color-scheme: dark)"));
        assertTrue(html.contains("color-scheme: light dark"));
        assertTrue(html.contains("var(--bg)"));
        assertTrue("the page uses the same inks as the diagrams", html.contains("--red: " + AutoPlanning.Diagram.RENDER_INK_RED)
                && html.contains("--blue: " + AutoPlanning.Diagram.RENDER_INK_BLUE));
        assertFalse("no scripts", html.contains("<script"));
        assertFalse("nothing is fetched from the internet", html.contains("http://") || html.contains("https://") || html.contains("//cdn"));
        assertFalse("no @import", html.contains("@import"));
        Document page = parse(html);
        assertEquals(1, all(page, "style").size());
        assertEquals(0, all(page, "link").size());
        assertEquals("charset and viewport meta", 2, all(page, "meta").size());
        // the only images are the route diagrams, next to the page (never absolute paths)
        for (Element img : all(page, "img")) {
            assertTrue(img.getAttribute("src"), img.getAttribute("src").matches("[A-Za-z0-9_-]+_(red|blue)\\.svg"));
        }
    }

    @Test
    public void markupInATitleOrNoteCannotBreakThePage() throws Exception {
        AutoRoute odd = AutoRoute.builder("odd").title("A & B <fast> \"auto\"").description("<b>x</b> & y").startTile("C1")
                .start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).waitSeconds(1).note("1 < 2 & 3 > 2").build();
        Document page = parse(RouteGallery.debugIndexHtml(Collections.singletonList(odd)));
        Element s = section(page, "odd");
        assertEquals("Route 1: A & B <fast> \"auto\"", all(s, "h2").get(0).getTextContent());
        assertEquals("A & B <fast> \"auto\"", withClass(s, "p", "fulltitle").get(0).getTextContent());
        assertTrue(s.getTextContent().contains("<b>x</b> & y"));
        assertTrue(s.getTextContent().contains("1 < 2 & 3 > 2"));
        assertEquals(0, all(s, "b").size());
    }

    @Test
    public void aGalleryOfOneRouteAndOfNoneStillWorks() throws Exception {
        assertEquals(1, withClass(parse(RouteGallery.debugIndexHtml(Collections.singletonList(simple("one", "One")))), "section", "route").size());
        Map<String, String> none = RouteGallery.build(Collections.<AutoRoute>emptyList());
        assertEquals(Collections.singleton("index.html"), none.keySet());
        assertEquals(0, withClass(parse(none.get("index.html")), "section", "route").size());
    }

    // ---- writing the files -------------------------------------------------------------------------

    private static String read(File f) throws IOException {
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    /** Runs the command line tool on {@code dir} and returns what it printed. */
    private static String runTool(File dir) throws Exception {
        return runTool(dir.getPath());
    }

    /** Runs the command line tool with these arguments and returns what it printed. */
    private static String runTool(String... args) throws Exception {
        PrintStream old = System.out;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setOut(new PrintStream(captured, true, "UTF-8"));
        try {
            RenderRoutesMain.main(args);
        } finally {
            System.setOut(old);
        }
        return captured.toString("UTF-8");
    }

    @Test
    public void writeCreatesTheDirectoryAndTheFilesMatchBuild() throws Exception {
        File dir = new File(temp.getRoot(), "nested/out");
        List<String> written = RouteGallery.write(dir, RouteCatalog.all());
        Map<String, String> expected = RouteGallery.build(RouteCatalog.all());
        assertEquals(new ArrayList<String>(expected.keySet()), written);
        for (Map.Entry<String, String> e : expected.entrySet()) {
            assertEquals(e.getKey(), e.getValue(), read(new File(dir, e.getKey())));
        }
        assertEquals(written, RouteGallery.write(dir, RouteCatalog.all()));
    }

    @Test
    public void theCommandLineToolWritesIntoTheGivenDirectoryAndSummarisesTheRoutes() throws Exception {
        File dir = temp.newFolder("cli");
        String out = runTool(dir);
        assertTrue(out, out.contains("Wrote " + (1 + 2 * RouteCatalog.all().size()) + " files"));
        assertTrue(out, out.contains("print style"));
        for (AutoRoute r : RouteCatalog.all()) {
            assertTrue(out, out.contains(r.id()));
            assertTrue(new File(dir, svg(r, Alliance.RED)).isFile());
            assertTrue(new File(dir, svg(r, Alliance.BLUE)).isFile());
        }
        assertFalse("no catalog route is refused: " + out, out.matches("(?s).*[^0-9][1-9][0-9]* ERROR.*"));
        assertTrue(out, out.contains("1 WARN"));
        assertTrue(out, out.contains("1st tip"));
        for (String line : out.split("\\r?\\n")) {
            for (AutoRoute r : RouteCatalog.all()) {
                if (line.startsWith(r.id() + " ")) {
                    assertTrue(line, line.contains(r.firstTip().name()));
                }
            }
        }
        assertTrue(new File(dir, "index.html").isFile());
        assertFalse("nothing stale to report in a fresh folder", out.contains("Note:"));
    }

    /** Situation: the tool run with --debug and a folder. Expected: the programmer gallery is written there, the same as buildDebug. */
    @Test
    public void theCommandLineToolWritesTheProgrammerGalleryWithDebug() throws Exception {
        File dir = temp.newFolder("debug");
        String out = runTool("--debug", dir.getPath());
        assertTrue(out, out.contains("programmer SVG diagrams"));
        Map<String, String> expected = RouteGallery.buildDebug(RouteCatalog.all());
        for (Map.Entry<String, String> e : expected.entrySet()) {
            assertEquals(e.getKey(), e.getValue(), read(new File(dir, e.getKey())));
        }
        assertFalse("the default debug folder is under build/, which git ignores", RenderRoutesMain.DEBUG_DIR.startsWith("docs"));
        assertTrue(RenderRoutesMain.DEBUG_DIR.startsWith("build/"));
    }

    @Test
    public void theCommandLineToolReportsOldDiagramsOfRemovedRoutesInsteadOfDeletingThem() throws Exception {
        File dir = temp.newFolder("stale");
        File old = new File(dir, "removed_route_red.svg");
        assertTrue(old.createNewFile());
        String out = runTool(dir);
        assertTrue(out, out.contains("removed_route_red.svg belongs to no route"));
        assertTrue("left alone", old.isFile());
    }

    // ---- FLOWER collects --------------------------------------------------------------------------------

    private static AutoRoute flowerRoute() {
        return AutoRoute.builder("flower_pickup").title("FLOWER collect").startTile("B1").start(35, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90)
                .shootUp(4).intakeFlower(2.634, 47.281, 4).build();
    }

    @Test
    public void aFlowerCollectIsDescribedWithItsTimeAndDrawnWithItsArrows() throws Exception {
        List<AutoRoute> routes = Collections.singletonList(flowerRoute());
        String html = RouteGallery.debugIndexHtml(routes);
        Matcher m = Pattern.compile("FLOWER collect: 4 POLLEN in about (\\d+\\.\\d) s with the shovel").matcher(html);
        assertTrue(html, m.find());
        assertFalse("no wheel words are left", html.contains("WHEEL CANNOT REACH"));
        Map<String, String> files = RouteGallery.buildDebug(routes);
        for (String name : new String[] {"01_flower_pickup_red.svg", "01_flower_pickup_blue.svg"}) {
            String svg = files.get(name);
            assertTrue(name, svg.contains("class=\"collect\""));
            assertFalse(name + ": no wiggle is drawn", svg.contains("wiggle x"));
        }
    }

    // ---- the committed copy ------------------------------------------------------------------------

    /** The folder with the committed gallery (Gradle starts in TeamCode; the second path covers the repository root). */
    private static File committedGalleryFolder() {
        for (String candidate : new String[] {"../docs/autos", "docs/autos"}) {
            if (new File(candidate, "index.html").isFile()) {
                return new File(candidate);
            }
        }
        throw new AssertionError("docs/autos/index.html was not found from " + new File(".").getAbsolutePath()
                + ": the committed gallery is part of the repository, run tools/render-autos.sh (or .bat) and commit the result");
    }

    /** The text with CRLF turned into LF (git may check files out with CRLF on Windows; that is not a difference). */
    private static String lineFeeds(String text) {
        return text.replace("\r\n", "\n");
    }

    @Test
    public void theCommittedGalleryCoversEveryRouteOfTheCatalog() throws Exception {
        File dir = committedGalleryFolder();
        String index = read(new File(dir, "index.html"));
        for (AutoRoute r : RouteCatalog.all()) {
            for (String name : new String[] {svg(r, Alliance.RED), svg(r, Alliance.BLUE)}) {
                assertTrue("docs/autos/" + name + " is missing: run tools/render-autos.sh (or .bat) and commit the result",
                        new File(dir, name).isFile());
                assertTrue("docs/autos/index.html does not show " + name + ": run tools/render-autos.sh (or .bat) and commit the result",
                        index.contains("src=\"" + name + "\""));
            }
        }
    }

    /**
     * Situation: the page and diagrams the CURRENT code draws for the whole catalog, compared with the committed copy in docs/autos.
     * Expected: every file is identical (line ends aside), no extra file. If it fails: run tools/render-autos.sh and commit docs/autos.
     */
    @Test
    public void theCommittedGalleryIsExactlyWhatTheCurrentCodeDraws() throws Exception {
        File dir = committedGalleryFolder();
        Map<String, String> fresh = RouteGallery.build(RouteCatalog.all());
        List<String> problems = new ArrayList<String>();
        for (Map.Entry<String, String> e : fresh.entrySet()) {
            File committed = new File(dir, e.getKey());
            if (!committed.isFile()) {
                problems.add(e.getKey() + " is missing");
                continue;
            }
            String why = firstDifference(lineFeeds(read(committed)), lineFeeds(e.getValue()));
            if (why != null) {
                problems.add(e.getKey() + " is out of date: " + why);
            }
        }
        File[] files = dir.listFiles();
        for (File f : files == null ? new File[0] : files) {
            if ((f.getName().endsWith("_red.svg") || f.getName().endsWith("_blue.svg")) && !fresh.containsKey(f.getName())) {
                problems.add(f.getName() + " belongs to no route of the catalog any more (delete it)");
            }
        }
        assertTrue("docs/autos is not what the code draws now; run tools/render-autos.sh (or .bat) and commit docs/autos:\n  "
                + String.join("\n  ", problems), problems.isEmpty());
    }

    @Test
    public void theGalleryComparisonSeesAChangedWordAndIgnoresLineEnds() {
        String page = RouteGallery.debugIndexHtml(RouteCatalog.all());
        assertNull("the same text is not different", firstDifference(page, page));
        assertNull("CRLF is not a difference", firstDifference(lineFeeds(page.replace("\n", "\r\n")), page));
        String old = page.replace("HIVE TIP", "HIVE tip");
        String why = firstDifference(old, page);
        assertNotNull("a changed word is reported", why);
        assertTrue(why, why.contains("line "));
    }

    /** Null if the texts are equal, else a sentence naming the first line that differs (each version cut to 160 characters). */
    private static String firstDifference(String committed, String fresh) {
        if (committed.equals(fresh)) {
            return null;
        }
        String[] a = committed.split("\n", -1);
        String[] b = fresh.split("\n", -1);
        for (int i = 0; i < Math.max(a.length, b.length); i++) {
            String x = i < a.length ? a[i] : "(no such line)";
            String y = i < b.length ? b[i] : "(no such line)";
            if (!x.equals(y)) {
                return "first difference at line " + (i + 1) + ": committed [" + cut(x) + "] but now [" + cut(y) + "]";
            }
        }
        return "the texts differ";
    }

    private static String cut(String line) {
        return line.length() <= 160 ? line : line.substring(0, 160) + "...";
    }
}
