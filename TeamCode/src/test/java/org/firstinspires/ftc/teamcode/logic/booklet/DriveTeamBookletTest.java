package org.firstinspires.ftc.teamcode.logic.booklet;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.BeforeClass;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Binding;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.OpMode;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Phase;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;
import org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * The printed drive team booklet ({@link DriveTeamBooklet}): every page in the planned order with its title and number, all 32
 * routes in menu order, no rule codes or validator words, controller callouts equal to the controller table, working doc links,
 * and the committed docs/booklet copy equal to what the code makes now.
 */
public class DriveTeamBookletTest {
    private static DriveTeamBooklet.Sources sources;
    private static List<DriveTeamBooklet.Page> pages;
    private static String html;

    @BeforeClass
    public static void build() throws IOException {
        sources = new DriveTeamBooklet.Sources(read("README.md"), read("docs/AUTOS.md"), read("docs/CONTROLS.md"));
        pages = DriveTeamBooklet.pages(sources, new TimingModel());
        html = DriveTeamBooklet.html(pages);
    }

    private static String read(String relativeToRepoRoot) throws IOException {
        return ControllerBindingsTest.read(relativeToRepoRoot);
    }

    /** The text a reader sees: no script, no style, no tags, entities turned back. */
    private static String visibleText(String page) {
        String t = page.replaceAll("(?s)<script>.*?</script>", " ").replaceAll("(?s)<style>.*?</style>", " ");
        t = t.replaceAll("(?s)<[^>]+>", " ");
        t = t.replace("&lt;", "<").replace("&gt;", ">").replace("&quot;", "\"").replace("&#39;", "'").replace("&nbsp;", " ").replace("&amp;", "&");
        return t.replaceAll("\\s+", " ");
    }

    // ------------------------------------------------------------------------------------------------ pages

    /** Situation: the whole booklet. Expected: the pages of the plan, in its order (cover ... match log), numbered 1, 2, 3, ... */
    @Test
    public void thePagesComeInThePlannedOrder() {
        List<String> expected = new ArrayList<String>(Arrays.asList("cover", "checklist-match", "controller-biobuzz-1", "choose-guide",
                "route-index", "partner", "partner-water-bears", "partner-m-and-ms", "partner-m2", "route-key"));
        for (int n = 1; n <= RouteCatalog.all().size(); n++) {
            expected.add("route-" + n);
        }
        expected.addAll(Arrays.asList("driver-station", "troubleshooting", "light"));
        List<String> ids = new ArrayList<String>();
        for (DriveTeamBooklet.Page p : pages) {
            ids.add(p.id);
        }
        assertEquals(expected, ids);
        for (int i = 0; i < pages.size(); i++) {
            assertEquals(pages.get(i).id, i + 1, pages.get(i).number);
        }
    }

    /**
     * Situation: each printed page. Expected: a title at the top, the branded footer with the page number, in the HTML in page order;
     * no build footer (commit, date) anywhere.
     */
    @Test
    public void everyPageHasItsTitleAndNumber() {
        int last = -1;
        for (DriveTeamBooklet.Page p : pages) {
            assertFalse(p.id + " has a title", p.title.trim().isEmpty());
            int at = html.indexOf("\" id=\"" + p.id + "\" data-page=\"");
            assertTrue(p.id + " is in the HTML after the page before it", at > last);
            int end = html.indexOf("</section>", at);
            String section = html.substring(at, end);
            // the cover prints "Drive Team Booklet" big; every other page has its title at the top
            assertTrue(p.id + " prints its title", p.id.equals("cover") ? section.contains("<p class=\"cover-title\">Drive Team Booklet</p>")
                    : Pattern.compile("<h1[^>]*>" + Pattern.quote(DriveTeamBooklet.esc(p.title)) + "</h1>").matcher(section).find());
            if (!p.id.equals("cover")) {
                assertTrue(p.id + " prints the footer and its page number", section.contains(
                        DriveTeamBooklet.esc(DriveTeamBooklet.FOOTER) + "</span><span class=\"pg\">" + p.number + "</span>"));
                assertTrue(p.id + " has a kicker", !p.kicker.isEmpty() && section.contains("<span class=\"kicker\">"));
                assertTrue(p.id + ": \"" + p.title + "\" fits on one line at the title size", DriveTeamBooklet.titleFits(p));
            }
            last = at;
        }
        String text = visibleText(html).toLowerCase(Locale.ROOT);
        assertFalse("no build footer", text.contains("built from") || html.contains("built-from-commit") || text.contains("not yet committed"));
    }

    /**
     * Situation: the booklet HTML (its own look: Roboto, ink, gray, one blue accent). Expected: only Roboto; outside the field
     * drawings only the booklet colors and the step colors of the route pictures; the team is "Mercy Bears 38063" (BIOBUZZ is the
     * game), never "Team 38063 BIOBUZZ"; the game line; nothing left of the old presentation template.
     */
    @Test
    public void theBookletFollowsItsStyle() {
        assertFalse(html.contains("Team 38063 BIOBUZZ"));
        assertFalse(visibleText(html).contains("Team 38063 BIOBUZZ"));
        assertTrue(html.contains("Mercy Bears 38063"));
        assertTrue(html.contains("BIOBUZZ presented by RTX"));
        assertTrue(html.contains("<i>FIRST</i> Tech Challenge"));
        assertFalse("no hexagons of the old template", html.contains("class=\"hexes\""));
        for (String f : new String[] {"Regular", "Bold", "Italic", "BoldItalic"}) {
            assertTrue("loads Roboto " + f, html.contains("url('fonts/Roboto-" + f + ".ttf')"));
            assertTrue("the font file is in the repository", exists("docs/booklet/fonts/Roboto-" + f + ".ttf"));
        }
        // every font-family names Roboto first (the CSS and the controller drawings)
        Matcher fam = Pattern.compile("font-family(?:=\"|:\\s*)'?([A-Za-z ]+)").matcher(html);
        int families = 0;
        while (fam.find()) {
            families++;
            assertEquals("only Roboto: " + fam.group(), "Roboto", fam.group(1).trim());
        }
        assertTrue(families > 0);
        for (String other : new String[] {"Helvetica,", "Consolas", "monospace", "Courier"}) {
            String noFallback = html.replace("Roboto, Helvetica, Arial, sans-serif", "Roboto");
            assertFalse("only Roboto: found " + other, noFallback.contains(other));
        }
        // colors outside the route field drawings and their legends (those keep the game's RED, BLUE, FLOWER and POLLEN colors)
        String chrome = html.replaceAll("(?s)<div class=\"pair\">.*?</div>\n<(p|ol) class", "<$1 class")
                .replaceAll("(?s)<div class=\"legend[^\"]*\">.*?</div>", "")
                .replace(org.firstinspires.ftc.teamcode.config.AutoPlanning.Diagram.RENDER_INK_RED, "")
                .replace(org.firstinspires.ftc.teamcode.config.AutoPlanning.Diagram.RENDER_INK_BLUE, "")
                .replace("#8a8a8a", "").replace("#d00", "");     // screen-only page background and overflow mark, never printed
        Set<String> palette = new HashSet<String>(java.util.Arrays.asList(DriveTeamBooklet.INK, DriveTeamBooklet.MUTED, DriveTeamBooklet.LINE,
                DriveTeamBooklet.SURFACE, DriveTeamBooklet.ACCENT, DriveTeamBooklet.ACCENT_TINT, DriveTeamBooklet.ACCENT_DEEP, DriveTeamBooklet.NEVER,
                "#D1D5DB", "#FFFFFF", "#000000"));
        // the step numbers are filled in their step's color, the same as on the route picture
        for (org.firstinspires.ftc.teamcode.logic.routes.StepKind k : org.firstinspires.ftc.teamcode.logic.routes.StepKind.values()) {
            palette.add(RouteSvgRenderer.kindColor(k, false).toUpperCase(Locale.ROOT));
            palette.add(RouteSvgRenderer.kindColor(k, true).toUpperCase(Locale.ROOT));
        }
        Matcher c = Pattern.compile("#[0-9a-fA-F]{6}\\b|#[0-9a-fA-F]{3}\\b").matcher(chrome);
        Set<String> bad = new HashSet<String>();
        while (c.find()) {
            String col = c.group().toUpperCase(Locale.ROOT);
            if (col.length() == 4) {
                col = "#" + col.charAt(1) + col.charAt(1) + col.charAt(2) + col.charAt(2) + col.charAt(3) + col.charAt(3);
            }
            if (!palette.contains(col)) {
                bad.add(col);
            }
        }
        assertTrue("colors outside the palette: " + bad, bad.isEmpty());
    }

    /** Situation: every text size in the booklet's CSS. Expected: nothing prints smaller than 9 pt (easy to read at the field). */
    @Test
    public void noPrintedTextIsSmallerThan9pt() {
        Matcher m = Pattern.compile("font-size:\\s*([0-9.]+)pt").matcher(html);
        int sizes = 0;
        while (m.find()) {
            sizes++;
            assertTrue("text at " + m.group(1) + " pt is too small to read", Double.parseDouble(m.group(1)) >= 9.0);
        }
        assertTrue(sizes > 0);
    }

    /** Situation: the route pages. Expected: all 7, in menu order, each titled with its menu number and Driver Station name. */
    @Test
    public void allRoutesArePrintedInMenuOrder() {
        List<AutoRoute> routes = RouteCatalog.all();
        assertEquals("the 9-route menu (2026-12-16)", 9, routes.size());
        int first = -1;
        for (int i = 0; i < pages.size(); i++) {
            if (pages.get(i).id.equals("route-1")) {
                first = i;
            }
        }
        assertTrue(first > 0);
        for (int k = 0; k < routes.size(); k++) {
            AutoRoute r = routes.get(k);
            DriveTeamBooklet.Page p = pages.get(first + k);
            int n = RouteCatalog.menuNumber(r.id());
            assertEquals(k + 1, n);
            assertEquals("route-" + n, p.id);
            assertEquals("the number leads the title", n + " \u00b7 " + RouteStepList.printName(RouteMenuNames.of(r)), p.title);
            String section = section(p);
            assertTrue(p.id + " shows RED", section.contains("RED alliance <span>(start tile"));
            assertTrue(p.id + " shows BLUE", section.contains("BLUE alliance <span>(start tile"));
            assertEquals("the chip names the route", "Route " + n, p.kicker);
            assertTrue(p.id + " has two field pictures", count(section, "<svg") >= 2);
        }
    }

    /** Situation: every step of every route page. Expected: one line each (a wrapped step pushed the last row off page 18). */
    @Test
    public void everyRouteStepFitsOnOneLine() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (RouteStepList.Line l : RouteStepList.forBoth(r, new TimingModel()).lines()) {
                assertTrue(r.id() + " step " + l.number + ": " + l.text + " " + DriveTeamBooklet.stepTime(l), DriveTeamBooklet.stepFits(l));
            }
        }
    }

    /** Situation: the route index. Expected: one row per route with the page that route is printed on. */
    @Test
    public void theRouteIndexPointsAtTheRightPages() {
        String index = visibleText(section(page("route-index")));
        for (AutoRoute r : RouteCatalog.all()) {
            int n = RouteCatalog.menuNumber(r.id());
            // printed as on every other page: "M²", not the Driver Station's "M^2"
            String name = RouteStepList.printName(RouteMenuNames.of(r));
            assertTrue(r.id(), index.contains(" " + n + " " + name + " "));
            assertTrue(r.id() + " page", index.matches(".* " + n + " " + Pattern.quote(name) + " .*? " + page("route-" + n).number + " .*"));
        }
    }

    /** Situation: every word on every page. Expected: no rule codes, no validator findings, no route ids, no code settings of the buttons. */
    @Test
    public void noRuleCodesValidatorTextOrInternalIds() {
        String text = visibleText(html);
        Matcher rule = Pattern.compile("\\b[GR]\\d{3}\\b").matcher(text);
        assertFalse("rule code " + (rule.find() ? rule.group() : ""), rule.find(0));
        for (String bad : new String[] {"Validator", "validator", "WARN:", "WARNING:", "Issue", "TODO", "null", "NaN", "Controls.",
                "BioBuzzConstants", "AutoAimSettings"}) {
            assertFalse("the booklet prints '" + bad + "'", text.contains(bad));
        }
        for (AutoRoute r : RouteCatalog.all()) {
            assertFalse("the booklet prints the route id " + r.id(), text.contains(r.id()));
            for (Alliance a : Alliance.values()) {
                for (Issue i : RouteValidator.check(r.forAlliance(a))) {
                    assertFalse("the booklet prints a validator finding: " + i.message, i.message.length() > 12 && text.contains(i.message));
                }
            }
        }
    }

    /**
     * Situation: the whole booklet HTML, after the tip rule changed (a robot may be under a tipping HIVE; only where the POLLEN land
     * matters, for 1 s) and M^2 was re-planned. Expected: no "NaN" anywhere (not even in a hidden part), and none of the removed
     * rules' words.
     */
    @Test
    public void noNaNAndNoWordsOfRemovedTipRules() {
        assertFalse("the booklet HTML has a NaN in it", html.contains("NaN"));
        assertFalse("the booklet HTML has an Infinity in it", html.contains("Infinity"));
        String text = visibleText(html).toLowerCase(Locale.ROOT);
        for (String stale : new String[] {"out from under", "under the hive until", "drives under the hive", "is under the hive",
                "spill clear", "spill-clear", "can still tip", "3 s after the tip", "3.5 s after", "on the seam"}) {
            assertFalse("the booklet still says '" + stale + "'", text.contains(stale));
        }
        for (String id : new String[] {"partner", "partner-water-bears", "partner-m-and-ms", "partner-m2"}) {
            String partner = visibleText(page(id).body).toLowerCase(Locale.ROOT);
            assertFalse(id + " talks about being under the HIVE", partner.contains("under the hive"));
            assertFalse(id + " says the robot crosses the whole field", partner.contains("across the field"));
        }
    }

    /**
     * Situation: the Route 35 M^2 page for TEAM M. Expected: every time on it comes from the route as built, the same numbers the route's
     * own TELL TEAM M text gives: tip-by, be fully in your spot by, the hold-until and crossing time, the time our robot is beside Team M's
     * way into its spot (on plan and after a give-up, and until when), and the 8th-POLLEN time.
     */
    @Test
    public void theM2PageQuotesTheRouteTimes() {
        String m2 = visibleText(page("partner-m2").body);
        org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.Facts f =
                org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.facts(org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.M2);
        String tell = RouteCatalog.byId(org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.M2).description();
        double[] quoted = {f.latestTipToTellSec, f.partnerInSpotBySec, f.holdUntilSec, f.approachFromSec, f.approachFromAfterGiveUpSec,
                f.approachUntilSec, f.outOfRearSpillSec, f.giveUpSec};
        String[] what = {"tip by", "fully in its spot by", "hold until", "beside its way in from", "beside its way in after a give-up from",
                "beside its way in until", "no 8th POLLEN before", "give-up"};
        for (int i = 0; i < quoted.length; i++) {
            assertFalse(what[i] + " is a number", Double.isNaN(quoted[i]) || Double.isInfinite(quoted[i]));
            assertTrue("the M^2 page quotes " + what[i] + " " + quoted[i] + " s", m2.contains(DriveTeamBooklet.sec(quoted[i]) + " s"));
            assertTrue("the route's own text quotes " + what[i] + " " + quoted[i] + " s",
                    tell.contains(String.format(Locale.ROOT, "%.1f s", quoted[i])));
        }
        assertEquals(org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.M2_HOLD_UNTIL_SEC, f.holdUntilSec, 1e-9);
        assertEquals(org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.TEAM_M_AT_REAR_FLOWER_SEC, f.partnerInSpotBySec, 1e-9);
        assertTrue("the approach window starts before it ends", f.approachFromAfterGiveUpSec <= f.approachFromSec && f.approachFromSec < f.approachUntilSec);
        assertTrue("TEAM M is told to be fully in its spot", m2.contains("fully in your spot"));
        assertTrue("TEAM M is told to come in from our alliance wall's side", m2.contains("from our alliance wall's side"));
        if (Double.isNaN(f.noLateTipUntilSec)) {
            assertTrue("a late tip is safe: the page says so", m2.contains("A later tip is safe for our robot"));
            assertFalse(m2.contains("do not tip until"));
        }
    }

    /**
     * Situation: the Route 8 M&Ms page for MERCY MECHS (team 18233). Expected: every time on it comes from the route as built: tip-by,
     * our give-up, parked-by, when our robot may cross their way in, and when it crosses it on plan (the slide into the zone).
     */
    @Test
    public void theMAndMsPageQuotesTheRouteTimes() {
        String mm = visibleText(page("partner-m-and-ms").body);
        org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.Facts f =
                org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.facts(org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.M_AND_MS);
        double[] quoted = {f.latestTipToTellSec, f.giveUpSec, f.partnerParkedBySec, f.inPartnerCrossingSec, f.intoZoneSec};
        String[] what = {"tip by", "give-up", "parked by", "may cross from", "crosses on plan"};
        for (int i = 0; i < quoted.length; i++) {
            assertFalse(what[i] + " is a number", Double.isNaN(quoted[i]) || Double.isInfinite(quoted[i]));
            assertTrue("the M&Ms page quotes " + what[i] + " " + quoted[i] + " s", mm.contains(DriveTeamBooklet.sec(quoted[i]) + " s"));
        }
        assertTrue("parked before our robot may cross their way in", f.partnerParkedBySec <= f.inPartnerCrossingSec);
        assertTrue("the page names the team", mm.contains("MERCY MECHS"));
    }

    // ------------------------------------------------------------------------------------------------ controllers

    /** Situation: each controller drawing. Expected: one callout per table row of that OpMode and gamepad, no more, no less. */
    @Test
    public void controllerCalloutsEqualTheTable() {
        for (OpMode m : OpMode.values()) {
            for (int pad = 1; pad <= 2; pad++) {
                List<Binding> rows = ControllerBindings.forPad(m, pad);
                List<String> expected = new ArrayList<String>();
                for (Binding b : rows) {
                    expected.add(ControllerSvg.key(b));
                }
                List<String> drawn = new ArrayList<String>(ControllerSvg.calloutKeys(rows));
                Collections.sort(expected);
                Collections.sort(drawn);
                assertEquals(m + " gamepad " + pad, expected, drawn);
                String svg = ControllerSvg.draw(m, pad, null);
                for (Binding b : rows) {
                    String head = b.control.shortName + " (" + (b.phase == Phase.INIT ? "INIT, " : "") + b.mode.word + "):";
                    assertTrue(m + " gamepad " + pad + " draws " + head, svg.contains(DriveTeamBooklet.esc(head)));
                }
            }
        }
    }

    /** Situation: the controller pages of the booklet. Expected: each shows its drawing with every callout of its table. */
    @Test
    public void controllerPagesShowTheirDrawings() {
        // only the BioBuzzRobot driver pad is printed (2026-12-16: gamepad 2 and the Manual TeleOp pages were dropped)
        String[][] list = {{"controller-biobuzz-1", "BIOBUZZ_ROBOT", "1"}};
        for (String[] c : list) {
            String section = section(page(c[0]));
            for (Binding b : ControllerBindings.forPad(OpMode.valueOf(c[1]), Integer.parseInt(c[2]))) {
                String head = b.control.shortName + " (" + (b.phase == Phase.INIT ? "INIT, " : "") + b.mode.word + "):";
                assertTrue(c[0] + " shows " + head, section.contains(DriveTeamBooklet.esc(head)));
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ docs

    /** Situation: relative links in README.md, docs/AUTOS.md and docs/CONTROLS.md. Expected: each file exists, each #anchor is a heading. */
    @Test
    public void docLinksResolve() throws IOException {
        Pattern link = Pattern.compile("\\]\\(([^)\\s]*)\\)");
        List<String> broken = new ArrayList<String>();
        for (String doc : new String[] {"README.md", "docs/AUTOS.md", "docs/CONTROLS.md"}) {
            String text = read(doc).replaceAll("(?s)```.*?```", "");
            String dir = doc.contains("/") ? doc.substring(0, doc.lastIndexOf('/') + 1) : "";
            Set<String> anchors = anchors(text);
            Matcher m = link.matcher(text);
            while (m.find()) {
                String target = m.group(1);
                if (target.matches("(?i)(https?|mailto):.*") || target.isEmpty()) {
                    continue;
                }
                int hash = target.indexOf('#');
                String file = hash < 0 ? target : target.substring(0, hash);
                String anchor = hash < 0 ? "" : target.substring(hash + 1);
                if (file.isEmpty()) {
                    if (!anchors.contains(anchor)) {
                        broken.add(doc + ": #" + anchor);
                    }
                } else if (!exists(normalize(dir + file))) {
                    broken.add(doc + ": " + target);
                }
            }
        }
        assertTrue("broken links: " + broken, broken.isEmpty());
    }

    /** Situation: README.md. Expected: it links the booklet PDF, the HTML and the script that makes them. */
    @Test
    public void theReadmeSaysHowToPrintTheBooklet() throws IOException {
        String readme = read("README.md");
        assertTrue(readme.contains("## Print the drive team booklet"));
        assertTrue(readme.contains("(docs/booklet/BIOBUZZ-drive-team-booklet.pdf)"));
        assertTrue(readme.contains("(docs/booklet/booklet.html)"));
        assertTrue(readme.contains("tools/render-booklet.sh"));
        assertTrue("the script is in the repository", exists("tools/render-booklet.sh"));
    }

    /**
     * Situation: the committed docs/booklet/booklet.html and controller drawings, compared with what the code makes now.
     * Expected: identical. If it fails: run tools/render-booklet.sh and commit docs/booklet.
     */
    @Test
    public void theCommittedBookletIsWhatTheCodeMakes() throws IOException {
        String committed = read("docs/booklet/" + BookletMain.HTML_FILE);
        assertTrue("docs/booklet/booklet.html is out of date: run tools/render-booklet.sh and commit docs/booklet",
                DriveTeamBooklet.html(pages).equals(committed));
        for (String[] f : BookletMain.controllerFiles()) {
            OpMode m = OpMode.valueOf(f[1]);
            int pad = Integer.parseInt(f[2]);
            String role = Character.toUpperCase(m.role.charAt(0)) + m.role.substring(1);
            String fresh = ControllerSvg.draw(m, pad, m.driverStationName + " (" + role + "): Gamepad " + pad);
            assertTrue("docs/booklet/" + f[0] + " is out of date: run tools/render-booklet.sh", fresh.equals(read("docs/booklet/" + f[0])));
        }
        assertTrue("the PDF is committed next to the HTML", exists("docs/booklet/BIOBUZZ-drive-team-booklet.pdf"));
    }

    /** Situation: building twice. Expected: the same text (no clock, no random order). */
    @Test
    public void buildingTwiceGivesTheSameBooklet() {
        assertEquals(html, DriveTeamBooklet.html(DriveTeamBooklet.pages(sources, new TimingModel())));
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private static DriveTeamBooklet.Page page(String id) {
        for (DriveTeamBooklet.Page p : pages) {
            if (p.id.equals(id)) {
                return p;
            }
        }
        throw new AssertionError("no page " + id);
    }

    private static String section(DriveTeamBooklet.Page p) {
        int at = html.indexOf("\" id=\"" + p.id + "\" data-page=\"");   // the class may also say "two-line"
        return html.substring(at, html.indexOf("</section>", at));
    }

    /**
     * Situation: the partner page and the step lists (2026-12-16: the HIDE routes are gone; this test checked the HIDE routes that
     * cross our LOADING ZONE). Expected: every route's step list ends in PARK, so there is no HIDE route left to name, and the page makes
     * no promise that a route never drives into the zone.
     */
    @Test
    public void thePartnerPageNamesEveryHideRouteThatCrossesTheZone() {
        String partner = null;
        for (DriveTeamBooklet.Page p : pages) {
            if (p.id.equals("partner")) {
                partner = visibleText(p.body);
            }
        }
        for (AutoRoute r : RouteCatalog.all()) {
            assertEquals(r.id(), "PARK", RouteStepList.forBoth(r, new TimingModel()).ending());
        }
        assertFalse("no promise that HIDE never drives into the zone", partner.contains("never drive into the zone"));
    }

    /** Situation: the route time on paper and on the Auto Route Picker. Expected: the same whole seconds (rounded, 19.4 -> 19, 19.5 -> 20). */
    @Test
    public void routeTimesRoundTheSameWayAsTheDriverStation() {
        assertEquals(19L, RouteStepList.aboutSeconds(19.4));
        assertEquals(20L, RouteStepList.aboutSeconds(19.5));
        for (AutoRoute r : RouteCatalog.all()) {
            RouteStepList s = RouteStepList.forBoth(r, new TimingModel());
            assertEquals(r.id(), "about " + Math.round(s.seconds()) + " s of 30 s", s.timeText());
        }
    }

    private static int count(String s, String part) {
        int n = 0;
        for (int i = s.indexOf(part); i >= 0; i = s.indexOf(part, i + 1)) {
            n++;
        }
        return n;
    }

    /** GitHub heading anchors of a Markdown text. */
    private static Set<String> anchors(String text) {
        Set<String> out = new HashSet<String>();
        for (String line : text.split("\n")) {
            if (line.startsWith("#")) {
                String h = line.replaceFirst("^#+\\s*", "").trim().toLowerCase(Locale.ROOT);
                out.add(h.replaceAll("[^a-z0-9 _-]", "").replace(' ', '-'));
            }
        }
        return out;
    }

    private static String normalize(String path) {
        List<String> parts = new ArrayList<String>();
        for (String p : path.split("/")) {
            if (p.equals("..")) {
                if (!parts.isEmpty()) {
                    parts.remove(parts.size() - 1);
                }
            } else if (!p.isEmpty() && !p.equals(".")) {
                parts.add(p);
            }
        }
        StringBuilder b = new StringBuilder();
        for (String p : parts) {
            b.append(b.length() == 0 ? "" : "/").append(p);
        }
        return b.toString();
    }

    private static boolean exists(String relativeToRepoRoot) {
        return new File("../" + relativeToRepoRoot).exists() || new File(relativeToRepoRoot).exists();
    }
}
