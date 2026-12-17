package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.esc;
import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FirstTip;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.StartPlacement;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.routes.TipModel;

/**
 * Builds the route gallery: an {@code index.html} plus {@code NN_<id>_red.svg} and {@code NN_<id>_blue.svg} per route (NN = the
 * Driver Station menu number, 01, 02, ..., so the files sort in menu order). Self-contained page.
 * Output depends only on the routes and {@link BioBuzzConstants} (no dates), so a test can spot an old copy. See {@link RenderRoutesMain}.
 */
public final class RouteGallery {
    /** The page that lists everything. */
    public static final String INDEX_FILE = "index.html";

    private RouteGallery() {
    }

    /**
     * The SVG file name of a route for an alliance: its menu number (1 = the first route of the list) zero-padded to two digits,
     * its id and the alliance, e.g. {@code 05_self_garden3_no_park_blue.svg}.
     */
    public static String svgFileName(int menuNumber, AutoRoute route, Alliance alliance) {
        return String.format(Locale.ROOT, "%02d_%s_%s.svg", menuNumber, route.id(), alliance.name().toLowerCase(Locale.ROOT));
    }

    /** Every gallery file by file name, {@code index.html} first, in the print style. Route ids become file names: letters, digits, '_' and '-', unique. */
    public static Map<String, String> build(List<AutoRoute> routes) {
        return build(routes, new TimingModel());
    }

    /** As {@link #build(List)} for a robot with other timing and wiggle numbers: all times and diagrams use them. */
    public static Map<String, String> build(List<AutoRoute> routes, TimingModel timing) {
        List<Entry> entries = entries(routes, timing, false);
        Map<String, String> files = new LinkedHashMap<String, String>();
        files.put(INDEX_FILE, contactSheet(entries));
        for (Entry e : entries) {
            files.put(svgFileName(e.number, e.route, Alliance.RED), RouteSvgRenderer.render(e.route, Alliance.RED, timing, e.number));
            files.put(svgFileName(e.number, e.route, Alliance.BLUE), RouteSvgRenderer.render(e.route, Alliance.BLUE, timing, e.number));
        }
        return files;
    }

    /**
     * The programmer gallery: the long page with every number, the tip arithmetic and the validator findings, and diagrams with findings,
     * rule codes and legal start strips. Never printed or committed: {@code RenderRoutesMain --debug} writes it under build/.
     */
    public static Map<String, String> buildDebug(List<AutoRoute> routes, TimingModel timing) {
        List<Entry> entries = entries(routes, timing, true);
        boolean bands = AutoPlanning.Diagram.RENDER_GALLERY_SHOWS_START_BANDS;
        Map<String, String> files = new LinkedHashMap<String, String>();
        files.put(INDEX_FILE, page(entries));
        for (Entry e : entries) {
            files.put(svgFileName(e.number, e.route, Alliance.RED), RouteSvgRenderer.renderDebug(e.route, Alliance.RED, e.redIssues, timing, bands, e.number));
            files.put(svgFileName(e.number, e.route, Alliance.BLUE), RouteSvgRenderer.renderDebug(e.route, Alliance.BLUE, e.blueIssues, timing, bands, e.number));
        }
        return files;
    }

    /** As {@link #buildDebug(List, TimingModel)} with the default timing. */
    public static Map<String, String> buildDebug(List<AutoRoute> routes) {
        return buildDebug(routes, new TimingModel());
    }

    private static List<Entry> entries(List<AutoRoute> routes, TimingModel timing, boolean validate) {
        Set<String> seen = new HashSet<String>();
        List<Entry> entries = new ArrayList<Entry>();
        for (AutoRoute route : routes) {
            if (!route.id().matches("[A-Za-z0-9_-]+")) {
                throw new IllegalArgumentException("route id '" + route.id() + "' cannot be a file name: use only letters, digits, '_' and '-'");
            }
            if (!seen.add(route.id())) {
                throw new IllegalArgumentException("two routes share the id '" + route.id() + "'");
            }
            entries.add(new Entry(route, entries.size() + 1, timing, validate));
        }
        return entries;
    }

    /** The printable index page (contact sheet) alone, for tests and previews. */
    public static String indexHtml(List<AutoRoute> routes) {
        return indexHtml(routes, new TimingModel());
    }

    /** As {@link #indexHtml(List)} for a robot with other timing and wiggle numbers. */
    public static String indexHtml(List<AutoRoute> routes, TimingModel timing) {
        List<Entry> entries = new ArrayList<Entry>();
        for (AutoRoute route : routes) {
            entries.add(new Entry(route, entries.size() + 1, timing, false));
        }
        return contactSheet(entries);
    }

    /** The programmer page alone (every number, tip arithmetic, validator findings). */
    public static String debugIndexHtml(List<AutoRoute> routes) {
        return debugIndexHtml(routes, new TimingModel());
    }

    /** As {@link #debugIndexHtml(List)} for a robot with other timing numbers. */
    public static String debugIndexHtml(List<AutoRoute> routes, TimingModel timing) {
        List<Entry> entries = new ArrayList<Entry>();
        for (AutoRoute route : routes) {
            entries.add(new Entry(route, entries.size() + 1, timing, true));
        }
        return page(entries);
    }

    /** Writes the print gallery into {@code dir} (created if needed) and returns the file names written. Old files of removed routes stay. */
    public static List<String> write(File dir, List<AutoRoute> routes) throws IOException {
        return writeFiles(dir, build(routes));
    }

    /** Writes the programmer gallery ({@link #buildDebug}) into {@code dir}. */
    public static List<String> writeDebug(File dir, List<AutoRoute> routes) throws IOException {
        return writeFiles(dir, buildDebug(routes));
    }

    private static List<String> writeFiles(File dir, Map<String, String> files) throws IOException {
        if (!dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("cannot create the output directory " + dir.getAbsolutePath());
        }
        List<String> written = new ArrayList<String>();
        for (Map.Entry<String, String> f : files.entrySet()) {
            try (OutputStream out = new FileOutputStream(new File(dir, f.getKey()))) {
                out.write(f.getValue().getBytes(StandardCharsets.UTF_8));      // the text is plain ASCII, see SvgWriter.esc
            }
            written.add(f.getKey());
        }
        return written;
    }

    /** A route with everything the page says about it, worked out once. */
    private static final class Entry {
        final AutoRoute route;
        /** The menu number: 1 for the first route of the list. */
        final int number;
        final AutoRoute red;
        final AutoRoute blue;
        final RouteAnalysis analysis;
        final List<Issue> redIssues;
        final List<Issue> blueIssues;

        /** The words of the print pages. */
        final RouteStepList steps;

        Entry(AutoRoute route, int number, TimingModel timing, boolean validate) {
            this.route = route;
            this.number = number;
            this.red = route.forAlliance(Alliance.RED);
            this.blue = route.forAlliance(Alliance.BLUE);
            this.analysis = RouteAnalysis.of(red, new FieldModel(), timing);
            this.steps = RouteStepList.of(analysis, number);
            if (validate) {
                RouteValidator validator = new RouteValidator(new FieldModel(), timing);
                this.redIssues = validator.validate(red);
                this.blueIssues = validator.validate(blue);
            } else {
                this.redIssues = new ArrayList<Issue>();
                this.blueIssues = new ArrayList<Issue>();
            }
        }

        int count(List<Issue> issues, Issue.Severity severity) {
            int n = 0;
            for (Issue i : issues) {
                if (i.severity == severity) {
                    n++;
                }
            }
            return n;
        }

        boolean sameFindings() {
            if (redIssues.size() != blueIssues.size()) {
                return false;
            }
            for (int i = 0; i < redIssues.size(); i++) {
                Issue a = redIssues.get(i);
                Issue b = blueIssues.get(i);
                if (a.severity != b.severity || a.rule != b.rule || a.stepIndex != b.stepIndex) {
                    return false;
                }
            }
            return true;
        }
    }

    private static final String CSS =
            ":root { color-scheme: light dark; --bg: #f6f5f1; --fg: #1d1d1b; --muted: #5d5d57; --card: #ffffff; --border: #d6d3c8;"
            + " --link: #0b57d0; --red: " + AutoPlanning.Diagram.RENDER_INK_RED + "; --blue: " + AutoPlanning.Diagram.RENDER_INK_BLUE + ";"
            + " --err: #b71c1c; --err-bg: #fdecea; --warn: #7a5a00; --warn-bg: #fff4d6; --ok: #1b5e20; --ok-bg: #e6f4ea; --code-bg: #ecebe4; }\n"
            + "@media (prefers-color-scheme: dark) {\n"
            + "  :root { --bg: #16161a; --fg: #e8e6df; --muted: #a3a198; --card: #202026; --border: #3a3a42; --link: #8ab4f8;"
            + " --red: #ef9a9a; --blue: #90caf9; --err: #ff8a80; --err-bg: #3b1f1f; --warn: #ffd36b; --warn-bg: #3a3017;"
            + " --ok: #81c995; --ok-bg: #1d3326; --code-bg: #2a2a31; }\n"
            + "}\n"
            + "* { box-sizing: border-box; }\n"
            + "body { margin: 0; background: var(--bg); color: var(--fg); font: 16px/1.5 system-ui, -apple-system, 'Segoe UI', Roboto, Helvetica, Arial, sans-serif; }\n"
            + "a { color: var(--link); }\n"
            + "header, main, footer { max-width: 1500px; margin: 0 auto; padding: 0 16px; }\n"
            + "header { padding-top: 24px; }\n"
            + "h1 { margin: 0 0 4px; font-size: 1.7rem; }\n"
            + "h2 { margin: 0 0 4px; font-size: 1.3rem; }\n"
            + "h3 { margin: 20px 0 6px; font-size: 1rem; }\n"
            + "p { margin: 6px 0; }\n"
            + ".muted { color: var(--muted); }\n"
            + "code { background: var(--code-bg); padding: 1px 5px; border-radius: 4px; font-size: 0.9em; }\n"
            + "section.route { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 16px; margin: 20px 0; }\n"
            + ".tablewrap { overflow-x: auto; }\n"
            + "table { border-collapse: collapse; width: 100%; }\n"
            + "th, td { text-align: left; padding: 5px 10px; border-bottom: 1px solid var(--border); vertical-align: top; }\n"
            + "thead th { color: var(--muted); font-weight: 600; font-size: 0.85rem; }\n"
            + "table.meta { max-width: 780px; margin: 10px 0; }\n"
            + "table.meta th { width: 15rem; color: var(--muted); font-weight: 600; }\n"
            // one diagram per row, as wide as the page allows (up to 1000 px)
            + ".pair { display: grid; grid-template-columns: minmax(0, 1fr); gap: 16px; margin: 14px 0; max-width: 1000px; }\n"
            + "figure { margin: 0; }\n"
            + "figcaption { font-weight: 600; margin-bottom: 4px; }\n"
            + "figure.red figcaption { color: var(--red); }\n"
            + "figure.blue figcaption { color: var(--blue); }\n"
            + "img.diagram { display: block; width: 100%; height: auto; background: #ffffff; border: 1px solid var(--border); border-radius: 6px; }\n"
            + "ol.steps, ul.tips { margin: 6px 0; padding-left: 1.6rem; }\n"
            + "ol.steps li, ul.tips li { margin: 3px 0; }\n"
            + ".kind { display: inline-block; min-width: 4.2rem; font-weight: 700; font-size: 0.85rem; }\n"
            + ".time { color: var(--muted); font-size: 0.85rem; }\n"
            + ".note { color: var(--muted); font-size: 0.9rem; }\n"
            + "ul.issues { list-style: none; margin: 6px 0; padding: 0; }\n"
            + "li.issue { margin: 5px 0; padding: 6px 10px; border-radius: 6px; border-left: 5px solid; }\n"
            + "li.error { background: var(--err-bg); border-color: var(--err); }\n"
            + "li.warn { background: var(--warn-bg); border-color: var(--warn); }\n"
            + "li.ok { background: var(--ok-bg); border-color: var(--ok); }\n"
            + "li.error strong { color: var(--err); }\n"
            + "li.warn strong { color: var(--warn); }\n"
            + "li.ok strong { color: var(--ok); }\n"
            + ".status-error { color: var(--err); font-weight: 700; }\n"
            + ".status-warn { color: var(--warn); font-weight: 700; }\n"
            + ".status-ok { color: var(--ok); font-weight: 700; }\n"
            + "footer { padding-bottom: 32px; color: var(--muted); font-size: 0.9rem; }\n";

    private static final String PRINT_CSS =
            "* { box-sizing: border-box; }\n"
            + "body { margin: 0; background: #FFFFFF; color: #15181D; font: 15px/1.45 Roboto, Helvetica, Arial, sans-serif; }\n"
            + "header, main, footer { max-width: 1400px; margin: 0 auto; padding: 0 16px; }\n"
            + "header { padding-top: 20px; }\n"
            + "h1 { margin: 0 0 6px; font-size: 1.6rem; color: #15181D; letter-spacing: -0.01em; }\n"
            + "h2 { margin: 0 0 4px; font-size: 1.2rem; color: #15181D; }\n"
            + "p { margin: 4px 0; }\n"
            + ".muted { color: #6B7280; }\n"
            + "a { color: #1452A8; }\n"
            + "table.summary { border-collapse: collapse; width: 100%; margin: 14px 0 6px; font-size: 0.9rem; }\n"
            + "table.summary th, table.summary td { text-align: left; padding: 3px 8px; border-bottom: 1px solid #E5E7EB; }\n"
            + "table.summary thead th { color: #6B7280; font-size: 0.75rem; letter-spacing: 0.08em; text-transform: uppercase; border-bottom: 2px solid #15181D; font-weight: 700; }\n"
            + "table.summary tbody td { background: #FFFFFF; }\n"
            + "section.route { border-top: 3px solid #15181D; padding: 10px 0 14px; margin-top: 12px; }\n"
            + ".meta { font-size: 0.95rem; }\n"
            + ".partner { font-weight: 700; background: #E8F0FD; border-radius: 6px; padding: 4px 10px; }\n"
            + ".pair { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 12px; margin-top: 8px; }\n"
            + "figure { margin: 0; }\n"
            + "figcaption { font-weight: 700; font-size: 0.9rem; margin-top: 2px; }\n"
            + "figure.red figcaption { color: " + AutoPlanning.Diagram.RENDER_INK_RED + "; }\n"
            + "figure.blue figcaption { color: " + AutoPlanning.Diagram.RENDER_INK_BLUE + "; }\n"
            + "img.diagram { display: block; width: 100%; height: auto; border: 1px solid #E5E7EB; border-radius: 6px; }\n"
            + "footer { padding: 16px; color: #6B7280; font-size: 0.85rem; }\n"
            + "@page { size: letter landscape; margin: 0.4in; }\n"
            + "@media print { body { font-size: 11pt; } a { color: inherit; text-decoration: none; }"
            + " section.route { break-inside: avoid; page-break-inside: avoid; } table.summary { break-after: page; } }\n";

    /** The printable index: a table of every route, then each route's RED and BLUE picture side by side. */
    private static String contactSheet(List<Entry> entries) {
        StringBuilder h = new StringBuilder(32 * 1024);
        h.append("<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\" />\n");
        h.append("<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\" />\n");
        h.append("<title>BIOBUZZ autonomous routes</title>\n<style>\n").append(PRINT_CSS).append("</style>\n</head>\n<body>\n");
        h.append("<header>\n<h1>Mercy Bears 38063: BIOBUZZ Autonomous Routes</h1>\n");
        h.append("<p>Every AUTO route on the Driver Station menu, drawn for the RED and the BLUE alliance. The field is seen from above with the ")
                .append("AUDIENCE at the bottom. The numbers on the field match the numbered steps beside it. Click a picture to open it full size.</p>\n");
        h.append("<p class=\"muted\">Made from the route code by <code>tools/render-autos.sh</code>: do not edit by hand.</p>\n</header>\n<main>\n");
        h.append("<table class=\"summary\">\n<thead><tr>");
        for (String col : new String[] {"Route", "Start Tile (RED / BLUE)", "Ends", "Time", "AUTO Points", "Partner"}) {
            h.append("<th>").append(esc(col)).append("</th>");
        }
        h.append("</tr></thead>\n<tbody>\n");
        for (Entry e : entries) {
            h.append("<tr class=\"summary-row\" data-route=\"").append(esc(e.route.id())).append("\"><td><a href=\"#").append(esc(e.route.id()))
                    .append("\">").append(esc(e.steps.title())).append("</a></td><td>").append(esc(tileOf(e.red))).append(" / ").append(esc(tileOf(e.blue)))
                    .append("</td><td>").append(esc(e.steps.ending())).append("</td><td>").append(esc(e.steps.timeText())).append("</td><td>")
                    .append(e.steps.points()).append("</td><td>").append(esc(partnerShort(e.analysis))).append("</td></tr>\n");
        }
        h.append("</tbody>\n</table>\n");
        for (Entry e : entries) {
            h.append("<section class=\"route\" id=\"").append(esc(e.route.id())).append("\" data-route=\"").append(esc(e.route.id())).append("\">\n");
            h.append("<h2>").append(esc(e.steps.title())).append("</h2>\n");
            h.append("<p class=\"meta\">").append(esc(e.steps.summary(null))).append("</p>\n");
            if (!e.steps.partnerNote().isEmpty()) {
                h.append("<p class=\"partner\">").append(esc(e.steps.partnerNote())).append("</p>\n");
            }
            h.append("<div class=\"pair\">\n");
            printFigure(h, e, Alliance.RED);
            printFigure(h, e, Alliance.BLUE);
            h.append("</div>\n</section>\n");
        }
        h.append("</main>\n<footer>\n<p>Generated by <code>logic.render.RenderRoutesMain</code> from <code>logic.routes.RouteCatalog</code>. ")
                .append("The programmer page with every number and the validator findings: <code>tools/render-autos.sh --debug</code> (written under build/). ")
                .append("How to add an auto: <code>docs/AUTOS.md</code>.</p>\n</footer>\n</body>\n</html>\n");
        return h.toString();
    }

    private static void printFigure(StringBuilder h, Entry e, Alliance alliance) {
        String file = svgFileName(e.number, e.route, alliance);
        String alt = e.steps.title() + ", " + alliance + " alliance: the field seen from above with the route and its numbered steps";
        h.append("<figure class=\"").append(alliance.name().toLowerCase(Locale.ROOT)).append("\">\n<a href=\"").append(esc(file))
                .append("\"><img class=\"diagram\" src=\"").append(esc(file)).append("\" alt=\"").append(esc(alt)).append("\" loading=\"lazy\" /></a>\n")
                .append("<figcaption>").append(alliance).append(" alliance</figcaption>\n</figure>\n");
    }

    /** The partner column: "-", "tips first, any time" or "tip COMPLETE by 19.4 s". */
    private static String partnerShort(RouteAnalysis a) {
        if (!a.partnerTipAssumed()) {
            return "-";
        }
        double latest = a.latestPartnerTipSec();
        return Double.isInfinite(latest) ? "tips first, any time" : "tip COMPLETE by " + RouteStepList.sec(PartnerTeamRoutes.quotedLatestTip(a)) + " s";
    }

    private static String page(List<Entry> entries) {
        StringBuilder h = new StringBuilder(64 * 1024);
        h.append("<!DOCTYPE html>\n");
        h.append("<html lang=\"en\">\n<head>\n");
        h.append("<meta charset=\"utf-8\" />\n");
        h.append("<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\" />\n");
        h.append("<title>BIOBUZZ autonomous routes</title>\n");
        h.append("<style>\n").append(CSS).append("</style>\n</head>\n<body>\n");

        h.append("<header>\n<h1>BIOBUZZ autonomous routes</h1>\n");
        h.append("<p class=\"muted\">Mercy Bears 38063. Every route of <code>RouteCatalog</code>, drawn for both alliances and checked by the validator. ");
        h.append("This page and the diagrams are generated: do not edit them by hand, change the catalog and run ");
        h.append("<code>tools/render-autos.sh</code> (or <code>tools/render-autos.bat</code>).</p>\n");
        h.append("<p class=\"muted\">How to read a diagram: top view of the ").append(n(FieldGeometry.SIZE_IN)).append(" x ")
                .append(n(FieldGeometry.SIZE_IN)).append(" in field, the AUDIENCE wall at the bottom, the red alliance on the left. ");
        h.append("A BLUE route is the RED route turned half a turn about the field center (not a mirror image), so a BLUE robot starts on the opposite wall: a RED start on the audience wall (the bottom of the picture) becomes a BLUE start on the rear wall (the top), and a RED start on the rear wall becomes a BLUE start on the audience wall. ");
        h.append("The words of a route (its title, description and step notes) are written for RED; every route says how to read them for BLUE, and its start tile, start pose and the words for placing the robot are worked out for each alliance. ");
        h.append("The robot is drawn to scale (").append(inches(BioBuzzConstants.Robot.LENGTH_IN)).append(" x ")
                .append(inches(BioBuzzConstants.Robot.WIDTH_IN)).append(", wedges included): the body is tinted, the two corner wedges are the dark triangles at the front, ");
        h.append("and the small ringed dot is its center of rotation, the point every pose refers to (it is ").append(inches(BioBuzzConstants.Robot.FRONT_EXTENT_IN))
                .append(" behind the front edge and ").append(inches(BioBuzzConstants.Robot.REAR_EXTENT_IN)).append(" in front of the back edge, so it is not in the middle). ");
        h.append("Its FRONT edge (the wedge tips) is green and its BACK edge (the shooter) is orange. A robot with an amber outline breaks a rule at that step. ");
        h.append("The tinted strips along the walls are where a robot that starts facing the way this route starts may be set up (rule G304: touching a wall, on its own half, clear of a FLOWER and the LOADING ZONE); ");
        h.append("the start footprint lies on top of them. The pose is a point inside the robot that nobody can measure to, so every route also says in words where to put the robot, by its edges and the floor tiles (a tile middle, a seam between two tiles, or a wall). ");
        h.append("A FLOWER collect uses the shovel: the robot comes empty, stands centered in front of the FLOWER, puts the shovel out standing still, "
                + "drives straight in slowly with the intake on until the shovel stops, waits while the POLLEN roll in, and backs straight out; then the shovel stows. ");
        h.append("The diagram draws the robot at the end of its drive in, with the extended shovel as a dashed box in front of it; the short solid arrow is the straight drive in and the dotted arrow the straight back-out. ");
        h.append("Times use placeholder speeds that nobody has measured yet, so compare routes with them but do not trust them to the second.</p>\n");
        h.append("<p id=\"tip-rule\" class=\"muted\">How a HIVE tips: ").append(esc(TipModel.explainRule())).append(" Every route says who shoots the first tip: ")
                .append("<code>").append(esc(FirstTip.SELF.summary(0.0))).append("</code> (our pre-loads are the first tip: ")
                .append(TipModel.firstTipPollen()).append(" of the ").append(GameRules.PRELOAD_POLLEN).append(" tip it) or <code>")
                .append(esc(FirstTip.PARTNER.summary(BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC)))
                .append("</code> (the alliance partner's volley is the first tip and our robot goes to the other side; the HIVE belongs to the alliance, so the partner's launches count for it), or <code>")
                .append(esc(AutoRoute.NO_SHOT_SUMMARY)).append("</code> (a NO TIP route: the shooter is not used). The partner's ")
                .append(GameRules.TIP_POINTS).append(" points are shown but never counted in the points of our robot. ")
                .append("The robot goes on after a partner's tip only when its camera has SEEN the tipped cell steady for ")
                .append(seconds(AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC)).append(", never because a time has passed.</p>\n");
        h.append("</header>\n<main>\n");

        h.append("<section id=\"summary\">\n<h2>All routes</h2>\n<div class=\"tablewrap\">\n<table class=\"summary\">\n<thead><tr>");
        for (String col : new String[] {"Route", "Start tile (RED / BLUE)", "First tip", "Steps", "Estimated time", "Our AUTO points", "Expected points (estimate)", "POLLEN balance", "Validator"}) {
            h.append("<th>").append(esc(col)).append("</th>");
        }
        h.append("</tr></thead>\n<tbody>\n");
        for (Entry e : entries) {
            RouteAnalysis a = e.analysis;
            h.append("<tr class=\"summary-row\" data-route=\"").append(esc(e.route.id())).append("\">");
            h.append("<td><a href=\"#").append(esc(e.route.id())).append("\">").append(esc(menuHeading(e))).append("</a><br />")
                    .append(esc(e.route.title())).append("<br /><code>").append(esc(e.route.id())).append("</code></td>");
            h.append("<td>").append(esc(tileOf(e.red))).append(" / ").append(esc(tileOf(e.blue))).append("</td>");
            h.append("<td>").append(esc(e.route.firstTipSummary()));
            if (a.partnerTipAssumed()) {
                h.append("<br /><span class=\"note\">").append(esc(latestTipText(a))).append("</span>");
            }
            h.append("</td>");
            h.append("<td>").append(e.route.size()).append("</td>");
            h.append("<td>").append(seconds(a.totalSeconds())).append("</td>");
            h.append("<td>").append(a.points()).append("</td>");
            h.append("<td>").append(oneDecimal(a.expectedPoints())).append("</td>");
            h.append("<td>").append(signed(a.pollenBalance())).append("</td>");
            h.append("<td>").append(statusHtml(e)).append("</td>");
            h.append("</tr>\n");
        }
        h.append("</tbody>\n</table>\n</div>\n</section>\n");

        for (Entry e : entries) {
            route(h, e);
        }

        h.append("</main>\n<footer>\n<p>Generated by <code>logic.render.RenderRoutesMain</code> from <code>logic.routes.RouteCatalog</code>. ");
        h.append("How to add an auto as one data entry: <code>docs/AUTOS.md</code>.</p>\n</footer>\n</body>\n</html>\n");
        return h.toString();
    }

    /** "Route 2: BEHIND CELL: SHOOT, FLOWER, SHOOT, PARK": the menu number and the short menu name, as on the Driver Station. */
    private static String menuHeading(Entry e) {
        return "Route " + e.number + ": " + RouteMenuNames.of(e.route);
    }

    private static void route(StringBuilder h, Entry e) {
        AutoRoute route = e.route;
        RouteAnalysis a = e.analysis;
        h.append("<section class=\"route\" id=\"").append(esc(route.id())).append("\" data-route=\"").append(esc(route.id())).append("\">\n");
        h.append("<h2>").append(esc(menuHeading(e))).append("</h2>\n");
        h.append("<p class=\"fulltitle\"><strong>").append(esc(route.title())).append("</strong></p>\n");
        h.append("<p class=\"muted\"><code>").append(esc(route.id())).append("</code></p>\n");
        h.append("<p class=\"readingkey muted\">").append(esc(readingKey(e))).append("</p>\n");
        if (!route.description().isEmpty()) {
            h.append("<p>").append(esc(route.description())).append("</p>\n");
        }

        h.append("<table class=\"meta\">\n");
        row(h, "Start tile", "RED " + esc(tileOf(e.red)) + ", BLUE " + esc(tileOf(e.blue)));
        row(h, "Start pose, RED", esc(pose(e.red.startPose())));
        row(h, "Start pose, BLUE", esc(pose(e.blue.startPose())));
        // the pose point is inside the robot: these words say where to put the robot by its EDGES and the floor tiles
        row(h, "Place the robot, RED", esc(StartPlacement.placementText(e.red)));
        row(h, "Place the robot, BLUE", esc(StartPlacement.placementText(e.blue)));
        row(h, "Steps", Integer.toString(route.size()));
        row(h, "First tip", esc(route.firstTipSummary()));
        row(h, "Estimated time", seconds(a.totalSeconds()) + " of the " + seconds(GameRules.AUTO_DURATION_SEC)
                + " AUTO (placeholder timing)");
        row(h, "Our AUTO points", a.points() + " = LEAVE " + a.leavePoints() + " + PARK " + a.parkPoints() + " + our HIVE TIP "
                + a.tipPoints());
        row(h, "Expected AUTO points (estimate)", esc(a.expectedPointsText()));
        if (!a.lastTipCompleteText().isEmpty()) {
            row(h, "When the tip is complete (plan)", esc(a.lastTipCompleteText()));
        }
        if (a.partnerTipAssumed()) {
            row(h, "Assumed partner tip", a.partnerTips() == 1
                    ? "+" + a.partnerTipPoints() + " for the alliance at " + seconds(a.partnerTipSec())
                            + ": an assumption, shown here and NOT counted in our points"
                    : "none: this route tips the HIVE itself before " + seconds(a.partnerTipSec()) + ", so the partner's tip is not needed");
            row(h, "Latest partner tip that works", esc(slackText(a)));
        }
        if (a.giveUpPlan() != null) {
            row(h, "If the tip is never confirmed", esc(giveUpText(a)));
        }
        row(h, "POLLEN", "hold " + GameRules.PRELOAD_POLLEN + " at the start, +" + a.pollenGained() + " taken, -"
                + a.pollenShot() + " fired, " + a.pollenEnd() + " at the end (balance " + signed(a.pollenBalance()) + ")");
        row(h, "Our HIVE TIPs", Integer.toString(a.tips()) + (a.tips() == 0 ? "" : " (the first needs " + TipModel.firstTipPollen()
                + " POLLEN into the UP cell, each later one " + TipModel.laterTipPollen() + "; " + esc(spareText(a)) + ")"));
        row(h, "Ends", "LEAVE " + (a.leave() ? "yes" : "no" + esc(leaveLostText(a))) + ", PARK " + (a.park() ? "yes, " + inches(a.parkOverlapIn()) + " inside the LOADING ZONE" : "no")
                + ", at " + esc(pose(a.endPose())));
        row(h, "Validator", statusHtml(e));
        h.append("</table>\n");

        h.append("<div class=\"pair\">\n");
        figure(h, e, Alliance.RED);
        figure(h, e, Alliance.BLUE);
        h.append("</div>\n");

        h.append("<h3>Steps</h3>\n<ol class=\"steps\">\n");
        for (RouteAnalysis.StepInfo info : a.steps()) {
            h.append("<li class=\"step\" data-kind=\"").append(info.step.kind().name()).append("\"><span class=\"kind\">")
                    .append(info.step.kind().name()).append("</span> ").append(esc(describeRest(info))).append(" <span class=\"time\">t = ")
                    .append(oneDecimal(info.startSec)).append(" to ").append(oneDecimal(info.endSec())).append(" s</span>");
            if (info.step instanceof Step.WaitForTip) {
                h.append("<div class=\"note waitnote\">").append(esc(waitText(a, info))).append("</div>");
            }
            if (info.confirmWaitSec > 0.0) {
                h.append("<div class=\"note confirmnote\">").append(esc("The robot stands here for " + seconds(info.confirmWaitSec)
                        + " until its camera has seen the cell that came up with its own tip steady (the settle time): a cell is shot at only after the"
                        + " camera has confirmed it, never because a time has passed, and the volley is skipped if the camera cannot.")).append("</div>");
            }
            if (!info.step.note().isEmpty()) {
                h.append("<div class=\"note\">").append(esc(info.step.note())).append("</div>");
            }
            h.append("</li>\n");
        }
        h.append("</ol>\n");

        tipArithmetic(h, a);

        h.append("<h3>Validator findings</h3>\n");
        if (e.sameFindings()) {
            issues(h, e.redIssues, "Same for RED and BLUE.");
        } else {
            issues(h, e.redIssues, "RED:");
            issues(h, e.blueIssues, "BLUE:");
        }
        h.append("</section>\n");
    }

    /** The tip arithmetic of THIS route in words: the partner's assumed tip (if any) and each volley. */
    private static void tipArithmetic(StringBuilder h, RouteAnalysis a) {
        h.append("<h3>HIVE tips</h3>\n<ul class=\"tips\">\n");
        boolean any = false;
        for (RouteAnalysis.TipEvent tip : a.tipEvents()) {
            if (tip.byPartner) {
                any = true;
                h.append("<li class=\"tipline partner\">The partner's assumed tip at ").append(seconds(tip.timeSec)).append(": the ")
                        .append(tip.releasingSide).append(" cell tips down and spills, the ").append(tip.newUpSide)
                        .append(" cell comes up with no NECTAR in it, so our robot needs ").append(TipModel.laterTipPollen())
                        .append(" POLLEN there for the next tip (plan ").append(TipModel.planningPollen(0))
                        .append(": no spare for an empty cell). The robot sees it confirmed ").append(seconds(a.tipSettleSec()))
                        .append(" after the tip, at ").append(seconds(a.partnerTipConfirmedSec())).append(". These ").append(GameRules.TIP_POINTS)
                        .append(" points are the alliance's, not ours.</li>\n");
            }
        }
        if (a.partnerTipVoided()) {
            any = true;
            h.append("<li class=\"tipline partner\">The partner's tip would be at ").append(seconds(a.partnerTipSec()))
                    .append(", but this route tips the HIVE itself before that, so the partner is not needed.</li>\n");
        }
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (!(info.step instanceof Step.Shoot)) {
                continue;
            }
            any = true;
            Step.Shoot shot = (Step.Shoot) info.step;
            int count = shot.count();
            h.append("<li class=\"tipline volley\" data-step=\"").append(info.index + 1).append("\">Step ").append(info.index + 1)
                    .append(": ");
            if (info.targetWasUp) {
                h.append(esc(TipModel.explainVolley(info.nectarInCellBefore, info.pollenInCellBefore, count,
                        !shot.hasFixedSeconds(), shot.hasFixedSeconds() ? 0 : info.firedAfterTip)));
            } else {
                h.append("fires ").append(count).append(" POLLEN at the ").append(info.targetSide)
                        .append(" cell, which faces down when they leave, so they count for nothing");
            }
            h.append(".</li>\n");
        }
        if (!any) {
            h.append("<li class=\"tipline none\">This route launches no POLLEN, so it does not tip the HIVE.</li>\n");
        }
        h.append("</ul>\n");
    }

    private static void figure(StringBuilder h, Entry e, Alliance alliance) {
        String name = alliance.name().toLowerCase(Locale.ROOT);
        String file = svgFileName(e.number, e.route, alliance);
        String alt = e.route.title() + ", " + alliance + " alliance: top view of the field with the route drawn on it";
        h.append("<figure class=\"").append(name).append("\">\n<figcaption>").append(alliance).append(" alliance</figcaption>\n");
        h.append("<a href=\"").append(esc(file)).append("\"><img class=\"diagram\" src=\"").append(esc(file)).append("\" alt=\"").append(esc(alt))
                .append("\" width=\"").append(n(AutoPlanning.Diagram.RENDER_CANVAS_PX)).append("\" height=\"")
                .append(n(AutoPlanning.Diagram.RENDER_CANVAS_PX)).append("\" loading=\"lazy\" /></a>\n</figure>\n");
    }

    private static void issues(StringBuilder h, List<Issue> issues, String heading) {
        h.append("<p class=\"muted\">").append(esc(heading)).append("</p>\n<ul class=\"issues\">\n");
        if (issues.isEmpty()) {
            h.append("<li class=\"issue ok\"><strong>OK</strong> no findings</li>\n");
        }
        for (Issue i : issues) {
            boolean error = i.isError();
            h.append("<li class=\"issue ").append(error ? "error" : "warn").append("\" data-severity=\"").append(i.severity.name())
                    .append("\" data-step=\"").append(i.stepNumber()).append("\"><strong>").append(i.severity.name()).append("</strong> ")
                    .append(i.stepIndex < 0 ? "route" : "step " + i.stepNumber()).append(" <code>").append(esc(i.rule.manualRule())).append("</code> ")
                    .append(esc(i.rule.title())).append(": ").append(esc(i.message)).append("</li>\n");
        }
        h.append("</ul>\n");
    }

    private static void row(StringBuilder h, String name, String htmlValue) {
        h.append("<tr><th>").append(esc(name)).append("</th><td>").append(htmlValue).append("</td></tr>\n");
    }

    private static String statusHtml(Entry e) {
        int errors = e.count(e.redIssues, Issue.Severity.ERROR);
        int warns = e.count(e.redIssues, Issue.Severity.WARN);
        if (errors > 0) {
            return "<span class=\"status-error\">" + errors + " ERROR" + (warns > 0 ? ", " + warns + " WARN" : "") + "</span>";
        }
        if (warns > 0) {
            return "<span class=\"status-warn\">" + warns + " WARN</span>";
        }
        return "<span class=\"status-ok\">no findings</span>";
    }

    /** What a step does without repeating its kind (the page shows the kind in its own column). */
    private static String describeRest(RouteAnalysis.StepInfo info) {
        if (info.collect != null) {
            // a FLOWER collect: POLLEN count, time, which FLOWER
            return info.pickupText() + " (" + info.sourceName + ")";
        }
        String d = info.step.describe();
        String kind = info.step.kind().name();
        return d.startsWith(kind + " ") ? d.substring(kind.length() + 1) : d;
    }

    /** Why LEAVE is lost: the robot ends too close to a wall (any wall, even in the LOADING ZONE: QA21). */
    private static String leaveLostText(RouteAnalysis a) {
        return " (the robot ends " + inches(Math.max(0.0, a.endWallGapIn())) + " from the " + a.endNearestWall() + "; LEAVE needs "
                + inches(AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN) + " off every wall at the end of AUTO, and touching any wall loses it, the one in the LOADING ZONE too: QA21)";
    }

    /** How much spare the route's tips have (smallest spare of its tipping volleys). Less than planned is a validator WARN. */
    private static String spareText(RouteAnalysis a) {
        int spare = a.minimumTipSpare();
        if (spare < 0) {
            return "no tip, so no spare";
        }
        if (a.tipBelowPlan()) {
            return "NO spare: exactly the minimum into a cell with NECTAR, which may not tip";
        }
        return spare == 0 ? "no spare: an empty cell tips with exactly the minimum, as planned" : spare + " POLLEN to spare";
    }

    /** What the robot does if the camera never confirms a needed tip: wait until give-up, skip the volleys that need it, still LEAVE and PARK. */
    private static String giveUpText(RouteAnalysis a) {
        RouteAnalysis g = a.giveUpPlan();
        int volleys = a.tipDependentSteps().size();
        String wait = "does not wait";
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (a.partnerTipAssumed() && info.step instanceof Step.WaitForTip) {
                wait = "waits until " + seconds(a.effectiveGiveUpSec(info));
                break;
            }
        }
        RouteAnalysis.StepInfo noTip = a.noTipVolley();
        String instead = noTip == null ? "" : ", runs the steps marked \"only if no tip\" instead (shoots " + ((Step.Shoot) noTip.step).count()
                + " at the " + noTip.targetSide + " cell, which was UP at the start, only if the camera sees it still UP)";
        return "the robot " + wait + ", leaves " + volleys + " volley" + (volleys == 1 ? "" : "s") + " out (no camera, no shot)" + instead + " and carries on: it ends at "
                + pose(g.endPose()) + " after " + seconds(g.totalSeconds()) + " with LEAVE " + (g.leave() ? "yes" : "no") + ", PARK "
                + (g.park() ? "yes" : "no") + ": " + g.points() + " points"
                // no shot if the camera is dead or sees that cell DOWN: the tip points are lost
                + (noTip == null ? "" : " (" + (g.points() - (noTip.tipped ? GameRules.TIP_POINTS : 0)) + " if the camera is dead or sees that cell DOWN: no shot)");
    }

    /** Short: the latest partner tip that still works, for the summary table. */
    private static String latestTipText(RouteAnalysis a) {
        double latest = a.latestPartnerTipSec();
        return Double.isInfinite(latest) ? "works with any partner tip time" : "latest tip that works: " + seconds(latest);
    }

    /** How late the partner may tip and the route still does all it plans. A guide only: the robot never shoots because of a time. */
    private static String slackText(RouteAnalysis a) {
        double latest = a.latestPartnerTipSec();
        if (Double.isInfinite(latest)) {
            return "any time: this route does not depend on when the partner tips (it never shoots at the cell that comes up)";
        }
        double slack = a.partnerTipSlackSec();
        String text = seconds(latest) + " is the latest partner tip the route can still use (the real limit: tell the partner "
                + seconds(PartnerTeamRoutes.quotedLatestTip(a)) + " at the latest, a little sooner for the camera's frame timing), "
                + seconds(Math.abs(slack)) + (slack >= 0 ? " of slack after" : " BEFORE") + " the assumed " + seconds(a.partnerTipSec()) + ".";
        if (slack < 0) {
            return text + " The route does not work with the assumed tip time.";
        }
        if (slack < AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC) {
            return text + " That is less than " + seconds(AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC)
                    + ": pick this route only if the partner is as fast as agreed.";
        }
        return text + " If the partner tips later than that, the robot gives up waiting, skips the volleys that need the tip"
                + " and still does LEAVE and PARK.";
    }

    /** The give-up time of a WAIT_FOR_TIP and the latest one the rest of the route allows. */
    private static String waitText(RouteAnalysis a, RouteAnalysis.StepInfo info) {
        double giveUp = ((Step.WaitForTip) info.step).giveUpSec();
        return "The robot shoots after the camera has SEEN the HIVE tipped, never at a time. It stops waiting at " + seconds(giveUp)
                + " on the route clock; the steps after this one take " + seconds(a.totalSeconds() - info.endSec())
                + ", so it may wait until " + seconds(a.latestGiveUpSec(info)) + " at the latest"
                + (((Step.WaitForTip) info.step).giveUpByAutoEnd()
                        ? " (counted to the end of AUTO, not the " + seconds(RouteAnalysis.timeBudgetSec()) + " budget: after a late tip the FLOWER"
                        + " collect after the volley is skipped if it no longer fits, so the robot still parks)."
                        : ".");
    }

    /** The name of the tile the start pose is in, worked out from the pose (the authored name is only a label). */
    private static String tileOf(AutoRoute r) {
        return TileGrid.nameAt(r.startPose().x, r.startPose().y);
    }

    /** How to read the words of a route for BLUE: written once for RED; BLUE is the route turned half a turn about the field center. */
    private static String readingKey(Entry e) {
        return "How to read this for BLUE: the title, description and step notes are written for the RED alliance (the left picture). For BLUE turn them half a turn"
                + " about the field center: the audience wall and the rear wall swap, left and right of the field swap, red and blue swap, and tile names turn too"
                + " (this route's start tile " + tileOf(e.red) + " is " + tileOf(e.blue) + " for BLUE; A and F, B and E, C and D swap, and so do rows 1 and 6, 2 and 5, 3 and 4)."
                + " The robot's own left and right do not swap. The x and y numbers in the text are RED numbers: the BLUE number is " + n(FieldGeometry.SIZE_IN)
                + " minus the RED one. The start tile and start pose rows are worked out for each alliance.";
    }

    private static String pose(Pose2 p) {
        return String.format(Locale.ROOT, "(%.1f, %.1f) in, heading %.0f deg", p.x, p.y, p.headingDegrees());
    }

    private static String inches(double v) {
        return String.format(Locale.ROOT, "%.2f in", v);
    }

    private static String oneDecimal(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }

    private static String seconds(double v) {
        return oneDecimal(v) + " s";
    }

    private static String signed(int v) {
        return v > 0 ? "+" + v : Integer.toString(v);
    }
}
