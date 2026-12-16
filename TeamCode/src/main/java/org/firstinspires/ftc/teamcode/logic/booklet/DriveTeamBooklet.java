package org.firstinspires.ftc.teamcode.logic.booklet;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Binding;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Control;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.OpMode;
import org.firstinspires.ftc.teamcode.logic.booklet.MarkdownText.Numbers;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;
import org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer;
import org.firstinspires.ftc.teamcode.logic.render.TextMetrics;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.ParkPoses;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteSet;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotGeometry;

/**
 * The drive team booklet: one HTML file (US Letter landscape, one topic per page) for the drive team, alliance partners and judges.
 * Every number comes from the code (routes, timing, buttons, constants). The match-day words are copied from their only home,
 * README.md (plus docs/AUTOS.md and docs/CONTROLS.md), at build time. {@code tools/render-booklet.sh} writes it and prints it to PDF.
 */
public final class DriveTeamBooklet {
    /** Team name on every page (BIOBUZZ is the game, not the team). */
    public static final String TEAM = "Mercy Bears 38063";
    /** The game line: the locked game name. */
    public static final String GAME = "BIOBUZZ presented by RTX";
    /** The footer on every page but the cover; the page number is printed at its right. */
    public static final String FOOTER = TEAM + "  ·  Drive Team Booklet";

    /** Printable page (in): US Letter landscape less the {@link #MARGIN_IN} print margin on every side. */
    static final double MARGIN_IN = 0.3;
    static final double PAGE_W_IN = 11.0 - 2 * MARGIN_IN;
    static final double PAGE_H_IN = 8.5 - 2 * MARGIN_IN - 0.04;

    /** Page title size (pt): one size on every page. */
    static final double TITLE_PT = 24.0;

    /**
     * The smallest a field picture may print (in, its width): its smallest words (18 px of the {@link RouteSvgRenderer#FIELD_VIEW_WIDTH_PX}
     * wide picture) then still print at 7.7 pt or more.
     */
    static final double MIN_FIELD_WIDTH_IN = 4.65;

    /** Columns of the symbol key on the "Reading a Route Page" page. */
    static final int KEY_COLUMNS = 2;

    /** Booklet colors: near-black ink, gray words and lines, one blue accent, red for "never". */
    static final String INK = "#15181D";
    static final String MUTED = "#6B7280";
    static final String LINE = "#E5E7EB";
    static final String SURFACE = "#F4F5F7";
    static final String ACCENT = "#1D6FE0";
    static final String ACCENT_TINT = "#E8F0FD";
    static final String ACCENT_DEEP = "#1452A8";
    static final String NEVER = "#C62828";

    private DriveTeamBooklet() {
    }

    /** The repository text files the booklet copies words from. */
    public static final class Sources {
        final String readme;
        final String autos;
        final String controls;

        /** README.md, docs/AUTOS.md and docs/CONTROLS.md as text. */
        public Sources(String readme, String autos, String controls) {
            this.readme = readme;
            this.autos = autos;
            this.controls = controls;
        }
    }

    /** One printed page. */
    public static final class Page {
        /** Short id, e.g. "route-3", "controller-biobuzz-1" (an HTML id, never printed). */
        public final String id;
        /** The title printed at the top. */
        public final String title;
        /** The small label beside the title, e.g. "CHECKLIST". */
        public final String kicker;
        final String body;
        /** Short facts printed on the chip line, at the right (HTML), or "". */
        final String facts;
        /** The page number (1 = the cover). */
        public int number;

        Page(String id, String title, String kicker, String body) {
            this(id, title, kicker, body, "");
        }

        Page(String id, String title, String kicker, String body, String facts) {
            this.id = id;
            this.title = title;
            this.kicker = kicker;
            this.body = body;
            this.facts = facts;
        }
    }

    /** The whole booklet as HTML. */
    public static String html(Sources src) {
        return html(pages(src, new TimingModel()));
    }

    /** Every page, numbered, in the printed order. */
    public static List<Page> pages(Sources src, TimingModel timing) {
        List<AutoRoute> routes = RouteCatalog.all();
        List<Page> pages = new ArrayList<Page>();
        pages.add(null);  // the cover, written last (it lists the page numbers)
        pages.add(matchChecklist(src));
        pages.add(controllerPage(src, OpMode.BIOBUZZ_ROBOT, 1));
        pages.add(controllerPage(src, OpMode.BIOBUZZ_ROBOT, 2));
        pages.add(controllerPage(src, OpMode.MANUAL_TELEOP, 1));
        int guideAt = pages.size();
        pages.add(null);    // names the PARTNER TEAMS pages: written once they have numbers
        Page index = new Page("route-index", "All " + RouteCatalog.all().size() + " Autos at a Glance", "Choosing the auto", "");
        pages.add(index);
        int partnerAt = pages.size();
        pages.add(null);
        int m2At = pages.size();
        pages.add(null);    // the PARTNER TEAMS pages name their route page: written once the route pages have numbers
        pages.add(null);
        pages.add(routeKey(routes, timing));
        int firstRoute = pages.size() + 1;
        for (AutoRoute r : routes) {
            pages.add(routePage(r, timing, m2At + 1, m2At + 2));
        }
        pages.add(driverStationPage(src));
        pages.add(troubleshootingPage(src));
        pages.add(lightPage());
        pages.add(judgesPage(src, routes, timing));
        pages.add(matchLogPage());
        for (int i = 0; i < pages.size(); i++) {
            if (pages.get(i) != null) {
                pages.get(i).number = i + 1;
            }
        }
        // pages that name other page numbers
        String teamPages = "TEAM M: page " + (m2At + 1) + ", COASTSIDE CIRCUITS: page " + (m2At + 2);
        pages.set(guideAt, chooseGuide(src, routes, timing, teamPages));
        pages.set(partnerAt, partnerPage(routes, timing, teamPages));
        pages.set(m2At, partnerTeamPage(PartnerTeamRoutes.M2, "TEAM M", timing, firstRoute));
        pages.set(m2At + 1, partnerTeamPage(PartnerTeamRoutes.WATER_BEARS, "COASTSIDE CIRCUITS", timing, firstRoute));
        for (int at : new int[] {guideAt, partnerAt, m2At, m2At + 1}) {
            pages.get(at).number = at + 1;
        }
        Page filled = routeIndex(routes, timing, firstRoute, m2At + 1, m2At + 2);
        filled.number = index.number;
        pages.set(pages.indexOf(index), filled);
        // words copied from the README that point to a page of this booklet get its number
        int messages = -1;
        int log = -1;
        int trouble = -1;
        for (Page p : pages) {
            if (p != null && p.id.equals("driver-station")) {
                messages = p.number;
            }
            if (p != null && p.id.equals("troubleshooting")) {
                trouble = p.number;
            }
            if (p != null && p.id.equals("match-log")) {
                log = p.number;
            }
        }
        for (int i = 1; i < pages.size(); i++) {
            Page p = pages.get(i);
            String body = p.body.replace("the Driver Station messages page", "the Driver Station messages page (page " + messages + ")")
                    .replace("the last page of the drive team booklet", "page " + log)
                    .replace("their PARTNER TEAMS page", "their page (" + teamPages + ")")
                    .replace("the Choosing the Auto page", "page " + (guideAt + 1));
            // README links between its sections ("table below", "Camera check") name the booklet page they are on
            if (p.id.equals("troubleshooting")) {
                body = body.replace("<span class=\"ds\">Stopped:</span> line.", "<span class=\"ds\">Stopped:</span> line (page " + messages + ").");
            }
            if (p.id.equals("driver-station")) {
                body = body.replace("Camera check after the match", "Camera check (page " + trouble + ") after the match");
            }
            if (!body.equals(p.body)) {
                Page q = new Page(p.id, p.title, p.kicker, body, p.facts);
                q.number = p.number;
                pages.set(i, q);
            }
        }
        Page cover = cover(pages, firstRoute, routes);
        cover.number = 1;
        pages.set(0, cover);
        return Collections.unmodifiableList(pages);
    }

    /** The pages as one printable HTML document (US Letter landscape, Roboto from docs/booklet/fonts). */
    public static String html(List<Page> pages) {
        StringBuilder h = new StringBuilder(2 * 1024 * 1024);
        h.append("<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\" />\n");
        h.append("<title>").append(esc(TEAM)).append(" - Drive Team Booklet</title>\n<style>\n").append(CSS).append("</style>\n</head>\n<body>\n");
        for (Page p : pages) {
            h.append("<section class=\"page\" id=\"").append(esc(p.id)).append("\" data-page=\"").append(p.number).append("\" data-title=\"")
                    .append(esc(p.title)).append("\">\n");
            if (p.id.equals("cover")) {
                h.append("<div class=\"content\">\n").append(p.body).append("</div>\n</section>\n");
                continue;
            }
            h.append("<header>");
            if (!p.kicker.isEmpty()) {
                h.append("<span class=\"kicker\">").append(esc(p.kicker.toUpperCase(Locale.ROOT))).append("</span>");
            }
            if (!p.facts.isEmpty()) {
                h.append("<span class=\"facts\">").append(p.facts).append("</span>");
            }
            h.append("<h1>").append(esc(p.title)).append("</h1></header>\n");
            h.append("<div class=\"content\">\n").append(p.body).append("</div>\n");
            h.append("<footer><span class=\"ft\">").append(esc(FOOTER)).append("</span><span class=\"pg\">")
                    .append(p.number).append("</span></footer>\n</section>\n");
        }
        h.append("<script>\n").append(OVERFLOW_CHECK).append("</script>\n</body>\n</html>\n");
        return h.toString();
    }

    /** True if a page title fits on one line at {@link #TITLE_PT} (Roboto Bold): titles are never made smaller to fit. */
    static boolean titleFits(Page p) {
        return TextMetrics.width(p.title, TITLE_PT, true) <= PAGE_W_IN * 72.0 - 4.0;
    }

    // ------------------------------------------------------------------------------------------------ cover and checklists

    private static Page cover(List<Page> pages, int firstRoute, List<AutoRoute> routes) {
        StringBuilder b = new StringBuilder();
        b.append("<div class=\"cover-bar\"></div>\n");
        b.append("<div class=\"cover-block\">\n<p class=\"cover-team\">").append(esc(TEAM.toUpperCase(Locale.ROOT))).append("</p>\n");
        b.append("<p class=\"cover-title\">Drive Team Booklet</p>\n");
        b.append("<p class=\"cover-sub\">").append(esc(GAME)).append("<br/><i>FIRST</i> Tech Challenge 2026\u201327</p>\n");
        b.append("<p class=\"cover-note\">Made from the robot code. Times are estimates.</p>\n</div>\n");
        b.append("<div class=\"contents\">\n<table class=\"toc\">\n");
        int lastRoute = firstRoute + routes.size() - 1;
        for (Page p : pages) {
            if (p == null || p.id.startsWith("route-") && !p.id.equals("route-index") && !p.id.equals("route-key")) {
                if (p != null && p.number == firstRoute) {
                    tocRow(b, firstRoute + "\u2013" + lastRoute, "Route pages");
                    for (String[] g : groups(routes)) {
                        tocRow(b, (firstRoute + Integer.parseInt(g[1]) - 1) + "\u2013" + (firstRoute + Integer.parseInt(g[2]) - 1),
                                "<span class=\"sub\">" + esc(g[0]) + "</span>", true);
                    }
                }
                continue;
            }
            tocRow(b, String.valueOf(p.number), p.title);
        }
        b.append("</table>\n</div>\n");
        return new Page("cover", TEAM + " - Drive Team Booklet", "", b.toString());
    }

    private static void tocRow(StringBuilder b, String number, String title) {
        tocRow(b, number, esc(title), true);
    }

    private static void tocRow(StringBuilder b, String number, String titleHtml, boolean html) {
        b.append("<tr><td class=\"pg\">").append(esc(number)).append("</td><td>").append(titleHtml).append("</td></tr>\n");
    }

    private static Page matchChecklist(Sources src) {
        String shoot = buttonName(Controls.SHOOT_BUTTON);
        String park = buttonName(Controls.PARK_BUTTON);
        String red = buttonName(Controls.ALLIANCE_RED_BUTTON);
        String blue = buttonName(Controls.ALLIANCE_BLUE_BUTTON);
        String jam = ControllerBindings.jamButtons();
        StringBuilder b = new StringBuilder("<div class=\"cols3\">\n");
        b.append(card("Before the Match", true,
                "Pit test, POLLEN out: drive, **Y B A**, hold **" + buttonName(Controls.HAND_SHOOT_BUTTON) + "**, robot still: gate opens; let go: flywheel stops, gate closes",
                "Fresh battery",
                "INIT **\"BioBuzzRobot\"**: no error, no `WARNINGS`, `NO GATE SERVO` or `NO SHOVEL SERVO` line",
                "`Drive: Pedro + Pinpoint` is shown",
                "Exactly **" + GameRules.PRELOAD_POLLEN + " POLLEN** loaded",
                "Gamepad 1: **Menu + A**. Gamepad 2: **Menu + B**",
                "Alliance: **" + red + "** RED, **" + blue + "** BLUE",
                "STOP, then pick the auto (the Choosing the Auto page)"));
        b.append("<div class=\"card\"><h2>Auto</h2>\n<ul class=\"ticks\">\n");
        tick(b, "Pick the route on **\"Auto Route Picker\"**");
        tick(b, "`Park` line: the end of the zone your partner leaves free (**" + buttonName(Controls.MENU_PARK_SIDE_BUTTON) + "** = other end)");
        tick(b, "Place the robot as the `Start` line says");
        tick(b, "Wait for `>>> READY`, stand back, PLAY");
        b.append("</ul>\n<h2>After the Auto</h2>\n<ul class=\"ticks\">\n");
        tick(b, "INIT **\"BioBuzzRobot\"** (already picked)");
        tick(b, "Check the alliance light");
        tick(b, "`START POSE` says AUTO, then PLAY");
        tick(b, "`heading NOT known yet`: face the robot away, hold **View** 0.5 s");
        b.append("</ul>\n</div>\n");
        b.append("<div class=\"card\"><h2>TeleOp</h2>\n<ul class=\"keys\">\n");
        key(b, shoot, "hold: auto-score until you let go");
        key(b, shoot + " up", "UP cell within " + ControllerBindings.num(AutoAimSettings.AutoShoot.PRESPIN_MAX_RANGE_IN)
                + " in: flywheel pre-spins, gate closed");
        key(b, buttonName(Controls.FLOWER_BUTTON), "hold at a FLOWER, robot EMPTY: shovel collect");
        key(b, park, "hold: park");
        key(b, jam.replace(" or ", " / "), "cancel auto-score, clear a jam");
        key(b, "A", "push a stuck POLLEN out the front");
        b.append("</ul>\n<h2>After the Match</h2>\n<ul class=\"ticks\">\n");
        tick(b, "Robot off, battery on the charger");
        tick(b, "Fill in the match log (the last page of the drive team booklet)");
        tick(b, "Look over wheels, roller, flywheel, gate arm, camera cable");
        b.append("</ul>\n</div>\n</div>\n");
        b.append("<p class=\"if\"><b>Backup:</b> <span class=\"ds\">LEGACY drive</span> or no camera? Use <b>\"Manual TeleOp\"</b> for this match.</p>\n");
        return new Page("checklist-match", "Match Checklist", "Checklist", b.toString());
    }

    /** A card: a heading and short lines (Markdown: **bold**, `screen words`), with tick boxes if {@code ticks}. */
    private static String card(String title, boolean ticks, String... lines) {
        StringBuilder b = new StringBuilder("<div class=\"card\"><h2>").append(esc(title)).append("</h2>\n<ul class=\"")
                .append(ticks ? "ticks" : "plain").append("\">\n");
        for (String l : lines) {
            if (ticks) {
                tick(b, l);
            } else {
                b.append("<li>").append(MarkdownText.inline(l)).append("</li>\n");
            }
        }
        return b.append("</ul>\n</div>\n").toString();
    }

    private static void tick(StringBuilder b, String md) {
        b.append("<li><span class=\"box\"></span>").append(MarkdownText.inline(md)).append("</li>\n");
    }

    /** A button and what it does, the button in a key cap. */
    private static void key(StringBuilder b, String button, String what) {
        b.append("<li><span class=\"cap\">").append(esc(button)).append("</span>").append(esc(what)).append("</li>\n");
    }

    private static String md(String markdown, Numbers numbers) {
        return MarkdownText.toHtml(markdown, numbers);
    }

    // ------------------------------------------------------------------------------------------------ controllers

    private static Page controllerPage(Sources src, OpMode opMode, int pad) {
        List<Binding> rows = ControllerBindings.forPad(opMode, pad);
        StringBuilder b = new StringBuilder();
        b.append("<div class=\"controller\">").append(inlineSvg(ControllerSvg.draw(rows, null), "pad-" + opMode.name().toLowerCase(Locale.ROOT)
                + "-" + pad)).append("</div>\n");
        b.append("<div class=\"keyline\"><span><b>Hold</b> keep it pressed</span><span><b>Press</b> one quick press</span>")
                .append("<span><b>INIT</b> after INIT, before PLAY</span><span><b>Connect</b> ")
                .append(pad == 1 ? "Menu + A" : "Menu + B (never Menu + A: it takes over driving)").append("</span></div>\n");
        List<String> notes = new ArrayList<String>();
        List<String> names = new ArrayList<String>();
        for (Binding r : rows) {
            if (r.note.isEmpty()) {
                continue;
            }
            String name = r.control.shortName + (r.phase == ControllerBindings.Phase.INIT ? " in INIT" : "");
            int same = notes.indexOf(r.note);
            if (same >= 0) {
                // "D-pad left in INIT" + "D-pad right in INIT" -> "D-pad left / right in INIT"
                String other = names.get(same);
                String common = r.phase == ControllerBindings.Phase.INIT && other.endsWith(" in INIT") ? " in INIT" : "";
                String a = other.substring(0, other.length() - common.length());
                String c = name.substring(0, name.length() - common.length());
                if (a.startsWith("D-pad ") && c.startsWith("D-pad ")) {
                    c = c.substring("D-pad ".length());
                }
                names.set(same, a + " / " + c + common);
            } else {
                notes.add(r.note);
                names.add(name);
            }
        }
        if (!notes.isEmpty()) {
            b.append("<ul class=\"notes\">\n");
            for (int i = 0; i < notes.size(); i++) {
                // a note may name screen words in `backticks`
                b.append("<li><b>").append(esc(names.get(i))).append("</b> ").append(MarkdownText.inline(notes.get(i))).append("</li>\n");
            }
            b.append("</ul>\n");
        }
        String who = pad == 1 ? "Gamepad 1 (Driver)" : "Gamepad 2 (Optional)";
        return new Page("controller-" + (opMode == OpMode.BIOBUZZ_ROBOT ? "biobuzz" : "manual") + "-" + pad,
                opMode.driverStationName + ": " + who, "Controllers: " + opMode.role, b.toString());
    }

    // ------------------------------------------------------------------------------------------------ choosing the auto

    /** {name, first, last} of each picker set (SELF TIP, PARTNER TIP, NO TIP, TEAM ROUTES), in menu order. */
    static List<String[]> groups(List<AutoRoute> routes) {
        List<String[]> out = new ArrayList<String[]>();
        for (int i = 0; i < routes.size(); i++) {
            String g = groupOf(routes.get(i));
            if (out.isEmpty() || !out.get(out.size() - 1)[0].equals(g)) {
                out.add(new String[] {g, String.valueOf(i + 1), String.valueOf(i + 1)});
            } else {
                out.get(out.size() - 1)[2] = String.valueOf(i + 1);
            }
        }
        return out;
    }

    /** The picker set title of a route: "SELF TIP", "PARTNER TIP", "NO TIP" or "TEAM ROUTES" ({@link RouteSet}). */
    static String groupOf(AutoRoute r) {
        return RouteSet.groupOf(r);
    }

    private static String[] group(List<AutoRoute> routes, String name) {
        for (String[] g : groups(routes)) {
            if (g[0].equals(name)) {
                return g;
            }
        }
        throw new IllegalStateException("no route set " + name);
    }

    private static String range(String[] g) {
        return g[1].equals(g[2]) ? "route " + g[1] : "routes " + g[1] + "\u2013" + g[2];
    }

    private static Page chooseGuide(Sources src, List<AutoRoute> routes, TimingModel timing, String teamPages) {
        String[] tip1 = group(routes, RouteSet.SELF_TIP.title);
        String[] tip2 = group(routes, RouteSet.PARTNER_TIP.title);
        String[] noShot = group(routes, RouteSet.NO_TIP.title);
        int m2 = RouteCatalog.menuNumber(PartnerTeamRoutes.M2);
        int wb = RouteCatalog.menuNumber(PartnerTeamRoutes.WATER_BEARS);
        int mm = RouteCatalog.menuNumber(PartnerTeamRoutes.M_AND_MS);
        int basic = RouteCatalog.menuNumber(FlowerRoutes.FLOWER_COLLECT_PARK);
        double[] tipBy = tipByRange(routes, timing, tip2);
        StringBuilder b = new StringBuilder("<div class=\"cols2 wide-left\">\n<div>\n<h2>Pick the First Row That Is True</h2>\n<ol class=\"pick\">\n");
        pick(b, "Partner is <b>TEAM M</b>", "Route " + m2, "");
        pick(b, "Partner is <b>COASTSIDE CIRCUITS</b>", "Route " + wb, "");
        pick(b, "Partner is <b>TEAM 18233</b>", "Route " + mm, "");
        pick(b, "Our shooter is broken", esc(RouteSet.NO_TIP.title), shortRange(noShot));
        pick(b, "Partner tips our HIVE first, COMPLETE by " + sec(tipBy[0]) + "\u2013" + sec(tipBy[1]) + " s", esc(RouteSet.PARTNER_TIP.title), shortRange(tip2));
        // the "basic" hint only helps when the set holds more than one route
        pick(b, "Anything else", esc(RouteSet.SELF_TIP.title), shortRange(tip1) + (tip1[1].equals(tip1[2]) ? "" : " \u00b7 basic: " + basic));
        b.append("</ol>\n<ul class=\"tips\">\n");
        b.append("<li><b>No camera?</b> Only ").append(esc(RouteSet.SELF_TIP.title)).append(" and ").append(esc(RouteSet.NO_TIP.title)).append(".</li>\n");
        b.append("<li><b>Partner parks at our HIVE end?</b> Press <b>").append(esc(buttonName(Controls.MENU_PARK_SIDE_BUTTON)))
                .append("</b>: we park LEFT, at the corner end (not on TEAM ROUTES: their park is agreed).</li>\n");
        b.append("<li><b>TEAM M or COASTSIDE CIRCUITS?</b> Read their page together (").append(esc(teamPages)).append(").</li>\n");
        b.append("</ul>\n</div>\n<div>\n<h2>On the Auto Route Picker</h2>\n<ol class=\"flow\">\n");
        flow(b, "Autonomous: <b>\"Auto Route Picker\"</b>. 30 s timer ON. INIT.");
        flow(b, "<span class=\"cap\">LB</span><span class=\"cap\">RB</span> set &nbsp; <span class=\"cap\">D-pad \u2195</span> route");
        flow(b, "<span class=\"cap\">D-pad \u2190</span> RED &nbsp; <span class=\"cap\">D-pad \u2192</span> BLUE");
        flow(b, "<span class=\"cap\">" + esc(buttonName(Controls.MENU_PARK_SIDE_BUTTON)) + "</span> park LEFT / RIGHT (as you see it): the <span class=\"ds\">Park</span> line.");
        flow(b, "Place the robot as the <span class=\"ds\">Start</span> line says.");
        flow(b, "<span class=\"ds\">&gt;&gt;&gt; READY</span>: stand back, PLAY.");
        b.append("</ol>\n<p class=\"if\"><span class=\"ds\">&gt;&gt;&gt; REFUSED</span>: the robot will not move. Fix the reason or pick another route.</p>\n");
        b.append("</div>\n</div>\n");
        return new Page("choose-guide", "Choosing the Auto", "Choosing the auto", b.toString());
    }

    /** "12–25" or "7". */
    private static String shortRange(String[] g) {
        return g[1].equals(g[2]) ? g[1] : g[1] + "\u2013" + g[2];
    }

    private static void pick(StringBuilder b, String whenHtml, String whatHtml, String detail) {
        b.append("<li><span class=\"when\">").append(whenHtml).append("</span><span class=\"arrow\">\u2192</span><span class=\"what\">")
                .append(whatHtml).append(detail.isEmpty() ? "" : " <span class=\"det\">" + esc(detail) + "</span>").append("</span></li>\n");
    }

    private static void flow(StringBuilder b, String html) {
        b.append("<li>").append(html).append("</li>\n");
    }

    /** Earliest and latest "tip COMPLETE by" time (s) of a group of routes. */
    private static double[] tipByRange(List<AutoRoute> routes, TimingModel timing, String[] g) {
        double lo = Double.POSITIVE_INFINITY;
        double hi = Double.NEGATIVE_INFINITY;
        for (int i = Integer.parseInt(g[1]); i <= Integer.parseInt(g[2]); i++) {
            RouteAnalysis a = analysis(routes.get(i - 1), timing);
            if (a.partnerTipAssumed() && !Double.isInfinite(a.latestPartnerTipSec())) {
                double t = PartnerTeamRoutes.quotedLatestTip(a);
                lo = Math.min(lo, t);
                hi = Math.max(hi, t);
            }
        }
        return new double[] {lo, hi};
    }

    private static Page routeIndex(List<AutoRoute> routes, TimingModel timing, int firstRoutePage, int m2Page, int wbPage) {
        StringBuilder b = new StringBuilder("<table class=\"index\">\n<thead><tr><th class=\"n\">#</th><th>Route</th>")
                .append("<th>Start (RED / BLUE)</th><th>Ends</th><th>Time</th><th class=\"n\">Points</th><th>Partner Tip Complete By</th>")
                .append("<th class=\"n\">Page</th></tr></thead>\n<tbody>\n");
        String lastGroup = "";
        for (int i = 0; i < routes.size(); i++) {
            AutoRoute r = routes.get(i);
            RouteStepList s = RouteStepList.forBoth(r, timing);
            String g = groupOf(r);
            b.append("<tr").append(g.equals(lastGroup) ? "" : " class=\"first\"").append("><td class=\"n\">").append(i + 1).append("</td><td>")
                    .append(esc(s.menuName())).append("</td><td>").append(esc(s.startTile(Alliance.RED))).append(" / ")
                    .append(esc(s.startTile(Alliance.BLUE))).append("</td><td>").append(esc(s.ending())).append("</td><td>")
                    .append(esc(upperFirst(s.timeText().replace(" of 30 s", "")))).append("</td><td class=\"n\">").append(s.points()).append("</td><td>")
                    .append(esc(tipBy(analysis(r, timing)))).append(esc(teamPageMark(r, m2Page, wbPage))).append("</td><td class=\"n\">")
                    .append(firstRoutePage + i).append("</td></tr>\n");
            lastGroup = g;
        }
        b.append("</tbody>\n</table>\n");
        b.append("<p class=\"caption\">Times are estimates. Points are ours only: LEAVE ").append(GameRules.LEAVE_POINTS).append(", PARK ")
                .append(GameRules.PARK_POINTS).append(", our tip ").append(GameRules.TIP_POINTS).append(". Tip-by times keep ")
                .append(sec(PartnerTeamRoutes.TIP_TEXT_MARGIN_SEC)).append(" s to spare. The Driver Station writes M² as M^2.</p>\n");
        return new Page("route-index", "All " + routes.size() + " Autos at a Glance", "Choosing the auto", b.toString());
    }

    /** A partner team route: ", more: page 10" (its partner page says what else the partner must do); "" for the other routes. */
    private static String teamPageMark(AutoRoute r, int m2Page, int wbPage) {
        if (r.id().equals(PartnerTeamRoutes.M2)) {
            return " (page " + m2Page + ")";
        }
        return r.id().equals(PartnerTeamRoutes.WATER_BEARS) ? " (page " + wbPage + ")" : "";
    }

    /** "\u2013" (none), "Any time" or "19.1 s". */
    private static String tipBy(RouteAnalysis a) {
        if (!a.partnerTipAssumed()) {
            return "\u2013";
        }
        return Double.isInfinite(a.latestPartnerTipSec()) ? "Any time" : sec(PartnerTeamRoutes.quotedLatestTip(a)) + " s";
    }

    // ------------------------------------------------------------------------------------------------ partners

    private static Page partnerPage(List<AutoRoute> routes, TimingModel timing, String teamPages) {
        String[] tip1 = group(routes, RouteSet.SELF_TIP.title);
        String[] tip2 = group(routes, RouteSet.PARTNER_TIP.title);
        String[] noShot = group(routes, RouteSet.NO_TIP.title);
        String[] teams = group(routes, RouteSet.TEAM_ROUTES.title);
        double zoneFree = FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - Footprint.of(ParkPoses.LOW_FACING_FIELD).bounds().maxY;
        double parkDepth = Footprint.of(ParkPoses.LOW_FACING_FIELD).bounds().maxY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
        AutoRoute basic = RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK);
        // range (in) from the ball exit to the UP cell at the route 1 (anchor) start: 40.1 in since the wedges (2026-12-16)
        CellSpec upCell = new FieldModel().cell(Alliance.RED, Side.AUDIENCE);
        double startRange = ShotGeometry.rangeTo(basic.startPose(), BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN, upCell.originX, upCell.originY);
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n");
        b.append("<div class=\"stats\">\n");
        stat(b, oneDecimal(BioBuzzConstants.Robot.LENGTH_IN) + " \u00d7 " + oneDecimal(BioBuzzConstants.Robot.WIDTH_IN) + " in", "mecanum, intake at the front");
        stat(b, GameRules.PRELOAD_POLLEN + " POLLEN", "pre-loads, " + GameRules.POLLEN_CAPACITY + " balls at most");
        stat(b, Math.round(startRange) + " in", "shoots our UP cell from here");
        stat(b, "Camera", "sees the HIVE tags and your tip");
        b.append("</div>\n");
        b.append("<h2>What We Can Do in AUTO</h2>\n<table class=\"md autos\">\n<tr><th>Set</th><th>Our Robot</th><th>From You</th></tr>\n");
        b.append("<tr><td><b>").append(esc(RouteSet.SELF_TIP.title)).append("</b> ").append(shortRange(tip1)).append("</td><td>Tips our HIVE with its ")
                .append(GameRules.PRELOAD_POLLEN).append(" pre-loads from tile ").append(startTile(basic)).append(" (BLUE: ")
                .append(RouteStepList.of(basic, Alliance.BLUE).startTile(Alliance.BLUE)).append(")</td><td>Do not shoot our HIVE first</td></tr>\n");
        b.append("<tr><td><b>").append(esc(RouteSet.PARTNER_TIP.title)).append("</b> ").append(shortRange(tip2))
                .append("</td><td>Waits for its camera to see YOUR tip, then shoots</td><td>Tip, COMPLETE by the time on the right</td></tr>\n");
        b.append("<tr><td><b>").append(esc(RouteSet.NO_TIP.title)).append("</b> ").append(shortRange(noShot))
                .append("</td><td>Leaves the wall and parks</td><td>Nothing</td></tr>\n");
        // 18233 has no page of its own: its tip COMPLETE time goes here
        RouteAnalysis mm = analysis(RouteCatalog.byId(PartnerTeamRoutes.M_AND_MS), timing);
        b.append("<tr><td><b>").append(esc(RouteSet.TEAM_ROUTES.title)).append("</b> ").append(shortRange(teams))
                .append("</td><td>For TEAM M, COASTSIDE CIRCUITS and TEAM 18233</td><td>").append(esc(teamPages))
                .append(". 18233: tip COMPLETE by <b>").append(esc(tipBy(mm))).append("</b>, park at the zone's corner end by ")
                .append(sec(PartnerTeamRoutes.T18233_PARKED_BY_SEC)).append(" s</td></tr>\n</table>\n");
        b.append("<h2>Where We End</h2>\n<ul class=\"plain\">\n");
        b.append("<li><b>PARK</b>: HIVE end of our LOADING ZONE, ").append(oneDecimal(parkDepth)).append(" in deep. ")
                .append(oneDecimal(zoneFree)).append(" in stay free for you.</li>\n");
        b.append("<li><b>Need the HIVE end?</b> Tell us: we can park at the corner end instead, the same depth.</li>\n</ul>\n");
        b.append("</div>\n<div>\n<h2>PARTNER TIP: Your Tip Complete By</h2>\n");
        b.append("<table class=\"md tight\">\n<tr><th class=\"n\">#</th><th>Auto</th><th>Start</th><th class=\"n\">We Wait From</th><th class=\"n\">Complete By</th></tr>\n");
        for (int i = Integer.parseInt(tip2[1]); i <= Integer.parseInt(tip2[2]); i++) {
            AutoRoute r = routes.get(i - 1);
            RouteAnalysis a = analysis(r, timing);
            b.append("<tr><td class=\"n\">").append(i).append("</td><td>").append(esc(RouteMenuNames.of(r)))
                    .append("</td><td>").append(esc(startTile(r))).append("</td><td class=\"n\">").append(sec(PartnerTeamRoutes.waitStart(a)))
                    .append(" s</td><td class=\"n\"><b>").append(esc(tipBy(a))).append("</b></td></tr>\n");
        }
        b.append("</table>\n<p class=\"caption\">RED tiles (BLUE: turned half a turn). Seconds of AUTO, ")
                .append(sec(PartnerTeamRoutes.TIP_TEXT_MARGIN_SEC)).append(" s to spare. No tip seen: we skip the shot and still end.</p>\n");
        b.append("<h2>Tell Us Before the Match</h2>\n<ul class=\"ticks\">\n");
        for (String q : new String[] {"Do you tip our HIVE? When?", "Where do you start and drive?", "Where do you park? Whole LOADING ZONE?"}) {
            tick(b, q);
        }
        b.append("</ul>\n</div>\n</div>\n");
        return new Page("partner", "For Our Alliance Partner", "Alliance partner", b.toString());
    }

    private static void stat(StringBuilder b, String big, String small) {
        b.append("<div class=\"stat\"><b>").append(esc(big)).append("</b><span>").append(esc(small)).append("</span></div>\n");
    }

    /** A partner timeline with more rows than this gets the smaller words (class "dense"). */
    static final int DENSE_TIMELINE_ROWS = 18;

    private static Page partnerTeamPage(String id, String partner, TimingModel timing, int firstRoutePage) {
        AutoRoute route = RouteCatalog.byId(id);
        int n = RouteCatalog.menuNumber(id);
        PartnerTeamRoutes.Facts f = PartnerTeamRoutes.facts(id);
        RouteStepList steps = RouteStepList.forBoth(route, timing);
        boolean m2 = id.equals(PartnerTeamRoutes.M2);
        StringBuilder b = new StringBuilder();
        b.append("<p class=\"meta\">Start RED <b>").append(esc(steps.startTile(Alliance.RED))).append("</b> / BLUE <b>")
                .append(esc(steps.startTile(Alliance.BLUE))).append("</b>&nbsp;&nbsp;\u00b7&nbsp;&nbsp;Ends ").append(esc(steps.ending())).append(", ")
                .append(esc(steps.timeText())).append("&nbsp;&nbsp;\u00b7&nbsp;&nbsp;Pictures: page ").append(firstRoutePage + n - 1)
                .append("&nbsp;&nbsp;\u00b7&nbsp;&nbsp;Named for RED: for BLUE swap rear and audience.</p>\n");
        List<String> must = new ArrayList<String>();
        List<String> mustNot = new ArrayList<String>();
        boolean lateTipSafe = m2 && Double.isNaN(f.noLateTipUntilSec);
        must.add("Tip our HIVE, COMPLETE by <b>" + sec(f.latestTipToTellSec) + " s</b> (plan " + sec(f.tipSec) + " s). We wait until " + sec(f.giveUpSec) + " s."
                + (lateTipSafe ? " A later tip is safe for our robot: we only skip the shot." : ""));
        if (m2) {
            must.add("Be <b>fully in your spot</b> at the rear FLOWER by <b>" + sec(f.partnerInSpotBySec) + " s</b>, coming from the side wall's side.");
            must.add("Shoot your next 4 into the rear cell: it then holds " + (f.shots + 4) + ", no tip.");
            must.add("Park at the corner end of the LOADING ZONE by " + sec(PartnerTeamRoutes.TEAM_M_PARKED_BY_SEC) + " s ("
                    + oneDecimal(f.zoneFreeIn) + " in free).");
            mustNot.add("8th POLLEN into the rear cell before <b>" + sec(f.outOfRearSpillSec) + " s</b>.");
            mustNot.add("Enter your spot before <b>" + sec(f.spotClearBySec) + " s</b>.");
            mustNot.add("Come straight up past the HIVE's corner from <b>" + sec(f.approachFromSec) + " s</b> (" + sec(f.approachFromAfterGiveUpSec)
                    + " s after a give-up) to <b>" + sec(f.approachUntilSec) + " s</b>. We hold beside your spot until <b>" + sec(f.holdUntilSec) + " s</b>.");
            if (!lateTipSafe) {
                mustNot.add("Tip late: after " + sec(f.latestTipToTellSec) + " s, wait until <b>" + sec(f.noLateTipUntilSec) + " s</b>.");
            }
        } else {
            must.add("Be <b>parked by " + sec(f.partnerParkedBySec) + " s</b>: HIVE end of the zone, on our alliance wall, at most <b>"
                    + oneDecimal(f.partnerZoneDepthIn) + " in</b> deep.");
            mustNot.add("Still be crossing at " + sec(f.partnerParkedBySec) + " s: we drive through from " + sec(f.inPartnerCrossingSec) + " s.");
            mustNot.add("Reach more than " + oneDecimal(f.partnerZoneDepthIn) + " in into the zone: we park " + oneDecimal(f.parkGapIn) + " in from you.");
        }
        b.append("<div class=\"cols2 boxes\">\n<div class=\"box-must\"><h3>").append(esc(partner)).append(" Must</h3>\n<ul>\n");
        for (String s : must) {
            b.append("<li>").append(s).append("</li>\n");
        }
        b.append("</ul>\n</div>\n<div class=\"box-must never\"><h3>").append(esc(partner)).append(" Must Not</h3>\n<ul>\n");
        for (String s : mustNot) {
            b.append("<li>").append(s).append("</li>\n");
        }
        b.append("</ul>\n</div>\n</div>\n");
        List<Object[]> rows = new ArrayList<Object[]>();
        for (RouteStepList.Line l : steps.lines()) {
            // what our drive team must watch at a FLOWER (a collect skipped after no shot) is on the route page, not for the partner
            String text = RouteStepList.withoutDriveTeamNotes(l.text);
            if (l.number == 1) {
                text = "Start in tile " + steps.startTile(Alliance.RED) + " (BLUE: " + steps.startTile(Alliance.BLUE) + ")";
            }
            rows.add(new Object[] {l.startSec, l.endSec, "", step(l, text)});
        }
        if (m2) {
            rows.add(new Object[] {0.0, PartnerTeamRoutes.TEAM_M_FIRST_VOLLEY_END_SEC, "First volley into the audience cell", ""});
            rows.add(new Object[] {f.tipSec, f.tipSec, "HIVE tipped: the rear cell is UP", ""});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_CORRIDOR_FROM_SEC, PartnerTeamRoutes.TEAM_M_CORRIDOR_TO_SEC,
                    "Drives up our side corridor (between the HIVE and our alliance wall)", ""});
            rows.add(new Object[] {f.partnerInSpotBySec, f.partnerInSpotBySec,
                    "<b>Fully in its spot</b> in front of the rear FLOWER", ""});
            rows.add(new Object[] {f.spotClearSec, f.spotClearSec, "", event("Out of TEAM M's spot")});
            rows.add(new Object[] {f.approachFromSec, f.approachFromSec, "", event("Beside TEAM M's way into its spot until "
                    + sec(f.approachUntilSec) + " s")});
            rows.add(new Object[] {f.outOfRearSpillSec, f.outOfRearSpillSec, "", event("Out of where the rear cell's POLLEN land")});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_FOURTH_REAR_SHOT_SEC, PartnerTeamRoutes.TEAM_M_FOURTH_REAR_SHOT_SEC,
                    "4th shot into the rear cell at the earliest (" + (f.shots + 4) + " POLLEN: no tip)", ""});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_REAR_TIP_SEC, PartnerTeamRoutes.TEAM_M_REAR_TIP_SEC,
                    "Their next " + (GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD - f.shots - 4) + " POLLEN tip the rear cell ("
                            + GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD + " in it; our robot is far away)", ""});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_PARKED_BY_SEC, PartnerTeamRoutes.TEAM_M_PARKED_BY_SEC,
                    "<b>Parked</b> at the corner end of the LOADING ZONE", ""});
        } else {
            rows.add(new Object[] {f.tipSec, f.tipSec, "HIVE tipped: the rear cell is UP", ""});
            rows.add(new Object[] {PartnerTeamRoutes.COASTSIDE_CROSSING_FROM_SEC, f.partnerParkedBySec,
                    "Crossing: drives past the rear-wall end of the HIVE into our LOADING ZONE", ""});
            rows.add(new Object[] {f.partnerParkedBySec, f.partnerParkedBySec, "<b>Parked</b> at the zone's HIVE end", ""});
            rows.add(new Object[] {f.inPartnerCrossingSec, f.inPartnerCrossingSec, "", event("Enters the crossing of COASTSIDE CIRCUITS")});
        }
        // by start time; at the same start a single moment ("0") before a span ("0 to 5"), then the partner before our robot
        Collections.sort(rows, (x, y) -> {
            int c = Double.compare((Double) x[0], (Double) y[0]);
            if (c != 0) {
                return c;
            }
            boolean xSpan = (Double) x[1] - (Double) x[0] >= 0.05;
            boolean ySpan = (Double) y[1] - (Double) y[0] >= 0.05;
            if (xSpan != ySpan) {
                return xSpan ? 1 : -1;
            }
            boolean xOurs = ((String) x[2]).isEmpty();
            boolean yOurs = ((String) y[2]).isEmpty();
            return xOurs == yOurs ? 0 : xOurs ? 1 : -1;
        });
        // the partner and our robot at the same times share one row
        for (int i = rows.size() - 1; i > 0; i--) {
            Object[] a = rows.get(i - 1);
            Object[] c = rows.get(i);
            boolean sameTime = Math.abs((Double) a[0] - (Double) c[0]) < 0.05 && Math.abs((Double) a[1] - (Double) c[1]) < 0.05;
            if (sameTime && ((String) a[3]).isEmpty() && ((String) c[2]).isEmpty()) {
                a[3] = c[3];
                rows.remove(i);
            }
        }
        // a long timeline: a little smaller words, so the page still fits
        b.append("<h2>Timeline</h2>\n<table class=\"md timeline").append(rows.size() > DENSE_TIMELINE_ROWS ? " dense" : "")
                .append("\">\n<tr><th>Match Clock</th><th>AUTO (s)</th><th>").append(esc(partner))
                .append("</th><th>Our Robot</th></tr>\n");
        for (Object[] r : rows) {
            double t0 = (Double) r[0];
            double t1 = (Double) r[1];
            boolean span = t1 - t0 >= 0.05;
            b.append("<tr><td>").append(span ? clock(t0) + "\u2013" + clock(t1) : clock(t0)).append("</td><td>")
                    .append(span ? sec(t0) + "\u2013" + sec(t1) : sec(t0)).append("</td><td>").append(r[2]).append("</td><td>").append(r[3])
                    .append("</td></tr>\n");
        }
        b.append("</table>\n");
        b.append("<p class=\"caption\">AUTO runs 2:30 to 2:00 on the match clock. Partner rows come from their match video.</p>\n");
        String title = "Route " + n + " " + RouteStepList.printName(RouteMenuNames.of(route).split(":")[0]) + " with " + partner;
        return new Page("partner-" + (m2 ? "m2" : "water-bears"), title, "Alliance partner", b.toString());
    }

    /** A numbered step: its number badge and its words, the words lined up after the badge when they wrap. */
    private static String step(RouteStepList.Line line, String text) {
        return "<div class=\"st\">" + badge(line) + "<span class=\"stx\">" + stepHtml(text) + "</span></div>";
    }

    /**
     * A step number in a column of fixed width, so the words of every step start at the same place; filled in its step's color (the
     * same as on the route picture), white digits.
     */
    static String badge(RouteStepList.Line line) {
        String c = RouteSvgRenderer.kindColor(line.kind, line.text.startsWith("Collect FLOWER"));
        return "<span class=\"bcol\"><span class=\"badge" + (line.number >= 10 ? " two" : "") + "\" style=\"background: " + c + "; border-color: " + c
                + "; color: #FFFFFF\">" + line.number + "</span></span>";
    }

    /** Step words as HTML: a tile name never breaks from the word "tile" or "BLUE:" in front of it. */
    static String stepHtml(String text) {
        return esc(text).replaceAll("(tile|BLUE:|BLUE|RED|corner|to|in) ([A-F][1-6])\\b", "$1&nbsp;$2");
    }

    /** Something that happens with no step of its own (bold, the same on both partner pages). */
    private static String event(String text) {
        return "<span class=\"ev\">" + esc(text) + "</span>";
    }

    // ------------------------------------------------------------------------------------------------ route pages

    /** The key of every symbol on the route pictures, once, before the route pages. */
    private static Page routeKey(List<AutoRoute> routes, TimingModel timing) {
        StringBuilder b = new StringBuilder("<div class=\"cols2 wide-left\">\n<div>\n<h2>Symbols</h2>\n<div class=\"legend key\">");
        b.append(inlineSvg(RouteSvgRenderer.renderKey(routes, Alliance.RED, timing, KEY_COLUMNS), "key")).append("</div>\n</div>\n<div>\n");
        b.append("<h2>How to Read It</h2>\n<ul class=\"plain big\">\n");
        b.append("<li>Each route page shows the route twice: <b>RED</b> left, <b>BLUE</b> right (turned half a turn).</li>\n");
        b.append("<li>The <b>numbers</b> on the field are the steps in the list below the pictures.</li>\n");
        b.append("<li>Times are <b>seconds of AUTO</b>, and estimates.</li>\n");
        b.append("<li>A red line at the steps: a FLOWER collect the robot skips if the shot before it is skipped (it must come empty).</li>\n");
        b.append("<li>A FLOWER collect: shovel out, straight in slowly, a short wait with the intake on, straight out.</li>\n");
        b.append("</ul>\n</div>\n</div>\n");
        return new Page("route-key", "Reading a Route Page", "Route pages", b.toString());
    }

    private static Page routePage(AutoRoute route, TimingModel timing, int m2Page, int wbPage) {
        int n = RouteCatalog.menuNumber(route.id());
        RouteStepList steps = RouteStepList.forBoth(route, timing);
        StringBuilder b = new StringBuilder();
        String facts = "<span class=\"lbl\">Ends:</span> <b>" + esc(steps.ending()) + "</b>&nbsp;&nbsp;|&nbsp;&nbsp;"
                + esc(upperFirst(steps.timeText())) + "&nbsp;&nbsp;|&nbsp;&nbsp;<b>" + steps.points() + "</b>"
                + esc(steps.pointsText().substring(String.valueOf(steps.points()).length()));
        b.append("<p class=\"place\"><span class=\"lbl\">Place:</span> ").append(stepHtml(steps.placeText())).append("</p>\n");
        b.append("<div class=\"pair\">\n");
        for (Alliance a : new Alliance[] {Alliance.RED, Alliance.BLUE}) {
            b.append("<figure class=\"").append(a.name().toLowerCase(Locale.ROOT)).append("\"><figcaption>").append(a).append(" alliance")
                    .append(" <span>(start tile ").append(esc(steps.startTile(a))).append(")</span></figcaption>")
                    .append(inlineSvg(RouteSvgRenderer.renderField(route, a, timing), "r" + n + a.name().toLowerCase(Locale.ROOT).charAt(0)))
                    .append("</figure>\n");
        }
        b.append("</div>\n");
        if (!steps.partnerNote().isEmpty()) {
            b.append("<p class=\"partner-note\"><span class=\"lbl\">Partner:</span> ").append(esc(steps.partnerNoteShort()))
                    .append(esc(teamNote(route, m2Page, wbPage))).append("</p>\n");
        }
        // one list for both pictures, in 3 columns (filled top to bottom); the time at the right of each step
        boolean full = false;
        for (RouteStepList.Line l : steps.lines()) {
            full |= RouteStepList.skipsFlowerIfNoShot(l.text);
        }
        b.append("<p class=\"steps-head\"><b>Steps</b> <i>RED and BLUE \u00b7 seconds of AUTO</i>")
                .append(full ? "<span class=\"full\">" + esc(RouteStepList.FULL_NOTE) + "</span>" : "").append("</p>\n");
        b.append("<ol class=\"steps\" style=\"--rows: ").append((steps.lines().size() + 2) / 3).append("\">\n");
        for (RouteStepList.Line l : steps.lines()) {
            b.append("<li>").append(badge(l)).append("<span class=\"stx\">").append(stepHtml(l.text)).append("</span><span class=\"t\">")
                    .append(esc(l.timeText().replace("-", "\u2013"))).append("</span></li>\n");
        }
        b.append("</ol>\n");
        // the symbols are explained once, on the key page before the route pages
        return new Page("route-" + n, steps.title(), "Route " + n, "<div class=\"route-layout\">\n" + b + "</div>\n", facts);
    }

    /**
     * A partner team route: what the partner must also do (the times are on its partner page, from the same code), after the tip-by
     * line. "" for the other routes.
     */
    static String teamNote(AutoRoute route, int m2Page, int wbPage) {
        if (route.id().equals(PartnerTeamRoutes.M2)) {
            PartnerTeamRoutes.Facts f = PartnerTeamRoutes.facts(PartnerTeamRoutes.M2);
            return " TEAM M: be in your spot by " + sec(f.partnerInSpotBySec) + " s, coming from the side wall's side (page " + m2Page + ").";
        }
        if (route.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
            PartnerTeamRoutes.Facts f = PartnerTeamRoutes.facts(PartnerTeamRoutes.WATER_BEARS);
            return " COASTSIDE CIRCUITS: parked by " + sec(f.partnerParkedBySec) + " s (page " + wbPage + ").";
        }
        if (route.id().equals(PartnerTeamRoutes.M_AND_MS)) {
            // 18233 tips first (2026-12-14): where and by when it parks, NEEDS 18233's OK
            return " TEAM 18233: parked at the zone's corner end by " + sec(PartnerTeamRoutes.T18233_PARKED_BY_SEC) + " s (NEEDS 18233's OK);"
                    + " we use the rear cell, the rear FLOWER and the zone's HIVE end.";
        }
        return "";
    }

    // ------------------------------------------------------------------------------------------------ messages, judges, log

    private static Page driverStationPage(Sources src) {
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n<h2>Auto Route Picker</h2>\n<table class=\"md msg\">\n");
        msg(b, "`>>> READY`", "Place the robot, stand back, PLAY.");
        msg(b, "`>>> REFUSED:` and a reason", "It will not move. Fix the reason or pick another route.");
        msg(b, "`Camera ...` line", "Fix the camera before PLAY.");
        msg(b, "`Set 1/4: ...`", "**LB / RB** change the set, **D-pad up / down** the route.");
        msg(b, "`Park: ...`", "**" + buttonName(Controls.MENU_PARK_SIDE_BUTTON) + "** parks at the other end of the LOADING ZONE (LEFT / RIGHT as you see it). "
                + "`not offered` = that end fails the route check. `fixed` = a TEAM ROUTE.");
        msg(b, "`PROBLEM` during the run", "The route skips that step and goes on. Write it in the match log, word for word. Press STOP only if the robot is unsafe.");
        b.append("</table>\n</div>\n<div>\n<h2>BioBuzzRobot: Waiting and Stopped</h2>\n");
        b.append("<p class=\"lead\"><span class=\"ds\">Waiting:</span> the feeder pauses until it clears. <span class=\"ds\">Stopped:</span> ")
                .append("you drive; press <b>").append(esc(buttonName(Controls.SHOOT_BUTTON))).append("</b> again to retry.</p>\n");
        b.append("<table class=\"md msg\">\n");
        // the README table, its first (words) and last (what to do) columns
        for (String line : MarkdownText.section(src.readme, "Waiting and Stopped").split("\n")) {
            String[] c = line.split("\\|");
            if (line.startsWith("|") && c.length >= 4 && !c[1].trim().equals("Word") && !c[1].trim().startsWith("---")) {
                msg(b, c[1].trim(), c[c.length - 1].trim().isEmpty() ? c[c.length - 2].trim() : c[c.length - 1].trim());
            }
        }
        b.append("</table>\n</div>\n</div>\n");
        return new Page("driver-station", "Driver Station Messages", "At the field", b.toString());
    }

    /** A table row: what the screen says, what to do (both Markdown). */
    private static void msg(StringBuilder b, String seenMd, String doMd) {
        b.append("<tr><td>").append(MarkdownText.inline(seenMd)).append("</td><td>").append(MarkdownText.inline(doMd)).append("</td></tr>\n");
    }

    private static Page troubleshootingPage(Sources src) {
        StringBuilder b = new StringBuilder("<div class=\"cols2 wide-left\">\n<div>\n<h2>If You See This</h2>\n<table class=\"md msg\">\n");
        String jam = ControllerBindings.jamButtons();
        msg(b, "A TeleOp refuses INIT", "Fix the setting it names, or **Revert** it on Kinetic.");
        msg(b, "No OpModes listed", "Build and deploy again.");
        msg(b, "`LEGACY drive`, `odometry failed`", "Check the Pinpoint cable (I2C bus 3). Use \"Manual TeleOp\".");
        msg(b, "`NO Limelight`, `NOT_CONNECTED`", "Blue USB 3 port. Wait 20 s after power-on.");
        msg(b, "Camera sees no tags", "Redo the exposure under the field lights, then the camera check.");
        msg(b, "Will not shoot", "Read the `Waiting:` or `Stopped:` line.");
        msg(b, "Flywheel slow", "Fresh battery. Check the flywheel encoder cable.");
        msg(b, "Light dark, or `Light: not in the configuration`", "Servo `light`, Control Hub servo port 5.");
        msg(b, "`NO GATE SERVO`, gate arm still", "Servo `gate`, Control Hub servo port 4, servo mode. Run \"Gate Servo Setup\".");
        msg(b, "`NO SHOVEL SERVO`, shovel still", "Servo `shovel`, Control Hub servo port 3, servo mode. Run \"Shovel Servo Setup\".");
        msg(b, "POLLEN jammed", "Hold **" + jam.replace(" or ", "** or **") + "**. At the intake: **A**.");
        msg(b, "Shots high or short (Manual)", "**D-pad up / down** until it scores. Write the speed down.");
        msg(b, "`IMU LOST` (long buzz)", "Robot-relative drive until the gyro is back. Tell a mentor.");
        msg(b, "`Position` stays `UNKNOWN`", "Back of the robot toward the HIVE (2+ tags).");
        msg(b, "\"Park refused\"", "Let the camera see tags. Try again from open floor.");
        msg(b, "Wrong side after a tip", "Let go of **" + buttonName(Controls.SHOOT_BUTTON) + "**. Camera check after the match.");
        b.append("</table>\n</div>\n<div>\n<h2>Camera Check</h2>\n<ol class=\"flow\">\n");
        flow(b, "Robot at the start: RED tile C1, front on the audience wall (BLUE: D6, rear wall).");
        flow(b, "TeleOp <b>\"Limelight Diagnostic\"</b>. INIT, alliance, PLAY. It does not drive.");
        flow(b, "<span class=\"ds\">Frame OK</span> and <span class=\"ds\">CLUSTER ... UP tags=4</span>.");
        flow(b, "Position error within about 1 in. Range = tape to the HIVE foot line + 3 in.");
        b.append("</ol>\n<p class=\"if\">Still wrong? Tell a mentor.</p>\n</div>\n</div>\n");
        return new Page("troubleshooting", "Quick Troubleshooting", "At the field", b.toString());
    }

    /** One row of the light page: a color dot, how it shows, what it means in TELEOP and in AUTO. */
    private static void lightRow(StringBuilder b, String css, String look, String teleOp, String auto) {
        b.append("<tr><td><span class=\"dot\" style=\"background:").append(css).append("\"></span> ").append(esc(look))
                .append("</td><td>").append(esc(teleOp)).append("</td><td>").append(esc(auto)).append("</td></tr>\n");
    }

    /** The goBILDA RGB indicator light: what each color means (LightPattern picks them; the most important state wins). */
    private static Page lightPage() {
        // a legend: the dots keep the light's real colors (like the route legends keep the game's)
        StringBuilder b = new StringBuilder("<h2>Read the Light</h2>\n<div class=\"legend light-key\">\n<table class=\"md light\">\n<tr><th>Light</th><th>TELEOP</th><th>AUTO</th></tr>\n");
        lightRow(b, "#d32f2f", "Red, fast flash", "An assist gave up: let go of the button. Or a loop error: sticks only.", "The route stopped.");
        lightRow(b, "#43a047", "Green, fast flash", "Shooting.", "Shooting.");
        lightRow(b, "#fdd835", "Yellow, flashing", "Auto-score aiming and spinning up.", "Waiting for the partner's tip.");
        lightRow(b, "#8e24aa", "Violet", "FLOWER collect (flashing: shovel by hand).", "FLOWER collect (shovel out).");
        lightRow(b, "#29b6f6", "Azure", "Park assist: flashing while driving, solid when parked.", "Parking (flashing).");
        lightRow(b, "#ffffff", "White, flashing", "Last " + Math.round(GameRules.TELEOP_DURATION_SEC - BioBuzzConstants.Light.END_GAME_FROM_SEC) + " s: go park (shown over everything for its first "
                + Math.round(BioBuzzConstants.Light.END_GAME_ALERT_SEC) + " s).", "");
        lightRow(b, "#fb8c00", "Orange", "Position not known: assists refuse. Let the camera see HIVE tags.", "Fast flash in INIT: REFUSED, read the screen.");
        lightRow(b, "#43a047", "Green, solid", "", "Route done.");
        lightRow(b, "#1e88e5", "Red or blue, solid", "Our alliance color: ready, nothing running.", "Ready in INIT; driving the route.");
        b.append("</table>\n</div>\n<p class=\"if\">The most important state wins (top of the table first). Dark light: see Quick Troubleshooting.</p>\n");
        return new Page("light", "Indicator Light", "At the field", b.toString());
    }

    private static Page judgesPage(Sources src, List<AutoRoute> routes, TimingModel timing) {
        int errors = 0;
        for (AutoRoute r : routes) {
            for (Issue i : RouteValidator.check(r)) {
                if (i.isError()) {
                    errors++;
                }
            }
        }
        StringBuilder b = new StringBuilder("<div class=\"stats wide\">\n");
        stat(b, String.valueOf(routes.size()), "autos, in " + groups(routes).size() + " sets");
        stat(b, errors == 0 ? "0" : String.valueOf(errors), "rule errors in the route checker");
        stat(b, oneDecimal(BioBuzzConstants.Robot.LENGTH_IN) + " \u00d7 " + oneDecimal(BioBuzzConstants.Robot.WIDTH_IN) + " in", "mecanum robot, wedges at the front");
        stat(b, BioBuzzConstants.Shooter.MANUAL_TARGET_TPS + "", "flywheel ticks/s by hand");
        b.append("</div>\n<div class=\"cols3\">\n");
        b.append(card("Sensors", false,
                "**Limelight 3A** reads the HIVE AprilTags: where we are, which cell is UP, when it tips",
                "**goBILDA Pinpoint** odometry and **Pedro Pathing** follow the planned paths",
                "**Gyro** for field-centric driving, **flywheel encoder** for the shot",
                "A **gate arm** holds the POLLEN; it opens only while the robot stands still (tip wait or aim), never while moving"));
        b.append(card("AUTO", false,
                "We pick the auto with our partner before each match",
                "Each auto is one entry in the code: simulated, timed, drawn and checked against the rules",
                "A PARTNER TIP auto waits until the camera **sees** the tip"));
        b.append(card("TeleOp", false,
                "Hold **" + buttonName(Controls.SHOOT_BUTTON) + "**: drive to a safe spot, aim with the camera, shoot",
                "Hold **" + buttonName(Controls.FLOWER_BUTTON) + "** at a FLOWER: line up, put the shovel out and collect its POLLEN",
                "Hold **" + buttonName(Controls.PARK_BUTTON) + "**: park in our LOADING ZONE",
                // feeder power and the s per POLLEN it gives; pre-spin = flywheel up before RT
                "Feeder at " + ControllerBindings.num(BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER) + " power: about "
                        + String.format(Locale.US, "%.2f", BioBuzzConstants.Auto.TIME_PER_SHOT_SEC)
                        + " s per POLLEN. The flywheel pre-spins when the camera sees our UP cell",
                "Backup TeleOp drives and shoots by hand",
                "Laptop unit tests and a robot check after every change"));
        b.append("</div>\n");
        return new Page("judges", "Robot at a Glance for Judges", "Judges", b.toString());
    }

    private static Page matchLogPage() {
        StringBuilder b = new StringBuilder("<table class=\"log\">\n<thead><tr>");
        String[] cols = {"Match", "Alliance", "Partner", "Route #", "Partner Tip Complete At", "AUTO Result", "Score", "Problems and Notes"};
        for (String c : cols) {
            b.append("<th>").append(c).append("</th>");
        }
        b.append("</tr></thead>\n<tbody>\n");
        for (int i = 0; i < 15; i++) {
            b.append("<tr>");
            for (int c = 0; c < cols.length; c++) {
                b.append("<td></td>");
            }
            b.append("</tr>\n");
        }
        b.append("</tbody>\n</table>\n<p class=\"caption\">Write every PROBLEM line word for word. Give this page to the programmers.</p>\n");
        return new Page("match-log", "Match Log", "Notes", b.toString());
    }

    // ------------------------------------------------------------------------------------------------ helpers

    /** The Xbox name of a button set in Controls, e.g. "D-pad up". */
    private static String buttonName(org.firstinspires.ftc.teamcode.config.Button b) {
        return b == null ? "(not set)" : Control.of(b).shortName;
    }

    private static RouteAnalysis analysis(AutoRoute r, TimingModel timing) {
        AutoRoute red = r.forAlliance(Alliance.RED);
        return RouteAnalysis.of(red, new org.firstinspires.ftc.teamcode.logic.field.FieldModel(), timing);
    }

    private static String startTile(AutoRoute r) {
        return RouteStepList.of(r, Alliance.RED).startTile(Alliance.RED);
    }

    /**
     * An SVG ready to sit inside the page: no fixed size (CSS sets the width) and every id given {@code prefix}, so the many pictures on
     * one page do not share ids.
     */
    static String inlineSvg(String svg, String prefix) {
        String s = svg.replaceFirst("<\\?xml[^>]*>\\s*", "");
        s = s.replaceAll("(?s)<title>.*?</title>\\s*", "");  // hover notes of the steps: never printed, and too technical
        int end = s.indexOf('>');
        String root = s.substring(0, end).replaceAll("\\s(width|height)=\"[^\"]*\"", "");
        s = root + s.substring(end);
        s = s.replaceAll("id=\"([^\"]+)\"", "id=\"" + prefix + "-$1\"");
        s = s.replace("url(#", "url(#" + prefix + "-");
        s = s.replaceAll("href=\"#", "href=\"#" + prefix + "-");
        java.util.regex.Matcher m = java.util.regex.Pattern.compile("aria-labelledby=\"([^\"]+)\"").matcher(s);
        StringBuffer sb = new StringBuffer();
        while (m.find()) {
            StringBuilder ids = new StringBuilder();
            for (String id : m.group(1).trim().split("\\s+")) {
                ids.append(ids.length() == 0 ? "" : " ").append(prefix).append('-').append(id);
            }
            m.appendReplacement(sb, "aria-labelledby=\"" + ids + "\"");
        }
        m.appendTail(sb);
        return sb.toString().trim();
    }

    /** AUTO seconds as the match clock: 8.5 -> "2:21.5" (AUTO starts at 2:30). */
    static String clock(double autoSec) {
        double left = 150.0 - autoSec;
        int min = (int) Math.floor(left / 60.0 + 1e-9);
        double s = left - 60.0 * min;
        String ss = sec(s);
        if (s < 10.0 - 1e-9) {
            ss = "0" + ss;
        }
        return min + ":" + ss;
    }

    static String sec(double v) {
        String s = String.format(Locale.ROOT, "%.1f", v);
        return s.endsWith(".0") ? s.substring(0, s.length() - 2) : s;
    }

    private static String oneDecimal(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }

    static String esc(String s) {
        return MarkdownText.esc(s);
    }

    private static String upperFirst(String s) {
        return s.isEmpty() ? s : Character.toUpperCase(s.charAt(0)) + s.substring(1);
    }

    /** Marks a page whose content is taller than the page (the render script reads the mark with a headless browser). */
    private static final String OVERFLOW_CHECK = "window.addEventListener('load', function () {\n"
            + "  var bad = [];\n"
            + "  document.querySelectorAll('section.page').forEach(function (p) {\n"
            + "    var c = p.querySelector('.content');\n"
            + "    if (c && c.scrollHeight > c.clientHeight + 1) { p.setAttribute('data-overflow', 'yes'); bad.push(p.getAttribute('data-page')); }\n"
            + "  });\n"
            + "  document.body.setAttribute('data-overflow-pages', bad.join(' '));\n"
            + "});\n";

    /** Least height (in) of the two field pictures: they print at least {@link #MIN_FIELD_WIDTH_IN} wide. */
    static double minFieldHeightIn() {
        return MIN_FIELD_WIDTH_IN * RouteSvgRenderer.FIELD_VIEW_HEIGHT_PX / RouteSvgRenderer.FIELD_VIEW_WIDTH_PX;
    }

    private static final String CSS = ""
            + "@font-face { font-family: 'Roboto'; src: url('fonts/Roboto-Regular.ttf') format('truetype'); font-weight: normal; font-style: normal; }\n"
            + "@font-face { font-family: 'Roboto'; src: url('fonts/Roboto-Bold.ttf') format('truetype'); font-weight: bold; font-style: normal; }\n"
            + "@font-face { font-family: 'Roboto'; src: url('fonts/Roboto-Italic.ttf') format('truetype'); font-weight: normal; font-style: italic; }\n"
            + "@font-face { font-family: 'Roboto'; src: url('fonts/Roboto-BoldItalic.ttf') format('truetype'); font-weight: bold; font-style: italic; }\n"
            + "@page { size: 11in 8.5in; margin: 0.3in; }\n"
            + "@page :first { margin: 0; }\n"
            + "* { box-sizing: border-box; }\n"
            + "html, body { margin: 0; padding: 0; }\n"
            + "body { font-family: Roboto, Helvetica, Arial, sans-serif; font-size: 11pt; line-height: 1.3; color: " + INK + "; -webkit-print-color-adjust: exact; print-color-adjust: exact; }\n"
            + ".page { position: relative; width: 10.4in; height: 7.86in; overflow: hidden; page-break-after: always; break-after: page; }\n"
            + ".page:last-of-type { page-break-after: auto; break-after: auto; }\n"
            + ".page > header { position: absolute; top: 0.04in; left: 0; right: 0; height: 0.72in; border-bottom: 0.75pt solid " + LINE + "; }\n"
            + ".kicker { display: block; font-size: 9pt; font-weight: bold; letter-spacing: 0.14em; color: " + MUTED + "; }\n"
            + ".kicker::before { content: ''; display: inline-block; width: 7pt; height: 7pt; border-radius: 1.5pt; background: " + ACCENT + "; margin-right: 5pt; vertical-align: -0.5pt; }\n"
            + ".page > header h1 { font-size: 24pt; font-weight: bold; color: " + INK + "; margin: 0.04in 0 0; line-height: 1.15; white-space: nowrap; letter-spacing: -0.01em; }\n"
            + ".page > header .facts { position: absolute; top: 0; right: 0; font-size: 10pt; color: " + MUTED + "; white-space: nowrap; }\n"
            + ".page > header .facts b { color: " + INK + "; }\n"
            + ".content { position: absolute; top: 0.9in; bottom: 0.32in; left: 0; right: 0; overflow: hidden; }\n"
            + ".content > :last-child { margin-bottom: 0; }\n"
            + ".page > footer { position: absolute; bottom: 0; left: 0; right: 0; height: 0.22in; font-size: 9pt; color: " + MUTED + "; display: flex; justify-content: space-between; align-items: flex-end; }\n"
            + ".page > footer .pg { font-weight: bold; color: " + INK + "; font-size: 10pt; }\n"
            + "h2 { font-size: 9pt; font-weight: bold; letter-spacing: 0.12em; text-transform: uppercase; color: " + MUTED + "; margin: 12pt 0 5pt; line-height: 1.2; }\n"
            + "h2:first-child { margin-top: 0; }\n"
            + "h3 { font-size: 11pt; font-weight: bold; color: " + INK + "; margin: 0 0 4pt; }\n"
            + "p { margin: 0 0 4pt; }\n"
            + "b, strong { color: " + INK + "; }\n"
            + "ul, ol { margin: 0 0 4pt; padding-left: 15pt; }\n"
            + "li { margin: 0 0 3pt; }\n"
            + "li::marker { color: " + MUTED + "; }\n"
            + ".caption { font-size: 9pt; color: " + MUTED + "; margin-top: 4pt; }\n"
            + ".lbl { font-weight: bold; color: " + INK + "; }\n"
            + ".ds { font-style: normal; font-size: 0.92em; background: " + SURFACE + "; border: 0.75pt solid " + LINE + "; padding: 0 3pt; border-radius: 3pt; white-space: nowrap; margin: 0 1pt; }\n"
            + ".cap { display: inline-block; min-width: 18pt; text-align: center; font-weight: bold; font-size: 9.5pt; background: " + INK + "; color: #FFFFFF; border-radius: 3pt; padding: 0.5pt 4pt; margin-right: 6pt; white-space: nowrap; }\n"
            + "ul.plain { list-style: none; padding-left: 0; }\n"
            + "ul.plain > li { padding-left: 10pt; position: relative; margin-bottom: 5pt; }\n"
            + "ul.plain > li::before { content: ''; position: absolute; left: 0; top: 5pt; width: 4pt; height: 4pt; border-radius: 2pt; background: " + ACCENT + "; }\n"
            + "ul.ticks, ol.ticks { list-style: none; padding-left: 0; }\n"
            + ".ticks > li { position: relative; padding-left: 18pt; margin-bottom: 6pt; }\n"
            + ".box { position: absolute; left: 0; top: 0.5pt; width: 10pt; height: 10pt; border: 1.2pt solid " + INK + "; border-radius: 2.5pt; background: #FFFFFF; }\n"
            + "ul.keys { list-style: none; padding-left: 0; }\n"
            + "ul.keys > li { margin-bottom: 6pt; }\n"
            + ".cols2 { display: flex; gap: 0.4in; }\n"
            + ".cols2 > div { flex: 1 1 0; min-width: 0; }\n"
            + ".cols2.wide-left > div:first-child { flex: 1.25 1 0; }\n"
            + ".cols3 { display: flex; gap: 0.3in; }\n"
            + ".cols3 > .card { flex: 1 1 0; min-width: 0; }\n"
            + ".card { border-top: 2.5pt solid " + INK + "; padding-top: 8pt; }\n"
            + ".card h2 { margin-top: 0; }\n"
            + ".card h2 ~ h2 { margin-top: 14pt; }\n"
            + ".if { margin-top: 14pt; font-size: 10.5pt; padding: 6pt 10pt; background: " + SURFACE + "; border-radius: 4pt; display: inline-block; }\n"
            + ".lead { font-size: 10pt; color: " + MUTED + "; }\n"
            + "table { border-collapse: collapse; }\n"
            + "table.md, table.index, table.log { width: 100%; }\n"
            + "table.md { font-size: 10pt; margin-bottom: 4pt; }\n"
            + "th { color: " + MUTED + "; font-weight: bold; font-size: 9pt; letter-spacing: 0.08em; text-transform: uppercase; text-align: left; vertical-align: bottom; border-bottom: 1.2pt solid " + INK + "; }\n"
            + "table.md th, table.md td { padding: 2.5pt 0.08in 2.5pt 0; vertical-align: top; text-align: left; border-bottom: 0.75pt solid " + LINE + "; }\n"
            + "table.tight td, table.tight th { padding: 1.5pt 0.08in 1.5pt 0; }\n"
            + "td.n, th.n { text-align: right; }\n"
            + "table.autos td:first-child { white-space: nowrap; }\n"
            + "table.msg td:first-child { width: 42%; padding-right: 10pt; }\n"
            + "table.light td:first-child { width: 28%; white-space: nowrap; }\n"
            + ".dot { display: inline-block; width: 9pt; height: 9pt; border-radius: 50%; border: 0.75pt solid " + MUTED + "; vertical-align: -1pt; margin-right: 4pt; }\n"
            + "#cover { width: 11in; height: 8.5in; background: #FFFFFF; }\n"
            + "#cover .content { top: 0; bottom: 0; }\n"
            + ".cover-bar { position: absolute; left: 0; top: 0; bottom: 0; width: 0.32in; background: " + ACCENT + "; }\n"
            + ".cover-block { position: absolute; left: 0.9in; top: 2.0in; width: 4.6in; }\n"
            + ".cover-team { font-size: 11pt; font-weight: bold; letter-spacing: 0.18em; color: " + MUTED + "; margin: 0; }\n"
            + ".cover-title { font-size: 54pt; font-weight: bold; line-height: 1.0; margin: 0.12in 0 0.2in; letter-spacing: -0.02em; }\n"
            + ".cover-sub { font-size: 15pt; line-height: 1.45; margin: 0; }\n"
            + ".cover-note { font-size: 11pt; color: " + MUTED + "; margin: 0.35in 0 0; }\n"
            + ".contents { position: absolute; left: 5.4in; top: 0.85in; width: 5.1in; }\n"
            + "table.toc { width: 100%; font-size: 13pt; }\n"
            + "table.toc td { white-space: nowrap; padding: 4pt 0; border-bottom: 0.75pt solid " + LINE + "; }\n"
            + "table.toc tr:last-child td { border-bottom: none; }\n"
            + "table.toc td.pg { width: 0.8in; font-weight: bold; color: " + ACCENT_DEEP + "; }\n"
            + "table.toc .sub { padding-left: 14pt; color: " + MUTED + "; font-size: 12pt; }\n"
            + ".controller svg { display: block; margin: 0 auto; width: 100%; height: 4.55in; }\n"
            + ".keyline { display: flex; gap: 0.35in; justify-content: center; font-size: 9.5pt; color: " + MUTED + "; margin: 4pt 0 10pt; }\n"
            + ".keyline b { color: " + INK + "; margin-right: 3pt; }\n"
            + "ul.notes { list-style: none; columns: 2; column-gap: 0.4in; font-size: 9.5pt; padding-left: 0; margin: 0; }\n"
            + "ul.notes li { break-inside: avoid; margin-bottom: 4pt; }\n"
            + "ul.notes li b { margin-right: 4pt; }\n"
            + "ol.pick { list-style: none; padding: 0; margin: 0 0 10pt; }\n"
            + "ol.pick > li { display: flex; align-items: center; border-bottom: 0.75pt solid " + LINE + "; padding: 7pt 0; font-size: 10.5pt; }\n"
            + "ol.pick .when { flex: 1 1 auto; }\n"
            + "ol.pick .arrow { flex: none; color: " + ACCENT_DEEP + "; font-weight: bold; margin: 0 10pt; }\n"
            + "ol.pick .what { flex: none; width: 2.3in; font-weight: bold; }\n"
            + "ol.pick .det { font-weight: normal; color: " + MUTED + "; margin-left: 4pt; }\n"
            + "ul.tips { list-style: none; padding-left: 0; font-size: 10pt; }\n"
            + "ul.tips li { margin-bottom: 5pt; }\n"
            + "ol.flow { list-style: none; padding-left: 0; counter-reset: f; }\n"
            + "ol.flow > li { counter-increment: f; position: relative; padding-left: 24pt; margin-bottom: 9pt; min-height: 15pt; }\n"
            + "ol.flow > li::before { content: counter(f); position: absolute; left: 0; top: -1pt; width: 15pt; height: 15pt; border-radius: 7.5pt; background: " + ACCENT + "; color: #FFFFFF; font-weight: bold; font-size: 9.5pt; text-align: center; line-height: 15pt; }\n"
            + "table.index { font-size: 9.5pt; line-height: 1.15; }\n"
            + "table.index th { padding: 2pt 0.08in 3pt 0; }\n"
            + "table.index td { padding: 0.9pt 0.08in 0.9pt 0; border-bottom: 0.75pt solid " + LINE + "; }\n"
            + "table.index tr.first td { border-top: 1.2pt solid " + INK + "; }\n"
            + ".stats { display: flex; gap: 0.2in; margin-bottom: 12pt; }\n"
            + ".stats .stat { flex: 1 1 0; background: " + SURFACE + "; border-radius: 5pt; padding: 7pt 9pt; }\n"
            + ".stats .stat b { display: block; font-size: 14pt; line-height: 1.1; }\n"
            + ".stats .stat span { display: block; font-size: 9pt; color: " + MUTED + "; margin-top: 2pt; }\n"
            + ".stats.wide .stat b { font-size: 22pt; }\n"
            + ".stats.wide { margin-bottom: 18pt; }\n"
            + ".meta { font-size: 10pt; color: " + MUTED + "; margin-bottom: 8pt; }\n"
            + ".meta b { color: " + INK + "; }\n"
            + ".boxes { font-size: 10pt; line-height: 1.25; margin-bottom: 6pt; }\n"
            + ".boxes .box-must { border-top: 2.5pt solid " + INK + "; padding-top: 6pt; }\n"
            + ".boxes .box-must.never { border-top-color: " + NEVER + "; }\n"
            + ".boxes .box-must.never h3 { color: " + NEVER + "; }\n"
            + ".boxes ul { padding-left: 12pt; margin: 0; }\n"
            + "table.timeline td:first-child, table.timeline td:nth-child(2) { white-space: nowrap; color: " + MUTED + "; }\n"
            + "table.timeline td:nth-child(3) { width: 34%; }\n"
            + "table.timeline td:nth-child(4) { width: 50%; }\n"
            + "table.timeline { font-size: 9.5pt; line-height: 1.15; }\n"
            + "table.timeline td { padding: 0.8pt 0.08in 0.8pt 0; vertical-align: middle; }\n"
            + "table.timeline .stx { line-height: 11pt; }\n"
            + "table.timeline .bcol { width: 15pt; }\n"
            + "table.timeline .badge { min-width: 11pt; height: 11pt; border-radius: 5.5pt; line-height: 9pt; }\n"
            + "table.timeline.dense td { padding: 0.3pt 0.08in 0.3pt 0; }\n"
            + "table.timeline.dense { font-size: 9pt; line-height: 1.1; }\n"
            + "table.timeline.dense .badge { min-width: 10pt; height: 10pt; border-radius: 5pt; line-height: 8pt; }\n"
            + "table.timeline.dense .stx { line-height: 10pt; }\n"
            + ".st { display: flex; align-items: flex-start; }\n"
            + ".ev { font-weight: bold; }\n"
            + ".route-layout { height: 100%; display: flex; flex-direction: column; }\n"
            + ".route-layout > * { flex: none; }\n"
            + ".place { font-size: 10pt; margin: 0 0 1pt; white-space: nowrap; overflow: hidden; color: " + MUTED + "; }\n"
            + ".place .lbl { color: " + INK + "; }\n"
            + ".route-layout > .pair { flex: 1 1 auto; min-height: " + String.format(Locale.ROOT, "%.2f", minFieldHeightIn()) + "in; display: flex; justify-content: space-between; gap: 0.1in; margin-top: 2pt; }\n"
            + ".pair figure { position: relative; margin: 0; flex: 1 1 0; min-width: 0; display: flex; }\n"
            + ".pair figcaption { position: absolute; top: 0; left: 0; font-weight: bold; font-size: 10pt; line-height: 1.15; white-space: nowrap; }\n"
            + ".pair figcaption span { font-weight: normal; color: " + MUTED + "; }\n"
            + ".pair figure.red figcaption { color: " + org.firstinspires.ftc.teamcode.config.AutoPlanning.Diagram.RENDER_INK_RED + "; }\n"
            + ".pair figure.blue figcaption { color: " + org.firstinspires.ftc.teamcode.config.AutoPlanning.Diagram.RENDER_INK_BLUE + "; }\n"
            + ".pair svg { display: block; flex: 1 1 0; min-width: 0; width: 100%; height: 100%; }\n"
            + ".partner-note { font-size: 9.5pt; line-height: 1.2; background: " + ACCENT_TINT + "; border-radius: 4pt; padding: 3pt 0.12in; margin: 3pt 0 2pt; }\n"
            + ".steps-head { font-size: 10pt; margin: 4pt 0 2pt; }\n"
            + ".steps-head i { color: " + MUTED + "; font-size: 9pt; font-style: normal; margin-left: 4pt; }\n"
            + ".steps-head .full { float: right; font-size: 9pt; color: " + NEVER + "; }\n"
            + "ol.steps { list-style: none; padding: 4pt 0 0; border-top: 0.75pt solid " + LINE + "; margin: 0 0 1pt; display: grid; grid-auto-flow: column; grid-template-rows: repeat(var(--rows), auto); grid-template-columns: repeat(3, minmax(0, 1fr)); column-gap: 0.25in; row-gap: 1.5pt; font-size: 9.5pt; }\n"
            + "ol.steps li { display: flex; align-items: flex-start; margin: 0; }\n"
            + ".bcol { flex: none; width: 17pt; }\n"
            + ".badge { display: inline-block; box-sizing: border-box; min-width: 12pt; height: 12pt; padding: 0 1pt; vertical-align: top; border: 1pt solid " + INK + "; border-radius: 6pt; text-align: center; font-size: 9pt; line-height: 10pt; font-weight: bold; color: " + INK + "; background: #FFFFFF; }\n"
            + ".badge.two { padding: 0 2.5pt; }\n"
            + ".stx { flex: 1 1 auto; line-height: 12pt; min-width: 0; }\n"
            + ".t { flex: none; margin-left: 5pt; white-space: nowrap; color: " + MUTED + "; line-height: 12pt; }\n"
            + ".legend.key svg { display: block; width: 100%; height: auto; }\n"
            + "ul.plain.big { font-size: 12pt; }\n"
            + "ul.plain.big > li { margin-bottom: 12pt; padding-left: 13pt; }\n"
            + "ul.plain.big > li::before { top: 6pt; width: 5pt; height: 5pt; }\n"
            + "table.log { font-size: 10pt; }\n"
            + "table.log th { padding: 3pt 0.08in 4pt 0; line-height: 1.1; }\n"
            + "table.log td { height: 0.38in; border-bottom: 0.75pt solid " + LINE + "; }\n"
            + "table.log + p { margin-top: 6pt; }\n"
            + "#checklist-match .content { font-size: 12pt; }\n"
            + "#checklist-match .ticks > li { padding-left: 21pt; margin-bottom: 10pt; }\n"
            + "#checklist-match .box { width: 12pt; height: 12pt; top: 1pt; }\n"
            + "#checklist-match ul.keys > li { margin-bottom: 10pt; }\n"
            + "#checklist-match .cap { font-size: 11pt; }\n"
            + "#checklist-match .card h2 ~ h2 { margin-top: 20pt; }\n"
            + "#checklist-match h2, #choose-guide h2 { font-size: 10pt; margin-bottom: 9pt; }\n"
            + "#choose-guide ol.pick > li { font-size: 13pt; padding: 11pt 0; }\n"
            + "#choose-guide ol.flow > li { font-size: 12pt; margin-bottom: 15pt; padding-left: 28pt; }\n"
            + "#choose-guide ol.flow > li::before { width: 18pt; height: 18pt; border-radius: 9pt; line-height: 18pt; font-size: 11pt; }\n"
            + "#choose-guide ul.tips { font-size: 10.5pt; margin-top: 14pt; }\n"
            + "#choose-guide .cap { font-size: 11pt; }\n"
            + "#judges .card { font-size: 11pt; }\n"
            + "#judges .card li { margin-bottom: 8pt; }\n"
            + "table.timeline .bcol { width: 19pt; }\n"
            + "@media screen { body { background: #8a8a8a; } .page { background: #FFFFFF; margin: 0.4in auto; outline: 0.3in solid #FFFFFF; } #cover { outline: none; } .page[data-overflow] { box-shadow: 0 0 0 0.35in #d00; } }\n";
}
