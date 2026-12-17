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
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;
import org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer;
import org.firstinspires.ftc.teamcode.logic.render.TextMetrics;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.ParkPoses;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteSet;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * The drive team booklet: one HTML file (US Letter landscape, one topic per page) for the drive team and alliance partners.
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
     * The smallest a field picture may print (in, its width): its smallest words (21 px of the {@link RouteSvgRenderer#FIELD_VIEW_WIDTH_PX}
     * wide picture) then still print at about 9.2 pt.
     */
    static final double MIN_FIELD_WIDTH_IN = 4.65;

    /** Columns of the symbol key on the "Reading a Route Page" page. */
    static final int KEY_COLUMNS = 1;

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
        int guideAt = pages.size();
        pages.add(null);    // names the PARTNER TEAMS pages: written once they have numbers
        Page index = new Page("route-index", "All " + RouteCatalog.all().size() + " Autos at a Glance", "Choosing the auto", "");
        pages.add(index);
        int partnerAt = pages.size();
        pages.add(null);
        // the PARTNER TEAMS pages, in menu order (routes 7, 8, 9); they name their route page: written once the route pages have numbers
        int teamAt = pages.size();
        pages.add(null);
        pages.add(null);
        pages.add(null);
        int wbPage = teamAt + 1;
        int mmPage = teamAt + 2;
        int m2Page = teamAt + 3;
        pages.add(routeKey(routes, timing));
        int firstRoute = pages.size() + 1;
        for (AutoRoute r : routes) {
            pages.add(routePage(r, timing, wbPage, mmPage, m2Page));
        }
        pages.add(driverStationPage(src));
        pages.add(troubleshootingPage(src));
        pages.add(lightPage());
        for (int i = 0; i < pages.size(); i++) {
            if (pages.get(i) != null) {
                pages.get(i).number = i + 1;
            }
        }
        // pages that name other page numbers
        String teamPages = "COASTSIDE CIRCUITS: page " + wbPage + ", MERCY MECHS: page " + mmPage + ", TEAM M: page " + m2Page;
        pages.set(guideAt, chooseGuide(src, routes, timing, teamPages));
        pages.set(partnerAt, partnerPage(routes, timing, teamPages));
        pages.set(teamAt, partnerTeamPage(PartnerTeamRoutes.WATER_BEARS, "COASTSIDE CIRCUITS", timing, firstRoute));
        pages.set(teamAt + 1, partnerTeamPage(PartnerTeamRoutes.M_AND_MS, "MERCY MECHS", timing, firstRoute));
        pages.set(teamAt + 2, partnerTeamPage(PartnerTeamRoutes.M2, "TEAM M", timing, firstRoute));
        for (int at : new int[] {guideAt, partnerAt, teamAt, teamAt + 1, teamAt + 2}) {
            pages.get(at).number = at + 1;
        }
        Page filled = routeIndex(routes, timing, firstRoute, wbPage, mmPage, m2Page);
        filled.number = index.number;
        pages.set(pages.indexOf(index), filled);
        // words copied from the README that point to a page of this booklet get its number
        int messages = -1;
        int trouble = -1;
        for (Page p : pages) {
            if (p != null && p.id.equals("driver-station")) {
                messages = p.number;
            }
            if (p != null && p.id.equals("troubleshooting")) {
                trouble = p.number;
            }
        }
        for (int i = 1; i < pages.size(); i++) {
            Page p = pages.get(i);
            String body = p.body.replace("the Driver Station messages page", "the Driver Station messages page (page " + messages + ")")
                    .replace("their PARTNER TEAMS page", "their page (" + teamPages + ")")
                    .replace("the Choosing the Auto page", "page " + (guideAt + 1))
                    .replace("see Quick Troubleshooting", "see page " + trouble);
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

    /** Route page step list: 3 columns {@link #STEPS_GAP_IN} apart; each step is a badge column, its words and its time, at {@link #STEP_PT}. */
    static final double STEPS_GAP_IN = 0.2;
    static final double STEP_BADGE_PT = 19.0;
    static final double STEP_TIME_GAP_PT = 5.0;
    static final double STEP_PT = 9.5;

    /** The time printed after a step: "3.9\u20136.1 s"; "only if early" for a hold that is already over on plan. */
    static String stepTime(RouteStepList.Line l) {
        return Double.isNaN(RouteStepList.ifEarlyHoldSec(l.text)) ? l.timeText().replace("-", "\u2013") : "only if early";
    }

    /** True if a step's words and time fit on one line of its column (Roboto): a wrapped step pushes the list off the page. */
    static boolean stepFits(RouteStepList.Line l) {
        double column = (PAGE_W_IN - 2 * STEPS_GAP_IN) * 72.0 / 3.0;
        return STEP_BADGE_PT + TextMetrics.width(l.text, STEP_PT, false) + STEP_TIME_GAP_PT + TextMetrics.width(stepTime(l), STEP_PT, false) <= column;
    }

    // ------------------------------------------------------------------------------------------------ cover and checklists

    private static Page cover(List<Page> pages, int firstRoute, List<AutoRoute> routes) {
        StringBuilder b = new StringBuilder();
        b.append("<div class=\"cover-bar\"></div>\n");
        b.append("<div class=\"cover-block\">\n<p class=\"cover-team\">").append(esc(TEAM.toUpperCase(Locale.ROOT))).append("</p>\n");
        b.append("<p class=\"cover-title\">Drive Team Booklet</p>\n");
        b.append("<p class=\"cover-sub\">").append(esc(GAME)).append("<br/><i>FIRST</i> Tech Challenge 2026\u201327</p>\n");
        b.append("</div>\n");
        b.append("<div class=\"contents\">\n<table class=\"toc\">\n");
        int lastRoute = firstRoute + routes.size() - 1;
        for (Page p : pages) {
            if (p == null || p.id.startsWith("route-") && !p.id.equals("route-index") && !p.id.equals("route-key")) {
                if (p != null && p.number == firstRoute) {
                    tocRow(b, "", "Route pages");      // a heading line: its rows below carry the page numbers
                    for (String[] g : groups(routes)) {
                        int from = firstRoute + Integer.parseInt(g[1]) - 1;
                        int to = firstRoute + Integer.parseInt(g[2]) - 1;
                        tocRow(b, from == to ? String.valueOf(from) : from + "\u2013" + to,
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
                "Pit test in **\"BioBuzzRobot\"**, POLLEN out: drive, **" + buttonName(Controls.INTAKE_BUTTON) + "**, **Y B A**, **"
                        + buttonName(Controls.FLOWER_BUTTON) + "** (shovel out), hold **" + buttonName(Controls.HAND_SHOOT_BUTTON)
                        + "**, robot still: gate opens; let go: flywheel stops, gate closes",
                "Fresh battery",
                "INIT **\"BioBuzzRobot\"**: no error, no `WARN`, `NO GATE SERVO` or `NO SHOVEL SERVO` line",
                "`Drive: Pedro + Pinpoint` is shown",
                "Exactly **" + GameRules.PRELOAD_POLLEN + " POLLEN** loaded",
                "Gamepad 1: **Menu + A**. Optional gamepad 2: **Menu + B** (" + padTwoButtons() + " only)",
                "STOP, then pick the auto (the Choosing the Auto page)"));
        b.append("<div class=\"card\"><h2>Auto</h2>\n<ul class=\"ticks\">\n");
        tick(b, "INIT **\"Auto Route Picker\"** (30 s timer ON)");
        // the picker starts RED every time: the alliance set in BioBuzzRobot before the match does not carry over
        tick(b, "Alliance: **" + red + "** RED, **" + blue + "** BLUE (starts RED)");
        tick(b, "Pick the route");
        tick(b, "`Park` line: the end of the zone your partner leaves free (**" + buttonName(Controls.MENU_PARK_SIDE_BUTTON) + "** = other end)");
        tick(b, "Place the robot as the `Start` line says");
        tick(b, "Wait for `>>> READY`, stand back, PLAY");
        b.append("</ul>\n<h2>After the Auto</h2>\n<ul class=\"ticks\">\n");
        // PROBLEM lines are only on the auto's screen: INIT of BioBuzzRobot clears them
        tick(b, "`PROBLEM` line? Photo the screen first (the hub log keeps it too)");
        tick(b, "INIT **\"BioBuzzRobot\"** (already picked)");
        tick(b, "Check the alliance light");
        tick(b, "`Start` line says AUTO (**" + shoot + "** to change), then PLAY");
        b.append("</ul>\n</div>\n");
        b.append("<div class=\"card\"><h2>TeleOp</h2>\n<ul class=\"keys\">\n");
        key(b, shoot, "hold: auto-score until you let go");
        key(b, buttonName(Controls.FLOWER_BUTTON), "hold at a FLOWER, robot EMPTY: shovel collect");
        key(b, park, "hold: park");
        key(b, buttonName(Controls.HAND_SHOOT_BUTTON), "hold, robot still: shoot by hand");
        key(b, buttonName(Controls.INTAKE_BUTTON), "hold: intake");
        key(b, jam.replace(" or ", " / "), "cancel auto-score, clear a jam");
        key(b, "A", "push a stuck POLLEN out the front");
        b.append("</ul>\n<h2>After the Match</h2>\n<ul class=\"ticks\">\n");
        tick(b, "Robot off, battery on the charger");
        tick(b, "Look over wheels, roller, shovel, flywheel, gate arm, camera cable");
        b.append("</ul>\n</div>\n</div>\n");
        // its buttons, from Controls: its controller page is not printed
        b.append("<p class=\"if\"><b>Backup:</b> <span class=\"ds\">LEGACY drive</span> or no camera? Use <b>\"Manual TeleOp\"</b> for this match: <b>")
                .append(esc(buttonName(Controls.MANUAL_SHOOT_BUTTON))).append("</b> shoot, <b>").append(esc(buttonName(Controls.SHOVEL_BUTTON)))
                .append("</b> shovel + intake, <b>").append(esc(buttonName(Controls.SPEED_UP_BUTTON) + " / " + buttonName(Controls.SPEED_DOWN_BUTTON)
                        .replace("D-pad ", ""))).append("</b> speed + / −, <b>").append(esc(buttonName(Controls.SPEED_RESET_BUTTON)))
                .append("</b> speed reset. <b>").append(esc(buttonName(Controls.INTAKE_BUTTON))).append(", Y, B, A</b> as in BioBuzzRobot.</p>\n");
        return new Page("checklist-match", "Match Checklist", "Checklist", b.toString());
    }

    /** The BioBuzzRobot buttons gamepad 2 can use after PLAY: "D-pad up, RB, Y, B, A". */
    private static String padTwoButtons() {
        List<String> names = new ArrayList<String>();
        for (Binding r : ControllerBindings.forPad(OpMode.BIOBUZZ_ROBOT, 2)) {
            if (r.phase != ControllerBindings.Phase.INIT && !names.contains(r.control.shortName)) {
                names.add(r.control.shortName);
            }
        }
        return String.join(", ", names);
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
        double[] tipBy = tipByRange(routes, timing, tip2);
        StringBuilder b = new StringBuilder("<div class=\"cols2 wide-left\">\n<div>\n<h2>Pick the First Row That Is True</h2>\n<ol class=\"pick\">\n");
        // no shooter or no camera first: every TEAM ROUTE shoots, and the picker refuses a route that waits for a tip without the camera
        pick(b, "Our shooter is broken", esc(RouteSet.NO_TIP.title), shortRange(noShot));
        pick(b, "Our camera does not work", esc(RouteSet.SELF_TIP.title), shortRange(tip1) + " (or " + RouteSet.NO_TIP.title + " " + shortRange(noShot) + ")");
        pick(b, "Partner is <b>COASTSIDE CIRCUITS</b>", "Route " + wb + " WATER BEARS", "");
        pick(b, "Partner is <b>MERCY MECHS</b>", "Route " + mm + " M&amp;Ms", "");
        pick(b, "Partner is <b>TEAM M</b>", "Route " + m2 + " M\u00b2", "");
        pick(b, "Partner tips our HIVE first, COMPLETE by " + sec(tipBy[0]) + "\u2013" + sec(tipBy[1]) + " s", esc(RouteSet.PARTNER_TIP.title), shortRange(tip2));
        pick(b, "Anything else", esc(RouteSet.SELF_TIP.title), shortRange(tip1));
        b.append("</ol>\n<ul class=\"tips\">\n");
        b.append("<li><b>Partner parks at our HIVE end?</b> Press <b>").append(esc(buttonName(Controls.MENU_PARK_SIDE_BUTTON)))
                .append("</b>: we park LEFT, at the corner end (not on TEAM ROUTES: their park is agreed).</li>\n");
        b.append("<li><b>A TEAM ROUTE?</b> Read the partner's page together (").append(esc(teamPages)).append(").</li>\n");
        // the AUTO park guard (RouteExecutor): what the drive team sees when a run falls behind
        b.append("<li><b>Running late?</b> AUTO drops extra shots, pick-ups and the tip wait to still park. "
                + "Never the volley that tips the HIVE, never a partner hold.</li>\n");
        b.append("</ul>\n</div>\n<div>\n<h2>On the Auto Route Picker</h2>\n<ol class=\"flow\">\n");
        flow(b, "Autonomous: <b>\"Auto Route Picker\"</b>. 30 s timer ON. INIT.");
        flow(b, "<span class=\"cap\">LB</span><span class=\"cap\">RB</span> set &nbsp; <span class=\"cap\">D-pad \u2195</span> route");
        flow(b, "<span class=\"cap\">D-pad \u2190</span> RED &nbsp; <span class=\"cap\">D-pad \u2192</span> BLUE");
        flow(b, "<span class=\"cap\">" + esc(buttonName(Controls.MENU_PARK_SIDE_BUTTON)) + "</span> park LEFT / RIGHT (as you see it): the <span class=\"ds\">Park</span> line.");
        flow(b, "Place the robot as the <span class=\"ds\">Start</span> line says.");
        flow(b, "<span class=\"ds\">&gt;&gt;&gt; READY</span>: stand back, PLAY.");
        b.append("</ol>\n<p class=\"if\"><span class=\"ds\">&gt;&gt;&gt; REFUSED</span>: the robot will not move. Fix the reason or pick another route.</p>\n");
        b.append("<h2>Which Route in the Set</h2>\n<ul class=\"tips\">\n");
        // the FLOWERS by alliance-free names (BLUE turns the field half a turn); each route with its own tip-by time and end time
        AutoRoute flower1 = RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK);
        AutoRoute garden1 = RouteCatalog.byId(SelfTipRoutes.GARDEN_BANK_PARK);
        b.append("<li><b>SELF TIP:</b> both our FLOWERS free \u2192 ").append(RouteCatalog.menuNumber(flower1.id()))
                .append(" (ends ").append(endText(flower1, timing)).append("). Partner wants a FLOWER \u2192 ").append(RouteCatalog.menuNumber(garden1.id()))
                .append(" (GARDEN, ends ").append(endText(garden1, timing)).append(").</li>\n");
        AutoRoute rear = RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK);
        AutoRoute side = RouteCatalog.byId(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK);
        AutoRoute garden2 = RouteCatalog.byId(PartnerTipRoutes.B6_GARDEN_TIP_PARK);
        b.append("<li><b>PARTNER TIP:</b> rear FLOWER free (BLUE: audience) \u2192 ")
                .append(RouteCatalog.menuNumber(rear.id())).append(", tip by ").append(esc(tipBy(analysis(rear, timing))))
                .append("; SIDE FLOWER free \u2192 ").append(RouteCatalog.menuNumber(side.id())).append(", by ").append(esc(tipBy(analysis(side, timing))))
                .append("; no FLOWER free \u2192 ").append(RouteCatalog.menuNumber(garden2.id())).append(" (GARDEN), by ")
                .append(esc(tipBy(analysis(garden2, timing)))).append(". Tip later? ").append(esc(RouteSet.SELF_TIP.title))
                .append(", and they do not shoot our HIVE first.</li>\n");
        b.append("</ul>\n</div>\n</div>\n");
        return new Page("choose-guide", "Choosing the Auto", "Choosing the auto", b.toString());
    }

    /** When a route ends, as the Auto Route Picker says it: "about 23 s"; "at 29.7 s" if it ends within {@link #TIGHT_END_SEC} of AUTO's end. */
    private static String endText(AutoRoute r, TimingModel timing) {
        double t = RouteStepList.forBoth(r, timing).seconds();
        return tightEnd(t) ? "at " + sec(t) + " s" : "about " + RouteStepList.aboutSeconds(t) + " s";
    }

    /** A route that ends this close to the end of AUTO (s) shows its exact end time: rounded, 29.7 s would read as 30 s. */
    static final double TIGHT_END_SEC = 1.0;

    private static boolean tightEnd(double seconds) {
        return seconds > GameRules.AUTO_DURATION_SEC - TIGHT_END_SEC;
    }

    /** The index's time column: "23 s", or "29.7 s" for a tight end. */
    private static String indexTime(double seconds) {
        return (tightEnd(seconds) ? sec(seconds) : String.valueOf(RouteStepList.aboutSeconds(seconds))) + " s";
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

    private static Page routeIndex(List<AutoRoute> routes, TimingModel timing, int firstRoutePage, int wbPage, int mmPage, int m2Page) {
        StringBuilder b = new StringBuilder("<table class=\"index\">\n<thead><tr><th class=\"n\">#</th><th>Route</th>")
                .append("<th>Start (RED / BLUE)</th><th>Time (about)</th><th class=\"n\">Points</th><th>Partner Tip Complete By</th><th>No Tip Seen</th>")
                .append("<th class=\"n\">Page</th></tr></thead>\n<tbody>\n");
        String lastGroup = "";
        for (int i = 0; i < routes.size(); i++) {
            AutoRoute r = routes.get(i);
            RouteStepList s = RouteStepList.forBoth(r, timing);
            String g = groupOf(r);
            b.append("<tr").append(g.equals(lastGroup) ? "" : " class=\"first\"").append("><td class=\"n\">").append(i + 1).append("</td><td>")
                    .append(esc(RouteStepList.printName(s.menuName()))).append("</td><td>").append(esc(s.startTile(Alliance.RED))).append(" / ")
                    .append(esc(s.startTile(Alliance.BLUE))).append("</td><td>")
                    .append(esc(indexTime(s.seconds()))).append("</td><td class=\"n\">").append(s.points()).append("</td><td>")
                    .append(esc(tipBy(analysis(r, timing)))).append(esc(teamPageMark(r, wbPage, mmPage, m2Page))).append("</td><td>").append(esc(noTipText(analysis(r, timing))))
                    .append("</td><td class=\"n\">")
                    .append(firstRoutePage + i).append("</td></tr>\n");
            lastGroup = g;
        }
        b.append("</tbody>\n</table>\n");
        b.append("<p class=\"caption\">Points are ours only: LEAVE ").append(GameRules.LEAVE_POINTS).append(", PARK ")
                .append(GameRules.PARK_POINTS).append(", our tip ").append(GameRules.TIP_POINTS).append(".</p>\n");
        return new Page("route-index", "All " + routes.size() + " Autos at a Glance", "Choosing the auto", b.toString());
    }

    /** What a route that waits for the partner does with no tip seen: "Parks, 8 points"; "\u2013" for the other routes. */
    private static String noTipText(RouteAnalysis a) {
        if (!a.partnerTipAssumed() || a.giveUpPlan() == null) {
            return "\u2013";
        }
        if (a.noTipVolley() != null) {
            // route 5: shoots its pre-loads into the start UP cell instead (only if the camera sees it UP)
            return "Shoots " + ((Step.Shoot) a.noTipVolley().step).count() + " if UP, parks, " + a.giveUpPlan().points() + " points";
        }
        return "Parks, " + a.giveUpPlan().points() + " points";
    }

    /** A partner team route: ", more: page 10" (its partner page says what else the partner must do); "" for the other routes. */
    private static String teamPageMark(AutoRoute r, int wbPage, int mmPage, int m2Page) {
        int page = teamPage(r, wbPage, mmPage, m2Page);
        return page > 0 ? " (page " + page + ")" : "";
    }

    /** The PARTNER TEAMS page of a team route; 0 for the other routes. */
    private static int teamPage(AutoRoute r, int wbPage, int mmPage, int m2Page) {
        return r.id().equals(PartnerTeamRoutes.WATER_BEARS) ? wbPage : r.id().equals(PartnerTeamRoutes.M_AND_MS) ? mmPage
                : r.id().equals(PartnerTeamRoutes.M2) ? m2Page : 0;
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
        double parkLength = Footprint.of(ParkPoses.LOW_FACING_FIELD).bounds().maxY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
        AutoRoute basic = RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK);
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n");
        b.append("<div class=\"stats\">\n");
        stat(b, oneDecimal(BioBuzzConstants.Robot.LENGTH_IN) + " \u00d7 " + oneDecimal(BioBuzzConstants.Robot.WIDTH_IN) + " in", "mecanum, intake at the front");
        stat(b, GameRules.PRELOAD_POLLEN + " POLLEN", "pre-loads, " + GameRules.POLLEN_CAPACITY + " POLLEN at most");
        // the range auto-aim prefers (in), the same number as the Driver Station messages page
        stat(b, "About " + Math.round(AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN) + " in", "our shooting distance from the HIVE");
        b.append("</div>\n");
        b.append("<h2>What We Can Do in AUTO</h2>\n<table class=\"md autos\">\n<tr><th>Set</th><th>Our Robot</th><th>From You</th></tr>\n");
        b.append("<tr><td><b>").append(esc(RouteSet.SELF_TIP.title)).append("</b> ").append(shortRange(tip1)).append("</td><td>Tips our HIVE with its ")
                .append(GameRules.PRELOAD_POLLEN).append(" pre-loads from tile ").append(startTile(basic)).append(" (BLUE: ")
                .append(RouteStepList.of(basic, Alliance.BLUE).startTile(Alliance.BLUE)).append(")</td><td>Do not shoot our HIVE first</td></tr>\n");
        b.append("<tr><td><b>").append(esc(RouteSet.PARTNER_TIP.title)).append("</b> ").append(shortRange(tip2))
                .append("</td><td>Waits for its camera to see YOUR tip, then shoots</td><td>Tip, COMPLETE by the time on the right</td></tr>\n");
        b.append("<tr><td><b>").append(esc(RouteSet.NO_TIP.title)).append("</b> ").append(shortRange(noShot))
                .append("</td><td>Leaves the wall and parks</td><td>Nothing</td></tr>\n");
        b.append("<tr><td><b>").append(esc(RouteSet.TEAM_ROUTES.title)).append("</b> ").append(shortRange(teams))
                .append("</td><td>For COASTSIDE CIRCUITS, MERCY MECHS and TEAM M</td><td>").append(esc(teamPages))
                .append("</td></tr>\n</table>\n");
        b.append("<h2>Tell Us Before the Match</h2>\n<ul class=\"ticks\">\n");
        for (String q : new String[] {"Do you tip our HIVE? When?", "Where do you start and drive?", "Where do you park? Whole LOADING ZONE?"}) {
            tick(b, q);
        }
        b.append("</ul>\n");
        b.append("</div>\n<div>\n<h2>PARTNER TIP: Your Tip Complete By</h2>\n");
        b.append("<table class=\"md tight\">\n<tr><th class=\"n\">#</th><th>Auto</th><th>Start (RED / BLUE)</th><th class=\"n\">We Wait From</th><th class=\"n\">Complete By</th></tr>\n");
        for (int i = Integer.parseInt(tip2[1]); i <= Integer.parseInt(tip2[2]); i++) {
            AutoRoute r = routes.get(i - 1);
            RouteAnalysis a = analysis(r, timing);
            b.append("<tr><td class=\"n\">").append(i).append("</td><td>").append(esc(RouteMenuNames.of(r)))
                    .append("</td><td>").append(esc(startTile(r))).append(" / ").append(esc(RouteStepList.of(r, Alliance.BLUE).startTile(Alliance.BLUE)))
                    .append("</td><td class=\"n\">").append(sec(PartnerTeamRoutes.waitStart(a)))
                    .append(" s</td><td class=\"n\"><b>").append(esc(tipBy(a))).append("</b></td></tr>\n");
        }
        b.append("</table>\n<p class=\"caption\">Seconds of AUTO. No tip seen: we skip the shot and still park. Only then, route ")
                .append(RouteCatalog.menuNumber(PartnerTipRoutes.B6_GARDEN_TIP_PARK))
                .append(" shoots its 4 into our start UP cell first, if its camera sees that cell still UP.</p>\n");
        // parkLength and zoneFree run along the alliance wall (in): the zone is only about 11.6 in deep from the wall
        b.append("<h2>Where We End</h2>\n<ul class=\"plain\">\n");
        b.append("<li><b>PARK, routes ").append(tip1[1]).append("\u2013").append(noShot[2]).append("</b>: we fill the HIVE end of our LOADING ZONE, ")
                .append(oneDecimal(parkLength)).append(" in along the wall (the rest of our robot sits outside the zone). The other ").append(oneDecimal(zoneFree)).append(" in (corner end) stay free for you.</li>\n");
        b.append("<li><b>Need the HIVE end?</b> Tell us: we park at the corner end instead.</li>\n");
        b.append("<li><b>").append(esc(RouteSet.TEAM_ROUTES.title)).append(" ").append(shortRange(teams)).append("</b>: the park is on your page.</li>\n</ul>\n");
        b.append("</div>\n</div>\n");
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
        boolean mm = id.equals(PartnerTeamRoutes.M_AND_MS);
        StringBuilder b = new StringBuilder();
        // the title has the name alone: the meta line starts with our steps (the menu name after the colon)
        String fullName = RouteStepList.printName(RouteMenuNames.of(route));
        String actions = fullName.substring(fullName.indexOf(':') + 1).trim();
        b.append("<p class=\"meta\"><b>").append(esc(actions)).append("</b>&nbsp;&nbsp;\u00b7&nbsp;&nbsp;Start RED <b>").append(esc(steps.startTile(Alliance.RED))).append("</b> / BLUE <b>")
                .append(esc(steps.startTile(Alliance.BLUE))).append("</b>&nbsp;&nbsp;\u00b7&nbsp;&nbsp;Ends ").append(esc(steps.ending())).append(", ")
                .append(esc(steps.timeText())).append("&nbsp;&nbsp;\u00b7&nbsp;&nbsp;Pictures: page ").append(firstRoutePage + n - 1)
                .append("&nbsp;&nbsp;\u00b7&nbsp;&nbsp;Named for RED: for BLUE swap rear and audience.</p>\n");
        List<String> must = new ArrayList<String>();
        List<String> mustNot = new ArrayList<String>();
        boolean lateTipSafe = m2 && Double.isNaN(f.noLateTipUntilSec);
        must.add("Tip our HIVE, COMPLETE by <b>" + sec(f.latestTipToTellSec) + " s</b> (usually " + sec(f.tipSec) + " s). We wait until " + sec(f.giveUpSec) + " s."
                + (lateTipSafe ? " A later tip is safe for our robot: we only skip the shot." : "") + (mm ? " Shoot from the audience end." : ""));
        if (mm) {
            double edge = PartnerTeamRoutes.T18233_PARKED.minY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
            must.add("Come in along our alliance wall (at most " + Math.round(PartnerTeamRoutes.T18233_ROBOT_IN) + " in out) and be <b>parked by "
                    + sec(f.partnerParkedBySec) + " s</b>: CORNER end of the zone, on our alliance wall, your HIVE-side edge at least "
                    + oneDecimal(edge) + " in past the zone's HIVE-end line.");
            must.add("The GARDEN and the SIDE FLOWER are yours.");
            mustNot.add("Use the rear cell or the rear FLOWER.");
            mustNot.add("Go above the HIVE more than " + Math.round(PartnerTeamRoutes.T18233_WAY.maxX) + " in out from our alliance wall: our robot is there until it parks.");
            mustNot.add("Still be driving in after " + sec(f.partnerParkedBySec) + " s: our robot crosses your way in soon after (on plan at "
                    + sec(f.intoZoneSec) + " s).");
        } else if (m2) {
            must.add("Be <b>fully in your spot</b> at the rear FLOWER by <b>" + sec(f.partnerInSpotBySec) + " s</b>, coming in from our alliance wall's side "
                    + "(we leave it at " + sec(f.spotClearBySec) + " s: a short window, be ready next to it).");
            must.add("Shoot your next 4 into the rear cell: it then holds " + (f.shots + 4) + ", no tip.");
            // TEAM M's own park time (25 s) is only on the timeline: our route does not need it
            must.add("Park at the corner end of the LOADING ZONE (" + oneDecimal(f.zoneFreeIn) + " in free).");
            mustNot.add("Shoot your 8th POLLEN into the rear cell before <b>" + sec(f.outOfRearSpillSec) + " s</b>.");
            mustNot.add("Enter your spot before <b>" + sec(f.spotClearBySec) + " s</b>.");
            mustNot.add("Come straight up past the HIVE's corner from <b>" + sec(f.approachFromSec) + " s</b> (" + sec(f.approachFromAfterGiveUpSec)
                    + " s if we gave up) to <b>" + sec(f.approachUntilSec) + " s</b>. We wait just below your spot (between it and the HIVE) until <b>"
                    + sec(f.holdUntilSec) + " s</b>.");
            if (!lateTipSafe) {
                mustNot.add("Tip late: after " + sec(f.latestTipToTellSec) + " s, wait until <b>" + sec(f.noLateTipUntilSec) + " s</b>.");
            }
        } else {
            must.add("Be <b>parked by " + sec(f.partnerParkedBySec) + " s</b>: HIVE end of the zone, on our alliance wall, at most <b>"
                    + oneDecimal(f.partnerZoneDepthIn) + " in</b> along the wall from the zone's HIVE end.");
            // after an early tip our robot only holds until the parked-by time, so it may drive through from then
            mustNot.add("Still be crossing at " + sec(f.partnerParkedBySec) + " s: our robot may drive through from then (on plan "
                    + sec(f.inPartnerCrossingSec) + " s).");
            mustNot.add("Reach more than " + oneDecimal(f.partnerZoneDepthIn) + " in along the wall from the zone's HIVE end: we park " + oneDecimal(f.parkGapIn) + " in from you.");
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
            // every step in its own place; a hold already over on plan also gets a row at the hold time (s), the time that matters to the partner
            double at = RouteStepList.ifEarlyHoldSec(l.text);
            // a hold already over on plan: its time column says "only if early", as on the route page
            rows.add(Double.isNaN(at) ? new Object[] {l.startSec, l.endSec, "", step(l, text)}
                    : new Object[] {l.startSec, l.endSec, "", step(l, text), Boolean.FALSE, Boolean.TRUE});
            if (!Double.isNaN(at)) {
                rows.add(new Object[] {at, at, "", event("Earliest our robot may drive into your way (only if early)")});
            }
        }
        if (m2) {
            rows.add(new Object[] {0.0, PartnerTeamRoutes.TEAM_M_FIRST_VOLLEY_END_SEC, "First volley into the audience cell", ""});
            rows.add(new Object[] {f.tipSec, f.tipSec, "HIVE tipped: the rear cell is UP", ""});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_CORRIDOR_FROM_SEC, PartnerTeamRoutes.TEAM_M_CORRIDOR_TO_SEC,
                    "Drives up our side corridor (between the HIVE and our alliance wall)", ""});
            rows.add(new Object[] {f.partnerInSpotBySec, f.partnerInSpotBySec,
                    "<b>Fully in its spot</b> in front of the rear FLOWER", ""});
            rows.add(new Object[] {f.spotClearSec, f.spotClearSec, "", event("Out of TEAM M's spot")});
            rows.add(new Object[] {f.approachFromSec, f.approachFromSec, "", event("In TEAM M's way into its spot until "
                    + sec(f.approachUntilSec) + " s")});
            rows.add(new Object[] {f.outOfRearSpillSec, f.outOfRearSpillSec, "", event("Out of where the rear cell's POLLEN land")});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_FOURTH_REAR_SHOT_SEC, PartnerTeamRoutes.TEAM_M_FOURTH_REAR_SHOT_SEC,
                    "4th shot into the rear cell at the earliest (" + (f.shots + 4) + " POLLEN: no tip)", ""});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_REAR_TIP_SEC, PartnerTeamRoutes.TEAM_M_REAR_TIP_SEC,
                    "Their next " + (GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD - f.shots - 4) + " POLLEN tip the rear cell ("
                            + GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD + " in it; our robot is far away)", ""});
            rows.add(new Object[] {PartnerTeamRoutes.TEAM_M_PARKED_BY_SEC, PartnerTeamRoutes.TEAM_M_PARKED_BY_SEC,
                    "<b>Parked</b> at the corner end of the LOADING ZONE", "", Boolean.TRUE});
        }
        // hard deadlines (bold, tinted): the latest tip, and when our robot stops waiting for it
        rows.add(new Object[] {f.latestTipToTellSec, f.latestTipToTellSec, "<b>Tip COMPLETE by now</b> (the latest)", "", Boolean.TRUE});
        rows.add(new Object[] {f.giveUpSec, f.giveUpSec, "", event("No tip seen by now: we skip the shot and park"), Boolean.TRUE});
        if (mm) {
            rows.add(new Object[] {f.tipSec, f.tipSec, "HIVE tipped: the rear cell is UP", ""});
            rows.add(new Object[] {f.partnerParkedBySec, f.partnerParkedBySec, "<b>Parked</b> at the zone's corner end", "", Boolean.TRUE});
            rows.add(new Object[] {f.besidePartnerParkSec, f.besidePartnerParkSec, "", event("Beside MERCY MECHS' park")});
        } else if (!m2) {
            rows.add(new Object[] {f.tipSec, f.tipSec, "HIVE tipped: the rear cell is UP", ""});
            rows.add(new Object[] {PartnerTeamRoutes.COASTSIDE_CROSSING_FROM_SEC, f.partnerParkedBySec,
                    "Crossing: drives past the rear-wall end of the HIVE into our LOADING ZONE", ""});
            rows.add(new Object[] {f.partnerParkedBySec, f.partnerParkedBySec, "<b>Parked</b> at the zone's HIVE end", "", Boolean.TRUE});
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
                rows.set(i - 1, new Object[] {a[0], a[1], a[2], c[3], deadline(a) || deadline(c)});
                rows.remove(i);
            }
        }
        // a long timeline: a little smaller words, so the page still fits
        b.append("<h2>Timeline</h2>\n<table class=\"md timeline").append(rows.size() > DENSE_TIMELINE_ROWS ? " dense" : "")
                .append("\">\n<tr><th>Match Clock</th><th>AUTO Seconds</th><th>").append(esc(partner))
                .append("</th><th>Our Robot</th></tr>\n");
        for (Object[] r : rows) {
            double t0 = (Double) r[0];
            double t1 = (Double) r[1];
            boolean span = t1 - t0 >= 0.05;
            boolean ifEarly = r.length > 5 && Boolean.TRUE.equals(r[5]);
            b.append(deadline(r) ? "<tr class=\"deadline\"><td>" : "<tr><td>").append(ifEarly ? "\u2013" : span ? clock(t0) + "\u2013" + clock(t1) : clock(t0)).append("</td><td>")
                    .append(ifEarly ? "only if early" : span ? sec(t0) + "\u2013" + sec(t1) : sec(t0)).append("</td><td>").append(r[2]).append("</td><td>").append(r[3])
                    .append("</td></tr>\n");
        }
        b.append("</table>\n");
        String title = "Route " + n + " " + RouteStepList.printName(RouteMenuNames.of(route).split(":")[0]) + " with " + partner;
        return new Page("partner-" + (m2 ? "m2" : mm ? "m-and-ms" : "water-bears"), title, "Alliance partner", b.toString());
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
        String c = RouteSvgRenderer.kindColor(line.kind, line.text.startsWith("Collect "));
        return "<span class=\"bcol\"><span class=\"badge" + (line.number >= 10 ? " two" : "") + "\" style=\"background: " + c + "; border-color: " + c
                + "; color: #FFFFFF\">" + line.number + "</span></span>";
    }

    /** Step words as HTML: a tile name never breaks from the word "tile" or "BLUE:" in front of it. */
    static String stepHtml(String text) {
        return esc(text).replaceAll("(tile|BLUE:|BLUE|RED|corner|to|in) ([A-F][1-6])\\b", "$1&nbsp;$2");
    }

    /** True for a timeline row that is a hard deadline (5th item TRUE). */
    private static boolean deadline(Object[] row) {
        return row.length > 4 && Boolean.TRUE.equals(row[4]);
    }

    /** Something that happens with no step of its own (bold, the same on both partner pages). */
    private static String event(String text) {
        return "<span class=\"ev\">" + esc(text) + "</span>";
    }

    // ------------------------------------------------------------------------------------------------ route pages

    /** The key of every symbol on the route pictures, once, before the route pages. */
    private static Page routeKey(List<AutoRoute> routes, TimingModel timing) {
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n<h2>Symbols</h2>\n<div class=\"legend key\">");
        b.append(inlineSvg(RouteSvgRenderer.renderKey(routes, Alliance.RED, timing, KEY_COLUMNS), "key")).append("</div>\n</div>\n<div>\n");
        b.append("<h2>How to Read It</h2>\n<ul class=\"plain big\">\n");
        b.append("<li>Each route page shows the route twice: <b>RED</b> left, <b>BLUE</b> right (turned half a turn). Step words are for RED: "
                + "for BLUE, swap rear/audience and up/down.</li>\n");
        b.append("<li>The <b>numbers</b> on the field are the steps below the pictures, with seconds of AUTO.</li>\n");
        // the drive line colors of RouteSvgRenderer: slow purple, half gold, full green
        b.append("<li>Drive line color is the speed: <b>purple</b> slow, <b>gold</b> half, <b>green</b> full speed.</li>\n");
        b.append("<li>A FLOWER collect: shovel out, straight in slowly, intake on, the shovel jogs up ")
                .append(times(BioBuzzConstants.Shovel.COLLECT_JOG_COUNT)).append(", small wiggles back and in ")
                .append(times(BioBuzzConstants.Shovel.COLLECT_WIGGLE_COUNT)).append(", straight out.</li>\n");
        if (BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT > 0) {
            // the GARDEN wiggle (Auto.GARDEN_WIGGLE_BACK_IN, in)
            b.append("<li><b>(wiggle)</b>: at the GARDEN wall, back up ").append(sec(BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN))
                    .append(" in and drive in again.</li>\n");
        }
        b.append("<li><b>(").append(RouteStepList.NO_SHOT_SKIP).append(")</b>: no tip seen, so no shot before it: the robot is still full and skips this pick-up.</li>\n");
        // route 5: the steps it runs only with no tip seen (gray dashed on the field)
        b.append("<li><b>(").append(RouteStepList.NO_TIP_ONLY).append(")</b>: runs only with no tip seen (gray dashes). It shoots only if the camera sees that cell UP.</li>\n");
        b.append("</ul>\n</div>\n</div>\n");
        return new Page("route-key", "Reading a Route Page", "Route pages", b.toString());
    }

    /** 1 -> "once", 2 -> "twice", 3 -> "3 times". */
    private static String times(int n) {
        return n == 1 ? "once" : n == 2 ? "twice" : n + " times";
    }

    private static Page routePage(AutoRoute route, TimingModel timing, int wbPage, int mmPage, int m2Page) {
        int n = RouteCatalog.menuNumber(route.id());
        RouteStepList steps = RouteStepList.forBoth(route, timing);
        StringBuilder b = new StringBuilder();
        String end = steps.ending().equals("PARK") ? "" : "<span class=\"lbl\">Ends:</span> <b>" + esc(steps.ending()) + "</b>&nbsp;&nbsp;|&nbsp;&nbsp;";
        String pollen = steps.pointsText().endsWith(" + scored POLLEN") ? " + scored POLLEN" : "";
        // the same end time as the index (29.7 s, not "about 30 s", for a route that ends near AUTO's end)
        // a tight end gets its exact time and the spare seconds: "about 30 s" would hide how little margin there is
        String facts = end + (tightEnd(steps.seconds()) ? "Ends " + sec(steps.seconds()) + " s of " + Math.round(GameRules.AUTO_DURATION_SEC)
                + " (" + sec(GameRules.AUTO_DURATION_SEC - steps.seconds()) + " s spare)" : "About " + RouteStepList.aboutSeconds(steps.seconds()) + " s")
                + "&nbsp;&nbsp;|&nbsp;&nbsp;<b>" + steps.points() + "</b> AUTO points"
                + esc(pollen);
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
                    .append(esc(teamNote(route, wbPage, mmPage, m2Page))).append("</p>\n");
        }
        // one list for both pictures, in 3 columns (filled top to bottom); the time at the right of each step
        b.append("<p class=\"steps-head\"><b>Steps</b> <i>RED words \u00b7 BLUE: swap rear/audience, up/down</i></p>\n");
        b.append("<ol class=\"steps\" style=\"--rows: ").append((steps.lines().size() + 2) / 3).append("\">\n");
        for (RouteStepList.Line l : steps.lines()) {
            b.append(l.noTip ? "<li class=\"notip\">" : "<li>").append(badge(l)).append("<span class=\"stx\">").append(stepHtml(l.text)).append("</span><span class=\"t\">")
                    .append(esc(stepTime(l))).append("</span></li>\n");
        }
        b.append("</ol>\n");
        // the symbols are explained once, on the key page before the route pages
        // the number leads the title: drivers pick a route by its number
        return new Page("route-" + n, n + " \u00b7 " + RouteStepList.printName(steps.menuName()), "Route " + n, "<div class=\"route-layout\">\n" + b + "</div>\n", facts);
    }

    /**
     * A partner team route: what the partner must also do (the times are on its partner page, from the same code), after the tip-by
     * line. "" for the other routes.
     */
    static String teamNote(AutoRoute route, int wbPage, int mmPage, int m2Page) {
        if (route.id().equals(PartnerTeamRoutes.M2)) {
            PartnerTeamRoutes.Facts f = PartnerTeamRoutes.facts(PartnerTeamRoutes.M2);
            return " Gray dotted box: TEAM M's spot, in it by " + sec(f.partnerInSpotBySec) + " s, coming in from our alliance wall's side (page " + m2Page + ").";
        }
        if (route.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
            PartnerTeamRoutes.Facts f = PartnerTeamRoutes.facts(PartnerTeamRoutes.WATER_BEARS);
            return " Gray dotted box: COASTSIDE CIRCUITS, parked by " + sec(f.partnerParkedBySec) + " s (page " + wbPage + ").";
        }
        if (route.id().equals(PartnerTeamRoutes.M_AND_MS)) {
            // 18233 tips first (2026-12-14): where and by when it parks
            return " Gray dotted box: MERCY MECHS, parked by " + sec(PartnerTeamRoutes.T18233_PARKED_BY_SEC) + " s (page " + mmPage + ").";
        }
        return "";
    }

    // ------------------------------------------------------------------------------------------------ messages, troubleshooting, light

    private static Page driverStationPage(Sources src) {
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n<h2>Auto Route Picker</h2>\n<table class=\"md msg\">\n");
        msg(b, "`>>> READY`", "Place the robot, stand back, PLAY.");
        msg(b, "`>>> REFUSED ...`", "It will not move. In INIT: fix the reason or pick another route. After PLAY: it sits out AUTO; photo the reason.");
        msg(b, "`Camera ...` line", "Fix the camera before PLAY.");
        msg(b, "`Set 1/4: ...`", "**LB / RB** change the set, **D-pad up / down** the route.");
        msg(b, "`Park: ...`", "**" + buttonName(Controls.MENU_PARK_SIDE_BUTTON) + "** switches the park end (LEFT / RIGHT as you see it). "
                + "`not offered` = that end fails the route check. `fixed` = a TEAM ROUTE.");
        msg(b, "`PROBLEM` during the run", "One step went wrong; the route goes on (the line says how). Photo the screen after AUTO (the hub log keeps it too). "
                + "STOP only if unsafe.");
        msg(b, "`STOPPED: ...`", "The route ended early; the robot stays still. Normal for `AUTO clock`. Else photo it, tell a mentor.");
        b.append("</table>\n</div>\n<div>\n<h2>BioBuzzRobot: Waiting and Stopped</h2>\n");
        b.append("<p class=\"lead\"><span class=\"ds\">Waiting:</span> the feeder pauses until it clears. <span class=\"ds\">Stopped:</span> ")
                .append("you drive; let go of <b>").append(esc(buttonName(Controls.SHOOT_BUTTON))).append("</b>, then press it again to retry.</p>\n");
        b.append("<table class=\"md msg\">\n");
        // the README table, its first (words) and last (what to do) columns
        for (String line : MarkdownText.section(src.readme, "Waiting and Stopped").split("\n")) {
            String[] c = line.split("\\|");
            if (line.startsWith("|") && c.length >= 4 && !c[1].trim().equals("Word") && !c[1].trim().startsWith("---")) {
                String what = c[c.length - 1].trim().isEmpty() ? c[c.length - 2].trim() : c[c.length - 1].trim();
                // the shooting distance (in) from the code, the same number as the partner page
                what = what.replaceAll("about \\d+(\\.\\d+)? in from the HIVE", "about " + Math.round(AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN) + " in from the HIVE");
                msg(b, c[1].trim(), what);
            }
        }
        // TeleOp lines from the park cue and the HIVE fill count (BioBuzzRobot)
        msg(b, "`PARK: leave in X s`", "Last " + ControllerBindings.num(GameRules.TELEOP_DURATION_SEC - BioBuzzConstants.Light.END_GAME_FROM_SEC)
                + " s. `leave NOW` + rumble: hold **" + buttonName(Controls.PARK_BUTTON) + "**. `no time yet`: show tags or let go.");
        msg(b, "`SHOVEL OUT from AUTO`", "Drive straight back about 8 in: then it stows.");
        msg(b, "`HIVE up: ... ~1 more to tip`", "Our POLLEN still needed to tip the UP cell. `?` = not known. `~0`: look at the HIVE.");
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
        msg(b, "An OpMode refuses INIT (`... has errors`)", "Fix the setting it names, or **Revert** it on Kinetic.");
        msg(b, "No OpModes listed", "Build and deploy again.");
        msg(b, "`LEGACY drive`, `odometry failed`", "Check the Pinpoint cable (I2C bus 3). Use \"Manual TeleOp\".");
        msg(b, "`NO Limelight`, `NO LINK`, or `Camera` not `OK`", "Blue USB 3 port. Wait 20 s after power-on. Name must be `limelight`.");
        msg(b, "Will not shoot", "Read the `Waiting:` or `Stopped:` line.");
        msg(b, "Flywheel slow", "Fresh battery. Check the flywheel encoder cable.");
        msg(b, "Light dark, or `Light: not in the configuration`", "Servo `light`, Control Hub servo port 5.");
        msg(b, "`NO GATE SERVO`, gate arm still", "Servo `gate`, Control Hub servo port 4, servo mode. Run \"Gate Servo Setup\".");
        msg(b, "`NO SHOVEL SERVO`, shovel still", "Servo `shovel`, Control Hub servo port 3, servo mode. Run \"Shovel Servo Setup\".");
        msg(b, "POLLEN jammed", "Hold **" + jam.replace(" or ", "** or **") + "**. At the intake: **A**.");
        msg(b, "Shots high or short in \"Manual TeleOp\"", "**" + buttonName(Controls.SPEED_UP_BUTTON) + " / " + buttonName(Controls.SPEED_DOWN_BUTTON)
                + "** until it scores (in BioBuzzRobot **" + buttonName(Controls.PARK_BUTTON) + "** parks). Write the speed down.");
        msg(b, "`IMU LOST` in \"Manual TeleOp\" (long buzz)", "Drive is robot-centric by itself. On `IMU came back`: robot faces away, hold **"
                + buttonName(Controls.HEADING_RESET_BUTTON) + "**, press **" + buttonName(Controls.DRIVE_MODE_BUTTON) + "**. Tell a mentor.");
        msg(b, "`GYROS DISAGREE`", "Keep driving. After the match check the Pinpoint cable (I2C bus 3). Tell a mentor.");
        // the right column: camera and position rows, then the camera check
        b.append("</table>\n</div>\n<div>\n<h2>Camera and Position</h2>\n<table class=\"md msg\">\n");
        msg(b, "Camera sees no tags", "A mentor redoes the Limelight exposure under the field lights. Then the camera check.");
        msg(b, "`Position` stays `UNKNOWN`", "Back of the robot toward the HIVE (2+ tags).");
        msg(b, "`Park refused`", "Position not known: show HIVE tags. `no safe route`: move to open floor. Then hold **"
                + buttonName(Controls.PARK_BUTTON) + "** again.");
        msg(b, "Wrong side after a tip", "Let go of **" + buttonName(Controls.SHOOT_BUTTON) + "**. Camera check after the match.");
        b.append("</table>\n<h2>Camera Check</h2>\n<ol class=\"flow\">\n");
        flow(b, "Robot at the start: RED tile C1, front on the audience wall (BLUE: D6, rear wall).");
        flow(b, "TeleOp <b>\"Limelight Diagnostic\"</b>. INIT, alliance, PLAY. It does not drive.");
        flow(b, "<span class=\"ds\">Frame: OK</span>, tags above 0, and <span class=\"ds\">Cell ...: UP  4 tags</span>.");
        flow(b, "<span class=\"ds\">dx / dy</span> each within about 1 in. <span class=\"ds\">range</span> = tape from the shooter exit "
                + "to the HIVE foot line, + 3 in.");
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
        StringBuilder b = new StringBuilder("<h2>Read the Light</h2>\n<div class=\"legend light-key\">\n<table class=\"md light\">\n<tr><th>Light</th><th>BIOBUZZROBOT</th><th>AUTO</th></tr>\n");
        lightRow(b, "#d32f2f", "Red, fast flash", "An assist gave up: let go of the button. Or Loop error on the screen: sticks only, tell a mentor.",
                "Stopped, or refused at PLAY: read the STOPPED / REFUSED line.");
        // same order as LightPattern.teleOp(): the end-game alert sits right under red because it shows over everything else
        String lastSec = String.valueOf(Math.round(GameRules.TELEOP_DURATION_SEC - BioBuzzConstants.Light.END_GAME_FROM_SEC));
        lightRow(b, "#ffffff", "White, flashing (first " + Math.round(BioBuzzConstants.Light.END_GAME_ALERT_SEC) + " s)",
                "Last " + lastSec + " s start: go park.", "");
        lightRow(b, "#43a047", "Green, fast flash", "Shooting.", "Shooting.");
        lightRow(b, "#43a047", "Green, slow flash", "Auto-score aiming and spinning up.", "");
        lightRow(b, "#fdd835", "Yellow, flashing", "", "Waiting for the camera to see the HIVE tip (ours or the partner's).");
        lightRow(b, "#8e24aa", "Violet", "FLOWER collect (flashing: shovel by hand).", "Taking GARDEN POLLEN, or FLOWER collect.");
        lightRow(b, "#29b6f6", "Azure", "Park assist: flashing while driving, solid when parked.", "Parking (flashing).");
        lightRow(b, "#ffffff", "White", "Flashing: last " + lastSec + " s, go park. Solid: ready (position known), nothing running.",
                "Solid: driving the route, or route done.");
        lightRow(b, "#fb8c00", "Orange", "Position not known: assists refuse. Let the camera see HIVE tags.", "Fast flash in INIT: REFUSED, read the screen.");
        lightRow(b, "linear-gradient(90deg, #d32f2f 50%, #1e88e5 50%)", "Red or blue, solid (INIT only)", "Our alliance color: ready.", "Our alliance color: ready.");
        b.append("</table>\n</div>\n<p class=\"if\">The highest row that is true wins. Dark light: see Quick Troubleshooting.</p>\n");
        return new Page("light", "Indicator Light", "At the field", b.toString());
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
        // round the AUTO time first, so clock + AUTO time is always 2:30
        double left = 150.0 - Math.round(autoSec * 10.0) / 10.0;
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
    /** Height (in) of the two route pictures side by side at the full page width (0.1 in gap). */
    static double fullFieldHeightIn() {
        return (PAGE_W_IN - 0.1) / 2.0 * RouteSvgRenderer.FIELD_VIEW_HEIGHT_PX / RouteSvgRenderer.FIELD_VIEW_WIDTH_PX;
    }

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
            + ".kicker { display: block; font-size: 9pt; font-weight: bold; letter-spacing: 0.05em; color: " + MUTED + "; }\n"
            + ".kicker::before { content: ''; display: inline-block; width: 7pt; height: 7pt; border-radius: 1.5pt; background: " + ACCENT + "; margin-right: 5pt; vertical-align: -0.5pt; }\n"
            + ".page > header h1 { font-size: 24pt; font-weight: bold; color: " + INK + "; margin: 0.04in 0 0; line-height: 1.15; white-space: nowrap; letter-spacing: -0.01em; }\n"
            + ".page > header .facts { position: absolute; top: 0; right: 0; font-size: 10pt; color: " + MUTED + "; white-space: nowrap; }\n"
            + ".page > header .facts b { color: " + INK + "; }\n"
            + ".content { position: absolute; top: 0.9in; bottom: 0.32in; left: 0; right: 0; overflow: hidden; }\n"
            + ".content > :last-child { margin-bottom: 0; }\n"
            + ".page > footer { position: absolute; bottom: 0; left: 0; right: 0; height: 0.22in; font-size: 9pt; color: " + MUTED + "; display: flex; justify-content: space-between; align-items: flex-end; }\n"
            + ".page > footer .pg { font-weight: bold; color: " + INK + "; font-size: 10pt; }\n"
            + "h2 { font-size: 9pt; font-weight: bold; letter-spacing: 0.05em; text-transform: uppercase; color: " + MUTED + "; margin: 12pt 0 5pt; line-height: 1.2; }\n"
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
            + "table.md, table.index { width: 100%; }\n"
            + "table.md { font-size: 10pt; margin-bottom: 4pt; }\n"
            + "th { color: " + MUTED + "; font-weight: bold; font-size: 9pt; letter-spacing: 0.04em; text-transform: uppercase; text-align: left; vertical-align: bottom; border-bottom: 1.2pt solid " + INK + "; }\n"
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
            + ".cover-team { font-size: 11pt; font-weight: bold; letter-spacing: 0.06em; color: " + MUTED + "; margin: 0; }\n"
            + ".cover-title { font-size: 54pt; font-weight: bold; line-height: 1.0; margin: 0.12in 0 0.2in; letter-spacing: -0.02em; }\n"
            + ".cover-sub { font-size: 15pt; line-height: 1.45; margin: 0; }\n"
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
            // short pages: bigger words so the page is not half empty (each still fits: the overflow check)
            + "#route-key .content { zoom: 1.25; }\n#light .content { zoom: 1.3; }\n#driver-station .content { zoom: 1.04; }\n#troubleshooting .content { zoom: 1.06; }\n"
            + "table.index { font-size: 12pt; line-height: 1.2; }\n"
            + "table.index td:not(:nth-child(2)):not(:nth-child(7)), table.index th { white-space: nowrap; }\n"
            // the "No Tip Seen" words may wrap (route 5 says what it shoots), so the route names keep their width
            + "table.index td:nth-child(7) { width: 1.45in; }\n"
            + "table.index td.n, table.index th.n { padding-right: 0.18in; }\n"
            + "table.index th { padding: 4pt 0.08in 6pt 0; font-size: 10.5pt; }\n"
            + "table.index td { padding: 8pt 0.08in 8pt 0; border-bottom: 0.75pt solid " + LINE + "; }\n"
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
            + "table.timeline td:nth-child(3) { width: 40%; }\n"
            + "table.timeline td:nth-child(4) { width: 44%; }\n"
            // partner column gray, our column blue; a white line between rows; a deadline row bold with blue lines
            + "table.timeline td:nth-child(3) { background: " + SURFACE + "; padding-left: 4pt; }\n"
            + "table.timeline td:nth-child(4) { background: " + ACCENT_TINT + "; padding-left: 4pt; }\n"
            + "table.timeline td:nth-child(3), table.timeline td:nth-child(4) { border-bottom: 1.5pt solid #FFFFFF; }\n"
            + "table.timeline tr.deadline td:nth-child(n) { font-weight: bold; color: " + INK + "; border-top: 1pt solid " + ACCENT + "; border-bottom: 1pt solid " + ACCENT + "; }\n"
            + "table.timeline th:nth-child(3), table.timeline th:nth-child(4) { padding-left: 4pt; }\n"
            + "table.timeline { font-size: 10.5pt; line-height: 1.15; border-collapse: collapse; }\n"
            + "table.timeline td { padding: 1.2pt 0.08in 1.2pt 0; vertical-align: middle; }\n"
            + "table.timeline .stx { line-height: 12pt; }\n"
            + "table.timeline .bcol { width: 15pt; }\n"
            + "table.timeline .badge { width: 15pt; height: 12pt; border-radius: 6pt; line-height: 10pt; }\n"
            + "table.timeline.dense td { padding: 0.4pt 0.08in 0.4pt 0; }\n"
            + "table.timeline.dense { font-size: 10pt; line-height: 1.1; }\n"
            + "table.timeline.dense .badge { width: 15pt; height: 11pt; border-radius: 5.5pt; line-height: 9pt; }\n"
            + "table.timeline.dense .stx { line-height: 11pt; }\n"
            + ".st { display: flex; align-items: flex-start; }\n"
            + ".ev { font-weight: bold; }\n"
            + ".route-layout { height: 100%; display: flex; flex-direction: column; }\n"
            + ".route-layout > * { flex: none; }\n"
            + ".place { font-size: 10pt; margin: 0 0 1pt; white-space: nowrap; overflow: hidden; color: " + MUTED + "; }\n"
            + ".place .lbl { color: " + INK + "; }\n"
            // the pictures grow up to their full width, never taller (a short route's steps then sit right under them), and shrink to make room
            + ".route-layout > .pair { flex: 0 1 " + String.format(Locale.ROOT, "%.2f", fullFieldHeightIn()) + "in; min-height: " + String.format(Locale.ROOT, "%.2f", minFieldHeightIn()) + "in; display: flex; justify-content: space-between; gap: 0.1in; margin-top: 2pt; }\n"
            + ".pair figure { position: relative; margin: 0; flex: 1 1 0; min-width: 0; display: flex; }\n"
            + ".pair figcaption { position: absolute; top: 0; left: 0; font-weight: bold; font-size: 10pt; line-height: 1.15; white-space: nowrap; }\n"
            + ".pair figcaption span { font-weight: normal; color: " + MUTED + "; }\n"
            + ".pair figure.red figcaption { color: " + org.firstinspires.ftc.teamcode.config.AutoPlanning.Diagram.RENDER_INK_RED + "; }\n"
            + ".pair figure.blue figcaption { color: " + org.firstinspires.ftc.teamcode.config.AutoPlanning.Diagram.RENDER_INK_BLUE + "; }\n"
            + ".pair svg { display: block; flex: 1 1 0; min-width: 0; width: 100%; height: 100%; }\n"
            + ".partner-note { font-size: 9.5pt; line-height: 1.2; background: " + ACCENT_TINT + "; border-radius: 4pt; padding: 3pt 0.12in; margin: 3pt 0 2pt; }\n"
            + ".steps-head { font-size: 10pt; margin: 4pt 0 2pt; }\n"
            + ".steps-head i { color: " + MUTED + "; font-size: 9pt; font-style: normal; margin-left: 4pt; }\n"
            + "ol.steps { list-style: none; padding: 4pt 0 0; border-top: 0.75pt solid " + LINE + "; margin: 0 0 1pt; display: grid; grid-auto-flow: column; grid-template-rows: repeat(var(--rows), auto); grid-template-columns: repeat(3, minmax(0, 1fr)); column-gap: " + STEPS_GAP_IN + "in; row-gap: 1.5pt; font-size: " + STEP_PT + "pt; }\n"
            + "ol.steps li { display: flex; align-items: flex-start; margin: 0; }\n"
            // a step that runs only if no tip is seen: gray words, as its gray dashed path
            + "ol.steps li.notip .stx, ol.steps li.notip .t { color: " + MUTED + "; font-style: italic; }\n"
            + "#checklist-match b { white-space: nowrap; }\n"
            + ".bcol { flex: none; width: " + STEP_BADGE_PT + "pt; }\n"
            + ".badge { display: inline-block; box-sizing: border-box; width: 15pt; height: 12pt; padding: 0; letter-spacing: -0.03em; vertical-align: top; border: 1pt solid " + INK + "; border-radius: 6pt; text-align: center; font-size: 9pt; line-height: 10pt; font-weight: bold; color: " + INK + "; background: #FFFFFF; }\n"
            + ".badge.two { letter-spacing: -0.06em; }\n"
            + ".stx { flex: 1 1 auto; line-height: 12pt; min-width: 0; }\n"
            + ".t { flex: none; margin-left: " + STEP_TIME_GAP_PT + "pt; white-space: nowrap; color: " + MUTED + "; line-height: 12pt; }\n"
            + ".legend.key svg { display: block; width: 100%; height: auto; }\n"
            // the one-column key fills the column's height (in, inside the 1.25 zoom), not its width
            + "#route-key .legend.key svg { width: auto; max-width: 100%; height: 4.1in; }\n"
            + "ul.plain.big { font-size: 12pt; }\n"
            + "ul.plain.big > li { margin-bottom: 8pt; padding-left: 13pt; }\n"
            + "ul.plain.big > li::before { top: 6pt; width: 5pt; height: 5pt; }\n"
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
            // the partner page: roomier, so both columns reach down the page
            + "#partner table.md { font-size: 11pt; }\n"
            + "#partner table.md th, #partner table.md td { padding: 5pt 0.08in 5pt 0; }\n"
            + "#partner h2 { font-size: 10pt; margin: 16pt 0 8pt; }\n"
            + "#partner ul.plain, #partner ul.ticks { font-size: 12pt; }\n"
            + "#partner ul.plain > li, #partner .ticks > li { margin-bottom: 10pt; }\n"
            + "#partner .box { width: 12pt; height: 12pt; top: 1pt; }\n"
            + "#partner .caption { font-size: 10pt; }\n"
            + "table.timeline .bcol { width: 19pt; }\n"
            + "@media screen { body { background: #8a8a8a; } .page { background: #FFFFFF; margin: 0.4in auto; outline: 0.3in solid #FFFFFF; } #cover { outline: none; } .page[data-overflow] { box-shadow: 0 0 0 0.35in #d00; } }\n";
}
