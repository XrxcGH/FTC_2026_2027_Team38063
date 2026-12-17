package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerCollectPlan;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.StartPoseSearch;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StraightPickup;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * Draws an {@link AutoRoute} as an SVG: top view of the 141.348 x 141.348 in field, AUDIENCE at the BOTTOM, red alliance on the LEFT.
 * SVG ids and classes ({@code #field}, {@code #route}, {@code g.drive-leg}, {@code #legend}, ...) are used by tests: do not rename them.
 */
public final class RouteSvgRenderer {
    private RouteSvgRenderer() {
    }

    /** The ink colour of routes of this alliance. */
    public static String inkFor(Alliance alliance) {
        return alliance == Alliance.RED ? AutoPlanning.Diagram.RENDER_INK_RED : AutoPlanning.Diagram.RENDER_INK_BLUE;
    }

    /** What a drawing shows. */
    private enum Mode {
        /** The print style: title, field, legend and step list. */
        PRINT,
        /** The print style field alone (no title, legend or step list), for pages that put two fields side by side. */
        FIELD,
        /** The programmer picture: validator findings, legal start strips, rule codes and step labels on the field. */
        DEBUG
    }

    // ---- print style (the default) ----

    /** Renders the route for the alliance in the print style (a RED route is turned half a turn for BLUE). */
    public static String render(AutoRoute route, Alliance alliance) {
        return render(route, alliance, new TimingModel());
    }

    /** As {@link #render(AutoRoute, Alliance)} with the given {@code timing}. */
    public static String render(AutoRoute route, Alliance alliance, TimingModel timing) {
        return render(route, alliance, timing, RouteCatalog.menuNumber(route.id()));
    }

    /** As above, with the Driver Station menu number {@code menuNumber} in the title ("Route 3 - ..."; 0 = no number). */
    public static String render(AutoRoute route, Alliance alliance, TimingModel timing, int menuNumber) {
        AutoRoute own = route.forAlliance(alliance);
        return new Drawing(own, RouteAnalysis.of(own, new FieldModel(), timing), new ArrayList<Issue>(), false, menuNumber, Mode.PRINT).draw();
    }

    /**
     * The print style field alone: the field with the route, its step numbers and the wall labels, no title, legend or step list.
     * Its viewBox is cropped to the field ({@link #FIELD_VIEW_WIDTH_PX} x {@link #FIELD_VIEW_HEIGHT_PX}). The numbers match
     * {@link RouteStepList}; RED and BLUE have the same numbers, so one step list serves both.
     */
    public static String renderField(AutoRoute route, Alliance alliance, TimingModel timing) {
        AutoRoute own = route.forAlliance(alliance);
        return new Drawing(own, RouteAnalysis.of(own, new FieldModel(), timing), new ArrayList<Issue>(), false,
                RouteCatalog.menuNumber(route.id()), Mode.FIELD).draw();
    }

    /** As {@link #renderField(AutoRoute, Alliance, TimingModel)} with the default timing. */
    public static String renderField(AutoRoute route, Alliance alliance) {
        return renderField(route, alliance, new TimingModel());
    }

    /**
     * The legend of the route alone (only the symbols its diagrams use), {@code widthPx} wide, in the alliance's ink.
     * For a page that shows {@link #renderField} pictures.
     */
    public static String renderLegend(AutoRoute route, Alliance alliance, TimingModel timing, double widthPx) {
        AutoRoute own = route.forAlliance(alliance);
        Drawing d = new Drawing(own, RouteAnalysis.of(own, new FieldModel(), timing), new ArrayList<Issue>(), false,
                RouteCatalog.menuNumber(route.id()), Mode.FIELD);
        return d.legendOnly(widthPx);
    }

    /** The order of the legend items on the key page (icon names of the legend). */
    private static final String[] KEY_ORDER = {"badge", "robot", "park", "end", "front", "drive", "gentle", "notip", "handle", "heading",
            "approach", "shoot", "intake", "flower", "up", "down"};

    /**
     * One legend for many routes (every symbol any of their pictures uses), in {@code columns} columns, for a key page.
     * Its words are 14.5 px, like the legend under a route picture.
     */
    public static String renderKey(List<AutoRoute> routes, Alliance alliance, TimingModel timing, int columns) {
        List<String[]> all = new ArrayList<String[]>();
        Drawing first = null;
        for (AutoRoute route : routes) {
            AutoRoute own = route.forAlliance(alliance);
            Drawing d = new Drawing(own, RouteAnalysis.of(own, new FieldModel(), timing), new ArrayList<Issue>(), false,
                    RouteCatalog.menuNumber(route.id()), Mode.FIELD);
            first = first == null ? d : first;
            for (String[] item : d.usedLegend()) {
                int seen = -1;
                for (int i = 0; i < all.size(); i++) {
                    seen = all.get(i)[0].equals(item[0]) ? i : seen;
                }
                if (seen < 0) {
                    all.add(item);
                } else if (item[1].length() > all.get(seen)[1].length()) {
                    all.set(seen, item);     // "Drive (color = speed)" over "Drive"
                }
            }
        }
        List<String[]> ordered = new ArrayList<String[]>();
        for (String icon : KEY_ORDER) {
            for (String[] item : all) {
                if (item[0].equals(icon)) {
                    ordered.add(item);
                }
            }
        }
        return first.keyOnly(ordered, columns);
    }

    /** Width and height (px) of the {@link #renderField} viewBox. */
    public static final double FIELD_VIEW_WIDTH_PX;
    public static final double FIELD_VIEW_HEIGHT_PX;

    static {
        double fieldPx = FieldGeometry.SIZE_IN * AutoPlanning.Diagram.RENDER_FIELD_SCALE_PX_PER_IN;
        FIELD_VIEW_WIDTH_PX = fieldPx + 2.0 * (RouteSvgRenderer.PRINT_AREA_SHOWN_IN * AutoPlanning.Diagram.RENDER_FIELD_SCALE_PX_PER_IN
                + RouteSvgRenderer.PRINT_FIELD_SIDE_ROOM_PX);
        FIELD_VIEW_HEIGHT_PX = fieldPx + RouteSvgRenderer.PRINT_FIELD_TOP_ROOM_PX + RouteSvgRenderer.PRINT_FIELD_BOTTOM_ROOM_PX;
    }

    // ---- programmer (debug) style ----

    /** The programmer picture: as the print style plus validator findings, rule codes and step labels (never printed). */
    public static String renderDebug(AutoRoute route, Alliance alliance) {
        AutoRoute own = route.forAlliance(alliance);
        return new Drawing(own, own.analyze(), new RouteValidator().validate(own), false, RouteCatalog.menuNumber(route.id()), Mode.DEBUG).draw();
    }

    /** As {@link #renderDebug(AutoRoute, Alliance)}, reusing validator findings the caller already has. */
    public static String renderDebug(AutoRoute route, Alliance alliance, List<Issue> issues) {
        AutoRoute own = route.forAlliance(alliance);
        return new Drawing(own, own.analyze(), issues, false, RouteCatalog.menuNumber(route.id()), Mode.DEBUG).draw();
    }

    /** As {@link #renderDebug(AutoRoute, Alliance)}, with the given {@code timing} for the route, findings and times. */
    public static String renderDebug(AutoRoute route, Alliance alliance, TimingModel timing) {
        AutoRoute own = route.forAlliance(alliance);
        RouteAnalysis analysis = RouteAnalysis.of(own, new FieldModel(), timing);
        return new Drawing(own, analysis, new RouteValidator(new FieldModel(), timing).validate(own), false, RouteCatalog.menuNumber(route.id()),
                Mode.DEBUG).draw();
    }

    /**
     * The programmer picture with findings the caller already has and the given {@code timing}; {@code startBands} also tints the legal
     * start stretches (G304) along the own walls ({@link StartPoseSearch#legalIntervals}).
     */
    public static String renderDebug(AutoRoute route, Alliance alliance, List<Issue> issues, TimingModel timing, boolean startBands) {
        return renderDebug(route, alliance, issues, timing, startBands, RouteCatalog.menuNumber(route.id()));
    }

    /** As above, with the route's Driver Station menu number {@code menuNumber} in the heading ("Route 3: ..."; 0 = no number). */
    public static String renderDebug(AutoRoute route, Alliance alliance, List<Issue> issues, TimingModel timing, boolean startBands, int menuNumber) {
        AutoRoute own = route.forAlliance(alliance);
        return new Drawing(own, RouteAnalysis.of(own, new FieldModel(), timing), issues, startBands, menuNumber, Mode.DEBUG).draw();
    }

    /** The heading of a route: "Route 2: BEHIND CELL: SHOOT, FLOWER, SHOOT, PARK | full title", or the full title alone when it has no menu number (0). */
    public static String heading(AutoRoute route, int menuNumber) {
        return menuNumber <= 0 ? route.title() : "Route " + menuNumber + ": " + RouteMenuNames.of(route) + " | " + route.title();
    }

    // small style details, kept here instead of in config/
    private static final String FONT = "Roboto, Helvetica, Arial, sans-serif";
    /** Chrome (title, step times): near-black headings, black body text. */
    private static final String CHROME_HEADING = "#15181D";
    private static final String CHROME_TEXT = "#000000";
    private static final String BORDER_COLOR = "#333333";
    private static final String MUTED_TEXT = "#555555";
    private static final String FRAME_FILL = "#9a9a9a";
    private static final String FRAME_STROKE = "#555555";
    private static final String FLOWER_FILL = "#f3b562";
    private static final String FLOWER_STROKE = "#b26a00";
    private static final String POLLEN_FILL = "#f2c230";
    private static final String POLLEN_STROKE = "#a67c00";
    private static final String ERROR_COLOR = "#b71c1c";
    private static final String WARN_COLOR = "#f9a825";
    private static final String HIGHLIGHT = "#ffffff";
    /** Print legend ink: dark gray, so one legend fits the RED and the BLUE picture. */
    private static final String LEGEND_INK = "#333333";
    /** The two corner wedges: dark triangles, the second tone of the robot next to the body in ink. */
    private static final String WEDGE_FILL = "#37474f";
    private static final String CHASSIS_OPACITY = "0.2";

    // print: the clean palette (light field like PathPlanner's, one color per kind of step)
    private static final String P_FLOOR = "#eef0f3";
    private static final String P_SEAM = "#ffffff";
    private static final String P_BORDER = "#474747";
    private static final String P_MUTED = "#6b7280";
    /** A step only for "no tip seen" (light gray, dashed). */
    static final String P_NO_TIP = "#9ca3af";
    private static final String P_HIVE = "#9aa0a6";
    private static final String P_FLOWER_RING = "#ef6c00";
    /** Start robot and START step. */
    static final String P_START = "#2e7d32";
    /** End robot (PARK or the last drive) and PARK step. */
    static final String P_END = "#c62828";
    /** Robot shown where it is half way through a turn on a drive. */
    static final String P_TURN = "#6c5ce7";
    static final String P_DRIVE = "#37474f";
    static final String P_SHOT = "#1565c0";
    static final String P_PICKUP = "#00695c";
    static final String P_FLOWER = "#bf360c";
    static final String P_WAIT = "#5d4037";
    /** The partner note under the step list (dark red for warnings). */
    private static final String P_NOTE = "#7a3b3b";

    /** Print: the color of a step's number (on the field and in the list); white text reads on each (contrast 4.5:1 or more). */
    public static String kindColor(StepKind kind, boolean flower) {
        switch (kind) {
            case START:
                return P_START;
            case SHOOT:
                return P_SHOT;
            case INTAKE:
                return flower ? P_FLOWER : P_PICKUP;
            case PARK:
                return P_END;
            case DRIVE:
                return P_DRIVE;
            default:
                return P_WAIT;
        }
    }
    private static final double BROKEN_FILL_OPACITY = 0.3;
    /** Space kept free (px) at the left and right edge of the image for the title, subtitle and footer. */
    private static final double LEFT_MARGIN_PX = 24.0;
    private static final double LEGEND_ROW_SPACING_PX = 17.0;
    private static final double FOOTER_GAP_PX = 22.0;
    private static final double ISSUE_LINE_SPACING_PX = 11.2;
    private static final int ISSUE_LINE_MAX_CHARS = 158;
    private static final double SAME_POSE_IN = 0.5;

    // print style: sizes (px) chosen so the smallest text is about 8 pt on a landscape Letter page
    /** Top of the print viewBox (px): the title sits above the rear wall label, at negative y. */
    private static final double PRINT_TOP_PX = -42.0;
    /** Full print picture width (px): field panel on the left, step list on the right. */
    private static final double PRINT_WIDTH_PX = 1320.0;
    /** Left edge (px) of the step list. */
    private static final double PRINT_PANEL_X_PX = 872.0;
    private static final double PRINT_MARGIN_PX = 24.0;
    private static final double PRINT_TITLE_PX = 25.0;
    private static final double PRINT_INFO_PX = 16.0;
    // field texts: the field picture prints at least 4.65 in wide in the booklet (0.437 pt per px), so 21 px is about 9.2 pt
    private static final double PRINT_FIELD_LABEL_PX = 19.0;
    private static final double PRINT_CELL_LABEL_PX = 21.0;
    private static final double PRINT_CUE_PX = 21.0;
    private static final double PRINT_TILE_LABEL_PX = 21.0;
    private static final double PRINT_WALL_LABEL_PX = 21.0;
    private static final double PRINT_AREA_LABEL_PX = 21.0;
    /** Letter spacing of the wall and area labels (em, 0.04 = 0.8 px at 20 px): more breaks "WALL" into "WAL L". */
    private static final double PRINT_LABEL_TRACKING_EM = 0.04;
    private static final double PRINT_ZONE_LABEL_PX = 18.0;
    private static final double PRINT_LEGEND_PX = 14.5;
    private static final double PRINT_STEP_PX = 15.5;
    private static final double PRINT_STEP_LINE_PX = 20.0;
    private static final double PRINT_BADGE_R_PX = 13.0;
    /** Print: the back (shooter) edge is this much thicker than the front edge, and dashed: they differ in black and white too. */
    private static final double BACK_EDGE_PRINT_WIDTH = 1.4;
    private static final String BACK_EDGE_PRINT_DASH = "7 4";
    /** Print: the light gray hatch on the other alliance's HIVE cells, so a black and white print still shows which cells are ours. */
    private static final String OTHER_HIVE_HATCH = "#9a9a9a";
    /** Digits of a step number circle (px): one digit, and two digits a little smaller so 10-14 fit the same circle. */
    private static final double PRINT_BADGE_FONT_PX = 18.0;
    private static final double PRINT_BADGE_FONT_2_PX = 15.0;
    /** Enlarged inset: a spot is crowded when this many step points sit in one tile; the inset shows it this many times bigger. */
    private static final int INSET_MIN_STEPS = 5;
    private static final double INSET_ZOOM = 2.0;
    /** Inset: room (in) kept around the crowded points, and the smallest and largest area (in) it shows. */
    private static final double INSET_MARGIN_IN = 4.0;
    private static final double INSET_MIN_SIDE_IN = 20.0;
    private static final double INSET_MAX_SIDE_IN = 24.0;
    /** The tag on the inset: drawn twice as big. */
    private static final String INSET_TAG = "\u00d72";
    /** Space kept free (px) around a step number circle (5 px is about 2 pt). */
    private static final double PRINT_BADGE_GAP_PX = 9.0;
    /** Longest free leader line (px, about 0.6 in printed) from a step number to its point; longer ones cost more. */
    private static final double PRINT_LEADER_MAX_PX = 96.0;
    /** How much of the ALLIANCE AREA is drawn outside the wall in print (in). */
    private static final double PRINT_AREA_SHOWN_IN = 6.0;
    /** Room (px) beside, above and below the field in the field-only picture (alliance labels, wall labels, tile letters). */
    private static final double PRINT_FIELD_SIDE_ROOM_PX = 30.0;
    private static final double PRINT_FIELD_TOP_ROOM_PX = 32.0;
    private static final double PRINT_FIELD_BOTTOM_ROOM_PX = 60.0;

    private static final class Drawing {
        private final AutoRoute route;
        private final RouteAnalysis a;
        private final List<Issue> issues;
        private final AllianceField f;
        private final Alliance alliance;
        /** The route's ink (the alliance colour); the print legend swaps it for {@link #LEGEND_INK} while it draws. */
        private String ink;
        // px per inch and where the field sits (px); the enlarged inset changes them while it draws
        private double s = AutoPlanning.Diagram.RENDER_FIELD_SCALE_PX_PER_IN;
        private final double canvas = AutoPlanning.Diagram.RENDER_CANVAS_PX;
        private double fieldPx;
        private double x0;
        private double yTop;
        private double yBottom;
        private final double legendTop;
        private final double fontPx = AutoPlanning.Diagram.RENDER_FONT_PX;
        private final double badgeR = AutoPlanning.Diagram.RENDER_BADGE_RADIUS_PX;
        private SvgWriter w = new SvgWriter();
        private final List<double[]> badges = new ArrayList<double[]>();     // {x, y}
        private final List<double[]> labelBoxes = new ArrayList<double[]>(); // {x0, y0, x1, y1}
        private final Set<String> labelledNominal = new HashSet<String>();

        /** True if the legal start stretches (rule G304) are drawn along the own walls. */
        private final boolean startBands;

        /** The Driver Station menu number shown in the title (0 = none). */
        private final int menuNumber;

        /** What is drawn: print (default), field only, or the programmer picture. */
        private final Mode mode;
        /** True for the print style and the field-only picture. */
        private final boolean print;
        /** Print: robot outlines (px corners), text boxes and structure boxes that labels and step numbers keep clear of. */
        private final List<double[][]> robots = new ArrayList<double[][]>();
        private final List<double[]> textBoxes = new ArrayList<double[]>();       // {x0, y0, x1, y1}
        private final List<Object[]> structureBoxes = new ArrayList<Object[]>(); // {owner, double[] box}
        /** Print: the step number circles {x, y, anchorX, anchorY}, by step index. */
        private final List<double[]> printBadges = new ArrayList<double[]>();
        /** Print: labels of the LOADING ZONEs, FLOWERs and GARDENs, always in the same spot, drawn over the route: {class, lines, fill}. */
        private final List<Object[]> topLabels = new ArrayList<Object[]>();
        private final RouteStepList steps;
        /** The steps as drawn: a step only for "no tip seen" as its give-up plan plays it ({@link RouteAnalysis#stepAsPlayed}). */
        private final List<RouteAnalysis.StepInfo> drawn = new ArrayList<RouteAnalysis.StepInfo>();

        Drawing(AutoRoute route, RouteAnalysis analysis, List<Issue> issues, boolean startBands, int menuNumber, Mode mode) {
            this.mode = mode;
            this.print = mode != Mode.DEBUG;
            this.menuNumber = menuNumber;
            this.startBands = startBands;
            this.route = route;
            this.alliance = route.alliance();
            this.a = analysis;
            this.f = a.field();
            this.issues = issues;
            this.ink = inkFor(alliance);
            this.fieldPx = f.model().size() * s;
            this.x0 = (canvas - fieldPx) / 2.0;
            this.yTop = AutoPlanning.Diagram.RENDER_FIELD_TOP_PX;
            this.yBottom = yTop + fieldPx;
            this.legendTop = yBottom + AutoPlanning.Diagram.RENDER_LEGEND_GAP_PX;
            this.steps = RouteStepList.of(analysis, menuNumber);
            for (int i = 0; i < analysis.steps().size(); i++) {
                drawn.add(analysis.stepAsPlayed(i));
            }
        }

        /** True for a step only for "no tip seen": drawn light gray and dashed, the full plan skips it. */
        private boolean noTip(RouteAnalysis.StepInfo info) {
            return route.giveUpOnly(info.index);
        }

        private double sx(double x) {
            return x0 + x * s;
        }

        private double sy(double y) {
            return yBottom - y * s;
        }

        private double len(double inches) {
            return inches * s;
        }

        private String pt(double x, double y) {
            return n(sx(x)) + "," + n(sy(y));
        }

        private String points(ConvexPolygon poly) {
            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < poly.size(); i++) {
                sb.append(i == 0 ? "" : " ").append(pt(poly.corner(i).x, poly.corner(i).y));
            }
            return sb.toString();
        }

        private String points(Footprint fp) {
            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < 4; i++) {
                if (i > 0) {
                    sb.append(' ');
                }
                sb.append(pt(fp.corner(i).x, fp.corner(i).y));
            }
            return sb.toString();
        }

        private double textWidth(String text, double size) {
            return text.length() * size * AutoPlanning.Diagram.RENDER_LABEL_CHAR_WIDTH_EM;
        }

        /** Font size (px) for a line at the left margin: {@code basePx}, or smaller so it fits (SVG text is never wrapped). */
        private double fitFontPx(String text, double basePx) {
            double room = canvas - 2.0 * LEFT_MARGIN_PX;
            double fitting = room / (text.length() * AutoPlanning.Diagram.RENDER_LABEL_CHAR_WIDTH_EM);
            // rounded DOWN to a tenth of a pixel so the line never goes past the margin
            return Math.min(basePx, Math.floor(fitting * 10.0) / 10.0);
        }

        String draw() {
            if (print) {
                return drawPrint();
            }
            header();
            w.empty("rect", "id", "background", "x", "0", "y", "0", "width", n(canvas), "height", n(canvas), "fill",
                    AutoPlanning.Diagram.RENDER_BACKGROUND);
            title();
            floor();
            structures();
            if (startBands) {
                startBands();
            }
            route();
            legend();
            footer();
            w.close("svg");
            return w.toString();
        }

        // =============================================================================================
        // print style
        // =============================================================================================

        private double areaPx() {
            return len(PRINT_AREA_SHOWN_IN);
        }

        /** The print picture: title, field with the route and step numbers, legend, step list. FIELD: the field alone. */
        private String drawPrint() {
            collectRobots();
            collectStructureBoxes();
            collectRouteLines();
            if (mode == Mode.PRINT) {
                printTitle();
            }
            printFloor();
            printStructures();
            planInset();
            route();
            double bottom = yBottom + PRINT_FIELD_BOTTOM_ROOM_PX - 8.0;
            double[] vb;
            if (mode == Mode.PRINT) {
                double legendBottom = printLegend(PRINT_MARGIN_PX, yBottom + 84.0, PRINT_PANEL_X_PX - 2.0 * PRINT_MARGIN_PX);
                double panelBottom = stepPanel();
                bottom = Math.max(legendBottom, panelBottom);
                vb = new double[] {0.0, PRINT_TOP_PX, PRINT_WIDTH_PX, Math.ceil(bottom + 16.0 - PRINT_TOP_PX)};
            } else {
                vb = new double[] {x0 - areaPx() - PRINT_FIELD_SIDE_ROOM_PX, yTop - PRINT_FIELD_TOP_ROOM_PX, FIELD_VIEW_WIDTH_PX, FIELD_VIEW_HEIGHT_PX};
            }
            SvgWriter head = new SvgWriter();
            printHead(head, vb);
            return head.toString() + w.toString() + "</svg>\n";
        }

        private void printHead(SvgWriter h, double[] vb) {
            String box = n(vb[0]) + " " + n(vb[1]) + " " + n(vb[2]) + " " + n(vb[3]);
            h.open("svg", "xmlns", "http://www.w3.org/2000/svg", "viewBox", box, "width", n(vb[2]), "height", n(vb[3]), "role", "img",
                    "aria-labelledby", "svg-title svg-desc", "font-family", FONT, "data-style", mode == Mode.PRINT ? "print" : "field");
            h.element("title", heading(route, menuNumber) + " - " + alliance + " alliance", "id", "svg-title");
            StringBuilder d = new StringBuilder();
            d.append("Top view of the BIOBUZZ field, audience at the bottom, red alliance on the left. ");
            d.append(steps.title()).append(" for the ").append(alliance).append(" alliance: ").append(steps.summary(alliance)).append(". Steps: ");
            for (RouteStepList.Line line : steps.lines()) {
                d.append(line.number == 1 ? "" : "; ").append(line.number).append(' ').append(line.fullText());
            }
            d.append('.');
            if (!steps.partnerNote().isEmpty()) {
                d.append(' ').append(steps.partnerNote());
            }
            h.element("desc", d.toString(), "id", "svg-desc");
            h.empty("rect", "id", "background", "x", n(vb[0]), "y", n(vb[1]), "width", n(vb[2]), "height", n(vb[3]), "fill",
                    AutoPlanning.Diagram.RENDER_BACKGROUND);
        }

        /** A print text: always carries its own font (some viewers do not pass the root font down). Its box is kept. */
        private void ptext(String cls, String id, String text, double x, double y, double size, boolean bold, String anchor, String fill,
                           double spacing, boolean rotated) {
            String transform = null;
            double ty = y;
            if (rotated) {
                // (x, y) is the middle of the line; the text is turned to read bottom to top
                ty = y + 0.29 * size;
                transform = "rotate(-90 " + n(x) + " " + n(y) + ")";
            }
            w.element("text", text, "class", cls, "id", id, "x", n(x), "y", n(ty), "font-family", FONT, "font-size", n(size),
                    "font-weight", bold ? "bold" : null, "text-anchor", "start".equals(anchor) ? null : anchor, "fill", fill,
                    "letter-spacing", spacing > 0.0 ? n(spacing) : null, "transform", transform);
        }

        /** One line of a label: what it says and where. Rotated lines give their middle in (x, y). */
        private final class TextLine {
            final String text;
            final double x;
            final double y;
            final String anchor;
            final double size;
            final boolean bold;
            final boolean rotated;
            final double spacing;

            TextLine(String text, double x, double y, String anchor, double size, boolean bold, boolean rotated, double spacing) {
                this.text = text;
                this.x = x;
                this.y = y;
                this.anchor = anchor;
                this.size = size;
                this.bold = bold;
                this.rotated = rotated;
                this.spacing = spacing;
            }

            double[] box() {
                double wd = TextMetrics.width(text, size, bold, spacing);
                if (rotated) {
                    double half = 0.51 * size;
                    return new double[] {x - half, y - wd / 2.0, x + half, y + wd / 2.0};
                }
                double left = "middle".equals(anchor) ? x - wd / 2.0 : "end".equals(anchor) ? x - wd : x;
                return new double[] {left, y - TextMetrics.ascent(size), left + wd, y + TextMetrics.descent(size)};
            }
        }

        private TextLine line(String text, double x, double y, String anchor, double size) {
            return new TextLine(text, x, y, anchor, size, true, false, 0.0);
        }

        private TextLine turned(String text, double cx, double cy, double size) {
            return new TextLine(text, cx, cy, "middle", size, true, true, 0.0);
        }

        /** Every robot outline the route draws (print: start and park, or the last drive's end), in px, so labels and step numbers keep off them. */
        private void collectRobots() {
            for (RouteAnalysis.StepInfo info : drawn) {
                if (info.step.kind() == StepKind.START) {
                    addRobot(info.to);
                } else if (info.step.kind() == StepKind.PARK) {
                    addRobot(((Step.Park) info.step).pose());
                }
            }
            RouteAnalysis.StepInfo last = drawn.get(drawn.size() - 1);
            if (last.step.kind() == StepKind.DRIVE) {
                addRobot(last.to);
            }
        }

        private void addRobot(Pose2 pose) {
            Footprint fp = Footprint.of(pose);
            double[][] poly = new double[4][];
            for (int i = 0; i < 4; i++) {
                poly[i] = new double[] {sx(fp.corner(i).x), sy(fp.corner(i).y)};
            }
            robots.add(poly);
        }

        private double[] pxBox(Rect r) {
            return new double[] {sx(r.minX), sy(r.maxY), sx(r.maxX), sy(r.minY)};
        }

        /** Field pieces that a label of another piece must not cover. */
        private void collectStructureBoxes() {
            for (int i = 0; i < f.flowerPlates().size(); i++) {
                structureBoxes.add(new Object[] {"flower" + i, pxBox(f.flowerPlates().get(i))});
            }
            for (Alliance g : Alliance.values()) {
                structureBoxes.add(new Object[] {"garden" + g, pxBox(f.garden(g))});
                structureBoxes.add(new Object[] {"zone" + g, pxBox(f.loadingZone(g))});
                Side up = f.model().initialUpSide(g);
                structureBoxes.add(new Object[] {"cell" + g + up, pxBox(f.cellPlan(g, up, true))});
                structureBoxes.add(new Object[] {"cell" + g + up.opposite(), pxBox(f.cellPlan(g, up.opposite(), false))});
            }
            for (ConvexPolygon piece : f.model().hiveSolid().pieces()) {
                double[] b = {Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
                for (int i = 0; i < piece.size(); i++) {
                    b[0] = Math.min(b[0], sx(piece.corner(i).x));
                    b[2] = Math.max(b[2], sx(piece.corner(i).x));
                    b[1] = Math.min(b[1], sy(piece.corner(i).y));
                    b[3] = Math.max(b[3], sy(piece.corner(i).y));
                }
                structureBoxes.add(new Object[] {"feet", b});
            }
        }

        private static boolean boxesOverlap(double[] p, double[] q, double pad) {
            return p[0] < q[2] + pad && p[2] > q[0] - pad && p[1] < q[3] + pad && p[3] > q[1] - pad;
        }

        /** True if an axis-aligned box and a convex polygon overlap (separating axis test). */
        private static boolean boxHitsPolygon(double[] box, double[][] poly, double pad) {
            double[][] rect = {{box[0] - pad, box[1] - pad}, {box[2] + pad, box[1] - pad}, {box[2] + pad, box[3] + pad}, {box[0] - pad, box[3] + pad}};
            return !separated(rect, poly) && !separated(poly, rect);
        }

        /** True if an edge normal of {@code a} separates the two convex shapes. */
        private static boolean separated(double[][] a, double[][] b) {
            for (int i = 0; i < a.length; i++) {
                double[] p = a[i];
                double[] q = a[(i + 1) % a.length];
                double nx = q[1] - p[1];
                double ny = p[0] - q[0];
                double aMin = Double.MAX_VALUE;
                double aMax = -Double.MAX_VALUE;
                for (double[] v : a) {
                    double d = v[0] * nx + v[1] * ny;
                    aMin = Math.min(aMin, d);
                    aMax = Math.max(aMax, d);
                }
                double bMin = Double.MAX_VALUE;
                double bMax = -Double.MAX_VALUE;
                for (double[] v : b) {
                    double d = v[0] * nx + v[1] * ny;
                    bMin = Math.min(bMin, d);
                    bMax = Math.max(bMax, d);
                }
                if (aMax < bMin || bMax < aMin) {
                    return true;
                }
            }
            return false;
        }

        /** Distance (px) from a point to a convex polygon: 0 inside it. */
        private static double distanceToPolygon(double x, double y, double[][] poly) {
            boolean inside = true;
            double best = Double.MAX_VALUE;
            double sign = 0.0;
            for (int i = 0; i < poly.length; i++) {
                double[] p = poly[i];
                double[] q = poly[(i + 1) % poly.length];
                double cross = (q[0] - p[0]) * (y - p[1]) - (q[1] - p[1]) * (x - p[0]);
                if (sign == 0.0) {
                    sign = Math.signum(cross);
                } else if (Math.signum(cross) != 0.0 && Math.signum(cross) != sign) {
                    inside = false;
                }
                best = Math.min(best, segmentDistance(x, y, p[0], p[1], q[0], q[1]));
            }
            return inside ? 0.0 : best;
        }

        private static double segmentDistance(double x, double y, double x1, double y1, double x2, double y2) {
            double dx = x2 - x1;
            double dy = y2 - y1;
            double l2 = dx * dx + dy * dy;
            double t = l2 < 1e-12 ? 0.0 : Math.max(0.0, Math.min(1.0, ((x - x1) * dx + (y - y1) * dy) / l2));
            return Math.hypot(x - (x1 + t * dx), y - (y1 + t * dy));
        }

        /** Distance (px) from a point to a box: 0 inside it. */
        private static double distanceToBox(double x, double y, double[] b) {
            double dx = Math.max(Math.max(b[0] - x, 0.0), x - b[2]);
            double dy = Math.max(Math.max(b[1] - y, 0.0), y - b[3]);
            return Math.hypot(dx, dy);
        }

        /** True if the segment crosses the box (or ends in it). */
        private static boolean segmentHitsBox(double x1, double y1, double x2, double y2, double[] b) {
            int steps = (int) Math.ceil(Math.hypot(x2 - x1, y2 - y1) / 2.0) + 1;
            for (int i = 0; i <= steps; i++) {
                double t = (double) i / steps;
                double x = x1 + (x2 - x1) * t;
                double y = y1 + (y2 - y1) * t;
                if (x > b[0] && x < b[2] && y > b[1] && y < b[3]) {
                    return true;
                }
            }
            return false;
        }

        /** How badly a label candidate collides (0 = free). {@code inField}: the label must be inside the field, else outside it. */
        private double labelCost(List<TextLine> lines, String owner, boolean inField) {
            double cost = 0.0;
            double[] field = {x0, yTop, x0 + fieldPx, yBottom};
            for (TextLine t : lines) {
                double[] b = t.box();
                if (inField) {
                    if (b[0] < field[0] + 3 || b[2] > field[2] - 3 || b[1] < field[1] + 3 || b[3] > field[3] - 3) {
                        cost += 1000.0;
                    }
                    for (double[][] robot : robots) {
                        if (boxHitsPolygon(b, robot, 4.0)) {
                            cost += 600.0;     // a few px clear of every robot outline (a label on a robot reads as its name)
                        }
                    }
                } else if (boxesOverlap(b, field, 2.0)) {
                    cost += 1000.0;
                }
                for (double[] o : textBoxes) {
                    if (boxesOverlap(b, o, 2.0)) {
                        cost += 200.0;
                    }
                }
                for (Object[] s : structureBoxes) {
                    double[] sb = (double[]) s[1];
                    boolean own = s[0].equals(owner) || owner.startsWith("cell") && s[0].equals("feet");   // a cell label may touch the legs
                    if (!own && boxesOverlap(b, sb, 1.0)) {
                        cost += 50.0;
                    } else if (s[0].equals(owner) && boxesOverlap(b, sb, 0.0) && !(b[0] >= sb[0] && b[2] <= sb[2] && b[1] >= sb[1] && b[3] <= sb[3])) {
                        cost += 30.0;     // its own label half in, half out of the box
                    }
                }
                double[] padded = {b[0] - 2.0, b[1] - 2.0, b[2] + 2.0, b[3] + 2.0};
                // one cost per step whose line crosses the label (a curved leg is many short segments)
                Set<Integer> crossed = new HashSet<Integer>();
                for (double[] seg : routeLines) {
                    if (!crossed.contains((int) seg[4]) && segmentHitsBox(seg[0], seg[1], seg[2], seg[3], padded)) {
                        crossed.add((int) seg[4]);
                    }
                }
                cost += 60.0 * crossed.size();
                for (double[] ring : rings) {
                    if (ringHitsBox(ring, padded)) {
                        cost += 150.0;
                    }
                }
            }
            return cost;
        }

        /** Picks the first candidate that collides with nothing (else the least bad one), keeps its boxes and returns it. */
        @SafeVarargs
        private final List<TextLine> placeLabel(String owner, boolean inField, List<TextLine>... candidates) {
            List<TextLine> best = chooseLabel(owner, inField, true, candidates);
            for (TextLine t : best) {
                textBoxes.add(t.box());
            }
            return best;
        }

        /**
         * A field label (FLOWER, GARDEN, LOADING ZONE, a cell): the first of its own spots that is clear of robots, route lines, rings
         * and other labels (else the least bad one, never slid away from its piece). It is drawn over the route with a white halo.
         */
        @SafeVarargs
        private final void topLabel(String cls, String owner, String fill, List<TextLine>... candidates) {
            List<TextLine> best = chooseLabel(owner, true, false, candidates);
            for (TextLine t : best) {
                textBoxes.add(t.box());
            }
            topLabels.add(new Object[] {cls, best, fill, owner});
        }

        /** The best candidate (see {@link #placeLabel}); {@code slide}: if all collide, may slide the first one outward. Keeps nothing. */
        @SafeVarargs
        private final List<TextLine> chooseLabel(String owner, boolean inField, boolean slide, List<TextLine>... candidates) {
            List<TextLine> best = candidates[0];
            double bestCost = Double.MAX_VALUE;
            for (List<TextLine> c : candidates) {
                double cost = labelCost(c, owner, inField);
                if (cost < bestCost) {
                    best = c;
                    bestCost = cost;
                    if (cost == 0.0) {
                        break;
                    }
                }
            }
            // all taken: slide the first choice step by step outward until it is free
            for (double rad = 8.0; slide && bestCost > 0.0 && rad <= 200.0; rad += 8.0) {
                for (int k = 0; k < 16 && bestCost > 0.0; k++) {
                    double angle = Math.toRadians(22.5 * k);
                    List<TextLine> moved = new ArrayList<TextLine>();
                    for (TextLine t : candidates[0]) {
                        moved.add(new TextLine(t.text, t.x + rad * Math.cos(angle), t.y + rad * Math.sin(angle), t.anchor, t.size, t.bold, t.rotated,
                                t.spacing));
                    }
                    double cost = labelCost(moved, owner, inField);
                    if (cost < bestCost) {
                        best = moved;
                        bestCost = cost;
                    }
                }
            }
            return best;
        }

        private List<TextLine> lines(TextLine... lines) {
            List<TextLine> out = new ArrayList<TextLine>();
            for (TextLine t : lines) {
                out.add(t);
            }
            return out;
        }

        private void emit(String cls, List<TextLine> lines, String fill) {
            for (TextLine t : lines) {
                ptext(cls, null, t.text, t.x, t.y, t.size, t.bold, t.anchor, fill, t.spacing, t.rotated);
            }
        }

        /**
         * Draws the fixed field labels: a small white box behind each line (it hides a line under the letters), then the letters.
         * Each word is drawn once, so text copied from a PDF reads right (a white text outline would print every letter twice).
         */
        @SuppressWarnings("unchecked")
        private void drawTopLabels() {
            for (Object[] l : topLabels) {
                labelLeader((List<TextLine>) l[1], (String) l[3], (String) l[2]);
            }
            for (Object[] l : topLabels) {
                List<TextLine> lines = (List<TextLine>) l[1];
                w.open("g", "class", "label-backed");
                for (TextLine t : lines) {
                    double[] b = t.box();
                    w.empty("rect", "class", "label-back", "x", n(b[0] - 2.0), "y", n(b[1] - 1.0), "width", n(b[2] - b[0] + 4.0), "height",
                            n(b[3] - b[1] + 2.0), "fill", HIGHLIGHT, "rx", "2");
                }
                emit((String) l[0], lines, (String) l[2]);
                w.close("g");
            }
        }

        /**
         * Print: a FLOWER or GARDEN label that had to move away from its piece gets a thin line to it, so it never reads as the name of
         * a robot or a tile. Nothing for a label right beside its piece.
         */
        private void labelLeader(List<TextLine> label, String owner, String fill) {
            if (!owner.startsWith("flower") && !owner.startsWith("garden")) {
                return;
            }
            double[] piece = null;
            for (Object[] st : structureBoxes) {
                if (st[0].equals(owner)) {
                    piece = (double[]) st[1];
                }
            }
            if (piece == null) {
                return;
            }
            double[] box = {Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
            for (TextLine t : label) {
                double[] b = t.box();
                box = new double[] {Math.min(box[0], b[0]), Math.min(box[1], b[1]), Math.max(box[2], b[2]), Math.max(box[3], b[3])};
            }
            // the nearest points of the two boxes
            double ax = Math.max(box[0], Math.min(box[2], (piece[0] + piece[2]) / 2.0));
            double ay = Math.max(box[1], Math.min(box[3], (piece[1] + piece[3]) / 2.0));
            double px = Math.max(piece[0], Math.min(piece[2], ax));
            double py = Math.max(piece[1], Math.min(piece[3], ay));
            ax = Math.max(box[0], Math.min(box[2], px));
            ay = Math.max(box[1], Math.min(box[3], py));
            double d = Math.hypot(px - ax, py - ay);
            if (d < 14.0) {
                return;
            }
            // start 2 px off the words, end on the piece
            double ux = (px - ax) / d;
            double uy = (py - ay) / d;
            w.empty("line", "class", "label-leader", "x1", n(ax + ux * 2.0), "y1", n(ay + uy * 2.0), "x2", n(px), "y2", n(py), "stroke", fill,
                    "stroke-width", "1.4");
        }

        /** Emits a fixed label (no choice of place) and keeps its box. */
        private void fixedText(String cls, String id, String text, double x, double y, double size, boolean bold, String anchor, String fill,
                               double spacing, boolean rotated) {
            textBoxes.add(new TextLine(text, x, y, anchor, size, bold, rotated, spacing).box());
            ptext(cls, id, text, x, y, size, bold, anchor, fill, spacing, rotated);
        }

        private void printTitle() {
            fixedText("title", "title", steps.title(), PRINT_MARGIN_PX, PRINT_TOP_PX + 30.0, PRINT_TITLE_PX, true, "start",
                    CHROME_HEADING, 0.0, false);
            String who = alliance + " alliance";
            String rest = "   |   " + steps.summary(alliance).replace("  |  ", "   |   ");
            double y = PRINT_TOP_PX + 56.0;
            double wd = TextMetrics.width(who, PRINT_INFO_PX, true) + TextMetrics.width(rest, PRINT_INFO_PX, false);
            textBoxes.add(new double[] {PRINT_MARGIN_PX, y - TextMetrics.ascent(PRINT_INFO_PX), PRINT_MARGIN_PX + wd, y + TextMetrics.descent(PRINT_INFO_PX)});
            w.openInline("text", "id", "info", "class", "info", "x", n(PRINT_MARGIN_PX), "y", n(y), "font-family", FONT, "font-size", n(PRINT_INFO_PX),
                    "fill", CHROME_TEXT);
            w.inlineElement("tspan", who, "font-weight", "bold", "fill", ink);
            w.text(rest);
            w.closeInline("text");
        }

        private void printFloor() {
            w.open("g", "id", "field");
            double shown = PRINT_AREA_SHOWN_IN;
            double yMin = FieldGeometry.RENDER_ALLIANCE_AREA_Y_MIN_IN;
            double yMax = FieldGeometry.RENDER_ALLIANCE_AREA_Y_MAX_IN;
            double size = f.model().size();
            String red = AutoPlanning.Diagram.RENDER_INK_RED;
            String blue = AutoPlanning.Diagram.RENDER_INK_BLUE;
            // the alliance areas: a faint band along each side wall, named in small letters
            w.empty("rect", "class", "alliance-area", "data-alliance", "RED", "x", n(sx(-shown)), "y", n(sy(yMax)), "width", n(len(shown)),
                    "height", n(len(yMax - yMin)), "fill", red, "fill-opacity", "0.07");
            w.empty("rect", "class", "alliance-area", "data-alliance", "BLUE", "x", n(sx(size)), "y", n(sy(yMax)), "width", n(len(shown)),
                    "height", n(len(yMax - yMin)), "fill", blue, "fill-opacity", "0.07");
            double cy = sy((yMin + yMax) / 2.0);
            fixedText("area-label", null, "RED ALLIANCE AREA", sx(-shown) - 11.0, cy, PRINT_AREA_LABEL_PX, false, "middle", red,
                    PRINT_LABEL_TRACKING_EM * PRINT_AREA_LABEL_PX, true);
            fixedText("area-label", null, "BLUE ALLIANCE AREA", sx(size + shown) + 11.0, cy, PRINT_AREA_LABEL_PX, false, "middle", blue,
                    PRINT_LABEL_TRACKING_EM * PRINT_AREA_LABEL_PX, true);
            floorTiles();
            for (int col = 0; col < TileGrid.count(); col++) {
                fixedText("tile-label", null, String.valueOf((char) ('A' + col)), sx(TileGrid.centerX(col)), yBottom + 22.0, PRINT_TILE_LABEL_PX,
                        false, "middle", P_MUTED, 0.0, false);
            }
            for (int row = 0; row < TileGrid.count(); row++) {
                fixedText("tile-label", null, String.valueOf(row + 1), x0 - 9.0, sy(TileGrid.centerY(row)) + 5.5, PRINT_TILE_LABEL_PX, false,
                        "end", P_MUTED, 0.0, false);
            }
            w.empty("rect", "id", "field-border", "x", n(x0), "y", n(yTop), "width", n(fieldPx), "height", n(fieldPx), "fill",
                    "none", "stroke", P_BORDER, "stroke-width", "2", "rx", "3");
            w.close("g");
        }

        /** Print: one light floor with thin white tile seams (no checkerboard). */
        private void floorTiles() {
            for (int col = 0; col < TileGrid.count(); col++) {
                for (int row = 0; row < TileGrid.count(); row++) {
                    Rect tile = TileGrid.tile(col, row);
                    w.empty("rect", "class", "tile", "data-tile", TileGrid.name(col, row), "x", n(sx(tile.minX)),
                            "y", n(sy(tile.maxY)), "width", n(len(tile.maxX - tile.minX)), "height", n(len(tile.maxY - tile.minY)), "fill",
                            P_FLOOR, "stroke", P_SEAM, "stroke-width", "1.5");
                }
            }
        }

        private void printStructures() {
            w.open("g", "id", "structures");
            structureShapes();
            double ax = x0 + fieldPx / 2.0;
            String audience = "AUDIENCE";
            double tracking = PRINT_LABEL_TRACKING_EM * PRINT_WALL_LABEL_PX;
            fixedText("wall-label", "audience-label", audience, ax, yBottom + 45.0, PRINT_WALL_LABEL_PX, false, "middle",
                    P_MUTED, tracking, false);
            double half = TextMetrics.width(audience, PRINT_WALL_LABEL_PX, false, tracking) / 2.0 + 16.0;
            for (int side = -1; side <= 1; side += 2) {
                double cx = ax + side * half;
                w.empty("polygon", "class", "compass-arrow", "points", n(cx - 5) + "," + n(yBottom + 36) + " " + n(cx + 5) + "," + n(yBottom + 36)
                        + " " + n(cx) + "," + n(yBottom + 45), "fill", P_MUTED);
            }
            fixedText("wall-label", "rear-label", "REAR WALL", ax, yTop - 10.0, PRINT_WALL_LABEL_PX, false, "middle", P_MUTED, tracking, false);
            w.close("g");
        }

        /** Print: the HIVE, FLOWERs, GARDENs and LOADING ZONEs (no words), for the field and for the enlarged inset. */
        private void structureShapes() {
            Rect frame = f.hiveFrame();
            w.empty("rect", "id", "hive-frame", "x", n(sx(frame.minX)), "y", n(sy(frame.maxY)), "width", n(len(frame.maxX - frame.minX)),
                    "height", n(len(frame.maxY - frame.minY)), "fill", P_HIVE, "fill-opacity", "0.16", "stroke", P_HIVE,
                    "stroke-width", "1.2", "rx", "2");
            w.open("g", "id", "hive-solid");
            for (ConvexPolygon piece : f.model().hiveSolid().pieces()) {
                StringBuilder pts = new StringBuilder();
                for (int i = 0; i < piece.size(); i++) {
                    pts.append(i == 0 ? "" : " ").append(pt(piece.corner(i).x, piece.corner(i).y));
                }
                w.empty("polygon", "class", "hive-foot", "points", pts.toString(), "fill", P_HIVE, "fill-opacity", "0.5", "stroke",
                        "none");
            }
            w.close("g");
            for (Alliance h : Alliance.values()) {
                hive(h);
            }
            for (int i = 0; i < f.flowerPlates().size(); i++) {
                flower(i);
            }
            for (Alliance g : Alliance.values()) {
                garden(g);
                loadingZone(g);
            }
        }

        /**
         * Print: a cell's label inside the cell ("UP", "DOWN", and "UP after tip" under DOWN if the route shoots there after the tip):
         * in the middle, or nearer the HIVE middle or the opening if a route line crosses the middle.
         */
        private void printCellLabel(Alliance h, Side side, boolean isUp, Rect plan, String color) {
            double cx = sx((plan.minX + plan.maxX) / 2.0);
            double top = sy(plan.maxY);
            double bottom = sy(plan.minY);
            boolean cue = !isUp && comesUpForTheRoute(h, side);
            double main = PRINT_CELL_LABEL_PX;
            // "UP after tip" is wider than a cell at 8 pt: two short lines under DOWN, all inside the cell, for both alliances
            double cueSize = PRINT_CUE_PX;
            double gap = 4.0;
            double block = TextMetrics.ascent(main) + (cue ? 2.0 * (gap + cueSize) : 0.0) + 2.0;
            // the inner edge (toward the middle of the HIVE) is the top of the picture for an AUDIENCE cell
            boolean innerOnTop = side == Side.AUDIENCE;
            double middleTop = (top + bottom) / 2.0 - block / 2.0;
            double innerTop = innerOnTop ? top + 6.0 : bottom - 6.0 - block;
            double outerTop = innerOnTop ? bottom - 6.0 - block : top + 6.0;
            if (!cue) {
                return;      // print: the fill says UP or DOWN (legend); only a cell that comes up for the route is named
            }
            block = 2.0 * cueSize + gap + 2.0;
            middleTop = (top + bottom) / 2.0 - block / 2.0;
            innerTop = innerOnTop ? top + 6.0 : bottom - 6.0 - block;
            outerTop = innerOnTop ? bottom - 6.0 - block : top + 6.0;
            List<List<TextLine>> candidates = new ArrayList<List<TextLine>>();
            for (double t : new double[] {middleTop, innerTop, outerTop}) {
                double base = t + TextMetrics.ascent(cueSize);
                List<TextLine> c = lines(line("UP after", cx, base, "middle", cueSize));
                c.add(line("the tip", cx, base + gap + cueSize, "middle", cueSize));
                candidates.add(c);
            }
            @SuppressWarnings("unchecked")
            List<TextLine>[] all = candidates.toArray(new List[0]);
            topLabel("cell-label", "cell" + h + side, color, all);
        }

        /** Print: the ring around {@code c} (radius in inches) as arcs inside the field, or null if the whole ring is inside. */
        private String clippedRing(Point2 c, double radiusIn) {
            int n = 96;
            double size = f.model().size();
            boolean[] inside = new boolean[n];
            boolean all = true;
            boolean none = true;
            for (int i = 0; i < n; i++) {
                double t = 2.0 * Math.PI * i / n;
                double x = c.x + radiusIn * Math.cos(t);
                double y = c.y + radiusIn * Math.sin(t);
                inside[i] = x >= 0.3 && x <= size - 0.3 && y >= 0.3 && y <= size - 0.3;
                all &= inside[i];
                none &= !inside[i];
            }
            if (all) {
                return null;
            }
            if (none) {
                return "M " + n(sx(c.x)) + " " + n(sy(c.y));
            }
            int first = 0;
            while (inside[first]) {
                first++;      // start the walk at a point outside, so no run is split in two
            }
            StringBuilder d = new StringBuilder();
            boolean drawing = false;
            for (int k = 1; k <= n; k++) {
                int i = (first + k) % n;
                if (inside[i]) {
                    double t = 2.0 * Math.PI * i / n;
                    d.append(d.length() == 0 ? "" : " ").append(drawing ? "L " : "M ").append(n(sx(c.x + radiusIn * Math.cos(t)))).append(' ')
                            .append(n(sy(c.y + radiusIn * Math.sin(t))));
                    drawing = true;
                } else {
                    drawing = false;
                }
            }
            return d.toString();
        }

        /** Print: every line the route draws (legs, moves, shots, pick-up and wiggle arrows) as px segments {x1, y1, x2, y2, step}. */
        private void collectRouteLines() {
            for (RouteAnalysis.StepInfo info : drawn) {
                int k = info.index;
                if (info.path != null) {
                    double length = info.path.length();
                    int n = Math.max(1, (int) Math.ceil(length / 1.5));
                    Point2 prev = info.path.pointAt(0.0);
                    for (int i = 1; i <= n; i++) {
                        Point2 p = info.path.pointAt(length * i / n);
                        segment(prev.x, prev.y, p.x, p.y, k);
                        prev = p;
                    }
                } else if (info.approach != null && info.from.distanceTo(info.to) >= 0.5) {
                    segment(info.from.x, info.from.y, info.to.x, info.to.y, k);
                }
                if (info.path != null && info.path.length() > 1.0) {
                    Point2 end = info.path.pointAt(info.path.length());
                    legEnds.add(new double[] {sx(end.x), sy(end.y), k});
                }
                if (info.step.kind() == StepKind.SHOOT) {
                    Pose2 stand = shotStand(info);
                    shotStandsPx.add(new double[] {sx(stand.x), sy(stand.y), k});
                    if (stand != info.shootPose) {
                        segment(info.shootPose.x, info.shootPose.y, stand.x, stand.y, k);
                    }
                    Point2 launch = RouteShotGeometry.launchPoint(stand);
                    Point2 aim = shotTip(launch, RouteShotGeometry.aimPoint(f.cell(info.targetSide)), info.targetSide);
                    segment(launch.x, launch.y, aim.x, aim.y, k);
                    shotLines.add(new double[] {sx(launch.x), sy(launch.y), sx(aim.x), sy(aim.y), k});
                }
                if (info.straightPickup != null) {
                    StraightPickup sp = info.straightPickup;
                    segment(sp.approach.start().x, sp.approach.start().y, sp.pickUp.x, sp.pickUp.y, k);
                    segment(sp.pickUp.x, sp.pickUp.y, sp.lineUp.x, sp.lineUp.y, k);
                }
                if (info.step.kind() == StepKind.INTAKE) {
                    Step.Intake in = (Step.Intake) info.step;
                    Point2 rc = ringCenter(in);     // where the ring is drawn (moved in from the walls)
                    rings.add(new double[] {sx(rc.x), sy(rc.y), len(ringRadius(in)), k});
                }
                if (info.collect != null) {
                    FlowerCollectPlan c = info.collect;
                    segment(c.spot.x, c.spot.y, c.collected.x, c.collected.y, k);
                    segment(c.collected.x, c.collected.y, c.clear.x, c.clear.y, k);
                }
            }
            for (RouteAnalysis.StepInfo out : noTipLegsAfter()) {
                // the no-tip run's legs: labels and numbers keep off them too
                int n = Math.max(1, (int) Math.ceil(out.path.length() / 1.5));
                Point2 prev = out.path.pointAt(0.0);
                for (int i = 1; i <= n; i++) {
                    Point2 p = out.path.pointAt(out.path.length() * i / n);
                    segment(prev.x, prev.y, p.x, p.y, out.index);
                    prev = p;
                }
            }
        }

        private final List<double[]> routeLines = new ArrayList<double[]>();
        /** Print: pick-up rings {cx, cy, r, step} in px. */
        private final List<double[]> rings = new ArrayList<double[]>();

        /** True if the ring's line runs through the box (a box fully inside or fully outside the ring is fine). */
        private static boolean ringHitsBox(double[] ring, double[] b) {
            double near = distanceToBox(ring[0], ring[1], b);
            double far = 0.0;
            for (double x : new double[] {b[0], b[2]}) {
                for (double y : new double[] {b[1], b[3]}) {
                    far = Math.max(far, Math.hypot(x - ring[0], y - ring[1]));
                }
            }
            return near < ring[2] + 1.5 && far > ring[2] - 1.5;
        }

        private void segment(double x1, double y1, double x2, double y2, int step) {
            routeLines.add(new double[] {sx(x1), sy(y1), sx(x2), sy(y2), step});
        }

        /** Print: the shot lines {x1, y1, x2, y2} and the arrowhead ends of the drive legs {x, y, step} (px). */
        private final List<double[]> shotLines = new ArrayList<double[]>();
        private final List<double[]> legEnds = new ArrayList<double[]>();
        /** Print: where the robot stands to shoot {x, y, step} (px); no robot is drawn there, so step numbers keep off the point. */
        private final List<double[]> shotStandsPx = new ArrayList<double[]>();

        /** True if the leader from a step number to its point runs across the inside of a robot it does not start or end in. */
        private boolean leaderCrossesRobot(double[] c, double[][] robot) {
            if (distanceToPolygon(c[2], c[3], robot) < 1.0) {
                return false;     // the point is on this robot: the leader has to end in it
            }
            for (int k = 1; k < 8; k++) {
                double t = k / 8.0;
                if (distanceToPolygon(c[0] + (c[2] - c[0]) * t, c[1] + (c[3] - c[1]) * t, robot) < 0.5) {
                    return true;
                }
            }
            return false;
        }

        private void printFlowerLabel(int i, Rect plate, Point2 c) {
            double size = f.model().size();
            double[] b = pxBox(plate);
            double s = PRINT_FIELD_LABEL_PX;
            String t = "FLOWER";
            double cy = (b[1] + b[3]) / 2.0;
            double cx = (b[0] + b[2]) / 2.0;
            // beside the plate first, then a little farther out along or off the wall
            List<List<TextLine>> c2 = new ArrayList<List<TextLine>>();
            if (c.x < 10) {
                c2.add(lines(line(t, b[2] + 6, cy + 6, "start", s)));
                for (int k = 0; k < 4; k++) {
                    c2.add(lines(line(t, x0 + 5, b[1] - 7 - 20 * k, "start", s)));
                    c2.add(lines(line(t, x0 + 5, b[3] + 19 + 20 * k, "start", s)));
                }
            } else if (c.x > size - 10) {
                c2.add(lines(line(t, b[0] - 6, cy + 6, "end", s)));
                for (int k = 0; k < 4; k++) {
                    c2.add(lines(line(t, x0 + fieldPx - 5, b[1] - 7 - 20 * k, "end", s)));
                    c2.add(lines(line(t, x0 + fieldPx - 5, b[3] + 19 + 20 * k, "end", s)));
                }
            } else if (c.y < 10) {
                c2.add(lines(line(t, cx, b[1] - 7, "middle", s)));
                c2.add(lines(line(t, b[2] + 6, yBottom - 6, "start", s)));
                c2.add(lines(line(t, b[0] - 6, yBottom - 6, "end", s)));
                for (int k = 1; k < 5; k++) {
                    c2.add(lines(line(t, b[2] + 6, b[1] - 7 - 20 * k, "start", s)));
                    c2.add(lines(line(t, b[0] - 6, b[1] - 7 - 20 * k, "end", s)));
                }
            } else {
                c2.add(lines(line(t, cx, b[3] + 19, "middle", s)));
                c2.add(lines(line(t, b[2] + 6, yTop + 19, "start", s)));
                c2.add(lines(line(t, b[0] - 6, yTop + 19, "end", s)));
                for (int k = 1; k < 5; k++) {
                    c2.add(lines(line(t, b[2] + 6, b[3] + 19 + 20 * k, "start", s)));
                    c2.add(lines(line(t, b[0] - 6, b[3] + 19 + 20 * k, "end", s)));
                }
            }
            for (int k = 1; k < 5 && c.y >= 10 && c.y <= size - 10 && (c.x < 10 || c.x > size - 10); k++) {
                // a side-wall FLOWER: also farther out into the field, level with the plate
                c2.add(lines(line(t, c.x < 10 ? b[2] + 6 + 14 * k : b[0] - 6 - 14 * k, cy + 6, c.x < 10 ? "start" : "end", s)));
            }
            for (int k = 1; k < 11 && (c.y < 10 || c.y > size - 10); k++) {
                // an end-wall FLOWER: along the wall a little farther to either side (a short line then joins it to its FLOWER)
                double along = c.y < 10 ? yBottom - 6 : yTop + 19;
                c2.add(lines(line(t, b[2] + 6 + 16 * k, along, "start", s)));
                c2.add(lines(line(t, b[0] - 6 - 16 * k, along, "end", s)));
            }
            for (int k = 1; k < 9 && (c.y < 10 || c.y > size - 10); k++) {
                // an end-wall FLOWER: also straight out from the wall
                c2.add(lines(line(t, cx, c.y < 10 ? b[1] - 7 - 20 * k : b[3] + 19 + 20 * k, "middle", s)));
            }
            for (int k = 1; k < 7 && c.y >= 10 && c.y <= size - 10 && (c.x < 10 || c.x > size - 10); k++) {
                // a side-wall FLOWER: along the wall a little farther up or down
                double wx = c.x < 10 ? x0 + 5 : x0 + fieldPx - 5;
                String an = c.x < 10 ? "start" : "end";
                c2.add(lines(line(t, wx, b[1] - 7 - 20 * (k + 3), an, s)));
                c2.add(lines(line(t, wx, b[3] + 19 + 20 * (k + 3), an, s)));
            }
            // the usual spot first; another one only if a robot, a route line or a label is there
            @SuppressWarnings("unchecked")
            List<TextLine>[] all = c2.toArray(new List[0]);
            topLabel("flower-label", "flower" + i, FLOWER_STROKE, all);
        }

        private void printGardenLabel(Alliance g, Rect z, String color) {
            double[] b = pxBox(z);
            double s = PRINT_FIELD_LABEL_PX;
            double cx = (b[0] + b[2]) / 2.0;
            boolean audienceWall = (z.minY + z.maxY) / 2.0 < f.model().center();
            // above (or below) the strip, then along the wall beside it, then higher up
            List<List<TextLine>> c = new ArrayList<List<TextLine>>();
            if (audienceWall) {
                c.add(lines(line("GARDEN", cx, b[1] - 7, "middle", s)));
                for (int k = 0; k < 5; k++) {
                    c.add(lines(line("GARDEN", b[2] + 6 + 15 * k, yBottom - 6, "start", s)));
                }
                for (int k = 1; k < 7; k++) {
                    c.add(lines(line("GARDEN", cx, b[1] - 7 - 20 * k, "middle", s)));
                }
            } else {
                c.add(lines(line("GARDEN", cx, b[3] + 19, "middle", s)));
                for (int k = 0; k < 5; k++) {
                    c.add(lines(line("GARDEN", b[0] - 6 - 15 * k, yTop + 19, "end", s)));
                }
                for (int k = 1; k < 7; k++) {
                    c.add(lines(line("GARDEN", cx, b[3] + 19 + 20 * k, "middle", s)));
                }
            }
            // the usual spot first; another one only if a robot, a route line or a label is there
            @SuppressWarnings("unchecked")
            List<TextLine>[] all = c.toArray(new List[0]);
            topLabel("garden-label", "garden" + g, color, all);
        }

        private void printZoneLabel(Alliance g, Rect z, String color) {
            double[] b = pxBox(z);
            double s = PRINT_ZONE_LABEL_PX;
            // always inside the box, reading upward, at the corner end (a parked robot reaches in from the other end)
            double cxz = (b[0] + b[2]) / 2.0;
            double halfLen = TextMetrics.width("LOADING", s, true) / 2.0 + 5.0;
            boolean cornerOnTop = (z.minY + z.maxY) / 2.0 > f.model().center();
            double cyz = cornerOnTop ? b[1] + halfLen : b[3] - halfLen;
            if (print) {
                // inside the box, reading upward, at the corner end (a parked robot reaches in from the other end); if a robot or a
                // route line is there: elsewhere in the box, then beside the box (along the wall, or out into the field)
                double midZ = (b[1] + b[3]) / 2.0;
                double hiveZ = cornerOnTop ? b[3] - halfLen : b[1] + halfLen;
                boolean left = (z.minX + z.maxX) / 2.0 < f.model().center();
                double wallX = left ? x0 + 5 : x0 + fieldPx - 5;
                double outX = left ? b[2] + 6 : b[0] - 6;
                String anchor = left ? "start" : "end";
                double cornerSide = cornerOnTop ? b[1] - 7 : b[3] + 19;       // baseline of the line nearest the zone, toward the corner
                double cornerStep = cornerOnTop ? -20.0 : 20.0;
                double hiveSide = cornerOnTop ? b[3] + 19 : b[1] - 7;
                double hiveStep = -cornerStep;
                List<List<TextLine>> c = new ArrayList<List<TextLine>>();
                c.add(lines(turned("LOADING", cxz - 10.5, cyz, s), turned("ZONE", cxz + 10.5, cyz, s)));
                c.add(lines(turned("LOADING", cxz - 10.5, midZ, s), turned("ZONE", cxz + 10.5, midZ, s)));
                c.add(lines(turned("LOADING", cxz - 10.5, hiveZ, s), turned("ZONE", cxz + 10.5, hiveZ, s)));
                c.add(lines(line("LOADING", wallX, Math.min(cornerSide, cornerSide + cornerStep), anchor, s),
                        line("ZONE", wallX, Math.max(cornerSide, cornerSide + cornerStep), anchor, s)));
                c.add(lines(line("LOADING", outX, midZ - 3, anchor, s), line("ZONE", outX, midZ + 17, anchor, s)));
                c.add(lines(line("LOADING", wallX, Math.min(hiveSide, hiveSide + hiveStep), anchor, s),
                        line("ZONE", wallX, Math.max(hiveSide, hiveSide + hiveStep), anchor, s)));
                for (int k = 1; k < 4; k++) {
                    c.add(lines(line("LOADING", outX + 14 * k * (left ? 1 : -1), midZ - 3, anchor, s),
                            line("ZONE", outX + 14 * k * (left ? 1 : -1), midZ + 17, anchor, s)));
                }
                @SuppressWarnings("unchecked")
                List<TextLine>[] all = c.toArray(new List[0]);
                topLabel("zone-label", "zone" + g, color, all);
                return;
            }
            double cx = (b[0] + b[2]) / 2.0;
            double cy = (b[1] + b[3]) / 2.0;
            boolean leftWall = (z.minX + z.maxX) / 2.0 < f.model().center();
            List<TextLine> inside = lines(turned("LOADING", cx - 9.5, cy, s), turned("ZONE", cx + 9.5, cy, s));
            // the same, pushed to the low or high end of the zone (clear of a robot parked in the other end)
            double half = TextMetrics.width("LOADING", s, true) / 2.0 + 5.0;
            List<TextLine> low = lines(turned("LOADING", cx - 9.5, b[3] - half, s), turned("ZONE", cx + 9.5, b[3] - half, s));
            List<TextLine> high = lines(turned("LOADING", cx - 9.5, b[1] + half, s), turned("ZONE", cx + 9.5, b[1] + half, s));
            List<TextLine> chosen;
            if (leftWall) {
                chosen = placeLabel("zone" + g, true, inside, low, high,
                        lines(line("LOADING", b[2] + 6, cy - 3, "start", s), line("ZONE", b[2] + 6, cy + 15, "start", s)),
                        lines(line("LOADING ZONE", x0 + 5, b[1] - 7, "start", s)),
                        lines(line("LOADING ZONE", x0 + 5, b[3] + 19, "start", s)),
                        lines(line("LOADING ZONE", x0 + 5, b[1] - 27, "start", s)),
                        lines(line("LOADING ZONE", x0 + 5, b[3] + 39, "start", s)));
            } else {
                chosen = placeLabel("zone" + g, true, inside, low, high,
                        lines(line("LOADING", b[0] - 6, cy - 3, "end", s), line("ZONE", b[0] - 6, cy + 15, "end", s)),
                        lines(line("LOADING ZONE", x0 + fieldPx - 5, b[3] + 19, "end", s)),
                        lines(line("LOADING ZONE", x0 + fieldPx - 5, b[1] - 7, "end", s)),
                        lines(line("LOADING ZONE", x0 + fieldPx - 5, b[3] + 39, "end", s)),
                        lines(line("LOADING ZONE", x0 + fieldPx - 5, b[1] - 27, "end", s)));
            }
            emit("zone-label", chosen, color);
        }

        // ---- print: the enlarged inset of a crowded spot ----

        /** True while the inset is drawn (no words there). */
        private boolean inInset;
        /** The inset on the page {x0, y0, x1, y1} (px), the area of the field it shows bigger (px), and that area's middle (in). */
        private double[] insetBox;
        private double[] insetArea;
        private double insetCxIn;
        private double insetCyIn;
        /** The two thin lines from the area's corners to the inset's matching corners, each {x1, y1, x2, y2} (px). */
        private final List<double[]> insetLinks = new ArrayList<double[]>();
        /** The "x2" tag in a corner of the inset {x0, y0, x1, y1} (px). */
        private double[] insetTag;
        /** The steps whose numbers sit in the inset. */
        private final Set<Integer> insetSteps = new HashSet<Integer>();
        /** Where step numbers may go {x0, y0, x1, y1} (px): the field, or the inset. */
        private double[] badgeArea;

        /**
         * Print: if {@link #INSET_MIN_STEPS} or more step points sit in one tile, picks the area around them and a clear spot of the
         * field for an inset that shows it {@link #INSET_ZOOM} times bigger. Their numbers then go in the inset. Nothing if no spot is clear.
         */
        private void planInset() {
            Rect t0 = TileGrid.tile(0, 0);
            double half = len(t0.maxX - t0.minX) / 2.0;
            List<double[]> anchors = new ArrayList<double[]>();
            for (RouteAnalysis.StepInfo info : drawn) {
                anchors.add(badgeAnchor(info));
            }
            // the most step points in one tile: a tile around each point, and around the middle of what it holds
            List<Integer> best = new ArrayList<Integer>();
            for (double[] c : anchors) {
                List<Integer> in = pointsNear(anchors, c[0], c[1], half);
                double[] m = middleOf(anchors, in);
                List<Integer> moved = pointsNear(anchors, m[0], m[1], half);
                in = moved.size() > in.size() ? moved : in;
                best = in.size() > best.size() ? in : best;
            }
            // the tight middle of it: the point farthest from the middle goes while the points spread over more than the inset can show
            while (best.size() > INSET_MIN_STEPS && spreadIn(anchors, best) > INSET_MAX_SIDE_IN - 2.0 * INSET_MARGIN_IN) {
                double[] m = middleOf(anchors, best);
                int far = 0;
                for (int k = 1; k < best.size(); k++) {
                    double[] p = anchors.get(best.get(k));
                    double[] q = anchors.get(best.get(far));
                    far = Math.hypot(p[0] - m[0], p[1] - m[1]) > Math.hypot(q[0] - m[0], q[1] - m[1]) ? k : far;
                }
                best.remove(far);
            }
            if (best.size() < INSET_MIN_STEPS) {
                return;
            }
            // the area (in): the points with room around them, square, inside the field
            double minX = Double.MAX_VALUE;
            double maxX = -Double.MAX_VALUE;
            double minY = Double.MAX_VALUE;
            double maxY = -Double.MAX_VALUE;
            for (int i : best) {
                double xIn = (anchors.get(i)[0] - x0) / s;
                double yIn = (yBottom - anchors.get(i)[1]) / s;
                minX = Math.min(minX, xIn);
                maxX = Math.max(maxX, xIn);
                minY = Math.min(minY, yIn);
                maxY = Math.max(maxY, yIn);
            }
            double size = f.model().size();
            double side = Math.max(Math.max(maxX - minX, maxY - minY) + 2.0 * INSET_MARGIN_IN, INSET_MIN_SIDE_IN);
            // slide it (points kept 3 in inside) to show the most floor clear of robots: room for the numbers
            double cx = 0.0;
            double cy = 0.0;
            double bestFree = -Double.MAX_VALUE;
            for (double ox = -side / 2.0; ox <= side / 2.0; ox += 1.0) {
                for (double oy = -side / 2.0; oy <= side / 2.0; oy += 1.0) {
                    double tx = Math.max(side / 2.0, Math.min(size - side / 2.0, (minX + maxX) / 2.0 + ox));
                    double ty = Math.max(side / 2.0, Math.min(size - side / 2.0, (minY + maxY) / 2.0 + oy));
                    if (minX < tx - side / 2.0 + 3.0 || maxX > tx + side / 2.0 - 3.0 || minY < ty - side / 2.0 + 3.0 || maxY > ty + side / 2.0 - 3.0) {
                        continue;
                    }
                    double free = freeFloorIn(tx, ty, side) - 0.01 * Math.hypot(ox, oy);
                    if (free > bestFree) {
                        bestFree = free;
                        cx = tx;
                        cy = ty;
                    }
                }
            }
            if (bestFree == -Double.MAX_VALUE) {
                cx = Math.max(side / 2.0, Math.min(size - side / 2.0, (minX + maxX) / 2.0));
                cy = Math.max(side / 2.0, Math.min(size - side / 2.0, (minY + maxY) / 2.0));
            }
            double[] area = {sx(cx - side / 2.0), sy(cy + side / 2.0), sx(cx + side / 2.0), sy(cy - side / 2.0)};
            // the clearest spot of the field, near the area
            double insetPx = side * s * INSET_ZOOM;
            double[] spot = null;
            double bestCost = 1000.0;
            for (double y = yTop + 6.0; y + insetPx <= yBottom - 6.0; y += 6.0) {
                for (double x = x0 + 6.0; x + insetPx <= x0 + fieldPx - 6.0; x += 6.0) {
                    double[] box = {x, y, x + insetPx, y + insetPx};
                    double cost = insetSpotCost(box, area);
                    if (cost < bestCost) {
                        bestCost = cost;
                        spot = box;
                    }
                }
            }
            if (spot == null) {
                return;     // no clear spot: every number stays on the field
            }
            insetBox = spot;
            insetArea = area;
            insetCxIn = cx;
            insetCyIn = cy;
            // every step point well inside the area goes in the inset
            double inner = len(2.0);
            for (int i = 0; i < anchors.size(); i++) {
                double[] p = anchors.get(i);
                if (p[0] > area[0] + inner && p[0] < area[2] - inner && p[1] > area[1] + inner && p[1] < area[3] - inner) {
                    insetSteps.add(i);
                }
            }
            for (double[] l : outerLinks(area, spot)) {
                insetLinks.add(l);
                routeLines.add(new double[] {l[0], l[1], l[2], l[3], -1});     // step numbers keep off the links too
            }
        }

        /** The two links {x1, y1, x2, y2}: corner to matching corner, the outer ones (both boxes on one side of each line). */
        private static List<double[]> outerLinks(double[] area, double[] box) {
            List<double[]> out = new ArrayList<double[]>();
            for (int k = 0; k < 4 && out.size() < 2; k++) {
                double[] p = corner(area, k);
                double[] q = corner(box, k);
                if (allOnOneSide(p, q, area) && allOnOneSide(p, q, box)) {
                    out.add(new double[] {p[0], p[1], q[0], q[1]});
                }
            }
            return out;
        }

        /** Corner k of a box {x0, y0, x1, y1}: 0 top left, 1 top right, 2 bottom right, 3 bottom left. */
        private static double[] corner(double[] b, int k) {
            return new double[] {k == 1 || k == 2 ? b[2] : b[0], k >= 2 ? b[3] : b[1]};
        }

        /** True if all four corners of the box are on one side of the line through p and q (or on it). */
        private static boolean allOnOneSide(double[] p, double[] q, double[] b) {
            boolean left = false;
            boolean right = false;
            for (int k = 0; k < 4; k++) {
                double[] c = corner(b, k);
                double cross = (q[0] - p[0]) * (c[1] - p[1]) - (q[1] - p[1]) * (c[0] - p[0]);
                left |= cross > 0.5;
                right |= cross < -0.5;
            }
            return !(left && right);
        }

        /** How many 1 in squares of the square area (middle cx, cy, side, in) no robot covers. */
        private int freeFloorIn(double cx, double cy, double side) {
            int free = 0;
            for (double x = cx - side / 2.0 + 0.5; x < cx + side / 2.0; x += 1.0) {
                for (double y = cy - side / 2.0 + 0.5; y < cy + side / 2.0; y += 1.0) {
                    boolean clear = true;
                    for (double[][] robot : robots) {
                        clear &= distanceToPolygon(sx(x), sy(y), robot) > 0.5;
                    }
                    free += clear ? 1 : 0;
                }
            }
            return free;
        }

        /** The indexes of the points within {@code half} px of (x, y) in x and in y (a square). */
        private static List<Integer> pointsNear(List<double[]> points, double x, double y, double half) {
            List<Integer> out = new ArrayList<Integer>();
            for (int i = 0; i < points.size(); i++) {
                if (Math.abs(points.get(i)[0] - x) <= half && Math.abs(points.get(i)[1] - y) <= half) {
                    out.add(i);
                }
            }
            return out;
        }

        /** How far (in) the points spread, the larger of across and up. */
        private double spreadIn(List<double[]> points, List<Integer> which) {
            double[] b = {Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
            for (int i : which) {
                b[0] = Math.min(b[0], points.get(i)[0]);
                b[1] = Math.min(b[1], points.get(i)[1]);
                b[2] = Math.max(b[2], points.get(i)[0]);
                b[3] = Math.max(b[3], points.get(i)[1]);
            }
            return Math.max(b[2] - b[0], b[3] - b[1]) / s;
        }

        private static double[] middleOf(List<double[]> points, List<Integer> which) {
            double x = 0.0;
            double y = 0.0;
            for (int i : which) {
                x += points.get(i)[0];
                y += points.get(i)[1];
            }
            return new double[] {x / which.size(), y / which.size()};
        }

        /** How bad a spot is for the inset (under 1000: it hides no line, robot, ring or label). */
        private double insetSpotCost(double[] box, double[] area) {
            if (boxesOverlap(box, area, 12.0)) {
                return Double.MAX_VALUE;
            }
            double[] pad = {box[0] - 6.0, box[1] - 6.0, box[2] + 6.0, box[3] + 6.0};
            double cost = 0.0;
            for (double[] seg : routeLines) {
                if (segmentCrossesBox(seg, pad)) {
                    return 1000.0 + cost;     // hides a route line
                }
            }
            for (double[][] robot : robots) {
                cost += boxHitsPolygon(pad, robot, 0.0) ? 1000.0 : 0.0;
            }
            for (double[] ring : rings) {
                cost += distanceToBox(ring[0], ring[1], pad) < ring[2] ? 1000.0 : 0.0;
            }
            for (double[] t : textBoxes) {
                cost += boxesOverlap(pad, t, 0.0) ? 1000.0 : 0.0;
            }
            for (Object[] st : structureBoxes) {
                String owner = (String) st[0];
                if (boxesOverlap(box, (double[]) st[1], 2.0)) {
                    cost += owner.startsWith("cell") || owner.equals("feet") ? 400.0 : 150.0;     // the HIVE, else a FLOWER, GARDEN or ZONE
                }
            }
            Rect partner = partnerRect();
            if (partner != null && boxesOverlap(box, pxBox(partner), 2.0)) {
                cost += 400.0;
            }
            // links that cut a ring, a label or a robot are harder to follow
            for (double[] l : outerLinks(area, box)) {
                for (double[] ring : rings) {
                    double near = segmentDistance(ring[0], ring[1], l[0], l[1], l[2], l[3]);
                    double far = Math.max(Math.hypot(l[0] - ring[0], l[1] - ring[1]), Math.hypot(l[2] - ring[0], l[3] - ring[1]));
                    cost += near < ring[2] && far > ring[2] ? 40.0 : 0.0;
                }
                for (double[] t : textBoxes) {
                    cost += segmentCrossesBox(l, t) ? 40.0 : 0.0;
                }
                for (Object[] st : structureBoxes) {
                    double[] fb = (double[]) st[1];     // a FLOWER with its orange ring around it
                    cost += ((String) st[0]).startsWith("flower") && segmentCrossesBox(l, new double[] {fb[0] - 14.0, fb[1] - 14.0, fb[2] + 14.0, fb[3] + 14.0})
                            ? 40.0 : 0.0;
                }
                for (double[][] robot : robots) {
                    cost += leaderCrossesRobot(new double[] {l[0], l[1], l[2], l[3]}, robot) ? 20.0 : 0.0;
                }
            }
            // nearer the area is easier to match
            return cost + 0.3 * Math.hypot((box[0] + box[2] - area[0] - area[2]) / 2.0, (box[1] + box[3] - area[1] - area[3]) / 2.0);
        }

        /** True if a segment {x1, y1, x2, y2, ...} runs into the box (clipped against its sides). */
        private static boolean segmentCrossesBox(double[] seg, double[] b) {
            double t0 = 0.0;
            double t1 = 1.0;
            double dx = seg[2] - seg[0];
            double dy = seg[3] - seg[1];
            double[] p = {-dx, dx, -dy, dy};
            double[] q = {seg[0] - b[0], b[2] - seg[0], seg[1] - b[1], b[3] - seg[1]};
            for (int i = 0; i < 4; i++) {
                if (Math.abs(p[i]) < 1e-12) {
                    if (q[i] < 0.0) {
                        return false;
                    }
                } else if (p[i] < 0.0) {
                    t0 = Math.max(t0, q[i] / p[i]);
                } else {
                    t1 = Math.min(t1, q[i] / p[i]);
                }
            }
            return t0 <= t1;
        }

        /** Switches px per inch and the field's place to the inset's; returns the old ones for {@link #restoreScale}. */
        private double[] useInsetScale() {
            double[] old = {s, x0, yTop, yBottom, fieldPx};
            double zs = s * INSET_ZOOM;
            s = zs;
            x0 = (insetBox[0] + insetBox[2]) / 2.0 - insetCxIn * zs;
            yBottom = (insetBox[1] + insetBox[3]) / 2.0 + insetCyIn * zs;
            fieldPx = f.model().size() * zs;
            yTop = yBottom - fieldPx;
            return old;
        }

        private void restoreScale(double[] old) {
            s = old[0];
            x0 = old[1];
            yTop = old[2];
            yBottom = old[3];
            fieldPx = old[4];
        }

        /** The lists step numbers keep clear of, in the order {@link #swapObstacles} keeps them. */
        @SuppressWarnings("unchecked")
        private List<Object>[] obstacleLists() {
            return new List[] {robots, textBoxes, structureBoxes, routeLines, rings, shotLines, legEnds, shotStandsPx};
        }

        /** Keeps the obstacles of the field and collects them again at the inset's scale (no words there). */
        private List<List<Object>> swapObstacles() {
            List<List<Object>> saved = new ArrayList<List<Object>>();
            for (List<Object> l : obstacleLists()) {
                saved.add(new ArrayList<Object>(l));
                l.clear();
            }
            collectRobots();
            collectStructureBoxes();
            collectRouteLines();
            return saved;
        }

        private void restoreObstacles(List<List<Object>> saved) {
            List<Object>[] lists = obstacleLists();
            for (int i = 0; i < lists.length; i++) {
                lists[i].clear();
                lists[i].addAll(saved.get(i));
            }
        }

        /**
         * The inset's "x2" tag: in the inset corner with the fewest lines and robots under it (a corner without a link line wins a tie).
         * Measured at the inset's scale.
         */
        private double[] insetTagBox() {
            double[] old = useInsetScale();
            List<List<Object>> saved = swapObstacles();
            double wd = TextMetrics.width(INSET_TAG, PRINT_CUE_PX, true) + 8.0;
            double ht = TextMetrics.ascent(PRINT_CUE_PX) + TextMetrics.descent(PRINT_CUE_PX) + 4.0;
            double[] b = insetBox;
            double[] best = null;
            double bestCost = Double.MAX_VALUE;
            for (int k = 0; k < 4; k++) {
                double[] c = corner(b, k);
                double x = k == 1 || k == 2 ? c[0] - 5.0 - wd : c[0] + 5.0;
                double y = k >= 2 ? c[1] - 5.0 - ht : c[1] + 5.0;
                double[] box = {x, y, x + wd, y + ht};
                double[] pad = {x - 3.0, y - 3.0, x + wd + 3.0, y + ht + 3.0};
                double cost = 0.0;
                for (double[] seg : routeLines) {
                    cost += segmentCrossesBox(seg, pad) ? 10.0 : 0.0;
                }
                for (double[][] robot : robots) {
                    cost += boxHitsPolygon(pad, robot, 0.0) ? 10.0 : 0.0;
                }
                for (double[] l : insetLinks) {
                    cost += Math.hypot(l[2] - c[0], l[3] - c[1]) < 1.0 ? 1.0 : 0.0;
                }
                if (cost < bestCost) {
                    bestCost = cost;
                    best = box;
                }
            }
            restoreObstacles(saved);
            restoreScale(old);
            return best;
        }

        /** Print: a thin box on the crowded area, two thin lines to the inset, and the inset: that area drawn bigger, in a frame, tagged "x2". */
        private void drawInset() {
            double[] b = insetBox;
            double[] a = insetArea;
            StringBuilder steps = new StringBuilder();
            for (int i : new java.util.TreeSet<Integer>(insetSteps)) {
                steps.append(steps.length() == 0 ? "" : " ").append(i + 1);
            }
            w.open("g", "id", "inset", "data-steps", steps.toString());
            w.empty("rect", "class", "inset-area", "x", n(a[0]), "y", n(a[1]), "width", n(a[2] - a[0]), "height", n(a[3] - a[1]), "fill", "none",
                    "stroke", P_BORDER, "stroke-width", "1.4", "rx", "2");
            for (double[] l : insetLinks) {
                w.empty("line", "class", "inset-link", "x1", n(l[0]), "y1", n(l[1]), "x2", n(l[2]), "y2", n(l[3]), "stroke", P_NO_TIP,
                        "stroke-width", "1.2");
            }
            w.open("clipPath", "id", "inset-clip");
            w.empty("rect", "x", n(b[0]), "y", n(b[1]), "width", n(b[2] - b[0]), "height", n(b[3] - b[1]));
            w.close("clipPath");
            w.empty("rect", "class", "inset-back", "x", n(b[0]), "y", n(b[1]), "width", n(b[2] - b[0]), "height", n(b[3] - b[1]), "fill", HIGHLIGHT);
            w.open("g", "class", "inset-art", "clip-path", "url(#inset-clip)");
            w.raw(insetArt());
            w.close("g");
            w.empty("rect", "class", "inset-frame", "x", n(b[0]), "y", n(b[1]), "width", n(b[2] - b[0]), "height", n(b[3] - b[1]), "fill", "none",
                    "stroke", P_BORDER, "stroke-width", "1.6", "rx", "3");
            // the tag: says the inset is drawn twice as big
            insetTag = insetTagBox();
            double[] t = insetTag;
            w.open("g", "class", "label-backed inset-tag");
            w.empty("rect", "class", "label-back", "x", n(t[0]), "y", n(t[1]), "width", n(t[2] - t[0]), "height", n(t[3] - t[1]), "fill", HIGHLIGHT,
                    "rx", "2");
            w.element("text", INSET_TAG, "class", "inset-zoom", "x", n(t[0] + 4.0), "y", n(t[1] + 2.0 + TextMetrics.ascent(PRINT_CUE_PX)), "font-family", FONT,
                    "font-size", n(PRINT_CUE_PX), "font-weight", "bold", "fill", P_BORDER);
            w.close("g");
            w.close("g");
        }

        /** The floor, field pieces and route at the inset's scale, as plain shapes (no ids, classes, tooltips or words). */
        private String insetArt() {
            double[] old = useInsetScale();
            SvgWriter page = w;
            w = new SvgWriter();
            inInset = true;
            floorTiles();
            w.empty("rect", "x", n(x0), "y", n(yTop), "width", n(fieldPx), "height", n(fieldPx), "fill", "none", "stroke", P_BORDER, "stroke-width", "2");
            structureShapes();
            partnerSpot();
            routeArt();
            String art = w.toString();
            w = page;
            inInset = false;
            restoreScale(old);
            // ids must be unique, and the classes and tooltips belong to the field's own copy
            return art.replaceAll("<title>[^<]*</title>\n?", "").replaceAll(" (id|class|data-[a-z-]+)=\"[^\"]*\"", "");
        }

        // ---- print: step numbers ----

        /** Places every step number: on or beside its leg or robot, inside the field, clear of other numbers, labels and robots. */
        private void placePrintBadges() {
            for (int i = 0; i < drawn.size(); i++) {
                printBadges.add(null);
            }
            badgeArea = new double[] {x0, yTop, x0 + fieldPx, yBottom};
            placeBadges(false);
            if (insetBox != null) {
                // the crowded steps: in the inset, with the route drawn bigger there
                double[] old = useInsetScale();
                List<List<Object>> saved = swapObstacles();
                textBoxes.add(insetTag);     // numbers keep off the "x2" tag
                badgeArea = insetBox;
                placeBadges(true);
                restoreObstacles(saved);
                restoreScale(old);
            }
        }

        /** Places the step numbers in the inset ({@code inInsetSteps}) or the others. */
        private void placeBadges(boolean inInsetSteps) {
            for (RouteAnalysis.StepInfo info : drawn) {
                if (insetSteps.contains(info.index) == inInsetSteps) {
                    printBadges.set(info.index, bestBadge(info, Double.MAX_VALUE));
                }
            }
            // a few passes: a number placed early may block a later one, so each number that still collides looks again with all the others placed
            for (int pass = 0; pass < 3; pass++) {
                for (RouteAnalysis.StepInfo info : drawn) {
                    if (insetSteps.contains(info.index) != inInsetSteps) {
                        continue;
                    }
                    double[] now = printBadges.get(info.index);
                    printBadges.set(info.index, null);
                    double nowCost = badgeCost(now, info.index);
                    double[] better = nowCost > 0.0 ? bestBadge(info, nowCost) : null;
                    printBadges.set(info.index, better != null ? better : now);
                }
            }
        }

        /** The cheapest place for a step number, or null if none costs less than {@code limit}. */
        private double[] bestBadge(RouteAnalysis.StepInfo info, double limit) {
            double[] best = null;
            double bestCost = limit;
            for (double[] c : badgeCandidates(info)) {
                double cost = badgeCost(c, info.index);
                if (cost < bestCost) {
                    best = c;
                    bestCost = cost;
                    if (cost == 0.0) {
                        break;
                    }
                }
            }
            return best;
        }

        /** Candidate places {x, y, anchorX, anchorY}, best first: along the leg, beside it, then rings around the anchor. */
        private List<double[]> badgeCandidates(RouteAnalysis.StepInfo info) {
            List<double[]> out = new ArrayList<double[]>();
            double r = PRINT_BADGE_R_PX;
            double[] anchor = badgeAnchor(info);
            if (info.path != null && info.path.length() > 1.0) {
                double length = info.path.length();
                double[] fractions = {0.5, 0.42, 0.58, 0.34, 0.66, 0.26, 0.74, 0.18, 0.82};
                double[] offsets = {0.0, r + 7.0, -(r + 7.0), 2.0 * r + 14.0, -(2.0 * r + 14.0)};
                for (double off : offsets) {
                    for (double fr : fractions) {
                        Point2 p = info.path.pointAt(length * fr);
                        Point2 p0 = info.path.pointAt(Math.max(0.0, length * fr - 0.5));
                        Point2 p1 = info.path.pointAt(Math.min(length, length * fr + 0.5));
                        double tx = sx(p1.x) - sx(p0.x);
                        double ty = sy(p1.y) - sy(p0.y);
                        double norm = Math.hypot(tx, ty);
                        if (norm < 1e-9) {
                            continue;
                        }
                        double px = sx(p.x);
                        double py = sy(p.y);
                        out.add(new double[] {px - ty / norm * off, py + tx / norm * off, px, py});
                    }
                }
            }
            if (info.step.kind() == StepKind.SHOOT) {
                // a shot: on its own dashed shot line first (in black and white the dashed line is what says "shot"), not past its middle
                for (double[] shot : shotLines) {
                    if ((int) shot[4] != info.index) {
                        continue;
                    }
                    for (double fr : new double[] {0.45, 0.35, 0.55, 0.28, 0.62}) {
                        double px = shot[0] + (shot[2] - shot[0]) * fr;
                        double py = shot[1] + (shot[3] - shot[1]) * fr;
                        out.add(new double[] {px, py, px, py});
                    }
                }
            }
            // rings, the first direction toward the middle of the field (away from the walls)
            double base = Math.atan2(sy(f.model().center()) - anchor[1], sx(f.model().center()) - anchor[0]);
            for (double rad = 0.0; rad <= 320.0; rad += 6.0) {
                int slots = rad == 0.0 ? 1 : 24;
                for (int k = 0; k < slots; k++) {
                    int step = (k + 1) / 2 * (k % 2 == 1 ? 1 : -1);
                    double angle = base + Math.toRadians(15.0 * step);
                    out.add(new double[] {anchor[0] + rad * Math.cos(angle), anchor[1] + rad * Math.sin(angle), anchor[0], anchor[1]});
                }
            }
            return out;
        }

        private boolean needsLeader(double[] c) {
            return Math.hypot(c[0] - c[2], c[1] - c[3]) > PRINT_BADGE_R_PX + 10.0;
        }

        /**
         * True if two leader lines {x, y, anchorX, anchorY} come within 8 px of each other (side by side or end to end). Two leaders
         * from the same point touch only if they leave it less than 20 deg apart.
         */
        private static boolean leadersTouch(double[] p, double[] q) {
            if (Math.hypot(p[2] - q[2], p[3] - q[3]) < 3.0) {
                double turn = Math.atan2(p[1] - p[3], p[0] - p[2]) - Math.atan2(q[1] - q[3], q[0] - q[2]);
                return Math.abs(Math.toDegrees(Math.atan2(Math.sin(turn), Math.cos(turn)))) < 20.0;
            }
            double near = Math.min(Math.min(segmentDistance(p[0], p[1], q[0], q[1], q[2], q[3]), segmentDistance(p[2], p[3], q[0], q[1], q[2], q[3])),
                    Math.min(segmentDistance(q[0], q[1], p[0], p[1], p[2], p[3]), segmentDistance(q[2], q[3], p[0], p[1], p[2], p[3])));
            return near < 8.0;
        }

        /** True if two steps are shots along the same line (from the same spot to the same cell), or the same step. */
        private boolean sameShotLine(int p, int q) {
            if (p == q) {
                return true;
            }
            double[] a = null;
            double[] b = null;
            for (double[] shot : shotLines) {
                a = (int) shot[4] == p ? shot : a;
                b = (int) shot[4] == q ? shot : b;
            }
            return a != null && b != null && Math.hypot(a[0] - b[0], a[1] - b[1]) < 1.0 && Math.hypot(a[2] - b[2], a[3] - b[3]) < 1.0;
        }

        /** True if two segments cross. */
        private static boolean segmentsCross(double ax, double ay, double bx, double by, double cx, double cy, double dx, double dy) {
            double d1 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx);
            double d2 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx);
            double d3 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
            double d4 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax);
            return d1 * d2 < 0 && d3 * d4 < 0;
        }

        /** How badly a step number at {@code c} collides (0 = free). */
        private double badgeCost(double[] c, int step) {
            double r = PRINT_BADGE_R_PX;
            double gap = PRINT_BADGE_GAP_PX;
            double cost = 0.0;
            double[] area = badgeArea;     // the field, or the inset for a crowded step
            if (c[0] < area[0] + r + 4 || c[0] > area[2] - r - 4 || c[1] < area[1] + r + 4 || c[1] > area[3] - r - 4) {
                cost += 10000.0;
            }
            if (insetBox != null && !insetSteps.contains(step)) {
                if (distanceToBox(c[0], c[1], insetBox) < r + gap) {
                    cost += 10000.0;  // never on the inset
                }
                if (distanceToBox(c[0], c[1], insetArea) < r + 2.0) {
                    cost += 300.0;    // on the area the inset shows bigger
                }
                if (needsLeader(c) && segmentHitsBox(c[0], c[1], c[2], c[3], insetBox)) {
                    cost += 400.0;    // a leader line across the inset
                }
            }
            boolean leader = needsLeader(c);
            double leaderLength = Math.hypot(c[0] - c[2], c[1] - c[3]);
            if (leaderLength > PRINT_LEADER_MAX_PX) {
                cost += 150.0 + (leaderLength - PRINT_LEADER_MAX_PX) * 3.0;     // a long leader is hard to follow
            }
            double[] prev = step > 0 && step - 1 < printBadges.size() ? printBadges.get(step - 1) : null;
            if (prev != null) {
                // two numbers side by side read left to right in step order
                if (Math.hypot(prev[0] - c[0], prev[1] - c[1]) < 4.5 * r && Math.abs(prev[1] - c[1]) < r && c[0] < prev[0]) {
                    cost += 35.0;
                }
            }
            for (int k = 0; k < printBadges.size(); k++) {
                double[] b = printBadges.get(k);
                if (k == step || b == null) {
                    continue;     // itself, or not placed yet
                }
                double apart = Math.hypot(b[0] - c[0], b[1] - c[1]);
                if (apart < 2.0 * r + gap) {
                    cost += 1000.0;
                } else if (apart < 4.0 * r) {
                    cost += 12.0;     // close beside another number: still readable, but slow to match
                }
                if (leader && needsLeader(b) && segmentsCross(c[0], c[1], c[2], c[3], b[0], b[1], b[2], b[3])) {
                    cost += 400.0;    // leader lines that cross
                }
                if (needsLeader(b) && segmentDistance(c[0], c[1], b[0], b[1], b[2], b[3]) < r + 2.0) {
                    cost += 300.0;    // sits on another number's leader line
                }
                if (leader && segmentDistance(b[0], b[1], c[0], c[1], c[2], c[3]) < r + 2.0) {
                    cost += 300.0;    // its leader line runs under another number
                }
                if (leader && needsLeader(b) && leadersTouch(c, b)) {
                    cost += 300.0;    // two leader lines run on top of each other (reads as one line)
                }
            }
            for (double[] stand : shotStandsPx) {
                if ((int) stand[2] != step && Math.hypot(c[0] - stand[0], c[1] - stand[1]) < r + 4.0) {
                    cost += 200.0;    // hides where the robot stands to shoot
                }
            }
            for (double[] t : textBoxes) {
                if (distanceToBox(c[0], c[1], t) < r + gap) {
                    cost += 500.0;
                }
                if (leader && segmentHitsBox(c[0], c[1], c[2], c[3], t)) {
                    cost += 20.0;
                }
            }
            for (double[][] robot : robots) {
                if (distanceToPolygon(c[0], c[1], robot) < r + gap + 2.0) {
                    cost += 1000.0;   // never on a robot
                }
                if (leader && leaderCrossesRobot(c, robot)) {
                    cost += 40.0;
                }
            }
            for (Object[] st : structureBoxes) {
                String owner = (String) st[0];
                if ((owner.startsWith("flower") || owner.startsWith("garden") || owner.startsWith("zone"))
                        && distanceToBox(c[0], c[1], (double[]) st[1]) < r + gap) {
                    cost += 150.0;    // covers a FLOWER, a GARDEN or a LOADING ZONE
                }
            }
            // one cost per other step whose line runs under the number (a curved leg is many short segments)
            Set<Integer> under = new HashSet<Integer>();
            for (double[] seg : routeLines) {
                double dist = segmentDistance(c[0], c[1], seg[0], seg[1], seg[2], seg[3]);
                if ((int) seg[4] != step && dist < r + 2.0 && !sameShotLine(step, (int) seg[4])) {
                    under.add((int) seg[4]);
                }
            }
            cost += 80.0 * under.size();
            for (double[] shot : shotLines) {
                boolean own = sameShotLine(step, (int) shot[4]) && Math.hypot(c[0] - c[2], c[1] - c[3]) < 1.0;     // a shot's number ON its own shot line
                if (!own && segmentDistance(c[0], c[1], shot[0], shot[1], shot[2], shot[3]) < r + 6.0) {
                    cost += 30.0;     // a shot line through the number, even its own
                }
            }
            for (double[] end : legEnds) {
                if ((int) end[2] != step && Math.hypot(c[0] - end[0], c[1] - end[1]) < r + 9.0) {
                    cost += 80.0;     // on another leg's arrowhead
                }
            }
            for (double[] ring : rings) {
                double fromMiddle = Math.hypot(c[0] - ring[0], c[1] - ring[1]);
                if ((int) ring[3] != step && Math.abs(fromMiddle - ring[2]) < r + 1.0) {
                    cost += 80.0;     // sits on another step's ring
                } else if ((int) ring[3] != step && fromMiddle < ring[2]) {
                    cost += 60.0;     // inside another step's ring (reads as part of that pick-up)
                }
            }
            // a little cost for distance, so of two bad places the nearer one wins
            return cost == 0.0 ? 0.0 : cost + Math.hypot(c[0] - c[2], c[1] - c[3]) * 0.01;
        }

        private void printBadgesDraw() {
            placePrintBadges();
            double r = PRINT_BADGE_R_PX;
            w.open("g", "id", "badges");
            for (RouteAnalysis.StepInfo info : drawn) {
                double[] p = printBadges.get(info.index);
                RouteStepList.Line line = steps.lines().get(info.index);
                w.open("g", "class", "badge", "data-step", Integer.toString(info.index + 1), "data-kind", info.step.kind().name());
                w.element("title", line.number + ": " + line.fullText());
                // the number is in the step's color (the same chip as in the step list), white digits
                String kc = kindColor(info.step.kind(), isFlower(info));
                boolean leader = needsLeader(p);
                if (leader) {
                    double dx = p[2] - p[0];
                    double dy = p[3] - p[1];
                    double d = Math.hypot(dx, dy);
                    w.empty("line", "class", "leader", "x1", n(p[0] + dx / d * r), "y1", n(p[1] + dy / d * r), "x2", n(p[2]), "y2", n(p[3]),
                            "stroke", kc, "stroke-width", "1.4");
                }
                w.empty("circle", "cx", n(p[0]), "cy", n(p[1]), "r", n(r), "fill", kc, "stroke", "#ffffff", "stroke-width", "1.8");
                // the same circle for every number: 10 and up get slightly smaller digits
                String number = Integer.toString(info.index + 1);
                double font = number.length() > 1 ? PRINT_BADGE_FONT_2_PX : PRINT_BADGE_FONT_PX;
                w.element("text", number, "x", n(p[0]), "y", n(p[1] + 0.36 * font), "font-family", FONT,
                        "font-size", n(font), "font-weight", "bold", "text-anchor", "middle", "fill", "#ffffff");
                if (leader) {
                    w.empty("circle", "class", "leader-dot", "cx", n(p[2]), "cy", n(p[3]), "r", "2.6", "fill", kc);
                }
                w.close("g");
            }
            w.close("g");
        }

        /** True for a FLOWER collect step. */
        private boolean isFlower(RouteAnalysis.StepInfo info) {
            return info.step.kind() == StepKind.INTAKE && ((Step.Intake) info.step).source() == IntakeSource.FLOWER;
        }

        // ---- print: step list and legend ----

        /** Splits words into lines no wider than {@code width} px; a token is never split. */
        private List<List<String>> wrap(List<String> tokens, double size, boolean bold, double width) {
            List<List<String>> out = new ArrayList<List<String>>();
            List<String> current = new ArrayList<String>();
            for (String token : tokens) {
                List<String> trial = new ArrayList<String>(current);
                trial.add(token);
                if (!current.isEmpty() && TextMetrics.width(join(trial), size, bold) > width) {
                    out.add(current);
                    current = new ArrayList<String>();
                    current.add(token);
                } else {
                    current = trial;
                }
            }
            if (!current.isEmpty()) {
                out.add(current);
            }
            return out;
        }

        private String join(List<String> tokens) {
            StringBuilder sb = new StringBuilder();
            for (String t : tokens) {
                sb.append(sb.length() == 0 ? "" : " ").append(t);
            }
            return sb.toString();
        }

        private List<String> words(String text) {
            List<String> out = new ArrayList<String>();
            for (String word : text.split(" ")) {
                if (!word.isEmpty()) {
                    out.add(word);
                }
            }
            return out;
        }

        /** The numbered steps right of the field; returns the bottom (px). */
        private double stepPanel() {
            double x = PRINT_PANEL_X_PX;
            double textX = x + 33.0;
            double width = PRINT_WIDTH_PX - PRINT_MARGIN_PX - textX;
            double size = PRINT_STEP_PX;
            double y = yTop + 8.0;
            w.open("g", "id", "steps");
            String heading = "Steps";
            String note = "  (seconds from the start of AUTO)";
            double hw = TextMetrics.width(heading, 18.0, true) + TextMetrics.width(note, 14.5, false);
            textBoxes.add(new double[] {x, y - TextMetrics.ascent(18.0), x + hw, y + TextMetrics.descent(18.0)});
            w.openInline("text", "id", "steps-heading", "x", n(x), "y", n(y), "font-family", FONT, "font-size", "18", "font-weight", "bold",
                    "fill", CHROME_HEADING);
            w.text(heading);
            w.inlineElement("tspan", note, "font-size", "14.5", "font-weight", "normal", "fill", P_MUTED);
            w.closeInline("text");
            y += 34.0;
            for (RouteStepList.Line item : steps.lines()) {
                w.open("g", "class", "step-item", "data-step", Integer.toString(item.number), "data-kind", item.kind.name());
                double cy = y - 5.5;
                // a chip in the step's color with white digits, like the number on the field
                String kc = kindColor(item.kind, item.text.startsWith("Collect "));
                w.empty("circle", "cx", n(x + 13.0), "cy", n(cy), "r", "11", "fill", kc);
                textBoxes.add(new double[] {x + 1.0, cy - 12.0, x + 25.0, cy + 12.0});
                w.element("text", Integer.toString(item.number), "class", "step-number", "x", n(x + 13.0), "y", n(cy + 5.0), "font-family", FONT,
                        "font-size", "14", "font-weight", "bold", "text-anchor", "middle", "fill", "#ffffff");
                String time = "(" + item.timeText() + ")";
                List<String> tokens = words(item.text);
                tokens.add(time.replace(' ', '\u0000'));
                List<List<String>> rows = wrap(tokens, size, false, width);
                for (List<String> row : rows) {
                    String all = join(row).replace('\u0000', ' ');
                    textBoxes.add(new double[] {textX, y - TextMetrics.ascent(size), textX + TextMetrics.width(all, size, false), y + TextMetrics.descent(size)});
                    w.openInline("text", "class", "step-text", "x", n(textX), "y", n(y), "font-family", FONT, "font-size", n(size), "fill",
                            CHROME_TEXT);
                    String last = row.get(row.size() - 1);
                    if (last.indexOf('\u0000') >= 0 || last.equals(time)) {
                        List<String> front = row.subList(0, row.size() - 1);
                        if (!front.isEmpty()) {
                            w.text(join(front) + " ");
                        }
                        w.inlineElement("tspan", last.replace('\u0000', ' '), "class", "step-time", "fill", P_MUTED);
                    } else {
                        w.text(all);
                    }
                    w.closeInline("text");
                    y += PRINT_STEP_LINE_PX;
                }
                w.close("g");
                y += 8.0;
            }
            String partner = steps.partnerNote();
            if (!partner.isEmpty()) {
                y += 8.0;
                w.open("g", "id", "partner-note");
                List<List<String>> rows = wrap(words(partner), size, true, PRINT_WIDTH_PX - PRINT_MARGIN_PX - x);
                for (List<String> row : rows) {
                    String all = join(row);
                    fixedText("partner-text", null, all, x, y, size, true, "start", P_NOTE, 0.0, false);
                    y += PRINT_STEP_LINE_PX;
                }
                w.close("g");
            }
            w.close("g");
            return y - PRINT_STEP_LINE_PX + TextMetrics.descent(size) + 4.0;
        }

        /** The legend symbols this route uses, in order: {icon, words}. */
        private List<String[]> usedLegend() {
            boolean drive = false;
            boolean approach = false;
            boolean shoot = false;
            boolean intake = false;
            boolean flower = false;
            boolean park = false;
            boolean speed = false;
            boolean gentleUsed = false;
            boolean handles = false;
            boolean preview = false;
            for (RouteAnalysis.StepInfo info : drawn) {
                if (info.path != null) {
                    drive = true;
                    speed |= info.path.length() >= 0.5;
                    gentleUsed |= gentleLeg(info);
                    handles |= info.path.degree() >= 2;
                    preview |= !Double.isNaN(previewArc(info.path));
                } else if (info.approach != null && info.from.distanceTo(info.to) >= 0.5) {
                    approach = true;
                }
                StepKind k = info.step.kind();
                shoot |= k == StepKind.SHOOT;
                approach |= k == StepKind.SHOOT && shotStand(info) != info.shootPose;     // the step to the planner's shot spot
                park |= k == StepKind.PARK;
                if (k == StepKind.INTAKE) {
                    if (((Step.Intake) info.step).source() == IntakeSource.FLOWER) {
                        flower = true;
                    } else {
                        intake = true;
                    }
                }
            }
            boolean end = drawn.get(drawn.size() - 1).step.kind() == StepKind.DRIVE;
            List<String[]> items = new ArrayList<String[]>();
            items.add(new String[] {"badge", "Step"});
            items.add(new String[] {"robot", "Start"});
            if (park) {
                items.add(new String[] {"park", "Parked"});
            }
            if (end) {
                items.add(new String[] {"end", "End"});
            }
            items.add(new String[] {"front", "Front (intake)"});
            if (drive && speed) {
                items.add(new String[] {"drive", "Drive (color = speed)"});
            } else if (drive) {
                items.add(new String[] {"drive", "Drive"});
            }
            if (gentleUsed) {
                items.add(new String[] {"gentle", "Gentle"});
            }
            if (route.hasGiveUpOnlySteps()) {
                items.add(new String[] {"notip", "Only if no tip"});
            }
            if (handles) {
                items.add(new String[] {"handle", "Curve handle"});
            }
            if (preview) {
                items.add(new String[] {"heading", "Turning"});
            }
            if (approach) {
                items.add(new String[] {"approach", "Short move"});
            }
            if (shoot) {
                items.add(new String[] {"shoot", "Shot"});
            }
            if (intake) {
                items.add(new String[] {"intake", "Pick up"});
            }
            if (flower) {
                items.add(new String[] {"flower", "FLOWER collect (shovel out)"});
            }
            items.add(new String[] {"up", "UP cell"});
            items.add(new String[] {"down", "DOWN cell"});
            return items;
        }

        /**
         * Where each legend item goes {x, y}: one row from (left, top) if it fits in {@code maxWidth}, else as few rows as fit, of about
         * the same width.
         */
        private List<double[]> legendLayout(List<String[]> items, double left, double top, double maxWidth) {
            double total = 0.0;
            for (String[] item : items) {
                total += legendItemWidth(item) + LEGEND_GAP_PX;
            }
            // as few rows as fit, all about the same width (so no row has one item alone)
            double rows = Math.max(1.0, Math.ceil((total - LEGEND_GAP_PX) / maxWidth));
            double rowWidth = rows <= 1.0 ? maxWidth : Math.min(maxWidth, total / rows + 40.0);
            List<double[]> out = new ArrayList<double[]>();
            double x = left;
            double y = top;
            for (String[] item : items) {
                double wd = legendItemWidth(item);
                if (x > left && x + wd > left + rowWidth) {
                    x = left;
                    y += 27.0;
                }
                out.add(new double[] {x, y});
                x += wd + LEGEND_GAP_PX;
            }
            return out;
        }

        /** Gap (px) between two legend items. */
        private static final double LEGEND_GAP_PX = 9.0;

        private double legendItemWidth(String[] item) {
            return iconWidth(item[0]) + TextMetrics.width(item[1], PRINT_LEGEND_PX, false);
        }

        /** Room (px) for a legend icon and the gap before its words. */
        private double iconWidth(String icon) {
            return icon.equals("robot") || icon.equals("heading") ? 30.0 : 31.0;
        }

        /** The legend in rows from (left, top); returns its bottom (px). */
        private double printLegend(double left, double top, double maxWidth) {
            List<String[]> items = usedLegend();
            List<double[]> at = legendLayout(items, left, top, maxWidth);
            w.open("g", "id", "legend");
            double bottom = top;
            for (int i = 0; i < items.size(); i++) {
                double[] p = at.get(i);
                legendInk(p[0], p[1], items.get(i)[0], items.get(i)[1]);
                bottom = Math.max(bottom, p[1] + 9.0);
            }
            w.close("g");
            return bottom;
        }

        /** The legend alone as an SVG {@code widthPx} wide. */
        String legendOnly(double widthPx) {
            List<String[]> items = usedLegend();
            List<double[]> at = legendLayout(items, 4.0, 14.0, widthPx - 8.0);
            double height = at.get(at.size() - 1)[1] + 14.0;
            w.open("svg", "xmlns", "http://www.w3.org/2000/svg", "viewBox", "0 0 " + n(widthPx) + " " + n(height), "width", n(widthPx), "height",
                    n(height), "font-family", FONT, "data-style", "legend");
            w.open("g", "id", "legend");
            for (int i = 0; i < items.size(); i++) {
                legendInk(at.get(i)[0], at.get(i)[1], items.get(i)[0], items.get(i)[1]);
            }
            w.close("g");
            w.close("svg");
            return w.toString();
        }

        /** {@code items} as a key: {@code columns} columns, filled top to bottom, one item per row. */
        String keyOnly(List<String[]> items, int columns) {
            double col = 0.0;
            for (String[] item : items) {
                col = Math.max(col, legendItemWidth(item) + 40.0);
            }
            int rows = (items.size() + columns - 1) / columns;
            double rowH = 34.0;
            double widthPx = columns * col;
            double height = rows * rowH + 10.0;
            w.open("svg", "xmlns", "http://www.w3.org/2000/svg", "viewBox", "0 0 " + n(widthPx) + " " + n(height), "width", n(widthPx), "height",
                    n(height), "font-family", FONT, "data-style", "legend");
            w.open("g", "id", "legend");
            for (int i = 0; i < items.size(); i++) {
                legendInk(4.0 + (i / rows) * col, 22.0 + (i % rows) * rowH, items.get(i)[0], items.get(i)[1]);
            }
            w.close("g");
            w.close("svg");
            return w.toString();
        }

        private void header() {
            w.open("svg", "xmlns", "http://www.w3.org/2000/svg", "viewBox", "0 0 " + n(canvas) + " " + n(canvas),
                    "width", n(canvas), "height", n(canvas), "role", "img", "aria-labelledby", "svg-title svg-desc",
                    "font-family", FONT);
            w.element("title", heading(route, menuNumber) + " - " + alliance + " alliance", "id", "svg-title");
            StringBuilder d = new StringBuilder();
            d.append("Top view of the ").append(n(f.model().size())).append(" by ").append(n(f.model().size()))
                    .append(" inch BIOBUZZ field, audience at the bottom, red alliance on the left. ");
            d.append("Route ").append(route.id()).append(" for the ").append(alliance).append(" alliance, starting in tile ")
                    .append(route.startTile()).append(", with ").append(route.size()).append(" steps: ");
            for (int i = 0; i < route.size(); i++) {
                d.append(i == 0 ? "" : "; ").append(i + 1).append(' ').append(route.step(i).describe());
            }
            d.append(". First tip: ").append(firstTipText()).append(". Estimated ").append(sec(a.totalSeconds()))
                    .append(", POLLEN balance ").append(signed(a.pollenBalance()))
                    .append(", up to ").append(a.points()).append(" points for our robot; ").append(countOf(Issue.Severity.ERROR))
                    .append(" errors and ").append(countOf(Issue.Severity.WARN)).append(" warnings.");
            w.element("desc", d.toString(), "id", "svg-desc");
            w.open("defs");
            gradient("area-red", AutoPlanning.Diagram.RENDER_INK_RED, true);
            gradient("area-blue", AutoPlanning.Diagram.RENDER_INK_BLUE, false);
            w.open("pattern", "id", "opponent-hatch", "width", "9", "height", "9", "patternUnits", "userSpaceOnUse",
                    "patternTransform", "rotate(45)");
            w.empty("line", "x1", "0", "y1", "0", "x2", "0", "y2", "9", "stroke", "#000000", "stroke-opacity", "0.07",
                    "stroke-width", "2.5");
            w.close("pattern");
            w.close("defs");
        }

        /** Fades from the wall (opaque) outward (transparent). */
        private void gradient(String id, String color, boolean towardLeft) {
            w.open("linearGradient", "id", id, "x1", towardLeft ? "1" : "0", "y1", "0", "x2", towardLeft ? "0" : "1", "y2", "0");
            w.empty("stop", "offset", "0", "stop-color", color, "stop-opacity", "0.30");
            w.empty("stop", "offset", "1", "stop-color", color, "stop-opacity", "0");
            w.close("linearGradient");
        }

        private int countOf(Issue.Severity severity) {
            int c = 0;
            for (Issue i : issues) {
                if (i.severity == severity) {
                    c++;
                }
            }
            return c;
        }

        /** Who shoots the first tip; for a partner route also the latest partner tip that still works. */
        private String firstTipText() {
            if (!a.partnerTipAssumed()) {
                return route.firstTipSummary();
            }
            double latest = a.latestPartnerTipSec();
            return route.firstTipSummary() + "; " + (Double.isInfinite(latest) ? "any tip time works" : "latest that works " + sec(latest));
        }

        private void title() {
            String text = heading(route, menuNumber) + " - " + alliance + " alliance";
            double size = Math.min(20.0, 852.0 / (text.length() * 0.56));
            w.element("text", text, "id", "title", "x", "24", "y", "27", "font-size", n(size), "font-weight", "bold",
                    "fill", AutoPlanning.Diagram.RENDER_TEXT_COLOR);
            String sub = "id " + route.id() + "  |  start tile " + route.startTile() + "  |  " + route.size() + " steps  |  "
                    + (alliance == Alliance.RED ? "red" : "blue") + " ink  |  first tip: " + firstTipText();
            w.element("text", sub, "id", "subtitle", "x", "24", "y", "45", "font-size", n(fitFontPx(sub, 12.0)), "fill", MUTED_TEXT);
            w.empty("rect", "x", "24", "y", "52", "width", "40", "height", "4", "fill", ink);
        }

        private void floor() {
            w.open("g", "id", "field");
            double shown = AutoPlanning.Diagram.RENDER_ALLIANCE_AREA_SHOWN_IN;
            double yMin = FieldGeometry.RENDER_ALLIANCE_AREA_Y_MIN_IN;
            double yMax = FieldGeometry.RENDER_ALLIANCE_AREA_Y_MAX_IN;
            double size = f.model().size();
            w.empty("rect", "class", "alliance-area", "data-alliance", "RED", "x", n(sx(-shown)), "y", n(sy(yMax)), "width",
                    n(len(shown)), "height", n(len(yMax - yMin)), "fill", "url(#area-red)");
            w.empty("rect", "class", "alliance-area", "data-alliance", "BLUE", "x", n(sx(size)), "y", n(sy(yMax)), "width",
                    n(len(shown)), "height", n(len(yMax - yMin)), "fill", "url(#area-blue)");
            areaLabel("RED ALLIANCE AREA", sx(-shown / 2.0), sy((yMin + yMax) / 2.0), AutoPlanning.Diagram.RENDER_INK_RED);
            areaLabel("BLUE ALLIANCE AREA", sx(size + shown / 2.0), sy((yMin + yMax) / 2.0), AutoPlanning.Diagram.RENDER_INK_BLUE);

            // tile pitch is 23.5 in and the outer tiles run to the walls (see TileGrid): draw each tile between its own seams
            for (int col = 0; col < TileGrid.count(); col++) {
                for (int row = 0; row < TileGrid.count(); row++) {
                    boolean light = (col + row) % 2 == 0;
                    Rect tile = TileGrid.tile(col, row);
                    w.empty("rect", "class", "tile", "data-tile", TileGrid.name(col, row), "x", n(sx(tile.minX)),
                            "y", n(sy(tile.maxY)), "width", n(len(tile.maxX - tile.minX)), "height", n(len(tile.maxY - tile.minY)), "fill",
                            light ? AutoPlanning.Diagram.RENDER_TILE_LIGHT : AutoPlanning.Diagram.RENDER_TILE_DARK);
                }
            }
            // the opponent half of the field: the whole robot stays off it in AUTO (G402, SIDE_LINE_MARGIN_IN)
            Rect own = f.ownHalf();
            double ox = own.minX < 1.0 ? f.model().center() : 0.0;
            w.empty("rect", "id", "opponent-side", "x", n(sx(ox)), "y", n(sy(size)), "width", n(len(size / 2.0)), "height",
                    n(len(size)), "fill", "url(#opponent-hatch)");
            w.empty("line", "id", "side-line", "x1", n(sx(f.model().center())), "y1", n(sy(0)), "x2", n(sx(f.model().center())),
                    "y2", n(sy(size)), "stroke", MUTED_TEXT, "stroke-width", "1", "stroke-dasharray", "6 4");
            // label beside the center line on the opponent side, in the empty strip between the HIVE keep-out and the rear wall
            double labelX = sx(f.model().center()) + (alliance == Alliance.RED ? 12.0 : -3.0);
            double labelY = sy((f.hiveKeepOut().maxY + size) / 2.0);
            String opponent = "opponent side in AUTO (G402)";
            w.element("text", opponent, "id", "opponent-label", "x", n(labelX), "y", n(labelY), "font-size", "9",
                    "fill", MUTED_TEXT, "text-anchor", "middle", "transform", "rotate(-90 " + n(labelX) + " " + n(labelY) + ")");
            double half = textWidth(opponent, 9.0) / 2.0;
            labelBoxes.add(new double[] {labelX - 10.0, labelY - half, labelX + 3.0, labelY + half});   // route labels keep clear of it
            for (int col = 0; col < TileGrid.count(); col++) {
                w.element("text", String.valueOf((char) ('A' + col)), "class", "tile-label", "x", n(sx(TileGrid.centerX(col))), "y",
                        n(yBottom + 16), "font-size", "13", "font-weight", "bold", "text-anchor", "middle", "fill", MUTED_TEXT);
            }
            for (int row = 0; row < TileGrid.count(); row++) {
                w.element("text", String.valueOf(row + 1), "class", "tile-label", "x", n(x0 - 7), "y", n(sy(TileGrid.centerY(row)) + 4.5),
                        "font-size", "13", "font-weight", "bold", "text-anchor", "end", "fill", MUTED_TEXT);
            }
            w.empty("rect", "id", "field-border", "x", n(x0), "y", n(yTop), "width", n(fieldPx), "height", n(fieldPx), "fill",
                    "none", "stroke", BORDER_COLOR, "stroke-width", "3");
            w.close("g");
        }

        private void areaLabel(String text, double cx, double cy, String color) {
            w.element("text", text, "x", n(cx), "y", n(cy), "font-size", "9", "fill", color, "text-anchor", "middle",
                    "transform", "rotate(-90 " + n(cx) + " " + n(cy) + ")");
        }

        private void structures() {
            w.open("g", "id", "structures");
            Rect frame = f.hiveFrame();
            w.empty("rect", "id", "hive-frame", "x", n(sx(frame.minX)), "y", n(sy(frame.maxY)), "width", n(len(frame.maxX - frame.minX)),
                    "height", n(len(frame.maxY - frame.minY)), "fill", FRAME_FILL, "fill-opacity", "0.30", "stroke", FRAME_STROKE,
                    "stroke-width", "2");
            Rect keep = f.hiveKeepOut();
            w.empty("rect", "id", "hive-keepout", "x", n(sx(keep.minX)), "y", n(sy(keep.maxY)), "width", n(len(keep.maxX - keep.minX)),
                    "height", n(len(keep.maxY - keep.minY)), "fill", "none", "stroke", FRAME_STROKE, "stroke-width", "1",
                    "stroke-dasharray", "2 3");
            // The solid part under the HIVE: two foot bars and four leg stubs; the open lane is where allowUnderHive may drive.
            w.open("g", "id", "hive-solid");
            for (ConvexPolygon piece : f.model().hiveSolid().pieces()) {
                StringBuilder pts = new StringBuilder();
                for (int i = 0; i < piece.size(); i++) {
                    pts.append(i == 0 ? "" : " ").append(pt(piece.corner(i).x, piece.corner(i).y));
                }
                w.empty("polygon", "class", "hive-foot", "points", pts.toString(), "fill", FRAME_STROKE, "fill-opacity", "0.55", "stroke",
                        FRAME_STROKE, "stroke-width", "1");
            }
            w.close("g");
            w.element("text", "HIVE frame", "x", n(sx(f.model().center())), "y", n(sy(f.model().center()) + 4), "font-size", "10",
                    "fill", MUTED_TEXT, "text-anchor", "middle");
            for (Alliance h : Alliance.values()) {
                hive(h);
            }
            for (int i = 0; i < f.flowerPlates().size(); i++) {
                flower(i);
            }
            for (Alliance g : Alliance.values()) {
                garden(g);
                loadingZone(g);
            }
            w.element("text", "AUDIENCE", "id", "audience-label", "x", n(canvas / 2.0), "y", n(yBottom + 38), "font-size", "15",
                    "font-weight", "bold", "letter-spacing", "4", "text-anchor", "middle", "fill",
                    AutoPlanning.Diagram.RENDER_TEXT_COLOR);
            double ax = canvas / 2.0;
            for (int side = -1; side <= 1; side += 2) {
                double cx = ax + side * 82;
                w.empty("polygon", "class", "compass-arrow", "points", n(cx - 6) + "," + n(yBottom + 28) + " " + n(cx + 6) + "," + n(yBottom + 28)
                        + " " + n(cx) + "," + n(yBottom + 40), "fill", AutoPlanning.Diagram.RENDER_TEXT_COLOR);
            }
            w.element("text", "REAR WALL", "x", n(canvas - 24), "y", n(yTop - 6), "font-size", "9", "fill", MUTED_TEXT, "text-anchor", "end");
            w.close("g");
        }

        /** One HIVE: its DOWN cell (dashed) and UP cell (filled) at match start, with tag ID ranges. */
        private void hive(Alliance h) {
            Side up = f.model().initialUpSide(h);
            String color = inkFor(h);
            w.open("g", "class", "hive", "data-alliance", h.name());
            boolean hatch = false;     // print: the other HIVE is drawn fainter instead of hatched
            if (hatch) {
                w.open("pattern", "id", "other-hive-hatch", "patternUnits", "userSpaceOnUse", "width", "7", "height", "7", "patternTransform",
                        "rotate(45)");
                w.empty("line", "x1", "0", "y1", "0", "x2", "0", "y2", "7", "stroke", OTHER_HIVE_HATCH, "stroke-width", "1.3");
                w.close("pattern");
            }
            for (int pass = 0; pass < 2; pass++) {
                boolean isUp = pass == 1;
                Side side = isUp ? up : up.opposite();
                Rect plan = f.cellPlan(h, side, isUp);
                CellSpec cell = f.model().cell(h, side);
                String tags = cell.baseTagId + "-" + (cell.baseTagId + cell.tagCount() - 1);
                w.open("g", "class", isUp ? "cell cell-up" : "cell cell-down", "data-alliance", h.name(), "data-side", side.name());
                if (isUp && print) {
                    // print: the UP cell is a soft filled box with its opening drawn thicker; the other alliance's HIVE is fainter
                    String op = h == alliance ? "0.22" : "0.10";
                    w.empty("rect", "x", n(sx(plan.minX)), "y", n(sy(plan.maxY)), "width", n(len(plan.maxX - plan.minX)), "height",
                            n(len(plan.maxY - plan.minY)), "fill", color, "fill-opacity", op, "stroke", color, "stroke-width", "1.5",
                            "stroke-opacity", h == alliance ? "1" : "0.5", "rx", "2");
                    double lipY = side == Side.AUDIENCE ? plan.minY : plan.maxY;
                    w.empty("line", "class", "cell-opening", "x1", n(sx(plan.minX)), "y1", n(sy(lipY)), "x2", n(sx(plan.maxX)), "y2",
                            n(sy(lipY)), "stroke", color, "stroke-width", "3", "stroke-opacity", h == alliance ? "1" : "0.5");
                    w.empty("circle", "class", "aim-point", "cx", n(sx(cell.originX)), "cy", n(sy(cell.originY)), "r", "3", "fill",
                            "#ffffff", "stroke", color, "stroke-width", "1.5");
                } else if (!isUp && print) {
                    w.empty("rect", "x", n(sx(plan.minX)), "y", n(sy(plan.maxY)), "width", n(len(plan.maxX - plan.minX)), "height",
                            n(len(plan.maxY - plan.minY)), "fill", "#ffffff", "fill-opacity", "0.5", "stroke", color, "stroke-width", "1.2",
                            "stroke-dasharray", "4 3", "stroke-opacity", h == alliance ? "1" : "0.5", "rx", "2");
                } else if (isUp) {
                    w.empty("rect", "x", n(sx(plan.minX)), "y", n(sy(plan.maxY)), "width", n(len(plan.maxX - plan.minX)), "height",
                            n(len(plan.maxY - plan.minY)), "fill", color, "fill-opacity", "0.28", "stroke", color, "stroke-width", "2");
                    double lipY = side == Side.AUDIENCE ? plan.minY : plan.maxY;
                    w.empty("line", "class", "cell-opening", "x1", n(sx(plan.minX)), "y1", n(sy(lipY)), "x2", n(sx(plan.maxX)), "y2",
                            n(sy(lipY)), "stroke", color, "stroke-width", "5");
                    w.empty("circle", "class", "aim-point", "cx", n(sx(cell.originX)), "cy", n(sy(cell.originY)), "r", "3.5", "fill",
                            "#ffffff", "stroke", color, "stroke-width", "1.5");
                } else {
                    w.empty("rect", "x", n(sx(plan.minX)), "y", n(sy(plan.maxY)), "width", n(len(plan.maxX - plan.minX)), "height",
                            n(len(plan.maxY - plan.minY)), "fill", "#ffffff", "fill-opacity", "0.35", "stroke", color, "stroke-width", "1.5",
                            "stroke-dasharray", "5 3");
                }
                if (hatch) {
                    w.empty("rect", "class", "other-hive-hatch", "x", n(sx(plan.minX)), "y", n(sy(plan.maxY)), "width", n(len(plan.maxX - plan.minX)),
                            "height", n(len(plan.maxY - plan.minY)), "fill", "url(#other-hive-hatch)", "stroke", "none");
                }
                if (print) {
                    if (!inInset) {
                        printCellLabel(h, side, isUp, plan, color);     // the inset has no words
                    }
                    w.close("g");
                    continue;
                }
                double cy = (plan.minY + plan.maxY) / 2.0;
                double labelY = isUp ? (side == Side.AUDIENCE ? plan.minY + 7.0 : plan.maxY - 7.0) : cy;
                w.element("text", (isUp ? "UP " : "DOWN ") + tags, "x", n(sx((plan.minX + plan.maxX) / 2.0)), "y", n(sy(labelY) + 3.5),
                        "font-size", "9.5", "font-weight", "bold", "fill", color, "text-anchor", "middle");
                if (!isUp && comesUpForTheRoute(h, side)) {
                    // at match start this cell is DOWN; the cue says it comes up with the tip (else the route looks like a G417 violation)
                    w.element("text", "UP after the tip", "class", "cell-cue", "x", n(sx((plan.minX + plan.maxX) / 2.0)), "y", n(sy(labelY) + 17.0),
                            "font-size", n(fontPx), "font-weight", "bold", "fill", color, "text-anchor", "middle");
                }
                w.close("g");
            }
            w.close("g");
        }

        /** True if the route fires, while this cell is UP, at a cell that is DOWN at match start. Only the route's own alliance has one. */
        private boolean comesUpForTheRoute(Alliance h, Side side) {
            if (h != alliance) {
                return false;
            }
            for (RouteAnalysis.StepInfo info : drawn) {
                if (info.step.kind() == StepKind.SHOOT && info.targetSide == side && info.targetWasUp) {
                    return true;
                }
            }
            return false;
        }

        private void flower(int i) {
            Rect plate = f.flowerPlates().get(i);
            Point2 c = f.flowerCenter(i);
            w.open("g", "class", "flower", "data-flower", Integer.toString(i + 1));
            if (print) {
                // print: an orange ring with its POLLEN in the middle (no words; the legend and step list name it)
                double r = len(Math.max(plate.maxX - plate.minX, plate.maxY - plate.minY) / 2.0);
                w.empty("circle", "class", "flower-ring", "cx", n(sx(c.x)), "cy", n(sy(c.y)), "r", n(r), "fill", "#ffffff", "stroke", P_FLOWER_RING,
                        "stroke-width", "2");
                w.empty("circle", "cx", n(sx(c.x)), "cy", n(sy(c.y)), "r", n(len(1.4)), "fill", POLLEN_FILL, "stroke", POLLEN_STROKE, "stroke-width", "1");
                w.close("g");
                return;
            }
            w.empty("rect", "x", n(sx(plate.minX)), "y", n(sy(plate.maxY)), "width", n(len(plate.maxX - plate.minX)), "height",
                    n(len(plate.maxY - plate.minY)), "fill", FLOWER_FILL, "stroke", FLOWER_STROKE, "stroke-width", "1.5");
            w.empty("circle", "cx", n(sx(c.x)), "cy", n(sy(c.y)), "r", n(len(1.4)), "fill", POLLEN_FILL, "stroke", POLLEN_STROKE,
                    "stroke-width", "1");
            if (print) {
                printFlowerLabel(i, plate, c);
                w.close("g");
                return;
            }
            double size = f.model().size();
            double lx = c.x;
            double ly = c.y;
            String anchor = "middle";
            double dy = 0;
            if (c.x < 10) {
                lx = plate.maxX + 1.5;
                anchor = "start";
                dy = 3;
            } else if (c.x > size - 10) {
                lx = plate.minX - 1.5;
                anchor = "end";
                dy = 3;
            } else if (c.y < 10) {
                ly = plate.maxY + 3.0;
                dy = 8;
            } else {
                ly = plate.minY - 3.0;
                dy = -2;
            }
            w.element("text", "FLOWER " + (i + 1), "x", n(sx(lx)), "y", n(sy(ly) + dy), "font-size", "9", "fill", FLOWER_STROKE,
                    "font-weight", "bold", "text-anchor", anchor);
            w.close("g");
        }

        private void garden(Alliance g) {
            Rect z = f.garden(g);
            String color = inkFor(g);
            w.open("g", "class", "garden", "data-alliance", g.name());
            w.empty("rect", "x", n(sx(z.minX)), "y", n(sy(z.maxY)), "width", n(len(z.maxX - z.minX)), "height", n(len(z.maxY - z.minY)),
                    "fill", color, "fill-opacity", print ? "0.06" : "0.10", "stroke", print ? "none" : color, "stroke-width", "1", "stroke-dasharray",
                    print ? null : "3 2");
            for (Point2 p0 : f.gardenPollen(g)) {
                Point2 p = print ? insideBorder(p0) : p0;
                w.empty("circle", "class", "pollen", "cx", n(sx(p.x)), "cy", n(sy(p.y)), "r", n(len(FieldGeometry.POLLEN_DIAMETER_IN / 2.0)),
                        "fill", POLLEN_FILL, "stroke", POLLEN_STROKE, "stroke-width", "1");
            }
            if (print) {
                w.close("g");
                return;
            }
            boolean red = g == Alliance.RED;
            w.element("text", "GARDEN", "x", n(sx((z.minX + z.maxX) / 2.0)), "y", red ? n(sy(z.maxY) - 5) : n(sy(z.minY) + 13), "font-size", "9",
                    "fill", color, "text-anchor", "middle", "font-weight", "bold");
            w.close("g");
        }

        private void loadingZone(Alliance g) {
            Rect z = f.loadingZone(g);
            String color = inkFor(g);
            w.open("g", "class", "loading-zone", "data-alliance", g.name());
            if (print) {
                w.empty("rect", "x", n(sx(z.minX)), "y", n(sy(z.maxY)), "width", n(len(z.maxX - z.minX)), "height", n(len(z.maxY - z.minY)),
                        "fill", color, "fill-opacity", "0.08", "stroke", color, "stroke-width", "1.5", "rx", "2");
                w.close("g");
                return;
            }
            w.empty("rect", "x", n(sx(z.minX)), "y", n(sy(z.maxY)), "width", n(len(z.maxX - z.minX)), "height", n(len(z.maxY - z.minY)),
                    "fill", color, "fill-opacity", "0.16", "stroke", color, "stroke-width", "2");
            double cx = sx((z.minX + z.maxX) / 2.0);
            double cy = sy((z.minY + z.maxY) / 2.0);
            w.element("text", "LOADING ZONE", "x", n(cx), "y", n(cy + 3.5), "font-size", "9.5", "font-weight", "bold", "fill", color,
                    "text-anchor", "middle", "transform", "rotate(-90 " + n(cx) + " " + n(cy) + ")");
            w.close("g");
        }

        /** Legal start stretches (G304): one {@code rect.start-band} per own wall (inches in {@code data-from}, {@code data-to}). */
        private void startBands() {
            double heading = route.startPose().headingDegrees();
            double thickness = AutoPlanning.Diagram.RENDER_START_BAND_THICKNESS_IN;
            double size = f.model().size();
            w.open("g", "id", "start-bands", "data-heading", n(heading));
            w.element("title", "Where a robot facing " + n(heading) + " degrees may be set up (rule G304): the tinted stretches of the own walls."
                    + " The gaps are the FLOWERS, the LOADING ZONE, the corners and the center line.");
            for (StartPoseSearch.Interval in : StartPoseSearch.legalIntervals(alliance, heading)) {
                Rect box;
                switch (in.wall) {
                    case RED:
                        box = new Rect(0.0, thickness, in.fromIn, in.toIn);
                        break;
                    case BLUE:
                        box = new Rect(size - thickness, size, in.fromIn, in.toIn);
                        break;
                    case AUDIENCE:
                        box = new Rect(in.fromIn, in.toIn, 0.0, thickness);
                        break;
                    default:
                        box = new Rect(in.fromIn, in.toIn, size - thickness, size);
                        break;
                }
                w.empty("rect", "class", "start-band", "data-wall", in.wall.name(), "data-from", n(in.fromIn), "data-to", n(in.toIn),
                        "x", n(sx(box.minX)), "y", n(sy(box.maxY)), "width", n(len(box.maxX - box.minX)), "height", n(len(box.maxY - box.minY)),
                        "fill", ink, "fill-opacity", n(AutoPlanning.Diagram.RENDER_START_BAND_OPACITY));
            }
            w.element("text", "tinted: where this start may stand (G304)", "class", "start-band-label", "x", n(x0), "y", n(yTop - 6),
                    "font-size", "9", "fill", MUTED_TEXT);
            w.close("g");
        }

        private void route() {
            String clip = null;
            if (print) {
                // nothing of the route is drawn past the walls (an intake ring by a corner would cross the tile letters)
                w.open("clipPath", "id", "field-clip");
                w.empty("rect", "x", n(x0 - 2), "y", n(yTop - 2), "width", n(fieldPx + 4), "height", n(fieldPx + 4));
                w.close("clipPath");
                clip = "url(#field-clip)";
            }
            w.open("g", "id", "route", "data-ink", ink, "data-alliance", alliance.name(), "data-route", route.id(), "clip-path", clip);
            if (print) {
                partnerSpot();
            }
            routeArt();
            if (print) {
                drawTopLabels();
                if (insetBox != null) {
                    drawInset();
                }
            }
            // pass 3: numbered badges (print: numbers only; debug: labels and issue marks too) on top
            if (print) {
                printBadgesDraw();
            } else {
                badgesAndLabels();
            }
            w.close("g");
        }

        /** The route's lines, rings and robots, without words or step numbers (also drawn again, bigger, in the inset). */
        private void routeArt() {
            // pass 1: paths and implicit moves (under everything else)
            for (RouteAnalysis.StepInfo info : drawn) {
                if (info.path != null) {
                    driveLeg(info);
                } else if (info.approach != null) {
                    approach(info);
                }
            }
            if (print) {
                noTipLegOut();
            }
            // pass 2: robot footprints, rings and shot arrows
            for (RouteAnalysis.StepInfo info : drawn) {
                switch (info.step.kind()) {
                    case START:
                        startFootprint(info);
                        break;
                    case INTAKE:
                        intake(info);
                        break;
                    case SHOOT:
                        shoot(info);
                        break;
                    case PARK:
                        park(info);
                        break;
                    default:
                        break;
                }
            }
            RouteAnalysis.StepInfo last = drawn.get(drawn.size() - 1);
            if (last.step.kind() == StepKind.DRIVE) {
                endOutline(last);
            }
            if (print) {
                piecesOnTop();
            }
        }

        /**
         * Print: where the partner team of a PARTNER TEAMS route is assumed to be (the same rectangles the route check uses): a gray
         * dashed box, named in the partner note ({@link RouteStepList#partnerNote}); a name in the field would crowd the labels there.
         * Nothing for the other routes.
         */
        private void partnerSpot() {
            Rect r = partnerRect();
            if (r == null) {
                return;
            }
            double[] b = pxBox(r);
            w.empty("rect", "class", "partner-spot", "x", n(b[0]), "y", n(b[1]), "width", n(b[2] - b[0]), "height", n(b[3] - b[1]), "fill", P_MUTED,
                    "fill-opacity", "0.08", "stroke", P_MUTED, "stroke-width", "2", "stroke-dasharray", "1 4", "stroke-linecap", "round", "rx", "2");
        }

        /**
         * Print: the legs after the last step only for "no tip seen", as the give-up plan drives them (from the no-tip spot on), where
         * they differ from the full plan's legs; empty for every other route.
         */
        private List<RouteAnalysis.StepInfo> noTipLegsAfter() {
            List<RouteAnalysis.StepInfo> out = new ArrayList<RouteAnalysis.StepInfo>();
            RouteAnalysis g = a.giveUpPlan();
            int last = -1;
            for (RouteAnalysis.StepInfo info : drawn) {
                last = noTip(info) ? info.index : last;
            }
            if (g == null || last < 0) {
                return out;
            }
            for (int k = last + 1; k < drawn.size(); k++) {
                RouteAnalysis.StepInfo leg = g.step(k);
                RouteAnalysis.StepInfo full = drawn.get(k);
                boolean same = full.path != null && full.from.distanceTo(leg.from) < SAME_POSE_IN && full.to.distanceTo(leg.to) < SAME_POSE_IN;
                if (leg.path != null && leg.path.length() >= 1.0 && !same) {
                    out.add(leg);
                }
            }
            return out;
        }

        /**
         * Print: a px offset {dx, dy} for a no-tip leg: beside a leg it drives back along, or away from the legs it runs close to
         * (a fifth of it or more within {@link #BACK_ALONG_NEAR_IN}); null if it runs clear.
         */
        private double[] noTipLegOffsetPx(RouteAnalysis.StepInfo leg) {
            double[] back = backAlongOffsetPx(leg);
            if (back != null) {
                return back;
            }
            DrivePath p = leg.path;
            Point2 a0 = p.pointAt(0.0);
            Point2 a1 = p.pointAt(p.length());
            double ux = sx(a1.x) - sx(a0.x);
            double uy = sy(a1.y) - sy(a0.y);
            double norm = Math.hypot(ux, uy);
            if (norm < 1.0) {
                return null;
            }
            int near = 0;
            int count = 0;
            double side = 0.0;
            for (double t = 0.0; t <= p.length() + 1e-9; t += 1.0) {
                Point2 pt = p.pointAt(t);
                count++;
                for (RouteAnalysis.StepInfo other : drawn) {
                    if (other.path == null) {
                        continue;
                    }
                    for (double u = 0.0; u <= other.path.length() + 1e-9; u += 0.5) {
                        Point2 q = other.path.pointAt(u);
                        if (Math.hypot(q.x - pt.x, q.y - pt.y) < BACK_ALONG_NEAR_IN) {
                            near++;
                            side += ux * (sy(q.y) - sy(pt.y)) - uy * (sx(q.x) - sx(pt.x));
                            u = Double.MAX_VALUE;     // one per leg is enough
                        }
                    }
                }
            }
            if (near < 0.2 * count) {
                return null;
            }
            double sign = side > 0.0 ? -1.0 : 1.0;     // away from the legs it runs beside
            return new double[] {-uy / norm * BACK_ALONG_OFFSET_PX * sign, ux / norm * BACK_ALONG_OFFSET_PX * sign};
        }

        /** Print: the no-tip run's legs ({@link #noTipLegsAfter}): light gray dashes, no numbers of their own. */
        private void noTipLegOut() {
            for (RouteAnalysis.StepInfo leg : noTipLegsAfter()) {
                double[] off = noTipLegOffsetPx(leg);
                w.open("g", "class", "no-tip-leg", "data-step", Integer.toString(leg.index + 1), "transform",
                        off == null ? null : "translate(" + n(off[0]) + " " + n(off[1]) + ")");
                w.element("title", "step " + (leg.index + 1) + " if no tip is seen");
                w.empty("path", "class", "no-tip", "d", pathData(leg.path), "fill", "none", "stroke", P_NO_TIP, "stroke-width", "2.6",
                        "stroke-dasharray", "7 5", "stroke-linecap", "round", "stroke-linejoin", "round");
                arrowAtColored(leg.path, leg.path.length(), P_NO_TIP);
                w.close("g");
            }
        }

        /** Where the partner team of a PARTNER TEAMS route is assumed to be (in this alliance's frame), or null for the other routes. */
        private Rect partnerRect() {
            Rect red;
            if (route.id().equals(PartnerTeamRoutes.M2)) {
                red = PartnerTeamRoutes.TEAM_M_SPOT;
            } else if (route.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
                red = PartnerTeamRoutes.COASTSIDE_PARKED;
            } else if (route.id().equals(PartnerTeamRoutes.M_AND_MS)) {
                red = PartnerTeamRoutes.T18233_PARKED;
            } else {
                return null;
            }
            return PartnerTeamRoutes.inFrame(a, red);
        }

        /** Print: the FLOWERs and the GARDEN POLLEN again, as outlines over the robots, so a robot beside them never hides them. */
        private void piecesOnTop() {
            w.open("g", "class", "pieces-on-top");
            for (int i = 0; i < f.flowerPlates().size(); i++) {
                Rect plate = f.flowerPlates().get(i);
                Point2 c = f.flowerCenter(i);
                double r = len(Math.max(plate.maxX - plate.minX, plate.maxY - plate.minY) / 2.0);
                w.empty("circle", "cx", n(sx(c.x)), "cy", n(sy(c.y)), "r", n(r), "fill", "none", "stroke", P_FLOWER_RING, "stroke-width", "2");
                w.empty("circle", "cx", n(sx(c.x)), "cy", n(sy(c.y)), "r", n(len(1.4)), "fill", POLLEN_FILL, "stroke", POLLEN_STROKE, "stroke-width", "1");
            }
            for (Alliance g : Alliance.values()) {
                for (Point2 p : f.gardenPollen(g)) {
                    Point2 q = insideBorder(p);
                    w.empty("circle", "cx", n(sx(q.x)), "cy", n(sy(q.y)), "r", n(len(FieldGeometry.POLLEN_DIAMETER_IN / 2.0)), "fill", POLLEN_FILL,
                            "fill-opacity", "0.8", "stroke", POLLEN_STROKE, "stroke-width", "1");
                }
            }
            w.close("g");
        }

        /** Print: a GARDEN POLLEN that touches a wall, moved in by the border's half width so the border line does not cut it. */
        private Point2 insideBorder(Point2 p) {
            double r = FieldGeometry.POLLEN_DIAMETER_IN / 2.0;
            double in = 0.4;     // in, about the half width of the drawn border
            double size = f.model().size();
            double x = Math.max(r + in, Math.min(size - r - in, p.x));
            double y = Math.max(r + in, Math.min(size - r - in, p.y));
            return new Point2(x, y);
        }

        /** The tooltip of a step. Route notes are written in RED words, so the BLUE picture leaves them out. */
        private String stepTitle(RouteAnalysis.StepInfo info) {
            if (print) {
                return "step " + (info.index + 1) + ": " + steps.lines().get(info.index).fullText();    // plain words only
            }
            boolean note = alliance == Alliance.RED && !info.step.note().isEmpty();
            return "step " + (info.index + 1) + ": " + info.step.describe() + String.format(Locale.ROOT, " (t = %.1f to %.1f s)",
                    info.startSec, info.endSec()) + (note ? " - " + info.step.note() : "");
        }

        private void driveLeg(RouteAnalysis.StepInfo info) {
            DrivePath path = info.path;
            // a leg back along an earlier one is drawn a little to the side, so the two lines can be told apart (also in black and white)
            double[] off = backAlongOffsetPx(info);
            w.open("g", "class", "drive-leg", "data-step", Integer.toString(info.index + 1), "data-mode", ((Step.Drive) info.step).mode().name(),
                    "transform", off == null ? null : "translate(" + n(off[0]) + " " + n(off[1]) + ")");
            w.element("title", stepTitle(info));
            if (noTip(info)) {
                // only if no tip is seen: light gray dashes, no speed colors (the full plan skips this leg)
                w.empty("path", "class", "leg no-tip", "d", pathData(path), "fill", "none", "stroke", P_NO_TIP, "stroke-width", print ? "2.6" : "3",
                        "stroke-dasharray", "7 5", "stroke-linecap", "round", "stroke-linejoin", "round");
                double length = path.length();
                if (length > 1.0) {
                    arrowAtColored(path, length, P_NO_TIP);
                }
                w.close("g");
                return;
            }
            if (print) {
                controlHandles(path);
                // a white edge keeps the line clear of the floor; the speed color runs inside it
                w.empty("path", "class", "leg", "d", pathData(path), "fill", "none", "stroke", "#ffffff", "stroke-width", "6.4", "stroke-linecap", "round",
                        "stroke-linejoin", "round");
                speedLine(info);
            } else {
                w.empty("path", "class", "leg", "d", pathData(path), "fill", "none", "stroke", ink, "stroke-width", "3", "stroke-linecap", "round",
                        "stroke-linejoin", "round");
            }
            double length = path.length();
            if (length > 1.0) {
                if (length > 24.0) {
                    arrowAt(path, length * 0.5);
                }
                arrowAt(path, length);
            }
            if (print) {
                headingPreview(info);
            }
            w.close("g");
        }

        /** Print: speed colors, slow to fast (the line's color comes from the planned speed / full speed). */
        private static final String SPEED_SLOW = "#6a1b9a";
        private static final String SPEED_MID = "#f2a900";
        private static final String SPEED_FAST = "#2e7d32";
        /** Print: how many speed shades a line uses (each shade is one SVG path, so the file stays small). */
        private static final int SPEED_SHADES = 8;
        /** Print: a leg that turns more than this (deg) while it drives shows the robot where it has turned half way. */
        private static final double HEADING_PREVIEW_MIN_DEG = 30.0;

        /** Print: the color for a share of full speed (0 = stopped: purple, 0.5: gold, 1 = full speed: green). */
        static String speedColor(double share) {
            double t = Math.max(0.0, Math.min(1.0, share));
            return t < 0.5 ? mix(SPEED_SLOW, SPEED_MID, t / 0.5) : mix(SPEED_MID, SPEED_FAST, (t - 0.5) / 0.5);
        }

        private static String mix(String a, String b, double t) {
            StringBuilder out = new StringBuilder("#");
            for (int i = 1; i < 7; i += 2) {
                int ca = Integer.parseInt(a.substring(i, i + 2), 16);
                int cb = Integer.parseInt(b.substring(i, i + 2), 16);
                out.append(String.format(Locale.ROOT, "%02x", (int) Math.round(ca + (cb - ca) * t)));
            }
            return out.toString();
        }

        /**
         * Print: the inside of a leg's line in the speed color: green at full speed, gold while it speeds up or brakes, purple near a stop.
         * A gentle stretch (POLLEN held, so it speeds up and brakes softly) is dashed.
         */
        private void speedLine(RouteAnalysis.StepInfo info) {
            DrivePath path = info.path;
            double length = path.length();
            if (length < 0.5) {
                return;
            }
            double fraction = ((Step.Drive) info.step).speedFraction();
            TimingModel timing = a.timing();
            double full = timing.fullSpeedInPerSec();
            int pieces = Math.max(2, (int) Math.ceil(length));
            StringBuilder d = null;
            int shade = -1;
            boolean gentle = false;
            for (int i = 0; i < pieces; i++) {
                double s0 = length * i / pieces;
                double s1 = length * (i + 1) / pieces;
                double mid = 0.5 * (s0 + s1);
                int k = (int) Math.round(Math.max(0.0, Math.min(1.0, timing.speedAt(path, fraction, mid) / full)) * SPEED_SHADES);
                boolean g = gentleAt(info, mid);
                if (d == null || k != shade || g != gentle) {
                    speedPiece(d, shade, gentle);
                    Point2 p0 = path.pointAt(s0);
                    d = new StringBuilder("M ").append(n(sx(p0.x))).append(' ').append(n(sy(p0.y)));
                    shade = k;
                    gentle = g;
                }
                Point2 p1 = path.pointAt(s1);
                d.append(" L ").append(n(sx(p1.x))).append(' ').append(n(sy(p1.y)));
            }
            speedPiece(d, shade, gentle);
        }

        private void speedPiece(StringBuilder d, int shade, boolean gentle) {
            if (d == null) {
                return;
            }
            w.empty("path", "class", gentle ? "speed gentle" : "speed", "data-speed", n((double) shade / SPEED_SHADES), "d", d.toString(), "fill", "none",
                    "stroke", speedColor((double) shade / SPEED_SHADES), "stroke-width", "3.2", "stroke-linecap", gentle ? "butt" : "round",
                    "stroke-linejoin", "round", "stroke-dasharray", gentle ? "5 3" : null);
        }

        /** Print: true where a leg drives gently (POLLEN held: soft start and soft stop). */
        private boolean gentleAt(RouteAnalysis.StepInfo info, double s) {
            return false;
        }

        /** Print: a curve's handles: thin dashed lines to its control points, each a small open square (no robot goes there). */
        private void controlHandles(DrivePath path) {
            if (path.degree() < 2) {
                return;
            }
            List<Point2> c = path.controlPoints();
            StringBuilder pts = new StringBuilder();
            for (Point2 p : c) {
                pts.append(pts.length() == 0 ? "" : " ").append(pt(p.x, p.y));
            }
            w.open("g", "class", "handles");
            w.empty("polyline", "class", "control-handle", "points", pts.toString(), "fill", "none", "stroke", HANDLE_INK, "stroke-width", "1",
                    "stroke-dasharray", "3 3", "stroke-opacity", "0.8");
            for (int i = 1; i < c.size() - 1; i++) {
                w.empty("rect", "class", "control-point", "x", n(sx(c.get(i).x) - 3.0), "y", n(sy(c.get(i).y) - 3.0), "width", "6", "height", "6",
                        "fill", "#ffffff", "stroke", HANDLE_INK, "stroke-width", "1.2");
            }
            w.close("g");
        }

        /** Print: fill of the start robot (the most solid robot of the picture). */
        private static final double START_FILL_PRINT = 0.18;

        /**
         * Print: a robot drawn like PathPlanner does: an outline in one color, its FRONT (intake) edge twice as thick, and a small ring
         * at the middle of the front.
         */
        private void printRobot(String cls, Pose2 pose, String color, double fill, double width) {
            Footprint fp = Footprint.of(pose);
            w.empty("polygon", "class", cls, "points", points(fp), "fill", color, "fill-opacity", n(fill), "stroke", color, "stroke-width", n(width),
                    "stroke-linejoin", "round");
            Point2 c0 = fp.corner(0);
            Point2 c3 = fp.corner(3);
            w.empty("line", "class", "front-edge", "x1", n(sx(c0.x)), "y1", n(sy(c0.y)), "x2", n(sx(c3.x)), "y2", n(sy(c3.y)), "stroke", color,
                    "stroke-width", n(width * 2.0), "stroke-linecap", "round");
            w.empty("circle", "class", "front-dot", "cx", n(sx((c0.x + c3.x) / 2.0)), "cy", n(sy((c0.y + c3.y) / 2.0)), "r", "3", "fill", "#ffffff",
                    "stroke", color, "stroke-width", "1.5");
        }

        /** Print: the gray of curve handles and of heading previews. */
        private static final String HANDLE_INK = "#474747";

        /**
         * Print: where a leg turns a lot while it drives, the robot half way through the turn, drawn see-through: only its corners
         * and a dashed front edge, so it never looks like a stop.
         */
        private void headingPreview(RouteAnalysis.StepInfo info) {
            double at = previewArc(info.path);
            if (!Double.isNaN(at)) {
                corners("heading-preview", info.path.poseAt(at));
            }
        }

        /** Print: where (in along the leg) the robot has turned half way, for a leg that turns a lot while it drives; NaN for other legs. */
        private double previewArc(DrivePath path) {
            double turnAlong = path.totalTurnRadians() - path.preTurnRadians();
            if (Math.toDegrees(Math.abs(turnAlong)) < HEADING_PREVIEW_MIN_DEG || path.length() < 12.0) {
                return Double.NaN;
            }
            double start = path.headingAt(0.0);
            double half = Math.abs(Angles.error(start, path.headingAt(path.length()))) / 2.0;
            for (double s = 0.0; s <= path.length(); s += 0.5) {
                if (Math.abs(Angles.error(start, path.headingAt(s))) >= half) {
                    return s;
                }
            }
            return path.length() / 2.0;
        }

        /** Print: true if some of a leg is driven gently. */
        private boolean gentleLeg(RouteAnalysis.StepInfo info) {
            for (double s = 0.5; s < info.path.length(); s += 1.0) {
                if (gentleAt(info, s)) {
                    return true;
                }
            }
            return false;
        }

        /** Print: a see-through robot: corner marks of the outline and a dashed front edge. */
        private void corners(String cls, Pose2 pose) {
            Footprint fp = Footprint.of(pose);
            w.open("g", "class", cls);
            for (int i = 0; i < 4; i++) {
                Point2 c = fp.corner(i);
                for (int j : new int[] {(i + 1) % 4, (i + 3) % 4}) {
                    Point2 o = fp.corner(j);
                    double k = 0.28;
                    w.empty("line", "x1", n(sx(c.x)), "y1", n(sy(c.y)), "x2", n(sx(c.x + (o.x - c.x) * k)), "y2", n(sy(c.y + (o.y - c.y) * k)),
                            "stroke", P_TURN, "stroke-width", "2", "stroke-linecap", "round");
                }
            }
            w.empty("line", "class", "front-edge", "x1", n(sx(fp.corner(0).x)), "y1", n(sy(fp.corner(0).y)), "x2", n(sx(fp.corner(3).x)), "y2",
                    n(sy(fp.corner(3).y)), "stroke", P_TURN, "stroke-width", "3", "stroke-dasharray", "4 3");
            w.close("g");
        }

        /** Print: how far (in) a leg may be from an earlier leg it runs back along, and how far (px) it is then drawn to the side. */
        private static final double BACK_ALONG_NEAR_IN = 2.0;
        private static final double BACK_ALONG_OFFSET_PX = 7.0;

        /**
         * Print: a px offset {dx, dy} for a leg that runs back along most of an earlier leg (the opposite way, almost on top of it),
         * away from that leg; null for every other leg.
         */
        private double[] backAlongOffsetPx(RouteAnalysis.StepInfo info) {
            if (!print || info.path == null || info.path.length() < 6.0) {
                return null;
            }
            DrivePath p = info.path;
            Point2 a0 = p.pointAt(0.0);
            Point2 a1 = p.pointAt(p.length());
            double ux = sx(a1.x) - sx(a0.x);
            double uy = sy(a1.y) - sy(a0.y);
            double norm = Math.hypot(ux, uy);
            if (norm < 1.0) {
                return null;
            }
            for (RouteAnalysis.StepInfo other : drawn) {
                if (other.index >= info.index) {
                    break;
                }
                DrivePath q = other.path;
                if (q == null || q.length() < 6.0) {
                    continue;
                }
                Point2 b0 = q.pointAt(0.0);
                Point2 b1 = q.pointAt(q.length());
                double vx = sx(b1.x) - sx(b0.x);
                double vy = sy(b1.y) - sy(b0.y);
                if (ux * vx + uy * vy > -0.5 * norm * Math.hypot(vx, vy)) {
                    continue;     // not the opposite way
                }
                int near = 0;
                int count = 0;
                double side = 0.0;
                for (double t = 0.0; t <= p.length() + 1e-9; t += 1.0) {
                    Point2 pt = p.pointAt(t);
                    count++;
                    double best = Double.MAX_VALUE;
                    Point2 closest = null;
                    for (double u = 0.0; u <= q.length() + 1e-9; u += 0.5) {
                        Point2 qt = q.pointAt(u);
                        double d = Math.hypot(qt.x - pt.x, qt.y - pt.y);
                        if (d < best) {
                            best = d;
                            closest = qt;
                        }
                    }
                    if (best < BACK_ALONG_NEAR_IN) {
                        near++;
                        // which side of this leg the earlier one is on (px, left of travel > 0)
                        side += ux * (sy(closest.y) - sy(pt.y)) - uy * (sx(closest.x) - sx(pt.x));
                    }
                }
                if (near >= 0.5 * count) {
                    double sign = side > 0.0 ? -1.0 : 1.0;     // away from the earlier leg (either way if it is right on it)
                    return new double[] {-uy / norm * BACK_ALONG_OFFSET_PX * sign, ux / norm * BACK_ALONG_OFFSET_PX * sign};
                }
            }
            return null;
        }

        private String pathData(DrivePath path) {
            List<Point2> c = path.controlPoints();
            StringBuilder d = new StringBuilder();
            d.append("M ").append(n(sx(c.get(0).x))).append(' ').append(n(sy(c.get(0).y)));
            if (path.degree() == 1) {
                d.append(" L ").append(n(sx(c.get(1).x))).append(' ').append(n(sy(c.get(1).y)));
            } else if (path.degree() == 2) {
                d.append(" Q ").append(n(sx(c.get(1).x))).append(' ').append(n(sy(c.get(1).y))).append(' ')
                        .append(n(sx(c.get(2).x))).append(' ').append(n(sy(c.get(2).y)));
            } else if (path.degree() == 3) {
                d.append(" C ").append(n(sx(c.get(1).x))).append(' ').append(n(sy(c.get(1).y))).append(' ')
                        .append(n(sx(c.get(2).x))).append(' ').append(n(sy(c.get(2).y))).append(' ')
                        .append(n(sx(c.get(3).x))).append(' ').append(n(sy(c.get(3).y)));
            } else {
                for (Pose2 p : path.sample(1.0)) {
                    d.append(" L ").append(n(sx(p.x))).append(' ').append(n(sy(p.y)));
                }
            }
            return d.toString();
        }

        /** An arrowhead on the path at arc length {@code arc} (inches), pointing the way of travel. */
        private void arrowAt(DrivePath path, double arc) {
            arrowAtColored(path, arc, print ? P_DRIVE : ink);
        }

        /** As {@link #arrowAt}, in {@code color}. */
        private void arrowAtColored(DrivePath path, double arc, String color) {
            double ahead = Math.min(path.length(), arc + 0.5);
            double behind = Math.max(0.0, arc - 0.5);
            Point2 p = path.pointAt(arc);
            Point2 b = path.pointAt(behind);
            Point2 c = path.pointAt(ahead);
            double dx = sx(c.x) - sx(b.x);
            double dy = sy(c.y) - sy(b.y);
            double norm = Math.hypot(dx, dy);
            if (norm < 1e-9) {
                return;
            }
            arrowhead(sx(p.x), sy(p.y), dx / norm, dy / norm, print ? 9.0 : 10.0, color);
        }

        /** An open (white) triangle with an ink edge, tip at (px, py): the head of a shot line in print. */
        private void hollowArrowhead(double px, double py, double ux, double uy, double size) {
            hollowArrowhead(px, py, ux, uy, size, ink);
        }

        /** As above, edged in {@code color}. */
        private void hollowArrowhead(double px, double py, double ux, double uy, double size, String color) {
            double bx = px - ux * size;
            double by = py - uy * size;
            double nx = -uy * size * 0.5;
            double ny = ux * size * 0.5;
            w.empty("polygon", "class", "arrowhead open", "points", n(px) + "," + n(py) + " " + n(bx + nx) + "," + n(by + ny) + " " + n(bx - nx) + ","
                    + n(by - ny), "fill", HIGHLIGHT, "stroke", color, "stroke-width", "2", "stroke-linejoin", "round");
        }

        /** A filled ink triangle with its tip at (px, py), pointing along the pixel direction (ux, uy); {@code size} in px. */
        private void arrowhead(double px, double py, double ux, double uy, double size) {
            arrowhead(px, py, ux, uy, size, ink);
        }

        /** As above, in {@code color}. */
        private void arrowhead(double px, double py, double ux, double uy, double size, String color) {
            double bx = px - ux * size;
            double by = py - uy * size;
            double nx = -uy * size * 0.5;
            double ny = ux * size * 0.5;
            w.empty("polygon", "class", "arrowhead", "points", n(px) + "," + n(py) + " " + n(bx + nx) + "," + n(by + ny) + " " + n(bx - nx) + ","
                    + n(by - ny), "fill", color);
        }

        private void approach(RouteAnalysis.StepInfo info) {
            double dist = info.from.distanceTo(info.to);
            if (dist < 0.5) {
                return;       // a pure turn in place has no line to draw
            }
            w.open("g", "class", "approach", "data-step", Integer.toString(info.index + 1));
            w.element("title", print ? stepTitle(info) : "step " + (info.index + 1) + ": move to the pose of " + info.step.kind());
            String c = print ? P_MUTED : ink;
            w.empty("line", "x1", n(sx(info.from.x)), "y1", n(sy(info.from.y)), "x2", n(sx(info.to.x)), "y2", n(sy(info.to.y)), "stroke", c,
                    "stroke-width", "2", "stroke-dasharray", "2 5", "stroke-linecap", "round", "opacity", "0.85");
            double dx = sx(info.to.x) - sx(info.from.x);
            double dy = sy(info.to.y) - sy(info.from.y);
            double norm = Math.hypot(dx, dy);
            arrowhead(sx(info.to.x), sy(info.to.y), dx / norm, dy / norm, 8.0, c);
            w.close("g");
        }

        /** True if the validator found an ERROR at this step (the robot there is drawn in the warning colour). */
        private boolean broken(RouteAnalysis.StepInfo info) {
            for (Issue i : issues) {
                if (i.stepIndex == info.index && i.isError()) {
                    return true;
                }
            }
            return false;
        }

        /**
         * The robot to scale: PERIMETER, CHASSIS body, corner WEDGES, FRONT and BACK edges.
         * The ringed dot is the center of rotation ({@link #poseMarker}), NOT the outline center. {@code broken} (an ERROR) is amber.
         */
        private void footprint(Pose2 pose, double fillOpacity, boolean dashed, boolean broken) {
            Footprint fp = Footprint.of(pose);
            w.empty("polygon", "class", broken ? "outline error" : "outline", "points", points(fp), "fill", broken ? WARN_COLOR : ink,
                    "fill-opacity", n(broken ? Math.max(fillOpacity, BROKEN_FILL_OPACITY) : fillOpacity), "stroke", broken ? WARN_COLOR : ink,
                    "stroke-width", broken ? "3.4" : "1.8", "stroke-dasharray", dashed ? "6 3" : null, "stroke-linejoin", "round");
            robotParts(pose, fp);
        }

        /** Everything inside the outline: chassis, front and back edges, corner wedges and the pose marker. */
        private void robotParts(Pose2 pose, Footprint fp) {
            chassisBody(pose);
            frontAndBackEdges(fp);
            wedges(pose);
            poseMarker(pose);
        }

        /** The robot's POSITION: its center of rotation (ringed dot with a cross), not the middle of the outline. */
        private void poseMarker(Pose2 pose) {
            double cx = sx(pose.x);
            double cy = sy(pose.y);
            double r = AutoPlanning.Diagram.RENDER_POSE_MARK_RADIUS_PX;
            w.open("g", "class", "pose-point", "data-x", n(pose.x), "data-y", n(pose.y));
            w.empty("circle", "cx", n(cx), "cy", n(cy), "r", n(r), "fill", "#ffffff", "fill-opacity", "0.92", "stroke", ink, "stroke-width", "1.6");
            w.empty("line", "x1", n(cx - r), "y1", n(cy), "x2", n(cx + r), "y2", n(cy), "stroke", ink, "stroke-width", "1");
            w.empty("line", "x1", n(cx), "y1", n(cy - r), "x2", n(cx), "y2", n(cy + r), "stroke", ink, "stroke-width", "1");
            w.close("g");
        }

        /**
         * Front edge (wedge tips) in the front colour, back edge (shooter) in the back colour. In print the back edge is also dashed,
         * so front and back differ in black and white too.
         */
        private void frontAndBackEdges(Footprint fp) {
            frontAndBackEdges(fp, "4.5");
        }

        private void frontAndBackEdges(Footprint fp, String width) {
            w.empty("line", "class", "front-edge", "x1", n(sx(fp.corner(0).x)), "y1", n(sy(fp.corner(0).y)), "x2", n(sx(fp.corner(3).x)),
                    "y2", n(sy(fp.corner(3).y)), "stroke", AutoPlanning.Diagram.RENDER_FRONT_COLOR, "stroke-width", width);
            w.empty("line", "class", "back-edge", "x1", n(sx(fp.corner(1).x)), "y1", n(sy(fp.corner(1).y)), "x2", n(sx(fp.corner(2).x)),
                    "y2", n(sy(fp.corner(2).y)), "stroke", AutoPlanning.Diagram.RENDER_BACK_COLOR, "stroke-width",
                    print ? n(Double.parseDouble(width) * BACK_EDGE_PRINT_WIDTH) : width, "stroke-dasharray", print ? BACK_EDGE_PRINT_DASH : null);
        }

        /** The first tone: the chassis body, tinted in the alliance ink. */
        private void chassisBody(Pose2 pose) {
            w.empty("polygon", "class", "chassis", "points", points(Footprint.chassis(pose)), "fill", ink, "fill-opacity", CHASSIS_OPACITY,
                    "stroke", ink, "stroke-width", "0.8", "stroke-linejoin", "round");
        }

        /** The second tone: the two corner wedges as dark triangles. Drawn last so the wedge tips show over the front edge. */
        private void wedges(Pose2 pose) {
            String[] sides = {"LEFT", "RIGHT"};
            List<ConvexPolygon> both = Footprint.wedges(pose);
            for (int i = 0; i < both.size(); i++) {
                w.empty("polygon", "class", "wedge", "data-side", sides[i], "points", points(both.get(i)), "fill", WEDGE_FILL, "fill-opacity", "0.88",
                        "stroke", WEDGE_FILL, "stroke-width", "0.8", "stroke-linejoin", "round");
            }
        }

        /** Programmer picture: the extended shovel at a FLOWER collect (where the robot has driven in), a see-through box in front of the frame. */
        private void shovel(Pose2 pose) {
            w.empty("polygon", "class", "shovel", "points", points(Footprint.shovelOut(pose)), "fill", ink, "fill-opacity", "0.18",
                    "stroke", ink, "stroke-width", "1.4", "stroke-dasharray", "4 2", "stroke-linejoin", "round");
        }

        private void startFootprint(RouteAnalysis.StepInfo info) {
            Pose2 p = info.to;
            w.open("g", "id", "start-footprint", "class", "footprint start", "data-step", "1");
            w.element("title", stepTitle(info));
            if (print) {
                // print: the start robot is green and the most solid (print draws no robot on the way)
                printRobot("outline", p, P_START, START_FILL_PRINT, 2.2);
            } else {
                footprint(p, 0.14, false, broken(info));
            }
            double dirX = Math.cos(p.heading);
            double dirY = -Math.sin(p.heading);
            double cx = sx(p.x);
            double cy = sy(p.y);
            double reach = len(Footprint.frontExtentIn()) - 5.0;
            if (print) {
                chevron(p);
                w.close("g");
                return;
            }
            w.empty("line", "class", "heading-arrow", "x1", n(cx + dirX * 11), "y1", n(cy + dirY * 11), "x2", n(cx + dirX * (reach - 8)), "y2",
                    n(cy + dirY * (reach - 8)), "stroke", ink, "stroke-width", "2.5");
            arrowhead(cx + dirX * reach, cy + dirY * reach, dirX, dirY, 10.0);
            w.close("g");
        }

        /** Print: the ring's center, moved in from the walls just enough that the whole ring is inside the field. */
        private Point2 ringCenter(Step.Intake in) {
            Point2 c = in.target();
            if (!print) {
                return c;
            }
            double r = ringRadius(in) + 0.6;
            double size = f.model().size();
            return new Point2(Math.max(r, Math.min(size - r, c.x)), Math.max(r, Math.min(size - r, c.y)));
        }

        /** Print: an open chevron by the front edge: shows the way the start robot faces, and is not a drive arrow. */
        private void chevron(Pose2 p) {
            double dirX = Math.cos(p.heading);
            double dirY = -Math.sin(p.heading);
            double cx = sx(p.x);
            double cy = sy(p.y);
            double reach = len(Footprint.frontExtentIn()) - 5.0;
            double tipX = cx + dirX * (reach - 6.0);
            double tipY = cy + dirY * (reach - 6.0);
            double baseX = cx + dirX * (reach - 17.0);
            double baseY = cy + dirY * (reach - 17.0);
            w.empty("polyline", "class", "heading-arrow", "points", n(baseX - dirY * 10.0) + "," + n(baseY + dirX * 10.0) + " " + n(tipX) + ","
                    + n(tipY) + " " + n(baseX + dirY * 10.0) + "," + n(baseY - dirX * 10.0), "fill", "none", "stroke", print ? P_START : ink,
                    "stroke-width", print ? "2.4" : "3",
                    "stroke-linecap", "round", "stroke-linejoin", "round");
        }

        /** Print: the start robot's front edge and chevron again, over an end outline drawn on top of it. */
        private void startFrontMarks(Pose2 p) {
            Footprint fp = Footprint.of(p);
            w.empty("line", "class", "front-edge", "x1", n(sx(fp.corner(0).x)), "y1", n(sy(fp.corner(0).y)), "x2", n(sx(fp.corner(3).x)),
                    "y2", n(sy(fp.corner(3).y)), "stroke", P_START, "stroke-width", "4.4", "stroke-linecap", "round");
            chevron(p);
        }

        /** Size (in) of the dashed pick-up ring. */
        private static double ringRadius(Step.Intake in) {
            return in.source() == IntakeSource.FLOWER ? AutoPlanning.Diagram.RENDER_INTAKE_RING_FLOWER_IN
                    : in.source() == IntakeSource.GARDEN ? AutoPlanning.Diagram.RENDER_INTAKE_RING_GARDEN_IN
                    : AutoPlanning.Diagram.RENDER_INTAKE_RING_FLOOR_IN;
        }

        private void intake(RouteAnalysis.StepInfo info) {
            Step.Intake in = (Step.Intake) info.step;
            double radius = ringRadius(in);
            FlowerCollectPlan collect = info.collect;
            w.open("g", "class", "intake", "data-step", Integer.toString(info.index + 1), "data-source", in.source().name());
            w.element("title", stepTitle(info) + (collect == null || print ? "" : " - " + info.pickupText()));
            // a FLOWER collect is drawn at the end of its drive in (front at the plate edge)
            // print: no robot here (only at start and park); the ring and the in/out arrow show the pick-up
            Pose2 shown = collect != null ? collect.collected : in.robotPose();
            if (shown != null && !print) {
                footprint(shown, 0.07, true, broken(info));
            }
            if (collect != null && !print) {
                shovel(collect.collected);
            }
            String ringPath = print ? clippedRing(ringCenter(in), radius) : null;
            if (ringPath != null) {
                // print: the part of the ring past a wall is left out (it would cross the tile letters)
                w.empty("path", "class", "intake-ring", "data-cx", n(sx(in.target().x)), "data-cy", n(sy(in.target().y)), "data-r", n(len(radius)),
                        "d", ringPath, "fill", "none", "stroke", in.source() == IntakeSource.FLOWER ? P_FLOWER : P_PICKUP, "stroke-width", "2.2",
                        "stroke-dasharray", in.source() == IntakeSource.FLOWER ? null : "6 4");
            } else {
                // print: a FLOWER collect is a solid ring, a pick-up a dashed one; the ring stays inside the field
                Point2 rc = print ? ringCenter(in) : in.target();
                boolean solid = print && in.source() == IntakeSource.FLOWER;
                String ringInk = !print ? ink : solid ? P_FLOWER : P_PICKUP;
                w.empty("circle", "class", "intake-ring", "cx", n(sx(rc.x)), "cy", n(sy(rc.y)), "r", n(len(radius)), "fill",
                        "none", "stroke", ringInk, "stroke-width", print ? "2.2" : "2.5", "stroke-dasharray", solid ? null : print ? "6 4" : "7 4");
            }
            if (collect != null) {
                straightArrows(info, "collect", collect.spot, collect.collected, collect.clear,
                        "puts the shovel out standing still, drives straight in slowly with the intake on, waits, then backs straight out until the front is "
                                + String.format(Locale.ROOT, "%.0f", collect.clearIn) + " in from the plate");
            }
            if (info.straightPickup != null) {
                straightIn(info, info.straightPickup);
            }
            w.close("g");
        }

        /**
         * A GARDEN or floor pick-up: a solid arrow for the straight drive in (intake on) from the line-up pose to the pick-up pose,
         * and a dotted one for the straight back-out. The robot never slides sideways into the POLLEN.
         */
        private void straightIn(RouteAnalysis.StepInfo info, StraightPickup pickup) {
            // the GARDEN wiggle runs on the same line (back up, in again), so it has no arrow of its own: the title says it
            String wiggle = pickup.wiggles <= 0 ? ""
                    : String.format(Locale.ROOT, " until the wall, at once backs up %.1f in and drives in again until the wall (%d x), no stop", pickup.wiggleBackIn, pickup.wiggles);
            straightArrows(info, "straight-in", pickup.approach.start(), pickup.pickUp, pickup.lineUp,
                    "lines up in front of the POLLEN, drives straight in slowly with the intake on" + wiggle + ", then backs straight out "
                    + String.format(Locale.ROOT, "%.0f", pickup.standoffIn) + " in", "data-standoff", n(pickup.standoffIn),
                    "data-wiggles", Integer.toString(pickup.wiggles));
        }

        /**
         * A straight pick-up (GARDEN, floor or FLOWER collect): a solid arrow for the drive in from {@code a0} to {@code a1} and a dotted
         * one for the back-out to {@code r1}; {@code cls} names the group, {@code title} says what it does, {@code data} adds attributes.
         */
        private void straightArrows(RouteAnalysis.StepInfo info, String cls, Pose2 a0, Pose2 a1, Pose2 r1, String title, String... data) {
            String[] attrs = new String[4 + data.length];
            attrs[0] = "class";
            attrs[1] = cls;
            attrs[2] = "data-step";
            attrs[3] = Integer.toString(info.index + 1);
            System.arraycopy(data, 0, attrs, 4, data.length);
            w.open("g", attrs);
            w.element("title", title);
            if (print) {
                // in and back out on the same line: one short arrow with a head at each end
                Pose2 out = r1;
                double ux = sx(a1.x) - sx(out.x);
                double uy = sy(a1.y) - sy(out.y);
                double norm = Math.hypot(ux, uy);
                if (norm > 1.0) {
                    ux /= norm;
                    uy /= norm;
                    w.empty("line", "class", "straight-in-arrow", "x1", n(sx(out.x) + ux * 6.0), "y1", n(sy(out.y) + uy * 6.0), "x2", n(sx(a1.x) - ux * 6.0),
                            "y2", n(sy(a1.y) - uy * 6.0), "stroke", P_PICKUP, "stroke-width", "2.6", "stroke-linecap", "round");
                    arrowhead(sx(a1.x), sy(a1.y), ux, uy, 8.0, P_PICKUP);
                    arrowhead(sx(out.x), sy(out.y), -ux, -uy, 8.0, P_PICKUP);
                }
                w.close("g");
                return;
            }
            double ux = sx(a1.x) - sx(a0.x);
            double uy = sy(a1.y) - sy(a0.y);
            double norm = Math.hypot(ux, uy);
            if (norm > 1.0) {
                w.empty("line", "class", "straight-in-arrow", "x1", n(sx(a0.x)), "y1", n(sy(a0.y)), "x2", n(sx(a1.x) - ux / norm * 6.0), "y2",
                        n(sy(a1.y) - uy / norm * 6.0), "stroke", ink, "stroke-width", "3", "stroke-linecap", "round");
                arrowhead(sx(a1.x), sy(a1.y), ux / norm, uy / norm, 9.0);
            }
            double rx = sx(r1.x) - sx(a1.x);
            double ry = sy(r1.y) - sy(a1.y);
            double rn = Math.hypot(rx, ry);
            if (rn > 1.0) {
                // drawn beside the drive in, so the two arrows do not hide each other
                double ox = -ry / rn * 5.0;
                double oy = rx / rn * 5.0;
                w.empty("line", "class", "back-out-arrow", "x1", n(sx(a1.x) + ox), "y1", n(sy(a1.y) + oy), "x2", n(sx(r1.x) + ox - rx / rn * 5.0),
                        "y2", n(sy(r1.y) + oy - ry / rn * 5.0), "stroke", ink, "stroke-width", "2", "stroke-dasharray", "2 4", "stroke-linecap", "round");
                arrowhead(sx(r1.x) + ox, sy(r1.y) + oy, rx / rn, ry / rn, 7.0);
            }
            w.close("g");
        }

        private void shoot(RouteAnalysis.StepInfo info) {
            CellSpec cell = f.cell(info.targetSide);
            Pose2 stand = shotStand(info);
            Point2 launch = RouteShotGeometry.launchPoint(stand);
            Point2 aim = shotTip(launch, RouteShotGeometry.aimPoint(cell), info.targetSide);
            w.open("g", "class", "shoot-pose", "data-step", Integer.toString(info.index + 1), "data-nominal",
                    info.shootPoseIsNominal ? "true" : "false");
            w.element("title", stepTitle(info) + (info.shootPoseIsNominal && !print ? " - pose drawn is the nominal standoff pose; the solver picks the real one" : ""));
            if (stand != info.shootPose) {
                // the route's spot is too close to an end of the shot table: the step to the spot the planner picks (on our half)
                shortMove(info.shootPose, stand);
            }
            // print: no robot at a shot spot (only at start and park); the shot line shows it
            if (!print) {
                footprint(stand, 0.10, info.shootPoseIsNominal, broken(info));
            }
            double lx = sx(launch.x);
            double ly = sy(launch.y);
            double ax = sx(aim.x);
            double ay = sy(aim.y);
            double dx = ax - lx;
            double dy = ay - ly;
            double norm = Math.hypot(dx, dy);
            if (norm > 1.0) {
                double ux = dx / norm;
                double uy = dy / norm;
                // print: a shot only for "no tip seen" is light gray with the no-tip dashes, like its drive legs (legend: "Only if no tip")
                boolean gray = print && noTip(info);
                String shotInk = gray ? P_NO_TIP : P_SHOT;
                w.empty("line", "class", gray ? "shot no-tip" : "shot", "x1", n(lx), "y1", n(ly), "x2", n(ax - ux * (print ? 11 : 9)),
                        "y2", n(ay - uy * (print ? 11 : 9)), "stroke", print ? shotInk : ink, "stroke-width", print ? "2.2" : "2.5",
                        "stroke-dasharray", gray ? "7 5" : print ? "6 4" : "8 5", "stroke-linecap", "round");
                if (print) {
                    hollowArrowhead(ax, ay, ux, uy, 11.0, shotInk);
                } else {
                    arrowhead(ax, ay, ux, uy, 10.0);
                }
            }
            w.close("g");
        }

        /**
         * Where the robot really shoots from: the route's spot, or the spot the shooting planner picks when the route's spot is outside
         * its range band ({@link RouteStepList#plannerShotPose}, the same pose object as {@code info.shootPose} when it does not move).
         */
        private Pose2 shotStand(RouteAnalysis.StepInfo info) {
            if (!shotStands.containsKey(info.index)) {
                Pose2 moved = RouteStepList.plannerShotPose(a, info);
                shotStands.put(info.index, moved == null ? info.shootPose : moved);
            }
            return shotStands.get(info.index);
        }

        private final java.util.Map<Integer, Pose2> shotStands = new java.util.HashMap<Integer, Pose2>();

        /** A short dotted move with an arrowhead (as a "short move" step), from one pose to another. */
        private void shortMove(Pose2 from, Pose2 to) {
            double dx = sx(to.x) - sx(from.x);
            double dy = sy(to.y) - sy(from.y);
            double norm = Math.hypot(dx, dy);
            if (norm < 1.0) {
                return;
            }
            String c = print ? P_MUTED : ink;
            w.empty("line", "class", "step-to-shot", "x1", n(sx(from.x)), "y1", n(sy(from.y)), "x2", n(sx(to.x)), "y2", n(sy(to.y)), "stroke", c,
                    "stroke-width", "2", "stroke-dasharray", "2 5", "stroke-linecap", "round", "opacity", "0.85");
            arrowhead(sx(to.x), sy(to.y), dx / norm, dy / norm, 8.0, c);
        }

        /**
         * Print: where the shot arrow ends: where the line from the launch point to the aim point enters the cell as drawn, so the
         * arrowhead stays outside the cell, clear of the cell's words. The aim point itself if the line does not cross the cell edge.
         */
        private Point2 shotTip(Point2 launch, Point2 aim, Side target) {
            if (!print) {
                return aim;
            }
            Rect r = f.cellPlan(alliance, target, target == f.model().initialUpSide(alliance));
            double dx = aim.x - launch.x;
            double dy = aim.y - launch.y;
            double[] p = {-dx, dx, -dy, dy};
            double[] q = {launch.x - r.minX, r.maxX - launch.x, launch.y - r.minY, r.maxY - launch.y};
            double t0 = 0.0;
            double t1 = 1.0;
            for (int i = 0; i < 4; i++) {
                if (Math.abs(p[i]) < 1e-12) {
                    if (q[i] < 0.0) {
                        return aim;        // parallel to this edge and outside it: never enters
                    }
                } else if (p[i] < 0.0) {
                    t0 = Math.max(t0, q[i] / p[i]);
                } else {
                    t1 = Math.min(t1, q[i] / p[i]);
                }
            }
            if (t0 > t1 || t0 <= 1e-6) {
                return aim;                // misses the cell, or starts inside it
            }
            return new Point2(launch.x + dx * t0, launch.y + dy * t0);
        }

        private void park(RouteAnalysis.StepInfo info) {
            finalOutline("park-outline", info, ((Step.Park) info.step).pose());
        }

        /** The robot's last pose when the route ends on a DRIVE, so LEAVE can be judged by eye. */
        private void endOutline(RouteAnalysis.StepInfo info) {
            finalOutline("end-outline", info, info.to);
        }

        /** The final footprint: a bold dashed outline (PARK: inside the LOADING ZONE) with the front and back edges. */
        private void finalOutline(String cls, RouteAnalysis.StepInfo info, Pose2 p) {
            Footprint fp = Footprint.of(p);
            boolean broken = broken(info);
            w.open("g", "class", cls, "data-step", Integer.toString(info.index + 1));
            w.element("title", stepTitle(info));
            if (print) {
                // one dashed outline; on top of the start robot only the outline, so front and back stay clear
                boolean onStart = p.distanceTo(route.startPose()) < 8.0;
                if (!onStart) {
                    printRobot("outline", p, P_END, 0.12, 2.2);     // the end robot: red, like PathPlanner's goal state
                } else {
                    w.empty("polygon", "class", "outline", "points", points(fp), "fill", "none", "stroke", P_END, "stroke-width", "2.2",
                            "stroke-dasharray", "6 4", "stroke-linejoin", "round");
                    startFrontMarks(route.startPose());     // the start robot's front stays readable over the end outline
                }
                w.close("g");
                return;
            }
            w.empty("polygon", "class", broken ? "outline error" : "outline", "points", points(fp), "fill", broken ? WARN_COLOR : ink,
                    "fill-opacity", n(broken ? BROKEN_FILL_OPACITY : 0.12), "stroke", broken ? WARN_COLOR : ink, "stroke-width", broken ? "3.8" : "3",
                    "stroke-dasharray", "9 4", "stroke-linejoin", "round");
            robotParts(p, fp);
            w.close("g");
        }

        /** Where a step's number circle wants to sit: on its leg, or at its pose. */
        private double[] badgeAnchor(RouteAnalysis.StepInfo info) {
            if (info.path != null) {
                Point2 mid = info.path.pointAt(info.path.length() / 2.0);
                return new double[] {sx(mid.x), sy(mid.y)};
            }
            if (info.step.kind() == StepKind.SHOOT) {
                return new double[] {sx(shotStand(info).x), sy(shotStand(info).y)};
            }
            if (info.step.kind() == StepKind.INTAKE && info.collect != null) {
                return new double[] {sx(info.collect.collected.x), sy(info.collect.collected.y)};     // the robot driven in, not backed out
            }
            if (info.straightPickup != null) {
                return new double[] {sx(info.straightPickup.pickUp.x), sy(info.straightPickup.pickUp.y)};    // at the pick-up, not backed out
            }
            return new double[] {sx(info.to.x), sy(info.to.y)};
        }

        /** The first free spot around the wanted one, so badges of steps at the same place fan out. */
        private double[] placeBadge(double[] want) {
            double minGap = badgeR * 2 + 1.5;
            for (int ring = 0; ring < 6; ring++) {
                int slots = ring == 0 ? 1 : 8;
                for (int k = 0; k < slots; k++) {
                    double angle = Math.toRadians(-45.0 + 45.0 * k);
                    double r = ring * (badgeR * 2 + 2);
                    double x = want[0] + r * Math.cos(angle);
                    double y = want[1] + r * Math.sin(angle);
                    boolean free = true;
                    for (double[] b : badges) {
                        if (Math.hypot(b[0] - x, b[1] - y) < minGap) {
                            free = false;
                            break;
                        }
                    }
                    if (free) {
                        return new double[] {x, y};
                    }
                }
            }
            return want;
        }

        /** Finds a free place for a label near an anchor; returns {x, y, 0 start | 1 middle | 2 end}. */
        private double[] placeLabel(String text, double size, double ax, double ay) {
            double wd = textWidth(text, size);
            double ht = size + 2;
            double[][] candidates = {{15, 18, 0}, {15, -9, 0}, {-15, 18, 2}, {-15, -9, 2}, {0, 30, 1}, {0, -20, 1}, {32, 5, 0}, {-32, 5, 2}};
            for (int scale = 1; scale <= 3; scale++) {
                for (double[] c : candidates) {
                    double x = ax + c[0] * scale;
                    double y = ay + c[1] * scale;
                    double left = c[2] == 0 ? x : c[2] == 1 ? x - wd / 2 : x - wd;
                    double[] box = {left, y - ht + 2, left + wd, y + 3};
                    if (box[0] < 3 || box[2] > canvas - 3 || box[1] < 4 || box[3] > legendTop - FOOTER_GAP_PX) {
                        continue;
                    }
                    if (collides(box)) {
                        continue;
                    }
                    labelBoxes.add(box);
                    return new double[] {x, y, c[2]};
                }
            }
            double x = ax + 15;
            double y = ay + 18;
            labelBoxes.add(new double[] {x, y - ht + 2, x + wd, y + 3});
            return new double[] {x, y, 0};
        }

        private boolean collides(double[] box) {
            for (double[] o : labelBoxes) {
                if (box[0] < o[2] && box[2] > o[0] && box[1] < o[3] && box[3] > o[1]) {
                    return true;
                }
            }
            for (double[] b : badges) {
                if (box[0] < b[0] + badgeR && box[2] > b[0] - badgeR && box[1] < b[1] + badgeR
                        && box[3] > b[1] - badgeR) {
                    return true;
                }
            }
            return false;
        }

        private void label(String text, double ax, double ay, boolean small) {
            double size = small ? fontPx - 1.0 : fontPx;
            labelText("step-label", text, placeLabel(text, size, ax, ay), size);
        }

        /** Bold ink text with a white halo at {@code at} = {x, y, anchor} from {@link #placeLabel}. */
        private void labelText(String cls, String text, double[] at, double size) {
            String anchor = at[2] == 0 ? "start" : at[2] == 1 ? "middle" : "end";
            w.element("text", text, "class", cls, "x", n(at[0]), "y", n(at[1]), "font-size", n(size), "font-weight", "bold", "fill", ink,
                    "text-anchor", anchor, "stroke", "#ffffff", "stroke-width", "3", "stroke-linejoin", "round", "paint-order", "stroke");
        }

        private void badgesAndLabels() {
            // reserve every badge first, so labels can avoid all of them
            List<double[]> placed = new ArrayList<double[]>();
            for (RouteAnalysis.StepInfo info : drawn) {
                double[] p = placeBadge(badgeAnchor(info));
                badges.add(p);
                placed.add(p);
            }
            w.open("g", "id", "badges");
            for (RouteAnalysis.StepInfo info : drawn) {
                double[] p = placed.get(info.index);
                w.open("g", "class", "badge", "data-step", Integer.toString(info.index + 1), "data-kind", info.step.kind().name());
                w.element("title", stepTitle(info));
                w.empty("circle", "cx", n(p[0]), "cy", n(p[1]), "r", n(badgeR), "fill", HIGHLIGHT, "stroke", ink, "stroke-width", "2.5");
                w.element("text", Integer.toString(info.index + 1), "x", n(p[0]), "y", n(p[1] + 3.8), "font-size", "11", "font-weight", "bold",
                        "text-anchor", "middle", "fill", AutoPlanning.Diagram.RENDER_TEXT_COLOR);
                w.close("g");
            }
            w.close("g");
            w.open("g", "id", "step-labels");
            for (RouteAnalysis.StepInfo info : drawn) {
                stepLabel(info, placed.get(info.index));
            }
            w.close("g");
            w.open("g", "id", "issue-marks");
            for (RouteAnalysis.StepInfo info : drawn) {
                issueMark(info, placed.get(info.index));
            }
            w.close("g");
        }

        private void stepLabel(RouteAnalysis.StepInfo info, double[] p) {
            Step step = info.step;
            switch (step.kind()) {
                case START:
                    label("START " + route.startTile(), p[0], p[1], false);
                    break;
                case DRIVE: {
                    String name = ((Step.Drive) step).label();
                    if (((Step.Drive) step).allowsUnderHive()) {
                        name = name.isEmpty() ? "UNDER HIVE" : name + " (under HIVE)";
                    }
                    if (!name.isEmpty()) {
                        label(name, p[0], p[1], true);
                    }
                    if (info.index == route.size() - 1) {
                        label("END", sx(info.to.x), sy(info.to.y), false);
                    }
                    break;
                }
                case INTAKE: {
                    Step.Intake in = (Step.Intake) step;
                    String what = in.source() == IntakeSource.FLOWER ? "COLLECT FLOWER x" + in.expectedCount() : "INTAKE " + in.source() + " +" + in.expectedCount();
                    label(what, sx(in.target().x), sy(in.target().y), false);
                    break;
                }
                case SHOOT: {
                    Step.Shoot sh = (Step.Shoot) step;
                    String text = "SHOOT " + sh.count() + (sharesPose(info) ? " (step " + (info.index + 1) + ")" : "");
                    Point2 launch = RouteShotGeometry.launchPoint(info.shootPose);
                    Point2 aim = RouteShotGeometry.aimPoint(f.cell(info.targetSide));
                    label(text, (sx(launch.x) + sx(aim.x)) / 2.0, (sy(launch.y) + sy(aim.y)) / 2.0, false);
                    if (info.shootPoseIsNominal && labelledNominal.add(n(info.shootPose.x) + "," + n(info.shootPose.y))) {
                        label("pose chosen by the solver", sx(info.shootPose.x), sy(info.shootPose.y), true);
                    }
                    if (info.tipped) {
                        label("HIVE TIP +" + GameRules.TIP_POINTS, sx(aim.x), sy(aim.y), false);
                    }
                    break;
                }
                case WAIT:
                case WAIT_FOR_TIP: {
                    String text = step.kind() == StepKind.WAIT_FOR_TIP
                            ? "WAIT FOR TIP (give up at " + n(((Step.WaitForTip) step).giveUpSec()) + " s)"
                            : ((Step.Wait) step).isUntil() ? "WAIT until " + n(((Step.Wait) step).untilSec()) + " s"
                            : "WAIT " + n(((Step.Wait) step).seconds()) + " s";
                    double[] pos = placeLabel(text, fontPx, p[0], p[1]);
                    double cx = pos[2] == 2 ? pos[0] - textWidth(text, fontPx) - 9 : pos[2] == 1 ? pos[0] - textWidth(text, fontPx) / 2 - 9 : pos[0] - 9;
                    double cy = pos[1] - 4;
                    w.open("g", "class", "clock");
                    w.empty("circle", "cx", n(cx), "cy", n(cy), "r", "5.5", "fill", "#ffffff", "stroke", ink, "stroke-width", "1.6");
                    w.empty("polyline", "points", n(cx) + "," + n(cy - 3.5) + " " + n(cx) + "," + n(cy) + " " + n(cx + 2.8) + "," + n(cy + 1.6),
                            "fill", "none", "stroke", ink, "stroke-width", "1.4", "stroke-linecap", "round");
                    w.close("g");
                    labelText("step-label", text, pos, fontPx);
                    break;
                }
                case PARK:
                    label("PARK", p[0], p[1], false);
                    break;
                default:
                    break;
            }
        }

        /** True if another SHOOT stands at the same pose and fires at the same cell, so the two arrows coincide. */
        private boolean sharesPose(RouteAnalysis.StepInfo info) {
            for (RouteAnalysis.StepInfo other : drawn) {
                if (other.index != info.index && other.step.kind() == StepKind.SHOOT && other.targetSide == info.targetSide
                        && other.shootPose.distanceTo(info.shootPose) < SAME_POSE_IN) {
                    return true;
                }
            }
            return false;
        }

        private void issueMark(RouteAnalysis.StepInfo info, double[] p) {
            Issue.Severity worst = null;
            for (Issue i : issues) {
                if (i.stepIndex == info.index) {
                    if (i.severity == Issue.Severity.ERROR) {
                        worst = Issue.Severity.ERROR;
                        break;
                    }
                    worst = Issue.Severity.WARN;
                }
            }
            if (worst == null) {
                return;
            }
            double cx = p[0] + 12;
            double cy = p[1] - 12;
            boolean error = worst == Issue.Severity.ERROR;
            w.open("g", "class", "issue-mark", "data-step", Integer.toString(info.index + 1), "data-severity", worst.name());
            w.empty("polygon", "points", n(cx) + "," + n(cy - 8) + " " + n(cx + 8) + "," + n(cy + 6) + " " + n(cx - 8) + "," + n(cy + 6), "fill",
                    error ? ERROR_COLOR : WARN_COLOR, "stroke", "#ffffff", "stroke-width", "1");
            w.element("text", "!", "x", n(cx), "y", n(cy + 4.6), "font-size", "10", "font-weight", "bold", "text-anchor", "middle", "fill",
                    error ? "#ffffff" : "#222222");
            w.close("g");
        }

        private void legend() {
            w.open("g", "id", "legend");
            double y1 = legendTop;
            double y2 = legendTop + LEGEND_ROW_SPACING_PX;
            double x = 24;
            x = legendItem(x, y1, "drive", "DRIVE leg");
            x = legendItem(x, y1, "approach", "move to a pose");
            x = legendItem(x, y1, "badge", "step number");
            x = legendItem(x, y1, "robot", "robot, dot = center of rotation");
            x = legendItem(x, y1, "front", "FRONT = intake");
            x = legendItem(x, y1, "back", "BACK = shooter");
            x = 24;
            x = legendItem(x, y2, "intake", "INTAKE");
            x = legendItem(x, y2, "shoot", "SHOOT: launch to aim point");
            x = legendItem(x, y2, "wait", "WAIT");
            x = legendItem(x, y2, "park", "PARK");
            x = legendItem(x, y2, "up", "UP cell");
            x = legendItem(x, y2, "down", "DOWN cell");
            legendItem(x, y2, "issue", "finding (amber robot = ERROR)");
            w.close("g");
        }

        /** A print legend item in neutral ink: one legend serves the RED and the BLUE picture. */
        private void legendInk(double x, double y, String icon, String text) {
            String keep = ink;
            ink = LEGEND_INK;
            legendItem(x, y, icon, text);
            ink = keep;
        }

        private double legendItem(double x, double y, String icon, String text) {
            String col = print ? CHROME_TEXT : AutoPlanning.Diagram.RENDER_TEXT_COLOR;
            w.open("g", "class", "legend-item", "data-icon", icon);
            if (print && printIcon(x, y, icon)) {
                double tx = x + iconWidth(icon);
                w.element("text", text, "x", n(tx), "y", n(y + 5), "font-family", FONT, "font-size", n(PRINT_LEGEND_PX), "fill", col);
                textBoxes.add(new double[] {tx, y + 5 - TextMetrics.ascent(PRINT_LEGEND_PX), tx + TextMetrics.width(text, PRINT_LEGEND_PX, false),
                        y + 5 + TextMetrics.descent(PRINT_LEGEND_PX)});
                w.close("g");
                return tx + TextMetrics.width(text, PRINT_LEGEND_PX, false) + 16;
            }
            switch (icon) {
                case "drive":
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 16), "y2", n(y), "stroke", ink, "stroke-width", "3", "stroke-linecap", "round");
                    arrowhead(x + 24, y, 1, 0, 9);
                    break;
                case "speed":
                    // the speed colors from slow to full, inside the ink edge of a drive line
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 24), "y2", n(y), "stroke", ink, "stroke-width", "5.4", "stroke-linecap", "round");
                    for (int i = 0; i < 4; i++) {
                        w.empty("line", "x1", n(x + i * 6), "y1", n(y), "x2", n(x + i * 6 + 6), "y2", n(y), "stroke", speedColor(i / 3.0), "stroke-width",
                                "2.6");
                    }
                    break;
                case "gentle":
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 24), "y2", n(y), "stroke", speedColor(0.5), "stroke-width", "3.2",
                            "stroke-dasharray", "5 3");
                    break;
                case "notip":
                    // a leg only for "no tip seen": light gray dashes
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 16), "y2", n(y), "stroke", P_NO_TIP, "stroke-width", "2.6",
                            "stroke-dasharray", "7 5", "stroke-linecap", "round");
                    arrowhead(x + 24, y, 1, 0, 9, P_NO_TIP);
                    break;
                case "handle":
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 20), "y2", n(y), "stroke", HANDLE_INK, "stroke-width", "1", "stroke-dasharray", "3 3");
                    w.empty("rect", "x", n(x + 18), "y", n(y - 3), "width", "6", "height", "6", "fill", "#ffffff", "stroke", HANDLE_INK, "stroke-width", "1.2");
                    break;
                case "heading":
                    // a see-through robot: corners and a dashed front edge (facing up)
                    for (double[] c : new double[][] {{x + 3, y - 10, 1, 1}, {x + 21, y - 10, -1, 1}, {x + 3, y + 10, 1, -1}, {x + 21, y + 10, -1, -1}}) {
                        w.empty("polyline", "points", n(c[0] + 6 * c[2]) + "," + n(c[1]) + " " + n(c[0]) + "," + n(c[1]) + " " + n(c[0]) + "," + n(c[1] + 6 * c[3]),
                                "fill", "none", "stroke", P_TURN, "stroke-width", "2", "stroke-linecap", "round");
                    }
                    w.empty("line", "x1", n(x + 3), "y1", n(y - 10), "x2", n(x + 21), "y2", n(y - 10), "stroke", P_TURN, "stroke-width", "3",
                            "stroke-dasharray", "4 3");
                    break;
                case "approach":
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 16), "y2", n(y), "stroke", ink, "stroke-width", "2", "stroke-dasharray", "2 5",
                            "stroke-linecap", "round");
                    arrowhead(x + 24, y, 1, 0, 8);
                    break;
                case "badge":
                    if (print) {
                        w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "11", "fill", "#ffffff", "stroke", ink, "stroke-width", "2.2");
                        w.element("text", "1", "x", n(x + 12), "y", n(y + 5.3), "font-family", FONT, "font-size", "15", "font-weight", "bold",
                                "text-anchor", "middle", "fill", col);
                        break;
                    }
                    w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "7", "fill", "#ffffff", "stroke", ink, "stroke-width", "2");
                    w.element("text", "1", "x", n(x + 12), "y", n(y + 3.5), "font-size", "10", "font-weight", "bold", "text-anchor", "middle", "fill", col);
                    break;
                case "robot":
                    if (print) {
                        // the start robot facing up, as on the field: body, front edge with the wedges on top, dashed back edge, chevron
                        w.empty("rect", "x", n(x + 2), "y", n(y - 11), "width", "20", "height", "22", "fill", ink, "fill-opacity", "0.14", "stroke", ink,
                                "stroke-width", "1.4");
                        w.empty("rect", "x", n(x + 4), "y", n(y - 7), "width", "16", "height", "16", "fill", ink, "fill-opacity", CHASSIS_OPACITY);
                        w.empty("line", "x1", n(x + 2), "y1", n(y - 11), "x2", n(x + 22), "y2", n(y - 11), "stroke", AutoPlanning.Diagram.RENDER_FRONT_COLOR,
                                "stroke-width", "3.5");
                        w.empty("line", "x1", n(x + 2), "y1", n(y + 11), "x2", n(x + 22), "y2", n(y + 11), "stroke", AutoPlanning.Diagram.RENDER_BACK_COLOR,
                                "stroke-width", "3.5", "stroke-dasharray", "4 3");
                        w.empty("polygon", "points", n(x + 2) + "," + n(y - 7) + " " + n(x + 2) + "," + n(y - 11) + " " + n(x + 7) + "," + n(y - 7), "fill", WEDGE_FILL);
                        w.empty("polygon", "points", n(x + 22) + "," + n(y - 7) + " " + n(x + 22) + "," + n(y - 11) + " " + n(x + 17) + "," + n(y - 7), "fill", WEDGE_FILL);
                        w.empty("polyline", "points", n(x + 7) + "," + n(y + 4) + " " + n(x + 12) + "," + n(y - 2) + " " + n(x + 17) + "," + n(y + 4),
                                "fill", "none", "stroke", ink, "stroke-width", "2.2", "stroke-linecap", "round", "stroke-linejoin", "round");
                        break;
                    }
                    w.empty("rect", "x", n(x), "y", n(y - 6), "width", "24", "height", "12", "fill", ink, "fill-opacity", "0.14", "stroke", ink, "stroke-width", "1.4");
                    w.empty("rect", "x", n(x), "y", n(y - 6), "width", "19", "height", "12", "fill", ink, "fill-opacity", CHASSIS_OPACITY);
                    // the two corner wedges (robot facing right): frame front at x + 19, tips at x + 24
                    w.empty("polygon", "points", n(x + 19) + "," + n(y - 6) + " " + n(x + 24) + "," + n(y - 6) + " " + n(x + 19) + "," + n(y - 2), "fill", WEDGE_FILL);
                    w.empty("polygon", "points", n(x + 19) + "," + n(y + 6) + " " + n(x + 24) + "," + n(y + 6) + " " + n(x + 19) + "," + n(y + 2), "fill", WEDGE_FILL);
                    // ringed dot = center of rotation, a little nearer the back than the middle
                    w.empty("circle", "cx", n(x + 11), "cy", n(y), "r", "2.2", "fill", "#ffffff", "stroke", ink, "stroke-width", "1.2");
                    break;
                case "front":
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 24), "y2", n(y), "stroke", AutoPlanning.Diagram.RENDER_FRONT_COLOR, "stroke-width", "4.5");
                    break;
                case "back":
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 24), "y2", n(y), "stroke", AutoPlanning.Diagram.RENDER_BACK_COLOR, "stroke-width",
                            print ? n(4.5 * BACK_EDGE_PRINT_WIDTH) : "4.5", "stroke-dasharray", print ? BACK_EDGE_PRINT_DASH : null);
                    break;
                case "intake":
                    w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "6.5", "fill", "none", "stroke", ink, "stroke-width", "2", "stroke-dasharray", "5 3");
                    break;
                case "shoot":
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 14), "y2", n(y), "stroke", ink, "stroke-width", "2.5", "stroke-dasharray", "6 4");
                    if (print) {
                        hollowArrowhead(x + 25, y, 1, 0, 11);     // a shot has an open head: it differs from a move in black and white
                    } else {
                        arrowhead(x + 24, y, 1, 0, 9);
                    }
                    break;
                case "wait":
                    w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "6", "fill", "#ffffff", "stroke", ink, "stroke-width", "1.6");
                    w.empty("polyline", "points", n(x + 12) + "," + n(y - 4) + " " + n(x + 12) + "," + n(y) + " " + n(x + 15) + "," + n(y + 2), "fill", "none",
                            "stroke", ink, "stroke-width", "1.4", "stroke-linecap", "round");
                    break;
                case "park":
                    w.empty("rect", "x", n(x), "y", n(y - 6), "width", "24", "height", "12", "fill", ink, "fill-opacity", "0.12", "stroke", ink, "stroke-width", "2.4",
                            "stroke-dasharray", "6 3");
                    break;
                case "up":
                    w.empty("rect", "x", n(x), "y", n(y - 6), "width", "24", "height", "12", "fill", ink, "fill-opacity", "0.28", "stroke", ink, "stroke-width", "1.8");
                    break;
                case "down":
                    w.empty("rect", "x", n(x), "y", n(y - 6), "width", "24", "height", "12", "fill", "#ffffff", "fill-opacity", "0.35", "stroke", ink,
                            "stroke-width", "1.4", "stroke-dasharray", "5 3");
                    break;
                case "issue":
                    w.empty("polygon", "points", n(x + 12) + "," + n(y - 8) + " " + n(x + 20) + "," + n(y + 6) + " " + n(x + 4) + "," + n(y + 6), "fill", WARN_COLOR);
                    w.element("text", "!", "x", n(x + 12), "y", n(y + 4.6), "font-size", "10", "font-weight", "bold", "text-anchor", "middle", "fill", "#222222");
                    break;
                case "flower":
                    // print: a solid ring (a pick-up ring is dashed)
                    w.empty("circle", "cx", n(x + 9), "cy", n(y), "r", "7", "fill", "none", "stroke", ink, "stroke-width", "2", "stroke-dasharray",
                            print ? null : "5 3");
                    w.empty("line", "x1", n(x + 15), "y1", n(y), "x2", n(x + 21), "y2", n(y), "stroke", ink, "stroke-width", "2.4");
                    arrowhead(x + 27, y, 1, 0, 7);
                    break;
                case "end":
                    w.empty("rect", "x", n(x), "y", n(y - 6), "width", "24", "height", "12", "fill", ink, "fill-opacity", "0.12", "stroke", ink, "stroke-width", "2.4",
                            "stroke-dasharray", "9 4");
                    break;
                default:
                    break;
            }
            if (print) {
                // the badge icon has a bigger number in print
                double tx = x + iconWidth(icon);
                w.element("text", text, "x", n(tx), "y", n(y + 5), "font-family", FONT, "font-size", n(PRINT_LEGEND_PX), "fill", col);
                textBoxes.add(new double[] {tx, y + 5 - TextMetrics.ascent(PRINT_LEGEND_PX), tx + TextMetrics.width(text, PRINT_LEGEND_PX, false),
                        y + 5 + TextMetrics.descent(PRINT_LEGEND_PX)});
                w.close("g");
                return tx + TextMetrics.width(text, PRINT_LEGEND_PX, false) + 16;
            }
            w.element("text", text, "x", n(x + 31), "y", n(y + 4), "font-size", "10.5", "fill", col);
            w.close("g");
            return x + 31 + textWidth(text, 10.5) + 18;
        }

        /** Print: a robot icon facing up: outline, thick front edge, front ring. */
        private void iconRobot(double x, double y, String color, double fill, boolean dashed) {
            w.empty("rect", "x", n(x + 3), "y", n(y - 10), "width", "18", "height", "20", "rx", "1", "fill", color, "fill-opacity", n(fill), "stroke",
                    color, "stroke-width", "1.6", "stroke-dasharray", dashed ? "4 3" : null);
            w.empty("line", "x1", n(x + 3), "y1", n(y - 10), "x2", n(x + 21), "y2", n(y - 10), "stroke", color, "stroke-width", "3.2", "stroke-linecap",
                    "round");
            w.empty("circle", "cx", n(x + 12), "cy", n(y - 10), "r", "2.4", "fill", "#ffffff", "stroke", color, "stroke-width", "1.2");
        }

        /** Print: draws the clean legend icon; false if the icon has no print look (the debug one is used). */
        private boolean printIcon(double x, double y, String icon) {
            switch (icon) {
                case "badge":
                    w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "10", "fill", P_DRIVE);
                    w.element("text", "1", "x", n(x + 12), "y", n(y + 4.8), "font-family", FONT, "font-size", "13", "font-weight", "bold",
                            "text-anchor", "middle", "fill", "#ffffff");
                    return true;
                case "robot":
                    iconRobot(x, y, P_START, START_FILL_PRINT, false);
                    return true;
                case "park":
                case "end":
                    iconRobot(x, y, P_END, 0.12, false);
                    return true;
                case "front":
                    w.empty("line", "x1", n(x + 2), "y1", n(y), "x2", n(x + 22), "y2", n(y), "stroke", P_DRIVE, "stroke-width", "3.2", "stroke-linecap",
                            "round");
                    w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "2.4", "fill", "#ffffff", "stroke", P_DRIVE, "stroke-width", "1.2");
                    return true;
                case "drive":
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 18), "y2", n(y), "stroke", "#ffffff", "stroke-width", "6.4", "stroke-linecap", "round");
                    for (int i = 0; i < 3; i++) {
                        w.empty("line", "x1", n(x + i * 6), "y1", n(y), "x2", n(x + i * 6 + 6), "y2", n(y), "stroke", speedColor(i / 2.0), "stroke-width",
                                "3.2");
                    }
                    arrowhead(x + 26, y, 1, 0, 8, P_DRIVE);
                    return true;
                case "approach":
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 16), "y2", n(y), "stroke", P_MUTED, "stroke-width", "2", "stroke-dasharray", "2 5",
                            "stroke-linecap", "round");
                    arrowhead(x + 24, y, 1, 0, 8, P_MUTED);
                    return true;
                case "shoot":
                    w.empty("line", "x1", n(x), "y1", n(y), "x2", n(x + 14), "y2", n(y), "stroke", P_SHOT, "stroke-width", "2.2", "stroke-dasharray", "6 4");
                    hollowArrowhead(x + 25, y, 1, 0, 10, P_SHOT);
                    return true;
                case "intake":
                    w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "7", "fill", "none", "stroke", P_PICKUP, "stroke-width", "2", "stroke-dasharray", "4 3");
                    return true;
                case "flower":
                    w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "7", "fill", "none", "stroke", P_FLOWER, "stroke-width", "2");
                    w.empty("circle", "cx", n(x + 12), "cy", n(y), "r", "2.4", "fill", POLLEN_FILL, "stroke", POLLEN_STROKE, "stroke-width", "0.8");
                    return true;
                case "up":
                    w.empty("rect", "x", n(x), "y", n(y - 7), "width", "24", "height", "14", "rx", "2", "fill", P_DRIVE, "fill-opacity", "0.22", "stroke",
                            P_DRIVE, "stroke-width", "1.5");
                    return true;
                case "down":
                    w.empty("rect", "x", n(x), "y", n(y - 7), "width", "24", "height", "14", "rx", "2", "fill", "#ffffff", "stroke", P_DRIVE,
                            "stroke-width", "1.2", "stroke-dasharray", "4 3");
                    return true;
                default:
                    return false;
            }
        }

        private void footer() {
            w.open("g", "id", "footer");
            double y = legendTop + LEGEND_ROW_SPACING_PX + FOOTER_GAP_PX;
            String line1 = "Estimated time " + sec(a.totalSeconds()) + " of the " + sec(GameRules.AUTO_DURATION_SEC)
                    + " AUTO (placeholder timing)   |   Our AUTO points: " + a.points() + "  (LEAVE " + a.leavePoints() + ", PARK "
                    + a.parkPoints() + ", HIVE TIP " + a.tipPoints() + ")";
            w.element("text", line1, "id", "footer-metrics", "x", "24", "y", n(y), "font-size", n(fitFontPx(line1, 12.0)),
                    "font-weight", "bold", "fill", AutoPlanning.Diagram.RENDER_TEXT_COLOR);
            int errors = countOf(Issue.Severity.ERROR);
            int warns = countOf(Issue.Severity.WARN);
            String line2 = "POLLEN: hold " + GameRules.PRELOAD_POLLEN + " at start, +" + a.pollenGained() + " taken, -"
                    + a.pollenShot() + " fired, " + a.pollenEnd() + " at the end (balance " + signed(a.pollenBalance()) + ")   |   Validator: "
                    + (errors + warns == 0 ? "no findings" : errors + " ERROR, " + warns + " WARN")
                    // the partner's assumed tip is shown, but never part of our points
                    + (a.partnerTips() > 0 ? "   |   Partner tip +" + a.partnerTipPoints() + " (not ours)" : "");
            w.element("text", line2, "id", "footer-pollen", "x", "24", "y", n(y + 16), "font-size", n(fitFontPx(line2, 12.0)), "fill",
                    errors > 0 ? ERROR_COLOR : AutoPlanning.Diagram.RENDER_TEXT_COLOR);
            int cap = AutoPlanning.Diagram.RENDER_MAX_ISSUE_LINES;
            int shown = Math.min(issues.size(), issues.size() > cap ? cap - 1 : cap);
            for (int i = 0; i < shown; i++) {
                Issue is = issues.get(i);
                boolean namesStep = is.message.startsWith("step " + is.stepNumber() + " ");
                String where = is.stepIndex < 0 ? "route: " : namesStep ? "" : "step " + is.stepNumber() + ": ";
                String text = (is.isError() ? "ERROR " : "WARN ") + where + is.message;
                if (text.length() > ISSUE_LINE_MAX_CHARS) {
                    text = text.substring(0, ISSUE_LINE_MAX_CHARS - 3) + "...";
                }
                w.open("g", "class", "issue-line", "data-severity", is.severity.name());
                w.element("title", is.toString());
                w.element("text", text, "x", "24", "y", n(y + 29 + ISSUE_LINE_SPACING_PX * i), "font-size", "10", "fill", is.isError() ? ERROR_COLOR : "#7a5a00");
                w.close("g");
            }
            if (issues.size() > shown) {
                w.element("text", "+ " + (issues.size() - shown) + " more findings (see the gallery page)", "x", "24", "y",
                        n(y + 29 + ISSUE_LINE_SPACING_PX * shown), "font-size", "10", "fill", MUTED_TEXT);
            }
            w.close("g");
        }

        private static String sec(double v) {
            return String.format(Locale.ROOT, "%.1f s", v);
        }

        private static String signed(int v) {
            return v > 0 ? "+" + v : Integer.toString(v);
        }
    }
}
