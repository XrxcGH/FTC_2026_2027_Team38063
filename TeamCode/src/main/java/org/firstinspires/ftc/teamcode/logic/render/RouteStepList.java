package org.firstinspires.ftc.teamcode.logic.render;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.regex.Matcher;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.routes.StartPlacement;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/**
 * A route in plain words for printed pages: title, one summary line and a numbered step list with times.
 * Step N here is badge N on the diagram. Only step 1 (where to start) differs between RED and BLUE.
 * Used by the print diagrams (docs/autos) and the drive team booklet.
 */
public final class RouteStepList {
    /** One numbered step. */
    public static final class Line {
        /** The number on the diagram (1 = the start). */
        public final int number;
        public final StepKind kind;
        /** What the robot does, in plain words, without the time. */
        public final String text;
        /** Route clock (s) when the step starts and ends. */
        public final double startSec;
        public final double endSec;

        Line(int number, StepKind kind, String text, double startSec, double endSec) {
            this.number = number;
            this.kind = kind;
            this.text = text;
            this.startSec = startSec;
            this.endSec = endSec;
        }

        /** "0-6 s", or "at 9.9 s" for a step that takes no time; a wait for a tip says its times are the plan ("planned 3.4-12.5 s"). */
        public String timeText() {
            String t = endSec - startSec < 0.05 ? "at " + sec(startSec) + " s" : sec(startSec) + "-" + sec(endSec) + " s";
            return kind == StepKind.WAIT_FOR_TIP ? "planned " + t : t;
        }

        /** The text and the time: "Shoot 4 POLLEN into the UP cell (0-6 s)". */
        public String fullText() {
            return text + " (" + timeText() + ")";
        }
    }

    private final AutoRoute route;
    private final RouteAnalysis analysis;
    private final int menuNumber;
    private final List<Line> lines;
    private final String startRed;
    private final String startBlue;
    /** True for the one list a page shows beside both pictures (RED words, with the BLUE tile where it differs). */
    private final boolean both;
    /** The same route parking at the other end of the zone (its tip times differ a little), or null; built on first use. */
    private RouteAnalysis otherSide;
    private boolean otherSideBuilt;

    private RouteStepList(AutoRoute route, RouteAnalysis analysis, int menuNumber, boolean both) {
        this.route = route;
        this.analysis = analysis;
        this.menuNumber = menuNumber;
        this.both = both;
        this.startRed = startText(route.forAlliance(Alliance.RED));
        this.startBlue = startText(route.forAlliance(Alliance.BLUE));
        List<Line> out = new ArrayList<Line>();
        for (RouteAnalysis.StepInfo info : analysis.steps()) {
            // step 1 is short (tile and the main wall): every placing detail is on the place line ({@link #placeText})
            String text = info.step.kind() == StepKind.START ? shortStart() : words(info);
            out.add(new Line(info.index + 1, info.step.kind(), text, info.startSec, info.endSec()));
        }
        this.lines = Collections.unmodifiableList(out);
    }

    /** The steps of {@code route} for {@code alliance}, with the default timing. */
    public static RouteStepList of(AutoRoute route, Alliance alliance) {
        return of(route, alliance, new TimingModel());
    }

    /** The steps of {@code route} for {@code alliance} with {@code timing}. */
    public static RouteStepList of(AutoRoute route, Alliance alliance, TimingModel timing) {
        AutoRoute own = route.forAlliance(alliance);
        return new RouteStepList(own, RouteAnalysis.of(own, new FieldModel(), timing), RouteCatalog.menuNumber(route.id()), false);
    }

    /** One list for a page that shows RED and BLUE side by side: step 1 names both starts. */
    public static RouteStepList forBoth(AutoRoute route, TimingModel timing) {
        AutoRoute red = route.forAlliance(Alliance.RED);
        return new RouteStepList(red, RouteAnalysis.of(red, new FieldModel(), timing), RouteCatalog.menuNumber(route.id()), true);
    }

    /** As {@link #of(AutoRoute, Alliance, TimingModel)} from an analysis the caller already has (its route's alliance). */
    static RouteStepList of(RouteAnalysis analysis, int menuNumber) {
        return new RouteStepList(analysis.route(), analysis, menuNumber, false);
    }

    /** The Driver Station menu number (0 = not in the catalog). */
    public int menuNumber() {
        return menuNumber;
    }

    /** The short menu name, e.g. "BEHIND CELL: SHOOT, FLOWER, SHOOT, PARK". */
    public String menuName() {
        return RouteMenuNames.of(route);
    }

    /** "Route 2 - BEHIND CELL: SHOOT, FLOWER, SHOOT, PARK" (the menu name alone if the route has no number), as printed ({@link #printName}). */
    public String title() {
        return menuNumber <= 0 ? printName(menuName()) : "Route " + menuNumber + " - " + printName(menuName());
    }

    /** A menu name as printed on paper: "M^2" (how the Driver Station writes it) becomes "M\u00b2". */
    public static String printName(String menuName) {
        return menuName.replace("M^2", "M\u00b2");
    }

    /** The start tile of the route for an alliance, e.g. "C1". */
    public String startTile(Alliance alliance) {
        AutoRoute r = route.forAlliance(alliance);
        return TileGrid.nameAt(r.startPose().x, r.startPose().y);
    }

    /** How the route ends: "PARK", "LEAVE" or "Stays at start (no LEAVE)". */
    public String ending() {
        if (analysis.park()) {
            return "PARK";
        }
        return analysis.leave() ? "LEAVE" : "Stays at start (no LEAVE)";
    }

    /** The planned time (s) of the whole route. */
    public double seconds() {
        return analysis.totalSeconds();
    }

    /** "about 14 s of 30 s" (rounded the same way as the Auto Route Picker's INIT line, {@link #aboutSeconds}). */
    public String timeText() {
        return "about " + aboutSeconds(analysis.totalSeconds()) + " s of " + Math.round(GameRules.AUTO_DURATION_SEC) + " s";
    }

    /** A route time rounded to whole seconds for "about N s": the one rule for paper and the Driver Station (19.4 -> 19, 19.5 -> 20). */
    public static long aboutSeconds(double seconds) {
        return Math.round(seconds);
    }

    /** Our robot's AUTO points (a partner's tip is never counted). */
    public int points() {
        return analysis.points();
    }

    /**
     * What the points count, e.g. "28 AUTO points (tip, LEAVE and PARK only)": the HIVE tip our volley makes, LEAVE and PARK. POLLEN
     * in the HIVE and a partner's tip are not counted.
     */
    public String pointsText() {
        List<String> parts = new ArrayList<String>();
        if (analysis.tipPoints() > 0) {
            parts.add("tip");
        }
        if (analysis.leavePoints() > 0) {
            parts.add("LEAVE");
        }
        if (analysis.parkPoints() > 0) {
            parts.add("PARK");
        }
        String what = parts.isEmpty() ? "" : parts.size() == 1 ? " for " + parts.get(0)
                : parts.size() == 2 ? " for " + parts.get(0) + " and " + parts.get(1)
                : " for " + parts.get(0) + ", " + parts.get(1) + " and " + parts.get(2);
        // POLLEN in the HIVE score too, but how many land is not known: they are named, not counted
        String pollen = !shoots() ? "" : analysis.partnerTipAssumed() ? ", plus POLLEN scored after the partner's tip" : ", plus POLLEN scored";
        return points() + " AUTO points" + what + pollen;
    }

    /** True if the route shoots POLLEN. */
    private boolean shoots() {
        for (RouteAnalysis.StepInfo info : analysis.steps()) {
            if (info.step.kind() == StepKind.SHOOT) {
                return true;
            }
        }
        return false;
    }

    /** "Start tile C1  |  Ends: PARK  |  about 10 s of 30 s  |  28 AUTO points (...)" for one alliance (null = both tiles). */
    public String summary(Alliance alliance) {
        String tile = alliance == null ? "Start tile RED " + startTile(Alliance.RED) + ", BLUE " + startTile(Alliance.BLUE)
                : "Start tile " + startTile(alliance);
        return tile + "  |  Ends: " + ending() + "  |  " + timeText() + "  |  " + pointsText();
    }

    /** The numbered steps; step 1 is the start. */
    public List<Line> lines() {
        return lines;
    }

    /** Where to put the robot for an alliance, e.g. "Start in tile C1, front on audience wall, centered on C1". */
    public String startLine(Alliance alliance) {
        return alliance == Alliance.RED ? startRed : startBlue;
    }

    /**
     * Step 1 in a few words: "Start C1 (BLUE D6), front on wall" on the list for both pictures, "Start C1, front on wall" on one
     * alliance's list. The M^2 start says where its right edge is (on the center line).
     */
    private String shortStart() {
        AutoRoute red = route.forAlliance(Alliance.RED);
        String tile = startTile(both ? Alliance.RED : route.alliance());
        String head = "Start " + tile + (both ? " (BLUE " + startTile(Alliance.BLUE) + ")" : "");
        if (route.id().equals(PartnerTeamRoutes.M2)) {
            return head + ", " + m2EdgeWords(red);
        }
        String where = StartPlacement.shortText(red).toLowerCase(Locale.ROOT);
        if (where.startsWith("in the ")) {
            head = "Start in corner " + tile + (both ? " (BLUE " + startTile(Alliance.BLUE) + ")" : "");
        }
        String main = where.contains("front on") ? "front on wall" : where.contains("back on") ? "back on wall"
                : where.contains("side on") ? "side on wall" : "";
        return main.isEmpty() ? head : head + ", " + main;
    }

    /** The M^2 start: "right edge on center line", or "right edge 1.4 in. from center line" (RED frame: the edge nearer x = 72). */
    private static String m2EdgeWords(AutoRoute red) {
        double gap = org.firstinspires.ftc.teamcode.config.FieldGeometry.CENTER_IN
                - org.firstinspires.ftc.teamcode.logic.geometry.Footprint.of(red.startPose()).bounds().maxX;
        return Math.abs(gap) < 0.05 ? "right edge on center line" : "right edge " + sec1(gap) + " in. from center line";
    }

    /**
     * Where to put the robot, for both pictures, in full: "RED tile C1, BLUE tile D6; front on the audience wall (BLUE: rear wall),
     * centered in the tile". Printed once on the route page (the place line), not in the steps.
     */
    public String placeText() {
        String text = bothStartText(route.forAlliance(Alliance.RED), route.forAlliance(Alliance.BLUE));
        if (route.id().equals(PartnerTeamRoutes.M2) && !text.contains("center line")) {
            String edge = m2EdgeWords(route.forAlliance(Alliance.RED)).replace("center line", "the center line") + ", never over it";
            // say the right edge once: "robot's right edge on the line between D6 and C6 (BLUE: ...)" becomes the center line words
            String once = text.replaceFirst("robot's right edge on the line between [^;]*?\\)", Matcher.quoteReplacement(edge));
            text = once.equals(text) ? text + "; " + edge : once;
        }
        return text.startsWith("Start: ") ? text.substring("Start: ".length()) : text;
    }

    /** What the alliance partner must do for this route, or "" if the route does not need the partner. */
    public String partnerNote() {
        if (!analysis.partnerTipAssumed()) {
            return "";
        }
        double latest = analysis.latestPartnerTipSec();
        StringBuilder sb = new StringBuilder();
        if (Double.isInfinite(latest)) {
            sb.append("Partner tips our HIVE first (usually at ").append(sec(analysis.partnerTipSec())).append(" s); any tip time works.");
        } else {
            // partner times are tip COMPLETE times: the tipping POLLEN leave the shooter about Auto.TIP_SETTLE_PLAN_SEC before
            double by = PartnerTeamRoutes.quotedLatestTip(analysis);
            sb.append("Partner's tip must be COMPLETE by ").append(sec1(by)).append(" s")
                    .append(brackets(analysis.partnerTipSec() < by ? "usually at " + sec1(analysis.partnerTipSec()) + " s" : "", otherSideTip())).append(".");
            double anchor = FlowerRoutes.anchorTipDoneSec();
            if (by < anchor) {
                sb.append(" That is faster than our own anchor tip (complete at ").append(sec1(anchor)).append(" s).");
            }
        }
        sb.append(lateNote(" A tip our camera sees after "));
        RouteAnalysis g = analysis.giveUpPlan();
        double giveUp = giveUpSec();
        if (g != null && analysis.dependsOnTipConfirmation() && !Double.isNaN(giveUp)) {
            // the give-up time is a little later than the tip-by time: the camera needs a moment to be sure of a tip
            sb.append(" Our robot waits until ").append(sec1(giveUp)).append(" s")
                    .append(brackets(otherSideGiveUp(giveUp), "its camera needs a moment to be sure of the tip"));
            sb.append("; with no tip seen, it skips its shot");
            sb.append(g.park() ? " and still parks." : g.leave() ? " and still drives off its start (LEAVE points)." : ".");
        }
        // the gray dotted box in the pictures (the partner's assumed place, the same one the route check uses)
        if (route.id().equals(PartnerTeamRoutes.M2)) {
            sb.append(" Gray dotted box: TEAM M's spot.");
        } else if (route.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
            sb.append(" Gray dotted box: COASTSIDE CIRCUITS parked.");
        }
        return sb.toString();
    }

    /**
     * {@link #partnerNote} in fewer words, for the one-line note box of a route page: "Partner tips our HIVE by 19.1 s (usually 12.5 s).
     * No tip seen by 19.9 s: we skip the shot and still park." "" if the route does not need the partner.
     */
    public String partnerNoteShort() {
        if (!analysis.partnerTipAssumed()) {
            return "";
        }
        double latest = analysis.latestPartnerTipSec();
        StringBuilder sb = new StringBuilder();
        if (Double.isInfinite(latest)) {
            sb.append("Partner tips our HIVE first (usually at ").append(sec(analysis.partnerTipSec())).append(" s); any time works.");
        } else {
            double by = PartnerTeamRoutes.quotedLatestTip(analysis);
            sb.append("Partner's tip COMPLETE by ").append(sec1(by)).append(" s")
                    .append(brackets(analysis.partnerTipSec() < by ? "usually " + sec1(analysis.partnerTipSec()) + " s" : "", otherSideTip())).append(".");
        }
        sb.append(lateNote(" Tip seen after "));
        RouteAnalysis g = analysis.giveUpPlan();
        double giveUp = giveUpSec();
        if (g != null && analysis.dependsOnTipConfirmation() && !Double.isNaN(giveUp)) {
            sb.append(" No tip seen by ").append(sec1(giveUp)).append(" s").append(brackets(otherSideGiveUp(giveUp))).append(": we skip the shot")
                    .append(g.park() ? " and still park." : g.leave() ? " and still leave." : ".");
        }
        if (route.id().equals(PartnerTeamRoutes.M2)) {
            sb.append(" Gray dotted box: TEAM M's spot.");
        } else if (route.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
            sb.append(" Gray dotted box: COASTSIDE CIRCUITS parked.");
        }
        return sb.toString();
    }

    /**
     * The late branch in a few words: {@code start} + "9.9 s: no 2nd shot, we park holding 4." (the switch time, s of AUTO); "" if the
     * route has no late branch.
     */
    private String lateNote(String start) {
        RouteAnalysis.StepInfo wait = analysis.lateBranchWait();
        RouteAnalysis late = analysis.latePlan();
        if (wait == null || late == null) {
            return "";
        }
        int held = GameRules.PRELOAD_POLLEN + late.pollenBalance();
        double switchSec = analysis.lateAfterSec(wait);
        RouteAnalysis o = otherSide();
        String other = o == null || o.lateBranchWait() == null ? "" : otherSideText(switchSec, o.lateAfterSec(o.lateBranchWait()));
        return start + sec1(switchSec) + " s" + brackets(other) + ": no 2nd shot, we park holding " + held + ".";
    }

    /** The same route built to park at the other end of the LOADING ZONE (the drive team may pick it with X), or null if it has none. */
    private RouteAnalysis otherSide() {
        if (!otherSideBuilt) {
            otherSideBuilt = true;
            ParkSide side = ParkSide.of(route);
            AutoRoute planned = RouteCatalog.menuNumber(route.id()) > 0 ? RouteCatalog.byId(route.id()) : null;
            AutoRoute other = planned == null || side == null ? null : RouteCatalog.withParkSide(planned, side.other());
            otherSide = other == null ? null : RouteAnalysis.of(other.forAlliance(route.alliance()), new FieldModel(), analysis.timing());
        }
        return otherSide;
    }

    /** "LEFT park: 12.2 s": the other park side's time (s) if the drive team may pick it and it differs; else "". */
    private String otherSideText(double here, double there) {
        RouteAnalysis o = otherSide();
        if (o == null || Double.isNaN(there) || sec1(here).equals(sec1(there))) {
            return "";
        }
        return ParkSide.of(o.route()).label + " park: " + sec1(there) + " s";
    }

    /** " (a; b)": the parts that are not empty, in one pair of brackets; "" if all are empty. */
    private static String brackets(String... parts) {
        StringBuilder b = new StringBuilder();
        for (String p : parts) {
            if (!p.isEmpty()) {
                b.append(b.length() == 0 ? "" : "; ").append(p);
            }
        }
        return b.length() == 0 ? "" : " (" + b + ")";
    }

    /** The other park side's tip-COMPLETE-by time, as {@link #otherSideText}. */
    private String otherSideTip() {
        RouteAnalysis o = otherSide();
        return o == null ? "" : otherSideText(PartnerTeamRoutes.quotedLatestTip(analysis), PartnerTeamRoutes.quotedLatestTip(o));
    }

    /** The other park side's give-up time, as {@link #otherSideText}. */
    private String otherSideGiveUp(double giveUp) {
        RouteAnalysis o = otherSide();
        if (o == null) {
            return "";
        }
        for (RouteAnalysis.StepInfo info : o.steps()) {
            if (info.step.kind() == StepKind.WAIT_FOR_TIP) {
                return otherSideText(giveUp, ((Step.WaitForTip) info.step).giveUpSec());
            }
        }
        return "";
    }

    /** When the robot stops waiting for the tip (s), or NaN if it never waits for one. */
    public double giveUpSec() {
        for (RouteAnalysis.StepInfo info : analysis.steps()) {
            if (info.step.kind() == StepKind.WAIT_FOR_TIP) {
                return ((Step.WaitForTip) info.step).giveUpSec();
            }
        }
        return Double.NaN;
    }

    // ---- words for one step ----

    private String words(RouteAnalysis.StepInfo info) {
        Step step = info.step;
        boolean last = info.index == analysis.steps().size() - 1;
        switch (step.kind()) {
            case DRIVE:
                return driveWords(info, (Step.Drive) step) + (last ? lastDriveEnd(info) : "");
            case INTAKE:
                return intakeWords(info, (Step.Intake) step);
            case SHOOT:
                return shootWords(info, (Step.Shoot) step);
            case WAIT_FOR_TIP:
                return (analysis.partnerTipAssumed() ? "Wait for partner's tip" : "Wait for HIVE tip") + " (until "
                        + sec1(((Step.WaitForTip) step).giveUpSec()) + " s)";
            case WAIT: {
                Step.Wait wait = (Step.Wait) step;
                if (!wait.isUntil()) {
                    return "Wait " + sec(wait.seconds()) + " s";
                }
                // a hold that is already over in the plan only matters when the robot gets here early (after skipping its shot)
                return wait.untilSec() <= info.startSec + 0.05 ? "If early, hold until " + sec(wait.untilSec()) + " s"
                        : "Hold until " + sec(wait.untilSec()) + " s";
            }
            case PARK:
                return (analysis.park() ? "Park" : "Stop (outside LOADING ZONE)")
                        + (info.pollenAfter > 0 ? ", holding " + info.pollenAfter + " POLLEN" : "");
            default:
                return step.describe();
        }
    }

    /**
     * Route labels that are RED-only words ("up the left corridor": BLUE drives down the right side) or code words, as short words
     * that fit both pictures. Labels not listed keep their own words.
     */
    private static final String[][] PLAIN_DRIVE = {
            {"up the left corridor", "Drive the side corridor"},
            {"up the corridor", "Drive the side corridor"},
            {"corridor", "Drive the side corridor"},
            {"up the wall", "Drive along our wall"},
            {"up past the zone", "Drive past LOADING ZONE"},
            {"up, wide of the POLLEN", "Drive around the POLLEN"},
            {"below the FLOWER", "Drive past FLOWER (HIVE side)"},
            {"past the FLOWER", "Drive past FLOWER"},
            {"to the rear shot", "Drive to 2nd shot spot"},
            {"back to the shot", "Back to shot spot"},
            {"to the shooting pose", "Drive to shot"},
            {"to the shot", "Drive to shot"},
            {"step to the shooting pose", "Step to shot"},
            {"step toward the cell", "Turn back to cell, short step"},
            {"to the zone", "Drive to LOADING ZONE"},
            {"to zone", "Drive to LOADING ZONE"},
            {"into the zone", "Drive into LOADING ZONE"},
            {"slide into the zone", "Slide into zone"},
            {"past Coastside", "Drive past COASTSIDE robot"},
            {"under the HIVE", "Drive under the HIVE"},
            {"slide left", "Slide left (robot's left)"},
            {"off the wall", "Drive off wall"},
            {"away from the wall", "Drive off wall"},
            {"to the FLOWER", "Drive to FLOWER"},
            {"in front of the FLOWER", "Drive to FLOWER"},
            {"line up in front of the GARDEN", "Line up at GARDEN"},
            {"up the side", "Drive up our side of HIVE"},
            {"down the side", "Down the side"},
            {"across and down the side", "Cross past TEAM M, down the side"},
            {"above the HIVE", "Drive above HIVE"},
            {"out of the corner", "Out of the corner"},
    };

    /** How the last step ends: "stop", and what the robot still holds for TeleOp. */
    private static String lastDriveEnd(RouteAnalysis.StepInfo info) {
        return info.pollenAfter > 0 ? ", hold " + info.pollenAfter + " POLLEN" : ", stop";
    }

    /** A short fragment for a drive: "Drive the side corridor", "Cross to B5 (BLUE: E2), past TEAM M". */
    private String driveWords(RouteAnalysis.StepInfo info, Step.Drive drive) {
        String label = drive.label().trim();
        String text = null;
        for (String[] p : PLAIN_DRIVE) {
            if (p[0].equals(label)) {
                text = p[1];
            }
        }
        if (text != null) {
            // a leg to the shot spot that also turns the robot (a side shot): say so, the picture shows the turned robot
            double turn = Math.abs(Math.toDegrees(org.firstinspires.ftc.teamcode.logic.geometry.Angles.normalize(info.to.heading - info.from.heading)));
            if (label.equals("to the shooting pose") && turn > 5.0) {
                text += ", turning to aim";
            }
            return text;
        }
        if (label.equals("along the wall")) {
            // the drawn leg is the planned straight line: sideways, and a little off the wall at the same time
            double dx = Math.abs(info.to.x - info.from.x);
            double dy = Math.abs(info.to.y - info.from.y);
            boolean endWall = info.from.y < 24.0 || info.from.y > new FieldModel().size() - 24.0;
            return endWall == (dx > dy) ? "Slide to " + tileText(info.to.x, info.to.y) + ", off wall"
                    : "Along wall to " + tileText(info.to.x, info.to.y);
        }
        if (label.equals("top of the lane")) {
            return "To shot spot in " + tileText(info.to.x, info.to.y);
        }
        if (label.equals("across")) {
            // across on our half: say which way (never "across the field": the other half is not ours in AUTO)
            double size = new FieldModel().size();
            boolean red = route.alliance() == Alliance.RED;
            double fromWall = red ? info.from.x : size - info.from.x;
            double toWall = red ? info.to.x : size - info.to.x;
            String to = tileText(info.to.x, info.to.y);
            if (route.id().equals(PartnerTeamRoutes.M2)) {
                return "Cross to " + to + ", past TEAM M";
            }
            return (toWall < fromWall ? "Toward our wall to " : "Toward center line to ") + to;
        }
        if (label.isEmpty()) {
            text = "Drive to next spot";
        } else if (startsWithVerb(label)) {
            text = upperFirst(label);
        } else {
            text = "Drive " + label;
        }
        if (drive.allowsUnderHive() && !label.toUpperCase(Locale.ROOT).contains("HIVE")) {
            text += " (under HIVE)";
        }
        // "the corner" alone does not say which one: name its tile
        if (text.contains("the corner")) {
            text = text.replaceFirst("the corner", "corner " + java.util.regex.Matcher.quoteReplacement(tileText(info.to.x, info.to.y)));
        }
        return text;
    }

    private static boolean startsWithVerb(String label) {
        for (String verb : new String[] {"line up", "hide", "slide", "step", "turn", "back up", "drive", "move", "go ", "into "}) {
            if (label.startsWith(verb)) {
                return true;
            }
        }
        return false;
    }

    /**
     * A tile: on the one list for both pictures, in RED words with the BLUE tile ("C5 (BLUE: D2)"); on the list of one alliance's
     * picture, that alliance's tile only.
     */
    private String tileText(double x, double y) {
        if (!both) {
            return TileGrid.nameAt(x, y);
        }
        double size = new FieldModel().size();
        boolean red = route.alliance() == Alliance.RED;
        double rx = red ? x : size - x;
        double ry = red ? y : size - y;
        return TileGrid.nameAt(rx, ry) + " (BLUE: " + TileGrid.nameAt(size - rx, size - ry) + ")";
    }

    /** Which FLOWER: "the FLOWER on our alliance wall", "the FLOWER on the rear wall (BLUE: audience wall)". */
    private String flowerName(Point2 c) {
        double size = new FieldModel().size();
        if (c.x < 10.0 || c.x > size - 10.0) {
            boolean redWall = c.x < 10.0;
            return (redWall == (route.alliance() == Alliance.RED)) ? "the FLOWER on our alliance wall" : "the FLOWER on the other alliance's wall";
        }
        if (!both) {
            return c.y < 10.0 ? "the FLOWER on the audience wall" : "the FLOWER on the rear wall";    // this picture's own wall
        }
        // RED words with the BLUE wall, for the one list of both pictures
        boolean audience = (c.y < 10.0) == (route.alliance() == Alliance.RED);
        return audience ? "the FLOWER on the audience wall (BLUE: rear wall)" : "the FLOWER on the rear wall (BLUE: audience wall)";
    }

    private String intakeWords(RouteAnalysis.StepInfo info, Step.Intake in) {
        if (in.source() == IntakeSource.FLOWER) {
            return skippedIfNoShot(info) ? "Collect FLOWER (shovel" + NO_SHOT_SKIP + ")" : "Collect FLOWER (shovel)";
        }
        if (in.source() == IntakeSource.GARDEN) {
            // the wiggle: at the wall it backs up and drives in again, no stop (Auto.GARDEN_WIGGLE_COUNT, GARDEN_WIGGLE_BACK_IN)
            int wiggles = info.straightPickup != null ? info.straightPickup.wiggles : 0;
            String back = wiggles <= 0 ? "" : inchesText(info.straightPickup.wiggleBackIn);
            String wiggle = wiggles <= 0 ? "" : " (back " + back + " in, in again" + (wiggles == 1 ? ")" : " x" + wiggles + ")");
            return "Take " + in.expectedCount() + " POLLEN at GARDEN" + wiggle;
        }
        return "Pick up " + in.expectedCount() + " POLLEN from floor";
    }

    private String shootWords(RouteAnalysis.StepInfo info, Step.Shoot shoot) {
        String shot = "Shoot " + shoot.count();
        Pose2 moved = plannerShotPose(analysis, info);
        if (moved != null) {
            // the route's spot is too close to an end of the shot table: the planner picks another one (on our half in AUTO)
            double dx = moved.x - info.shootPose.x;
            double dy = moved.y - info.shootPose.y;
            boolean red = route.alliance() == Alliance.RED;
            String way = Math.abs(dx) >= Math.abs(dy) ? ((dx < 0) == red ? "toward our wall" : "toward center line")
                    : "to " + tileText(moved.x, moved.y);
            return "Step " + Math.round(Math.hypot(dx, dy)) + " in. " + way + ", " + lowerFirst(shot);
        }
        if (stepsFirst(info)) {
            return "Small step, then " + lowerFirst(shot);
        }
        if (route.id().equals(PartnerTeamRoutes.M2) && shoot.count() < GameRules.PRELOAD_POLLEN) {
            // M^2 shoots fewer on purpose: TEAM M's next 4 into the same cell must not tip it
            return shot + " only (TEAM M's 4 must not tip)";
        }
        boolean cameUp = info.targetWasUp && info.upSideBefore != analysis.field().initialUpSide();
        if (info.tipped) {
            return shot + ", tips the HIVE (+" + GameRules.TIP_POINTS + " points)";
        }
        // a cell the tip turned UP is drawn as DOWN (how it starts) with "UP after tip" in it
        return shot + (cameUp ? " into new UP cell" : info.targetWasUp ? " into UP cell" : " at DOWN cell (no points)");
    }

    /**
     * Where the robot really shoots from when the route's own spot is outside the planner's range band: the spot the shooting
     * planner picks from there, kept on our half (the same planner, settings and area as the AUTO run); null if it shoots from the
     * route's spot. The time estimate does not include this move.
     */
    public static Pose2 plannerShotPose(RouteAnalysis a, RouteAnalysis.StepInfo info) {
        if (info.step.kind() != StepKind.SHOOT || info.shootPose == null || info.shootPoseIsNominal || info.targetSide == null) {
            return null;
        }
        ScoringPlanner.Config cfg = ScoringPlanner.Config.fromConstants(ShotTable.fromConstants());
        cfg.area = a.field().ownHalf(AutoPlanning.Checker.SIDE_LINE_MARGIN_IN);
        ScoringPlanner planner = new ScoringPlanner(a.field().model(), cfg);
        org.firstinspires.ftc.teamcode.logic.field.CellSpec cell = a.field().cell(info.targetSide);
        if (planner.inBand(planner.standAt(info.shootPose, cell, info.shootPose).rangeIn)) {
            return null;
        }
        ScoringPlanner.Solution sol = planner.solve(info.shootPose, cell);
        return sol.ok() && sol.pose.distanceTo(info.shootPose) >= 1.0 ? sol.pose : null;
    }

    /** True if a step drawn toward this y change (route frame) heads to the rear wall in RED words (BLUE: the audience wall). */
    private boolean rearInRed(double dy) {
        return (dy > 0) == (route.alliance() == Alliance.RED);
    }

    /**
     * An end wall in RED words, with the BLUE wall on the one list for both pictures ("the rear wall (BLUE: audience wall)"); on the
     * list of one alliance's picture, that picture's own wall.
     */
    private String endWall(boolean rearInRed) {
        if (both) {
            return rearInRed ? "the rear wall (BLUE: audience wall)" : "the audience wall (BLUE: rear wall)";
        }
        boolean rear = rearInRed == (route.alliance() == Alliance.RED);
        return rear ? "the rear wall" : "the audience wall";
    }

        /** True if the give-up plan (the shot before it skipped: the robot still holds POLLEN) skips this FLOWER collect. */
    private boolean skippedIfNoShot(RouteAnalysis.StepInfo info) {
        RouteAnalysis g = analysis.giveUpPlan();
        return g != null && g.steps().size() == analysis.steps().size() && g.steps().get(info.index).skipped;
    }

    /** In a FLOWER collect: the robot skips it if the shot before it is skipped. See {@link #FULL_NOTE}. */
    private static final String NO_SHOT_SKIP = "; skipped if no shot";

    /** What the drive team watches at such a collect (printed once on the route page, not in the step). */
    public static final String FULL_NOTE = "No shot before a FLOWER: the robot still holds POLLEN and skips the collect (it must come empty).";

    /** True if a step is a FLOWER collect the robot skips when the shot before it is skipped: print {@link #FULL_NOTE}. */
    public static boolean skipsFlowerIfNoShot(String text) {
        return text.startsWith("Collect FLOWER") && text.endsWith(NO_SHOT_SKIP + ")");
    }

    /** Step words without the notes only our drive team needs (a FLOWER collect skipped after no shot), e.g. for a partner's page. */
    public static String withoutDriveTeamNotes(String text) {
        return skipsFlowerIfNoShot(text) ? "Collect FLOWER (shovel)" : text;
    }

    /**
     * True if the robot moves before this volley: the route's shot spot is outside the planner's range band (the shot table less
     * RANGE_MARGIN_IN at each end), so the robot steps to a spot the planner picks (on our half in AUTO).
     */
    private boolean stepsFirst(RouteAnalysis.StepInfo info) {
        if (info.shootPose == null || info.shootPoseIsNominal || info.targetSide == null) {
            return false;
        }
        ShotTable table = ShotTable.fromConstants();
        double margin = BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
        double range = RouteShotGeometry.standoff(info.shootPose, analysis.field().cell(info.targetSide));
        return range < table.minRange() + margin - 1e-6 || range > table.maxRange() - margin + 1e-6;
    }

    /** "Start in tile C1: front on the audience wall, centered on C1". */
    private static String startText(AutoRoute r) {
        String where = seams(plainWalls(StartPlacement.shortText(r)));
        if (where.startsWith("In the ")) {
            return "Start " + lowerFirst(where);     // "Start in the A6 corner: ..." (the corner already names the tile)
        }
        return "Start in tile "+ TileGrid.nameAt(r.startPose().x, r.startPose().y) + ": " + lowerFirst(where);
    }

    /**
     * Wall and edge words that read the same on both pictures: "red wall" is "the RED alliance wall", and the robot's "left edge" is
     * its "side edge" (the BLUE robot's left edge is on the right of the page).
     */
    static String plainWalls(String where) {
        return where.replace("left side on red wall", "side on the RED alliance wall").replace("left side on blue wall", "side on the BLUE alliance wall")
                .replace("right side on red wall", "side on the RED alliance wall").replace("right side on blue wall", "side on the BLUE alliance wall")
                .replace("left edge on", "robot's left edge on").replace("right edge on", "robot's right edge on")
                .replace("on red wall", "on the RED alliance wall").replace("on blue wall", "on the BLUE alliance wall")
                .replace("facing red wall", "facing the RED alliance wall").replace("facing blue wall", "facing the BLUE alliance wall")
                .replace("on audience wall", "on the audience wall").replace("on rear wall", "on the rear wall")
                .replace("facing audience wall", "facing the audience wall").replace("facing rear wall", "facing the rear wall");
    }

    /** "side edge on A6/B6 seam" -> "side edge on the line between A6 and B6" (a seam is the line between two floor tiles). */
    static String seams(String where) {
        return where.replaceAll("on ([A-F][1-6])/([A-F][1-6]) seam", "on the line between $1 and $2");
    }

    /**
     * Step 1 of the one list for both pictures, each tile once and each wall word with its BLUE word:
     * "Start: RED tile C1, BLUE tile D6; front on the audience wall (BLUE: rear wall), centered in the tile".
     */
    static String bothStartText(AutoRoute red, AutoRoute blue) {
        String r = ownWall(seams(plainWalls(StartPlacement.shortText(red))), Alliance.RED);
        String b = ownWall(seams(plainWalls(StartPlacement.shortText(blue))), Alliance.BLUE);
        String redTile = TileGrid.nameAt(red.startPose().x, red.startPose().y);
        String blueTile = TileGrid.nameAt(blue.startPose().x, blue.startPose().y);
        r = r.replace("centered on " + redTile, "centered in the tile");
        b = b.replace("centered on " + blueTile, "centered in the tile");
        String head;
        if (r.startsWith("In the ") && b.startsWith("In the ") && r.contains(": ") && b.contains(": ")) {
            // "In the A6 corner: ..." names the tile already
            head = "Start: RED " + lowerFirst(r.substring(0, r.indexOf(": "))) + ", BLUE " + lowerFirst(b.substring(0, b.indexOf(": ")));
            r = r.substring(r.indexOf(": ") + 2);
            b = b.substring(b.indexOf(": ") + 2);
        } else {
            head = "Start: RED tile " + redTile + ", BLUE tile " + blueTile;
        }
        r = lowerFirst(r);
        b = lowerFirst(b);
        String[] rc = r.split(", ");
        String[] bc = b.split(", ");
        if (rc.length != bc.length) {
            return head + "; RED " + r + "; BLUE " + b;
        }
        StringBuilder sb = new StringBuilder(head).append("; ");
        for (int i = 0; i < rc.length; i++) {
            sb.append(i == 0 ? "" : ", ").append(merged(rc[i], bc[i]));
        }
        return sb.toString();
    }

    /** The start's own alliance wall as "our alliance wall": the same words for RED and BLUE. */
    private static String ownWall(String where, Alliance a) {
        return where.replace("the " + a + " alliance wall", "our alliance wall")
                .replace("from " + a.name().toLowerCase(Locale.ROOT) + " wall", "from our alliance wall");
    }

    /** One clause for both: "front on the audience wall" + "front on the rear wall" -> "front on the audience wall (BLUE: rear wall)". */
    private static String merged(String red, String blue) {
        if (red.equals(blue)) {
            return red;
        }
        String[] r = red.split(" ");
        String[] b = blue.split(" ");
        int same = 0;
        while (same < r.length - 1 && same < b.length - 1 && r[same].equals(b[same])) {
            same++;
        }
        StringBuilder rest = new StringBuilder();
        for (int i = same; i < b.length; i++) {
            rest.append(i == same ? "" : " ").append(b[i]);
        }
        return red + " (BLUE: " + rest + ")";
    }

    /** Seconds with one decimal always ("20.0"), for the tip-by and give-up times a partner is told. */
    static String sec1(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }

    static String sec(double v) {
        String s = String.format(Locale.ROOT, "%.1f", v);
        return s.endsWith(".0") ? s.substring(0, s.length() - 2) : s;
    }

    private static String lowerFirst(String s) {
        if (s.isEmpty() || s.length() > 1 && Character.isUpperCase(s.charAt(1))) {
            return s;      // "NOT LEGAL", "UP": keep capitals
        }
        return Character.toLowerCase(s.charAt(0)) + s.substring(1);
    }

    private static String upperFirst(String s) {
        return s.isEmpty() ? s : Character.toUpperCase(s.charAt(0)) + s.substring(1);
    }

    /** A distance (in) as text: "6" when whole, else one decimal ("6.5"). */
    private static String inchesText(double in) {
        return Math.abs(in - Math.rint(in)) < 0.05 ? String.format(Locale.ROOT, "%.0f", in) : String.format(Locale.ROOT, "%.1f", in);
    }
}
