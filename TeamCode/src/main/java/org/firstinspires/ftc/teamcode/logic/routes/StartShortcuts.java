package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Shortcuts that the free start of G304 offers, as routes with the START left open ({@link RouteTemplate}). Families: see {@link #all()}.
 * {@link StartPoseSearch#bestStart} says how many seconds a smarter start saves over the standard starts (tiles B1 and C1).
 */
public final class StartShortcuts {
    private StartShortcuts() {
    }

    /** A start worth naming: about this wall and heading; the search finds the exact spot. */
    public static final class Named {
        public final String name;
        public final Wall wall;
        public final double headingDeg;
        public final double alongIn;

        Named(String name, Wall wall, double headingDeg, double alongIn) {
            this.name = name;
            this.wall = wall;
            this.headingDeg = headingDeg;
            this.alongIn = alongIn;
        }
    }

    /** One route family: the template, the standard starts to compare with and the named starts. */
    public static final class Shortcut {
        public final String id;
        public final String title;
        public final String idea;
        public final RouteTemplate template;
        public final List<String> standardNames;
        public final List<Pose2> standardStarts;
        public final TimingModel timing;
        public final List<Named> named;

        Shortcut(String id, String title, String idea, RouteTemplate template, List<String> standardNames, List<Pose2> standardStarts, TimingModel timing,
                 List<Named> named) {
            this.id = id;
            this.title = title;
            this.idea = idea;
            this.template = template;
            this.standardNames = Collections.unmodifiableList(standardNames);
            this.standardStarts = Collections.unmodifiableList(standardStarts);
            this.timing = timing;
            this.named = Collections.unmodifiableList(named);
        }
    }

    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final double HIVE_AXIS_X = FieldGeometry.RED_HIVE_AXIS_X_IN;
    /** How far along the wall a start may be from a named spot and still count as "there", in. */
    private static final double THERE_IN = 3.0;

    /** True if a robot at {@code p} may fire at the {@code side} cell of the red HIVE (standoff and aim, plus the placement margin). */
    static boolean isShootingPose(Pose2 p, Side side) {
        CellSpec cell = new AllianceField(new FieldModel(), Alliance.RED).cell(side);
        double standoff = RouteShotGeometry.standoff(p, cell);
        return RouteShotGeometry.onOpeningSide(p, cell)
                && standoff >= AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN - AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN
                && standoff <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN + AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN
                && Math.toDegrees(RouteShotGeometry.aimError(p, cell)) <= AutoPlanning.Checker.SHOOT_AIM_TOLERANCE_DEG + AutoPlanning.Checker.START_PLACEMENT_MARGIN_DEG;
    }

    private static AutoRoute.Builder opening(String id, String title, Pose2 s, boolean partner) {
        AutoRoute.Builder b = AutoRoute.builder(id).title(title).startTile(TileGrid.nameAt(s.x, s.y));
        if (partner) {
            b.partnerTipsFirst();
        }
        return b.start(s.x, s.y, s.headingDegrees());
    }

    /** The volley of 4 at the cell on {@code side}: from the start if it is a shooting pose, else from the solver's pose after a drive. */
    private static AutoRoute.Builder shoot4(AutoRoute.Builder b, Pose2 s, Side side) {
        return isShootingPose(s, side) ? b.shootUp(s.x, s.y, s.headingDegrees(), 4) : b.shootUp(4);
    }

    /**
     * Fire pose for a start a bit too far: moved back until the ball exit is {@code AutoShoot.PREFERRED_RANGE_IN} (in) from the aim point.
     * Null if the start is not too far, not aimed at the cell, or the step is longer than {@code Checker.IMPLICIT_MOVE_WARN_IN}.
     */
    private static Pose2 stepIntoTheBand(Pose2 start, Side side) {
        CellSpec cell = new AllianceField(new FieldModel(), Alliance.RED).cell(side);
        double standoff = RouteShotGeometry.standoff(start, cell);
        if (standoff <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN) {
            return null;
        }
        // solve |exit + t u - aim| = target for t (nearer root)
        double back = start.heading + Math.PI;
        double ux = Math.cos(back);
        double uy = Math.sin(back);
        Point2 exit = RouteShotGeometry.launchPoint(start);
        double wx = exit.x - cell.originX;
        double wy = exit.y - cell.originY;
        double target = AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN;
        double along = ux * wx + uy * wy;
        double disc = along * along - (wx * wx + wy * wy - target * target);
        if (disc < 0.0) {
            return null;
        }
        double t = -along - Math.sqrt(disc);
        if (t <= 0.0 || t > AutoPlanning.Checker.IMPLICIT_MOVE_WARN_IN) {
            return null;
        }
        Pose2 moved = new Pose2(start.x + t * ux, start.y + t * uy, start.heading);
        return Math.toDegrees(RouteShotGeometry.aimError(moved, cell)) <= AutoPlanning.Checker.SHOOT_AIM_TOLERANCE_DEG ? moved : null;
    }

    /** Fire pose when the robot may step toward the cell: the start if it is a shooting pose, else {@link #stepIntoTheBand}, else null. */
    private static Pose2 shootingPoseWithAStep(Pose2 s, Side side) {
        CellSpec cell = new AllianceField(new FieldModel(), Alliance.RED).cell(side);
        double standoff = RouteShotGeometry.standoff(s, cell);
        boolean inTheBand = standoff >= AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN && standoff <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN;
        if (inTheBand && isShootingPose(s, side)) {
            return s;
        }
        return stepIntoTheBand(s, side);
    }

    private static RouteTemplate shootThenPark() {
        return new RouteTemplate() {
            @Override
            public AutoRoute build(Pose2 s) {
                return shoot4(opening("shoot_park", "Shoot 4, left corridor, park", s, false), s, Side.AUDIENCE)
                        .driveConstant(30.0, 14.8, -90.0).label("along the wall")
                        .driveReverseTangent(30.0, 100.0).label("corridor")
                        .driveLinear(12.0, 108.0, 0.0).label("to zone")
                        .park(12.0, 108.0, 0.0).build();
            }
        };
    }

    private static RouteTemplate shootThenGarden() {
        return new RouteTemplate() {
            @Override
            public AutoRoute build(Pose2 s) {
                // the same pick-up as the GARDEN routes: all 4, the wedges funnel the corner one in (2026-12-16, was 3 from x 9.0)
                double x = SelfTipRoutes.GARDEN_ROBOT_X;
                return shoot4(opening("shoot_garden", "Shoot 4, take 4 GARDEN POLLEN, step off the wall", s, false), s, Side.AUDIENCE)
                        .driveConstant(x, FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, -90).label("line up in front of the GARDEN")
                        .intakeGarden(SelfTipRoutes.GARDEN_TARGET_X, FieldGeometry.RED_GARDEN_POLLEN_Y_IN, x, FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN, -90,
                                BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN)
                        .driveConstant(20.0, 24.0, -90).label("off the wall").build();
            }
        };
    }

    private static RouteTemplate shootThenFlowerThenPark() {
        final double[] flower = FieldGeometry.FLOWER_CENTERS_IN[0];            // the red-wall FLOWER
        return new RouteTemplate() {
            @Override
            public AutoRoute build(Pose2 s) {
                return shoot4(opening("shoot_flower", "Shoot 4, collect the 4 of the red-wall FLOWER, park", s, false), s, Side.AUDIENCE)
                        .driveConstant(30.0, 14.8, -90.0).label("along the wall")
                        .intakeFlower(flower[0], flower[1], GameRules.FLOWER_POLLEN)
                        .driveConstant(15.0, 80.0, 180.0).label("up the wall")
                        .driveLinear(15.0, 108.0, 0.0).label("to zone")
                        .park(15.0, 108.0, 0.0).build();
            }
        };
    }

    private static RouteTemplate partnerShootThenPark() {
        return new RouteTemplate() {
            @Override
            public AutoRoute build(Pose2 s) {
                // The short step is made BEFORE the wait, so the partner's shooting hides it.
                AutoRoute.Builder b = opening("partner_park", "Partner tips: wait, shoot 4 at the rear cell, park", s, true);
                Pose2 at = shootingPoseWithAStep(s, Side.REAR);
                if (at != null && at != s) {
                    b.driveLinear(at.x, at.y, at.headingDegrees()).label("step to the shooting pose");
                }
                b.waitForTip(PartnerTipRoutes.GIVE_UP_SEC);
                return (at != null ? b.shootUp(at.x, at.y, at.headingDegrees(), 4) : b.shootUp(4))
                        .driveConstant(s.x, 112.0, s.headingDegrees()).label("off the wall")
                        .driveLinear(12.0, 108.0, 0.0).label("to zone")
                        .park(12.0, 108.0, 0.0).build();
            }
        };
    }

    private static RouteTemplate partnerShootThenFlower() {
        final double[] flower = FieldGeometry.FLOWER_CENTERS_IN[1];            // the rear-wall FLOWER
        // Give-up time 16 s (route clock); this longer route does not fit in 30 s whatever it is, so it stays.
        return new RouteTemplate() {
            @Override
            public AutoRoute build(Pose2 s) {
                return shoot4(opening("partner_flower", "Partner tips: wait, shoot 4, collect the 4 of the rear FLOWER, leave", s, true).waitForTip(16.0), s, Side.REAR)
                        .driveConstant(s.x, 121.0, s.headingDegrees()).label("off the wall")
                        .driveConstant(flower[0], 121.0, 90.0).label("in front of the FLOWER")
                        .intakeFlower(flower[0], flower[1], GameRules.FLOWER_POLLEN)
                        .driveConstant(35.0, 112.0, 90.0).label("away from the wall").build();
            }
        };
    }

    private static RouteTemplate leaveAndPark() {
        return new RouteTemplate() {
            @Override
            public AutoRoute build(Pose2 s) {
                return opening("leave_park", "Leave and park only", s, false)
                        .driveLinear(15.0, 108.0, 0.0).label("to zone")
                        .park(15.0, 108.0, 0.0).build();
            }
        };
    }

    /** Tiles B1 and C1 of the audience wall, front first: the usual starts, to compare with. */
    private static List<Pose2> audienceStandard() {
        return Arrays.asList(new Pose2(TileGrid.centerX(1), FRONT, -Math.PI / 2.0), new Pose2(TileGrid.centerX(2), FRONT, -Math.PI / 2.0));
    }

    /** Every family. Route DATA like {@link RouteCatalog}: poses are typed by hand, so this file is not scanned for hidden constants. */
    public static List<Shortcut> all() {
        List<String> audienceNames = Arrays.asList("tile B1, front on the audience wall", "tile C1, front on the audience wall");
        List<Named> audienceNamed = Collections.singletonList(
                new Named("front on the audience wall, in line with the HIVE", Wall.AUDIENCE, -90.0, HIVE_AXIS_X));
        List<String> partnerNames = Collections.singletonList("a straight start on the rear wall (x = 61.1)");
        List<Pose2> partnerStandard = Collections.singletonList(Pose2.ofDegrees(61.1, SIZE - FRONT, 90.0));
        List<Named> partnerNamed = Collections.singletonList(
                new Named("front on the rear wall, in line with the rear cell, clear of the rear FLOWER", Wall.REAR, 90.0, HIVE_AXIS_X));
        TimingModel shipped = new TimingModel();
        double flowerY = FieldGeometry.FLOWER_CENTERS_IN[0][1];
        List<Named> leftNamed = Arrays.asList(audienceNamed.get(0),
                new Named("on the red wall beside the red-wall FLOWER, front toward the wall", Wall.RED, 180.0,
                        flowerY + FieldGeometry.FLOWER_BRACKET_ALONG_WALL_IN / 2.0 + BioBuzzConstants.Robot.LEFT_EXTENT_IN));
        List<Named> parkNamed = Collections.singletonList(
                new Named("on the red wall just below the LOADING ZONE, facing it", Wall.RED, 0.0, FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN
                        - BioBuzzConstants.Robot.LEFT_EXTENT_IN));
        List<Shortcut> out = new ArrayList<Shortcut>();
        out.add(new Shortcut("shoot_park", "Shoot 4 at the UP cell, left corridor, park",
                "start in a shooting pose: no drive before the first volley", shootThenPark(), audienceNames, audienceStandard(), shipped, audienceNamed));
        out.add(new Shortcut("shoot_garden", "Shoot 4, take 4 GARDEN POLLEN, step off the wall",
                "a shooting pose that is also near the GARDEN corner", shootThenGarden(), audienceNames, audienceStandard(), shipped, audienceNamed));
        out.add(new Shortcut("shoot_flower", "Shoot 4, collect the 4 of the red-wall FLOWER, park",
                "start nearer the FLOWER", shootThenFlowerThenPark(), audienceNames, audienceStandard(), shipped, leftNamed));
        out.add(new Shortcut("partner_park", "Partner tips first: wait, shoot 4 at the rear cell, park",
                "the rear-wall equivalent of a shooting-pose start, clear of the rear FLOWER", partnerShootThenPark(), partnerNames, partnerStandard, shipped,
                partnerNamed));
        out.add(new Shortcut("partner_flower", "Partner tips first: wait, shoot 4, collect the 4 of the rear FLOWER, leave",
                "a shooting pose beside the rear FLOWER", partnerShootThenFlower(), partnerNames, partnerStandard, shipped, partnerNamed));
        out.add(new Shortcut("leave_park", "Leave and park only",
                "a start close to the LOADING ZONE", leaveAndPark(), audienceNames, audienceStandard(), shipped, parkNamed));
        return Collections.unmodifiableList(out);
    }

    /** One start for a template: time, whether the validator accepts it, and whether it keeps the placement margin. */
    private static String describeStart(RouteTemplate template, Pose2 start, StartPoseSearch.Settings settings) {
        StartRobustness.Report r = StartRobustness.check(template, start, Alliance.RED, settings.timing, settings.marginIn, settings.marginDeg);
        String own = r.nominalErrors.isEmpty() ? "valid" : "INVALID (" + r.nominalErrors.get(0).message + ")";
        String margin = "";
        if (r.nominalErrors.isEmpty()) {
            margin = r.placementSafe() ? ", keeps the margin" : ", FAILS the margin (" + (r.newErrors().isEmpty() ? "an ERROR that the start has too" : r.newErrors().get(0).rule.toString()) + ")";
        }
        return String.format(Locale.ROOT, "%s  %.1f s  %s%s", pose(start), r.nominalSeconds, own, margin);
    }

    private static String pose(Pose2 p) {
        return String.format(Locale.ROOT, "(x %.2f, y %.2f, heading %.0f deg)", p.x, p.y, p.headingDegrees());
    }

    /** The table as text. Per family: standard starts, best start (with and without margin) and named starts, with the time saved. */
    public static String table(StartPoseSearch.Settings base) {
        return table(base, null);
    }

    /** As {@link #table(StartPoseSearch.Settings)} for the family with this id only ({@code null} = all). */
    public static String table(StartPoseSearch.Settings base, String onlyId) {
        StringBuilder sb = new StringBuilder();
        sb.append(String.format(Locale.ROOT, "WHERE TO SET THE ROBOT UP (rule G304), red frame. Grid: a start every %.2f in along the walls, every %.0f degrees. Placement margin: %.1f in and %.0f degrees.%n",
                base.stepIn, base.headingStepDeg, base.marginIn, base.marginDeg));
        sb.append("Times are the plan's estimates (placeholder drive and shooter numbers), never a promise.\n");
        for (Shortcut s : all()) {
            if (onlyId != null && !onlyId.equals(s.id)) {
                continue;
            }
            StartPoseSearch.Settings st = base.withTiming(s.timing);
            sb.append('\n').append(s.title).append("\n  idea: ").append(s.idea).append('\n');
            StartPoseSearch.Best best = StartPoseSearch.bestStart(s.template, s.standardStarts, st);
            for (int i = 0; i < s.standardStarts.size(); i++) {
                sb.append("  standard, ").append(s.standardNames.get(i)).append(": ").append(describeStart(s.template, s.standardStarts.get(i), st)).append('\n');
            }
            appendBest(sb, "best start", s.template, best, st);
            StartPoseSearch.Settings none = st.withMargin(0.0, 0.0);
            appendBest(sb, "best start with NO margin", s.template, StartPoseSearch.bestStart(s.template, s.standardStarts, none), none);
            for (Named n : s.named) {
                appendNamed(sb, s, n, st, best);
            }
        }
        return sb.toString();
    }

    /** A named start: the nearest spot that keeps the margin and gives a valid route. If none, says how much of the margin works. */
    private static void appendNamed(StringBuilder sb, Shortcut s, Named n, StartPoseSearch.Settings st, StartPoseSearch.Best best) {
        Pose2 at = StartPoseSearch.nearestSafeStart(Alliance.RED, n.wall, n.headingDeg, n.alongIn, st.marginIn, st.marginDeg);
        if (isThere(n, at) && StartRobustness.passes(s.template, at, Alliance.RED, st.timing, st.marginIn, st.marginDeg)) {
            sb.append("  named, ").append(n.name).append(": ").append(describeStart(s.template, at, st));
            if (!Double.isNaN(best.standardSeconds)) {
                double sec = RouteAnalysis.of(s.template.build(at), new FieldModel(), st.timing).totalSeconds();
                double difference = sec - best.standardSeconds;
                // Prints "+0.0", never "-0.0".
                sb.append(String.format(Locale.ROOT, ", %+.1f s against the standard", Math.abs(difference) < 0.05 ? 0.0 : difference));
            }
            sb.append("\n");
            return;
        }
        sb.append("  named, ").append(n.name).append(": NO start there keeps the margin of ").append(st.marginIn).append(" in and ").append(st.marginDeg).append(" degrees");
        for (double scale = 0.9; scale > -0.05; scale -= 0.1) {
            double in = st.marginIn * scale;
            double deg = st.marginDeg * scale;
            Pose2 loose = StartPoseSearch.nearestSafeStart(Alliance.RED, n.wall, n.headingDeg, n.alongIn, in, deg);
            if (isThere(n, loose) && StartRobustness.passes(s.template, loose, Alliance.RED, st.timing, in, deg)) {
                sb.append(String.format(Locale.ROOT, "; it works with %.0f%% of it (%.1f in, %.1f degrees): ", scale * 100.0, in, deg));
                sb.append(describeStart(s.template, loose, st.withMargin(in, deg)));
                break;
            }
        }
        sb.append("\n");
    }

    private static boolean isThere(Named n, Pose2 start) {
        return start != null && Math.abs(n.wall.along(start) - n.alongIn) <= THERE_IN;
    }

    private static void appendBest(StringBuilder sb, String label, RouteTemplate template, StartPoseSearch.Best best, StartPoseSearch.Settings settings) {
        if (!best.found) {
            sb.append("  ").append(label).append(": none. ").append(best.reason).append("\n");
            return;
        }
        sb.append("  ").append(label).append(": ").append(describeStart(template, best.start, settings));
        if (!Double.isNaN(best.standardSeconds)) {
            sb.append(String.format(Locale.ROOT, ", saves %.1f s against the standard start", best.secondsSaved()));
        }
        sb.append("\n      place it: ").append(StartPlacement.placementText(best.start, Alliance.RED)).append("\n");
    }

    /** Prints the table (one family if its id is given); run {@code tools/start-shortcuts.sh [id]}. */
    public static void main(String[] args) {
        System.out.println(table(StartPoseSearch.Settings.standard(), args.length > 0 ? args[0] : null));
    }
}
