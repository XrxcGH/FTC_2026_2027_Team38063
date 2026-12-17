package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.field.HiveSolid;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;

/**
 * Checks a route against the field geometry and the AUTO rules (TU12, 2026-12-05) and reports every finding as an {@link Issue}. Never throws.
 * One numbered section per check below. Legs are swept by {@link Sweep}; HIVE tips (G417, G409) are checked in {@link TipRules}.
 */
public final class RouteValidator {
    private static final double EPS = 1e-9;

    private final FieldModel model;
    private final TimingModel timing;

    public RouteValidator() {
        this(new FieldModel(), new TimingModel());
    }

    public RouteValidator(FieldModel model, TimingModel timing) {
        this.model = model;
        this.timing = timing;
    }

    /** Validates a route in its own alliance frame. */
    public List<Issue> validate(AutoRoute route) {
        RouteAnalysis a = RouteAnalysis.of(route, model, timing);
        List<Issue> out = new ArrayList<Issue>();
        checkStart(a, out);
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (!info.skipped) {      // a step only for "no tip seen" is checked with its branch
                checkStep(a, info, out);
            }
        }
        TipRules.check(a, out);
        checkTime(a, out);
        checkEnd(a, out);
        checkLateBranch(a, out);
        checkGiveUpBranch(a, out);
        Collections.sort(out, new Comparator<Issue>() {
            @Override
            public int compare(Issue x, Issue y) {
                int ix = x.stepIndex < 0 ? Integer.MAX_VALUE : x.stepIndex;
                int iy = y.stepIndex < 0 ? Integer.MAX_VALUE : y.stepIndex;
                if (ix != iy) {
                    return ix < iy ? -1 : 1;
                }
                return x.severity.compareTo(y.severity);
            }
        });
        return Collections.unmodifiableList(out);
    }

    /** The first ERROR of the route, or null. Stops early, so it is much quicker than {@link #validate}. */
    public Issue firstError(AutoRoute route) {
        RouteAnalysis a = RouteAnalysis.of(route, model, timing);
        List<Issue> out = new ArrayList<Issue>();
        checkStart(a, out);
        checkTime(a, out);
        checkEnd(a, out);
        Issue found = firstErrorOf(out);
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (found != null) {
                return found;
            }
            if (!info.skipped) {
                checkStep(a, info, out);
            }
            found = firstErrorOf(out);
        }
        if (found != null) {
            return found;
        }
        TipRules.check(a, out);
        checkLateBranch(a, out);
        checkGiveUpBranch(a, out);
        return firstErrorOf(out);
    }

    /** Every per-step check (sections 2 to 4 and 7 to 9). */
    private void checkStep(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        checkMotion(a, info, out);
        checkPollen(a, info, out);
        checkShoot(a, info, out);
        checkPark(a, info, out);
        checkUnplannedMove(info, out);
    }

    private static Issue firstErrorOf(List<Issue> issues) {
        for (Issue i : issues) {
            if (i.isError()) {
                return i;
            }
        }
        return null;
    }

    /** Validates with the default field and timing model. */
    public static List<Issue> check(AutoRoute route) {
        return new RouteValidator().validate(route);
    }

    /** True if no ERROR is among the issues. */
    public static boolean isRunnable(List<Issue> issues) {
        return firstErrorOf(issues) == null;
    }

    // ---- 1. START (G304) ----
    // Footprint in the field and own half, touching a wall. Not in own LOADING ZONE (G304.E), a FLOWER (G304.D) or the HIVE frame (G304.B).

    /** Turns the {@link StartRules} findings (rule G304) into issues of step 1, the START. */
    private void checkStart(RouteAnalysis a, List<Issue> out) {
        boolean overTheLine = false;
        for (StartRules.Finding finding : StartRules.check(a.field(), a.route().startPose())) {
            out.add(finding.error ? error(0, Rule.START_G304, finding.message) : warn(0, Rule.START_G304, finding.message));
            overTheLine |= finding.part == StartRules.Part.OWN_SIDE;
        }
        // At the start G304.A is the rule: touching the line from our side is on our side. Inside the margin there is only a WARN;
        // the first step must then move the robot off the line (checkDeparture). A start over the line is the G304.A finding above.
        Pose2 start = a.route().startPose();
        double margin = AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
        double past = a.field().bodyPastCenterLine(Footprint.of(start));     // in past the line (0 or less: short of it)
        if (!overTheLine && past > EPS) {
            // over by less than the G304.A rounding tolerance: still over the line
            out.add(error(0, Rule.SIDE_G402, "START: the robot outline reaches " + in(past) + " past the center line into the opponent half at "
                    + pose(start) + "; set the edge ON the line, never over it. Going into the other side in AUTO is a MAJOR FOUL"));
        } else if (startInsideLineMargin(a)) {
            double gap = -a.field().bodyPastCenterLine(Footprint.of(start));     // in short of the line
            out.add(warn(0, Rule.SIDE_G402, "START: the robot outline is only " + in(Math.max(0.0, gap)) + " from the center line at "
                    + pose(start) + ", inside the " + in(margin) + " margin (AutoPlanning.Checker.SIDE_LINE_MARGIN_IN). Legal at the start "
                    + "(G304.A: touching the line from our side is on our side): set the edge ON the line, never over it. The first move "
                    + "must take the robot " + in(margin) + " or more off the line; over the line in AUTO is a MAJOR FOUL"));
        }
    }

    /** True if the start is on our side (touching the line is) but closer than {@code SIDE_LINE_MARGIN_IN} to the center line (G304.A allows it). */
    private static boolean startInsideLineMargin(RouteAnalysis a) {
        double past = a.field().bodyPastCenterLine(Footprint.of(a.route().startPose()));     // in past the line (0 or less: short of it)
        return past <= EPS && past + AutoPlanning.Checker.SIDE_LINE_MARGIN_IN > EPS;
    }

    /**
     * The center-line margin a leg must keep (in). Every leg: SIDE_LINE_MARGIN_IN. Only the move of step 1 from a start inside the
     * margin: never closer to the line than the start (it is leaving the line); {@link #checkDeparture} wants the margin at its end.
     */
    private static double lineMarginFor(RouteAnalysis a, RouteAnalysis.StepInfo info, DrivePath leg) {
        double margin = AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
        if (info.index != 1 || leg != (info.path != null ? info.path : info.approach) || !startInsideLineMargin(a)) {
            return margin;
        }
        double gap = -a.field().bodyPastCenterLine(Footprint.of(a.route().startPose()));
        return Math.max(0.0, Math.min(margin, gap));
    }

    /**
     * A start inside the center-line margin: step 1 must be a move that ends with the whole robot SIDE_LINE_MARGIN_IN or more on our
     * side. A wait or a volley at the start would hold the robot on the line.
     */
    private void checkDeparture(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        if (info.index != 1 || !startInsideLineMargin(a)) {
            return;
        }
        double margin = AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
        DrivePath leg = info.path != null ? info.path : info.approach;
        if (leg == null) {
            out.add(error(info.index, Rule.SIDE_G402, describe(info) + ": the robot starts inside the " + in(margin) + " center-line margin "
                    + "and this step does not move it off the line. Make step 1 a move that ends " + in(margin) + " or more from the line "
                    + "(AutoPlanning.Checker.SIDE_LINE_MARGIN_IN): in AUTO the WHOLE robot stays on its side"));
            return;
        }
        Pose2 end = leg.end();
        double past = a.field().bodyPastCenterLine(Footprint.of(end));
        if (past + margin > EPS) {
            out.add(error(info.index, Rule.SIDE_G402, describe(info) + ": the first move from a start on the center line ends only "
                    + in(Math.max(0.0, -past)) + " from the line at " + pose(end) + "; it must end " + in(margin) + " or more from it "
                    + "(AutoPlanning.Checker.SIDE_LINE_MARGIN_IN)"));
        }
    }

    // ---- 2 and 3. every leg: field, HIVE, FLOWERS, sides ----
    // Footprint stays in the field, out of the HIVE frame and FLOWER plates (9.2, G418, G417, G409). Center AND whole outline stay on
    // own side, the outline SIDE_LINE_MARGIN_IN from the line (G402, AUTO opponent interference).
    // Exceptions: a FLOWER collect (its front may touch that FLOWER's plate, its shovel goes under it; see checkCollect) and a DRIVE
    // with allowUnderHive (HIVE_LANE_MARGIN_IN to spare).

    private void checkMotion(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        checkDeparture(a, info, out);
        FlowerCollectPlan collect = info.collect;
        DrivePath leg = info.path != null ? info.path : info.approach;
        if (leg != null) {
            // a DRIVE or the implicit move to a pose: the whole robot is checked
            checkLeg(a, info, leg, describe(info), null, out);
        }
        if (collect != null) {
            // the collect: the straight drive in and back-out with the shovel out; only here may the front touch this FLOWER's plate
            String pickup = describeStep(info);
            checkLeg(a, info, collect.driveIn, pickup + ", the straight drive in with the shovel out", collect, out);
            checkLeg(a, info, collect.backOut, pickup + ", the straight back-out with the shovel out", collect, out);
            checkCollect(a, info, collect, out);
        }
        StraightPickup straight = info.straightPickup;
        if (straight != null) {
            // GARDEN or floor: the straight drive in (intake on) and the straight back-out to the line-up pose. The GARDEN wiggle
            // backs up and drives in again on the same line, never past the pick-up pose or behind the line-up pose, so these two sweeps cover it.
            String pickup = describeStep(info);
            checkLeg(a, info, straight.approach, pickup + ", the straight drive in to the pick-up pose", null, out);
            checkLeg(a, info, straight.retreatPath, pickup + ", the straight back-out to the line-up pose", null, out);
        }
    }

    /** Sweeps every rule over one leg ({@link LegSweeps}). With a {@code collect}, the shovel is out and that FLOWER may be touched. */
    private void checkLeg(RouteAnalysis a, RouteAnalysis.StepInfo info, DrivePath leg, String what, FlowerCollectPlan collect,
                          List<Issue> out) {
        final AllianceField f = a.field();
        // only the planned path of a DRIVE may use the lane under the HIVE
        final boolean underHive = info.step instanceof Step.Drive && ((Step.Drive) info.step).allowsUnderHive() && leg == info.path;
        final HiveSolid solid = f.model().hiveSolid();
        final double laneMargin = AutoPlanning.Checker.HIVE_LANE_MARGIN_IN;
        final double fieldTol = AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN;
        double jumpArc = leg.headingJumpArc();
        if (!Double.isNaN(jumpArc)) {
            // a heading jump cannot be swept: report only that
            out.add(pathShapeError(info, what, leg.poseAt(jumpArc)));
            return;
        }
        final double lineMargin = lineMarginFor(a, info, leg);
        LegSweeps sweeps = LegSweeps.run(f, leg, collect, underHive, lineMargin);
        Sweep.Result bounds = sweeps.bounds;
        Sweep.Result hive = sweeps.hive;
        Sweep.Result side = sweeps.side;
        Sweep.Result[] flowers = sweeps.flowers;

        Pose2 unprovable = sweeps.unprovablePose();
        if (unprovable != null) {
            out.add(pathShapeError(info, what, unprovable));       // a gap that could not be proven clear
        }
        if (bounds.broken()) {
            out.add(error(info.index, Rule.FIELD_BOUNDS, what + ": the robot footprint leaves the field by up to "
                    + in(bounds.worst + fieldTol + EPS) + " (first at " + pose(bounds.firstPose) + "); a robot cannot drive or turn through"
                    + " a wall"));
        }
        if (hive.broken() && underHive) {
            out.add(error(info.index, Rule.HIVE_KEEPOUT, what + ": the robot footprint comes within " + in(laneMargin) + " of the HIVE's foot bars or"
                    + " leg stubs (it may drive under the HIVE, along the lane between the feet, but it needs " + in(laneMargin)
                    + " to spare on both sides) from " + in(hive.firstArc) + " to " + in(hive.lastArc) + " along the move, first at "
                    + pose(hive.firstPose) + "; the lane is " + in(solid.narrowestLane()[1] - solid.narrowestLane()[0]) + " wide where the leg stubs"
                    + " narrow it, x " + in(solid.narrowestLane()[0]) + " to " + in(solid.narrowestLane()[1])));
        } else if (hive.broken()) {
            out.add(error(info.index, Rule.HIVE_KEEPOUT, what + ": the robot footprint enters the HIVE frame keep-out ("
                    + "frame + " + in(AutoPlanning.Checker.HIVE_KEEPOUT_MARGIN_IN) + ") from "
                    + in(hive.firstArc) + " to " + in(hive.lastArc) + " along the move, first at " + pose(hive.firstPose)
                    + "; a robot is kept out of the whole HIVE unless the DRIVE says allowUnderHive"));
        }
        for (int i = 0; i < flowers.length; i++) {
            if (flowers[i].broken() && collect != null && collect.flower == i) {
                out.add(error(info.index, Rule.FLOWER_COLLECT, what + ": the robot's front goes over the plate of FLOWER " + (i + 1)
                        + " it collects, by up to " + in(flowers[i].worst + EPS) + " (first at " + pose(flowers[i].firstPose)
                        + "); only the shovel goes under the FLOWER, the front stops at the plate edge"));
            } else if (flowers[i].broken()) {
                out.add(error(info.index, Rule.FLOWER_KEEPOUT, what + ": the robot footprint comes within "
                        + in(AutoPlanning.Checker.FLOWER_KEEPOUT_MARGIN_IN) + " of the plate of FLOWER " + (i + 1) + " (first at "
                        + pose(flowers[i].firstPose) + "); only a FLOWER collect may bring the front up to the plate of the FLOWER it collects"));
            }
        }
        if (sweeps.shovelBounds.broken()) {
            out.add(error(info.index, Rule.FIELD_BOUNDS, what + ": the extended shovel leaves the field by up to "
                    + in(sweeps.shovelBounds.worst + fieldTol + EPS) + " (first at " + pose(sweeps.shovelBounds.firstPose) + ")"));
        }
        if (sweeps.shovelHive.broken()) {
            out.add(error(info.index, Rule.HIVE_KEEPOUT, what + ": the extended shovel enters the HIVE frame keep-out (first at "
                    + pose(sweeps.shovelHive.firstPose) + ")"));
        }
        for (int i = 0; i < sweeps.shovelFlowers.length; i++) {
            if (sweeps.shovelFlowers[i].broken()) {
                out.add(error(info.index, Rule.FLOWER_KEEPOUT, what + ": the extended shovel runs into the plate of FLOWER " + (i + 1)
                        + " (first at " + pose(sweeps.shovelFlowers[i].firstPose) + "); it may only go under the FLOWER it collects"));
            }
        }
        if (side.broken()) {
            out.add(error(info.index, Rule.SIDE_G402, what + ": the robot center crosses the center line into the opponent"
                    + " half by up to " + in(side.worst + EPS) + " (first at " + pose(side.firstPose) + "); in AUTO a "
                    + a.route().alliance() + " robot must stay on its own side"));
        } else if (sweeps.sideBody.broken()) {
            // the center is fine but a corner reaches over: still on the other alliance's side
            double margin = AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
            double past = sweeps.sideBody.worst - lineMargin + EPS;      // in past the line (0 or less: short of it, but inside the margin)
            String how = past > 0.0 ? "reaches " + in(past) + " past the center line into the opponent half"
                    : "comes within " + in(-past) + " of the center line";
            out.add(error(info.index, Rule.SIDE_G402, what + ": the robot outline " + how + " (first at " + pose(sweeps.sideBody.firstPose)
                    + "); in AUTO columns A-C are red and D-F blue, so the WHOLE robot stays at least " + in(margin) + " on the "
                    + a.route().alliance() + " side (AutoPlanning.Checker.SIDE_LINE_MARGIN_IN). Going into the other side is a MAJOR FOUL"));
        }
    }

    /** The ERROR for a leg whose heading jumps near {@code at}: no robot can follow it. */
    private Issue pathShapeError(RouteAnalysis.StepInfo info, String what, Pose2 at) {
        return error(info.index, Rule.PATH_SHAPE, what + ": the robot's heading JUMPS near " + pose(at) + ", so the robot cannot follow this path and no check can say"
                + " where it is during the jump. A path that turns back on itself does this (a via point past the target, or in a line with it, in a tangent"
                + " mode), and so does a leg that keeps facing a point and drives through that point. A via point only bends the path toward it: it is not a"
                + " point to pass through");
    }

    /**
     * FLOWER collect checks besides the legs: the shovel swings out at the spot, standing still, and swings in at the clear pose
     * while the next step already starts (about Shovel.EXTEND_SEC: its turn on the spot and its first inches); while it swings it
     * reaches {@code Robot.SHOVEL_SWING_REACH_IN} ahead. Nothing but the FLOWER it collects may be there: the field wall, the HIVE
     * keep-out or another FLOWER is an ERROR.
     */
    private void checkCollect(RouteAnalysis a, RouteAnalysis.StepInfo info, FlowerCollectPlan collect, List<Issue> out) {
        AllianceField f = a.field();
        String what = describeStep(info) + " at FLOWER " + (collect.flower + 1);
        Pose2[] poses = {collect.spot, collect.clear};
        String[] names = {"swings out", "swings in"};
        for (int k = 0; k < poses.length; k++) {
            if (k == 1 && poses[1].distanceTo(poses[0]) < EPS) {
                break;      // the same pose: already checked
            }
            List<String> hits = swingHits(f, collect, poses[k]);
            if (!hits.isEmpty()) {
                out.add(error(info.index, Rule.FLOWER_COLLECT, what + ": the shovel " + names[k] + " at " + pose(poses[k]) + " and reaches "
                        + in(BioBuzzConstants.Robot.SHOVEL_SWING_REACH_IN) + " ahead of the robot center, into " + String.join(", ", hits)
                        + "; only the FLOWER it collects may be in front of it"));
            }
        }
        // the next step starts while the shovel swings in: its turn on the spot and the first inches it can drive from rest in that time
        if (info.index + 1 >= a.steps().size()) {
            return;
        }
        RouteAnalysis.StepInfo next = a.step(info.index + 1);
        DrivePath leg = next.path != null ? next.path : next.approach;
        if (leg == null) {
            return;
        }
        double stowSec = BioBuzzConstants.Shovel.EXTEND_SEC;
        double firstIn = Math.min(leg.length(), 0.5 * BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2 * stowSec * stowSec);
        List<Pose2> start = new ArrayList<Pose2>(leg.turnInPlaceSamples(Math.toRadians(SWING_TURN_STEP_DEG)));
        for (double s = 0.0; s <= firstIn + EPS; s += SWING_STEP_IN) {
            start.add(leg.poseAt(Math.min(s, firstIn)));
        }
        for (Pose2 p : start) {
            List<String> hits = swingHits(f, collect, p);
            if (!hits.isEmpty()) {
                out.add(error(next.index, Rule.FLOWER_COLLECT, describe(next) + ": starts while the shovel still swings in after the collect at"
                        + " FLOWER " + (collect.flower + 1) + " (about " + String.format(Locale.ROOT, "%.2f", stowSec) + " s); at " + pose(p) + " the shovel reaches into "
                        + String.join(", ", hits) + ". Start this step straighter or farther from the FLOWER"));
                return;
            }
        }
    }

    /** Sample steps (deg, in) for the shovel swing at the start of the step after a collect (the swing reach is 1.3 in past the robot). */
    private static final double SWING_TURN_STEP_DEG = 2.0;
    private static final double SWING_STEP_IN = 0.25;

    /** What the swinging shovel at {@code p} reaches into: the field wall, the HIVE keep-out or a FLOWER other than the collected one. */
    private static List<String> swingHits(AllianceField f, FlowerCollectPlan collect, Pose2 p) {
        Footprint swing = Footprint.shovelSwing(p);
        List<String> hits = new ArrayList<String>();
        if (swing.signedOvershoot(f.fieldRect()) > AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN + EPS) {
            hits.add("the field wall");
        }
        if (swing.signedGap(f.hiveKeepOut()) < -EPS) {
            hits.add("the HIVE keep-out");
        }
        for (int i = 0; i < f.flowerPlates().size(); i++) {
            if (i != collect.flower && swing.signedGap(f.flowerKeepOut(i)) < -EPS) {
                hits.add("FLOWER " + (i + 1));
            }
        }
        return hits;
    }

    // ---- 4. POLLEN (G407, 10.3.1, G402) ----
    // Start with 4; each FLOWER and GARDEN holds 4. Holding more than 4 or firing more than held is an ERROR. An empty source is a WARN;
    // taking from the other alliance's GARDEN or a FLOWER on the other half is an ERROR (G402).
    // G407 counts SCORING ELEMENTS (POLLEN + NECTAR); our robot only takes POLLEN. A FLOWER collect takes all a FLOWER holds (up to
    // 4), so the robot must come to it EMPTY: holding any POLLEN there is an ERROR.

    private void checkPollen(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        if (info.step instanceof Step.Intake) {
            Step.Intake intake = (Step.Intake) info.step;
            if (info.pollenAfter > GameRules.POLLEN_CAPACITY) {
                out.add(error(info.index, Rule.CAPACITY_G407, describe(info) + ": the robot would hold " + info.pollenAfter
                        + " POLLEN (" + info.pollenBefore + " + " + intake.expectedCount() + "); at most "
                        + GameRules.POLLEN_CAPACITY + " may be controlled at once"));
            }
            if (intake.source() == IntakeSource.FLOWER && info.pollenBefore > 0 && !info.skipped) {
                out.add(error(info.index, Rule.CAPACITY_G407, flowerNotEmptyMessage(describe(info), info.pollenBefore)));
            }
            if (intake.source() == IntakeSource.FLOOR) {
                boolean shotBefore = false;
                for (int i = 0; i < info.index; i++) {
                    shotBefore |= a.step(i).step instanceof Step.Shoot;
                }
                if (!shotBefore) {
                    out.add(warn(info.index, Rule.SOURCE, describe(info) + ": no POLLEN lies on the floor at match start"
                            + " (all 40 are in FLOWERS, GARDENS or robots); a floor intake only finds POLLEN that earlier"
                            + " shots missed or a HIVE tip spilled"));
                }
            } else if (info.sourceName == null) {
                out.add(warn(info.index, Rule.SOURCE, describe(info) + ": the target point " + intake.target() + " is not within "
                        + in(AutoPlanning.Checker.INTAKE_TARGET_MATCH_RADIUS_IN) + " of any "
                        + (intake.source() == IntakeSource.FLOWER ? "FLOWER; there is nothing to collect" : "GARDEN; there is nothing to take")));
            }
            if (info.sourceOffLimits) {
                out.add(error(info.index, Rule.SOURCE, describe(info) + ": takes POLLEN from " + info.sourceName
                        + ", which lies on the opposing side; controlling elements there in AUTO is a MAJOR FOUL (G402)"));
            } else if (info.sourceName != null && info.sourceRemainingBefore >= 0
                    && info.sourceRemainingBefore < intake.expectedCount()) {
                out.add(warn(info.index, Rule.SOURCE, describe(info) + (intake.source() == IntakeSource.FLOWER ? ": expects to collect " : ": expects +")
                        + intake.expectedCount() + " from "
                        + info.sourceName + " but only " + info.sourceRemainingBefore + " POLLEN are left there"));
            }
        } else if (info.step instanceof Step.Shoot) {
            Step.Shoot sh = (Step.Shoot) info.step;
            if (info.pollenBefore <= 0) {
                out.add(error(info.index, Rule.CAPACITY_G407, describe(info) + ": fires " + sh.count()
                        + " POLLEN but the robot holds none"));
            } else if (sh.count() > info.pollenBefore) {
                out.add(error(info.index, Rule.CAPACITY_G407, describe(info) + ": fires " + sh.count()
                        + " POLLEN but the robot holds only " + info.pollenBefore));
            }
        }
    }

    /** G407 ERROR text: a FLOWER collect while the robot still holds {@code held} POLLEN. */
    static String flowerNotEmptyMessage(String what, int held) {
        return what + ": collects a FLOWER while the robot still holds " + held + " POLLEN. A FLOWER holds " + GameRules.FLOWER_POLLEN
                + " and the shovel takes them all at once, so the robot could control more than " + GameRules.POLLEN_CAPACITY
                + " (G407). Come empty: shoot first (the runner skips a collect while the robot holds POLLEN)";
    }

    // ---- 5. time (10.1, 10.4) ----
    // The estimate must fit in 30 s minus TIME_SAFETY_MARGIN_SEC: ERROR beyond 30 s, WARN inside the margin.

    private void checkTime(RouteAnalysis a, List<Issue> out) {
        double total = a.totalSeconds();
        double limit = GameRules.AUTO_DURATION_SEC;
        double margin = AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC;
        // the FLOWER collects after the last volley run SHORT (one wiggle, one jog) when the robot is late, so the park still fits
        double shortSaving = 0.0;
        for (int i = a.steps().size() - 1; i >= 0 && !(a.step(i).step instanceof Step.Shoot); i--) {
            if (a.step(i).collect != null) {
                shortSaving += a.timing().collectShortSavingSec(a.step(i).collect);
            }
        }
        if (total > limit && total - shortSaving <= limit) {
            out.add(warn(-1, Rule.TIME_G401, "the estimated time " + sec(total) + " is longer than the " + sec(limit)
                    + " AUTO period, but the last FLOWER collect runs SHORT when late (" + sec(total - shortSaving) + "), so the robot still parks"));
        } else if (total > limit) {
            out.add(error(-1, Rule.TIME_G401, "the estimated time " + sec(total) + " is longer than the " + sec(limit)
                    + " AUTO period (manual 10.4); the robot would be stopped mid-route"));
        } else if (total > limit - margin) {
            out.add(warn(-1, Rule.TIME_G401, "the estimated time " + sec(total) + " is inside the " + sec(margin)
                    + " safety margin before the " + sec(limit) + " limit; the timing numbers are placeholders"));
        }
    }

    // ---- 5b. late branch ----
    // A wait with a late branch: the legs that start somewhere else once the full-plan steps are skipped get every per-step check,
    // and the late branch must end like the full plan (PARK and LEAVE kept). Its time is checked with the wait (TipRules).

    private void checkLateBranch(RouteAnalysis a, List<Issue> out) {
        RouteAnalysis late = a.latePlan();
        if (late == null) {
            return;
        }
        List<Issue> found = new ArrayList<Issue>();
        for (RouteAnalysis.StepInfo li : late.steps()) {
            RouteAnalysis.StepInfo full = a.step(li.index);
            boolean moved = li.from.distanceTo(full.from) > 1e-6 || Math.abs(li.from.heading - full.from.heading) > 1e-6;
            if (!li.skipped && moved) {
                checkStep(late, li, found);
            }
        }
        checkEnd(late, found);
        int last = late.steps().size() - 1;
        if ((a.park() && !late.park()) || (a.leave() && !late.leave())) {
            found.add(warn(last, Rule.END_POSE, "the late branch ends at " + pose(late.endPose()) + " without the "
                    + (a.park() && !late.park() ? "PARK" : "LEAVE") + " the full plan earns: a late tip must never cost the PARK"));
        }
        String switchText = sec(a.lateAfterSec(a.lateBranchWait()));
        for (Issue i : found) {
            boolean same = false;
            for (Issue o : out) {
                same |= o.stepIndex == i.stepIndex && o.message.equals(i.message);
            }
            if (!same) {
                out.add(new Issue(i.severity, i.stepIndex, i.rule, "LATE BRANCH (tip seen after " + switchText + "): " + i.message));
            }
        }
    }

    // ---- 5c. no-tip branch ----
    // A route with steps only for "no tip seen" (AutoRoute.giveUpOnly): those steps, and the legs that start somewhere else in that
    // branch, get every per-step check, the volley checks and the falling POLLEN check (G409); the branch must end like the full plan.

    private void checkGiveUpBranch(RouteAnalysis a, List<Issue> out) {
        RouteAnalysis g = a.route().hasGiveUpOnlySteps() ? a.giveUpPlan() : null;
        if (g == null) {
            return;
        }
        List<Issue> found = new ArrayList<Issue>();
        for (RouteAnalysis.StepInfo gi : g.steps()) {
            RouteAnalysis.StepInfo full = a.step(gi.index);
            boolean moved = gi.from.distanceTo(full.from) > 1e-6 || Math.abs(gi.from.heading - full.from.heading) > 1e-6;
            if (!gi.skipped && (moved || a.route().giveUpOnly(gi.index))) {
                checkStep(g, gi, found);
            }
        }
        TipRules.checkBranch(g, found);
        checkEnd(g, found);
        int last = g.steps().size() - 1;
        if ((a.park() && !g.park()) || (a.leave() && !g.leave())) {
            found.add(warn(last, Rule.END_POSE, "the no-tip branch ends at " + pose(g.endPose()) + " without the "
                    + (a.park() && !g.park() ? "PARK" : "LEAVE") + " the full plan earns: no tip must never cost the PARK"));
        }
        String giveUpText = "";
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.WaitForTip && giveUpText.isEmpty()) {
                giveUpText = sec(a.effectiveGiveUpSec(info));
            }
        }
        for (Issue i : found) {
            boolean same = false;
            for (Issue o : out) {
                same |= o.stepIndex == i.stepIndex && o.message.endsWith(i.message);
            }
            if (!same) {
                out.add(new Issue(i.severity, i.stepIndex, i.rule, "NO TIP BRANCH (no tip seen by " + giveUpText + "): " + i.message));
            }
        }
    }

    // ---- 6. end pose ----
    // Ending inside the HIVE frame box is an ERROR (team rule, not a manual rule). Reaching over the center line is caught by the leg sweep (G402).
    // In the LOADING ZONE within LEAVE_WALL_MARGIN_IN of a wall: PARK counts but LEAVE is lost (QA21), a WARN.

    private void checkEnd(RouteAnalysis a, List<Issue> out) {
        AllianceField f = a.field();
        int last = a.steps().size() - 1;
        Pose2 end = a.endPose();
        Footprint fp = Footprint.of(end);
        if (fp.overlaps(f.hiveFrame())) {
            out.add(error(last, Rule.END_POSE, "the route ends at " + pose(end) + " inside the HIVE frame footprint "
                    + f.hiveFrame() + "; team rule: do not end AUTO inside the HIVE frame box, TELEOP would start next to the legs (G417 if it touches them)"));
        }
        if (a.park() && !a.leave()) {
            // QA21: touching any perimeter wall at the end (also in the LOADING ZONE) loses LEAVE
            double margin = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN;
            out.add(warn(last, Rule.LEAVE_QA21, "the robot ends at " + pose(end) + " in the LOADING ZONE but only " + in(Math.max(0.0, a.endWallGapIn()))
                    + " from the " + a.endNearestWall() + ": PARK (" + GameRules.PARK_POINTS + ") still counts, but a robot that touches ANY wall at the end of AUTO,"
                    + " the one inside the LOADING ZONE too, loses its LEAVE (" + GameRules.LEAVE_POINTS + ", FIRST's Q&A QA21). To claim both, end"
                    + " " + in(margin) + " or more off every wall: the zone is " + in(FieldGeometry.RED_LOADING_ZONE_X_MAX_IN - FieldGeometry.RED_LOADING_ZONE_X_MIN_IN)
                    + " deep, so a robot standing " + in(margin) + " off its wall still reaches " + in(FieldGeometry.RED_LOADING_ZONE_X_MAX_IN - margin)
                    + " into it"));
        }
        // a body over the center line at the end is already a G402 ERROR of the last leg (section 2 and 3)
    }

    // ---- 7. SHOOT pose and target ----
    // WARN unless the launch point is on the open side of the cell, SHOOT_STANDOFF_MIN_IN to SHOOT_STANDOFF_MAX_IN from its aim point,
    // with the back within SHOOT_AIM_TOLERANCE_DEG of it (G417). Whether the cell is UP is checked in TipRules.

    private void checkShoot(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        if (!(info.step instanceof Step.Shoot)) {
            return;
        }
        Step.Shoot sh = (Step.Shoot) info.step;
        if (sh.isAutoPose()) {
            return;     // the solver picks a pose inside the standoff band
        }
        CellSpec cell = a.field().cell(info.targetSide);
        Pose2 p = info.shootPose;
        String what = describe(info) + " from " + pose(p);
        if (!RouteShotGeometry.onOpeningSide(p, cell)) {
            out.add(warn(info.index, Rule.SHOOT_POSE, what + ": the launch point is on the wrong side of the HIVE; the "
                    + cell + " opens toward " + (cell.side == Side.AUDIENCE ? "the audience wall" : "the rear wall")));
        }
        double d = RouteShotGeometry.standoff(p, cell);
        boolean outsideStandoff = d < AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN || d > AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN;
        if (outsideStandoff) {
            out.add(warn(info.index, Rule.SHOOT_POSE, what + ": the launch point is " + in(d) + " from the aim point of the "
                    + cell + "; the standoff band is " + in(AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN) + " to "
                    + in(AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN) + " for the fixed-angle shooter"));
        }
        // Inside the standoff band but outside the robot's own range band (the same test it makes before a volley): it then steps to a spot
        // of its own first, a move the plan leaves out.
        ScoringPlanner planner = new ScoringPlanner(a.field().model(), ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        double range = planner.standAt(p, cell, p).rangeIn;
        if (!outsideStandoff && !planner.inBand(range)) {
            out.add(warn(info.index, Rule.SHOOT_POSE, what + ": the ball leaves " + in(range) + " from the " + cell + ", outside the band the"
                    + " robot shoots from (the shot table less " + in(BioBuzzConstants.Shooter.RANGE_MARGIN_IN) + " at each end), so the volley"
                    + " first steps to a spot of its own: a move the plan leaves out. Move the shooting pose into the band"));
        }
        double aim = Math.toDegrees(RouteShotGeometry.aimError(p, cell));
        if (aim > AutoPlanning.Checker.SHOOT_AIM_TOLERANCE_DEG) {
            out.add(warn(info.index, Rule.SHOOT_POSE, what + ": the back of the robot is " + String.format(Locale.ROOT, "%.0f", aim)
                    + " deg away from the aim point of the " + cell + " (tolerance "
                    + String.format(Locale.ROOT, "%.0f", AutoPlanning.Checker.SHOOT_AIM_TOLERANCE_DEG) + " deg)"));
        }
    }

    // ---- 8. PARK ----
    // Must overlap the own LOADING ZONE (ERROR); less than PARK_MIN_OVERLAP_IN is a WARN (10.5.4).

    private void checkPark(RouteAnalysis a, RouteAnalysis.StepInfo info, List<Issue> out) {
        if (!(info.step instanceof Step.Park)) {
            return;
        }
        Pose2 p = ((Step.Park) info.step).pose();
        Rect zone = a.field().ownLoadingZone();
        Rect clipped = Footprint.of(p).clippedBounds(zone);
        if (clipped == null) {
            out.add(error(info.index, Rule.PARK_ZONE, describe(info) + ": the robot at " + pose(p)
                    + " is not even partly inside the own LOADING ZONE " + zone + "; that earns no PARK (10.5.4)"));
            return;
        }
        double depth = Math.min(clipped.maxX - clipped.minX, clipped.maxY - clipped.minY);
        if (depth < AutoPlanning.Checker.PARK_MIN_OVERLAP_IN) {
            out.add(warn(info.index, Rule.PARK_ZONE, describe(info) + ": the robot at " + pose(p) + " overlaps the LOADING ZONE"
                    + " by only " + in(depth) + "; with the +/-1 in field tolerance a PARK needs at least "
                    + in(AutoPlanning.Checker.PARK_MIN_OVERLAP_IN) + " to be safe (Fig 10-7)"));
        }
    }

    // ---- 9. unplanned moves ----
    // An explicit INTAKE/SHOOT/PARK pose farther than IMPLICIT_MOVE_WARN_IN from the robot's position is a WARN: add a DRIVE.
    // For a GARDEN or floor INTAKE that pose is its line-up pose: the DRIVE ends in front of the POLLEN, never on them.

    private void checkUnplannedMove(RouteAnalysis.StepInfo info, List<Issue> out) {
        if (info.approach == null) {
            return;
        }
        // a FLOWER collect has a derived pose and a planned leg, so it is not an unplanned move
        boolean explicit = (info.step instanceof Step.Intake && info.collect == null) || info.step instanceof Step.Park
                || (info.step instanceof Step.Shoot && !info.shootPoseIsNominal);
        Pose2 target = info.approach.end();
        double d = info.from.distanceTo(target);
        if (explicit && d > AutoPlanning.Checker.IMPLICIT_MOVE_WARN_IN) {
            String what = info.straightPickup != null ? "the line-up pose in front of the POLLEN " : "the pose ";
            out.add(warn(info.index, Rule.IMPLICIT_MOVE, describe(info) + ": " + what + pose(target) + " is " + in(d)
                    + " from where the previous step leaves the robot " + pose(info.from)
                    + "; add a DRIVE so that the path is planned and checked"));
        }
    }

    // ---- helpers ----

    /** "step 3 (INTAKE)": the step by itself. */
    static String describeStep(RouteAnalysis.StepInfo info) {
        return "step " + (info.index + 1) + " (" + info.step.kind() + ")";
    }

    static String describe(RouteAnalysis.StepInfo info) {
        String label = info.step instanceof Step.Drive && !((Step.Drive) info.step).label().isEmpty()
                ? " '" + ((Step.Drive) info.step).label() + "'" : "";
        String suffix = info.path == null && info.approach != null ? ", the move to its pose" : "";
        return "step " + (info.index + 1) + " (" + info.step.kind() + label + suffix + ")";
    }

    static String pose(Pose2 p) {
        return String.format(Locale.ROOT, "(%.1f, %.1f, %.0f deg)", p.x, p.y, p.headingDegrees());
    }

    static String in(double v) {
        return String.format(Locale.ROOT, "%.1f in", v);
    }

    static String sec(double v) {
        return String.format(Locale.ROOT, "%.1f s", v);
    }

    private static Issue error(int step, Rule rule, String message) {
        return new Issue(Severity.ERROR, step, rule, message);
    }

    private static Issue warn(int step, Rule rule, String message) {
        return new Issue(Severity.WARN, step, rule, message);
    }
}
