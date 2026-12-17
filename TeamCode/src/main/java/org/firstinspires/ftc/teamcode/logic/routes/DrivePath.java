package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * One DRIVE leg: a line or Bezier curve (via points = control points) plus the robot heading at every point ({@link HeadingMode}).
 * Starts at {@code from} (end pose of the previous step); a different heading there means a turn in place first.
 */
public final class DrivePath {
    private static final double TINY = 1e-9;
    /** Numeric guard: the heading cut loop never halves one interval more often than this. */
    private static final int MAX_CUT_DEPTH = 24;
    /** Numeric guard: rounding noise when two headings are compared, radians. */
    private static final double TINY_ANGLE = 1e-6;
    // Curve table: nodes per inch of the control polygon (within the min and max table size). Numeric resolution, not a tuning knob.
    private static final double TABLE_NODES_PER_IN = 4.0;
    private static final int TABLE_MIN_NODES = 64;
    private static final int TABLE_MAX_NODES = 4000;
    // Closest-point search: a coarse pass every NEAREST_STEP_IN (at least NEAREST_MIN_SAMPLES points), then NEAREST_REFINE_ROUNDS of
    // ternary search (each keeps 2/3 of the interval). Numeric resolution, not tuning knobs.
    private static final double NEAREST_STEP_IN = 0.5;
    private static final int NEAREST_MIN_SAMPLES = 8;
    private static final int NEAREST_REFINE_ROUNDS = 20;
    private static final double THIRD = 1.0 / 3.0;

    private final Pose2 from;
    private final List<Point2> control;
    private final HeadingMode mode;
    private final Pose2 target;
    private final Point2 facePoint;
    private final boolean faceWithBack;
    /** LINEAR only: the whole turn along the leg (rad, + = counter-clockwise); normally the short way. */
    private final double linearTurn;
    /** How the leg brakes at its end. */
    private final LegStop stop;
    /** PathPlanner extras: rotation targets, point-towards zones, speed zones, event markers. */
    private final PathPlan plan;
    // curve table: parameter t and arc length s (inches) at each node
    private final double[] tTable;
    private final double[] sTable;
    private final double length;
    /** {@link #headingJumpArc()}, worked out on first use. */
    private boolean jumpKnown;
    private double jumpArc = Double.NaN;

    private DrivePath(Pose2 from, List<Point2> control, HeadingMode mode, Pose2 target, Point2 facePoint,
                      boolean faceWithBack, double linearTurn, LegStop stop, PathPlan plan) {
        this.from = from;
        this.plan = plan == null ? PathPlan.NONE : plan;
        this.linearTurn = linearTurn;
        this.stop = stop;
        this.control = Collections.unmodifiableList(new ArrayList<Point2>(control));
        this.mode = mode;
        this.target = target;
        this.facePoint = facePoint;
        this.faceWithBack = faceWithBack;

        double polyLength = 0.0;
        for (int i = 1; i < control.size(); i++) {
            polyLength += control.get(i - 1).distanceTo(control.get(i));
        }
        int n = (int) Math.max(TABLE_MIN_NODES, Math.min(TABLE_MAX_NODES, Math.ceil(polyLength * TABLE_NODES_PER_IN)));
        tTable = new double[n + 1];
        sTable = new double[n + 1];
        Point2 prev = bezier(0.0);
        for (int i = 1; i <= n; i++) {
            double t = (double) i / n;
            Point2 p = bezier(t);
            tTable[i] = t;
            sTable[i] = sTable[i - 1] + prev.distanceTo(p);
            prev = p;
        }
        length = sTable[n];
    }

    /** The path of a DRIVE step, beginning at {@code from}. A LINEAR leg turns the short way. */
    public static DrivePath of(Pose2 from, Step.Drive step) {
        return of(from, step, Double.NaN);
    }

    /**
     * As {@link #of(Pose2, Step.Drive)}, but a LINEAR leg turns the way closest to {@code plannedTurnRad} (rad, + = counter-clockwise;
     * NaN = the short way). A turn near 180 deg then goes the planned way even if the measured start heading is a little off.
     */
    public static DrivePath of(Pose2 from, Step.Drive step, double plannedTurnRad) {
        List<Point2> pts = new ArrayList<Point2>();
        pts.add(new Point2(from.x, from.y));
        pts.addAll(step.via());
        pts.add(new Point2(step.target().x, step.target().y));
        double turn = Angles.error(from.heading, step.target().heading);
        if (!Double.isNaN(plannedTurnRad)) {
            // the same end heading, a full turn more or less, whichever is closest to the plan
            double best = turn;
            for (double k = -1.0; k <= 1.0; k += 1.0) {
                double t = turn + k * 2.0 * Math.PI;
                if (Math.abs(t - plannedTurnRad) < Math.abs(best - plannedTurnRad)) {
                    best = t;
                }
            }
            turn = best;
        }
        return new DrivePath(from, pts, step.mode(), step.target(), step.facePoint(), step.faceWithBack(), turn, step.stop(), step.plan());
    }

    /** A straight move with the heading turning evenly: the implicit move to reach an INTAKE, SHOOT or PARK pose. */
    public static DrivePath straight(Pose2 from, Pose2 to) {
        List<Point2> pts = new ArrayList<Point2>();
        pts.add(new Point2(from.x, from.y));
        pts.add(new Point2(to.x, to.y));
        return new DrivePath(from, pts, HeadingMode.LINEAR, to, null, false, Angles.error(from.heading, to.heading), LegStop.AUTO, PathPlan.NONE);
    }

    /** Arc length of the whole path in inches. */
    public double length() {
        return length;
    }

    /** FACE_POINT only: the field point the robot keeps facing (null for other modes). */
    public Point2 facePoint() {
        return facePoint;
    }

    /** FACE_POINT only: true if the robot's BACK (the shooter), not its front, faces {@link #facePoint()}. */
    public boolean facesWithBack() {
        return faceWithBack;
    }

    public HeadingMode mode() {
        return mode;
    }

    /** LINEAR only: the whole turn along the leg (rad, + = counter-clockwise). */
    public double linearTurnRadians() {
        return linearTurn;
    }

    /** How the leg brakes at its end (see {@link Step.Drive#stop()}). */
    public LegStop stop() {
        return stop;
    }

    /** The PathPlanner extras of the leg ({@link PathPlan#NONE} if none). */
    public PathPlan plan() {
        return plan;
    }

    /** Share (0-1) of the leg done at arc length s: 0 = start, 1 = end. */
    public double shareAt(double s) {
        return length < TINY ? 1.0 : Math.max(0.0, Math.min(1.0, s / length));
    }

    /** Arc length (in) of the point on the leg closest to {@code p}: checked every 0.5 in, then refined. */
    public double nearestArc(Point2 p) {
        if (length < TINY) {
            return 0.0;
        }
        int n = (int) Math.max(NEAREST_MIN_SAMPLES, Math.ceil(length / NEAREST_STEP_IN));
        double best = 0.0;
        double bestD = Double.POSITIVE_INFINITY;
        for (int i = 0; i <= n; i++) {
            double s = length * i / n;
            double d = pointAt(s).distanceTo(p);
            if (d < bestD) {
                bestD = d;
                best = s;
            }
        }
        // refine inside the two neighbours
        double lo = Math.max(0.0, best - length / n);
        double hi = Math.min(length, best + length / n);
        for (int k = 0; k < NEAREST_REFINE_ROUNDS; k++) {
            double a = lo + (hi - lo) * THIRD;
            double b = hi - (hi - lo) * THIRD;
            if (pointAt(a).distanceTo(p) <= pointAt(b).distanceTo(p)) {
                hi = b;
            } else {
                lo = a;
            }
        }
        return (lo + hi) / 2.0;
    }

    /** The control polygon: the start point, the via points, the end point. */
    public List<Point2> controlPoints() {
        return control;
    }

    /** Degree: 1 = straight line, 2 = quadratic Bezier (one via point), 3 = cubic, ... */
    public int degree() {
        return control.size() - 1;
    }

    private Point2 bezier(double t) {
        int n = control.size();
        double[] xs = new double[n];
        double[] ys = new double[n];
        for (int i = 0; i < n; i++) {
            xs[i] = control.get(i).x;
            ys[i] = control.get(i).y;
        }
        return deCasteljau(xs, ys, t);
    }

    /** The derivative of the Bezier at t (not normalized). */
    private Point2 derivative(double t) {
        int n = control.size() - 1;      // degree
        if (n < 1) {
            return new Point2(0, 0);
        }
        // derivative control points: n * (P[i+1] - P[i]), a Bezier of degree n-1
        double[] xs = new double[n];
        double[] ys = new double[n];
        for (int i = 0; i < n; i++) {
            xs[i] = n * (control.get(i + 1).x - control.get(i).x);
            ys[i] = n * (control.get(i + 1).y - control.get(i).y);
        }
        return deCasteljau(xs, ys, t);
    }

    /** The point at t of the Bezier with these control points (de Casteljau). Overwrites the arrays. */
    private static Point2 deCasteljau(double[] xs, double[] ys, double t) {
        for (int level = xs.length - 1; level > 0; level--) {
            for (int i = 0; i < level; i++) {
                xs[i] += (xs[i + 1] - xs[i]) * t;
                ys[i] += (ys[i + 1] - ys[i]) * t;
            }
        }
        return new Point2(xs[0], ys[0]);
    }

    /** The curve parameter t at arc length s (clamped to the path). */
    private double tAt(double s) {
        if (length < TINY) {
            return 0.0;
        }
        double c = Math.max(0.0, Math.min(length, s));
        int lo = 0;
        int hi = sTable.length - 1;
        while (hi - lo > 1) {
            int mid = (lo + hi) >>> 1;
            if (sTable[mid] <= c) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        double span = sTable[hi] - sTable[lo];
        double f = span < TINY ? 0.0 : (c - sTable[lo]) / span;
        return tTable[lo] + f * (tTable[hi] - tTable[lo]);
    }

    /** The point at arc length s (clamped to [0, length]). */
    public Point2 pointAt(double s) {
        return bezier(tAt(s));
    }

    /** Direction of travel at arc length s (radians); the previous heading if the path has no length. */
    private double travelDirection(double s) {
        if (length < TINY) {
            return from.heading;
        }
        double t = tAt(s);
        Point2 d = derivative(t);
        if (Math.hypot(d.x, d.y) < 1e-6) {
            // control points coincide at this end: use a point slightly further along
            double back = Math.max(0.0, s - 0.5);
            double fwd = Math.min(length, s + 0.5);
            Point2 a = bezier(tAt(back));
            Point2 b = bezier(tAt(fwd));
            d = new Point2(b.x - a.x, b.y - a.y);
            if (Math.hypot(d.x, d.y) < 1e-9) {
                return from.heading;
            }
        }
        return Math.atan2(d.y, d.x);
    }

    /** Direction the robot moves at arc length s (radians, field frame); the previous heading if the path has no length. */
    public double directionAt(double s) {
        return travelDirection(s);
    }

    /**
     * The robot heading (radians) at arc length s. With a plan (like PathPlanner): inside a point-towards zone the robot faces its
     * point; elsewhere it turns evenly (the short way) between the start heading, the rotation targets, the zone edges and the end
     * heading of the heading mode.
     */
    public double headingAt(double s) {
        if (!plan.steersHeading() || length < TINY) {
            return modeHeadingAt(s);
        }
        double f = shareAt(s);
        PathPlan.PointTowardsZone zone = plan.zoneAt(f);
        if (zone != null) {
            return facing(pointAt(s), zone.point, zone.withBack, modeHeadingAt(s));
        }
        // the key headings just before and just after f
        double f0 = 0.0;
        double h0 = modeHeadingAt(0.0);
        double f1 = 1.0;
        double h1 = modeHeadingAt(length);
        for (PathPlan.RotationTarget t : plan.rotationTargets()) {
            if (t.at <= f && t.at >= f0) {
                f0 = t.at;
                h0 = t.headingRad;
            }
            if (t.at >= f && t.at <= f1) {
                f1 = t.at;
                h1 = t.headingRad;
            }
        }
        for (PathPlan.PointTowardsZone z : plan.pointTowardsZones()) {
            if (z.to <= f && z.to >= f0) {
                f0 = z.to;
                h0 = facing(pointAt(z.to * length), z.point, z.withBack, h0);
            }
            if (z.from >= f && z.from <= f1) {
                f1 = z.from;
                h1 = facing(pointAt(z.from * length), z.point, z.withBack, h1);
            }
        }
        double share = f1 - f0 < 1e-9 ? 1.0 : (f - f0) / (f1 - f0);
        return Angles.normalize(h0 + Angles.error(h0, h1) * share);
    }

    /** Heading (rad) that points the front (or back) from {@code p} at {@code point}; {@code fallback} if they are the same spot. */
    private static double facing(Point2 p, Point2 point, boolean withBack, double fallback) {
        if (p.distanceTo(point) < TINY) {
            return fallback;
        }
        double toPoint = Math.atan2(point.y - p.y, point.x - p.x);
        return Angles.normalize(withBack ? toPoint + Math.PI : toPoint);
    }

    /** The heading (rad) of the heading mode alone at arc length s, without the plan. */
    private double modeHeadingAt(double s) {
        double frac = length < TINY ? 1.0 : Math.max(0.0, Math.min(1.0, s / length));
        switch (mode) {
            case TANGENT:
                return Angles.normalize(travelDirection(s));
            case REVERSE_TANGENT:
                return Angles.normalize(travelDirection(s) + Math.PI);
            case LINEAR:
                return Angles.normalize(from.heading + linearTurn * linearTurnShare(frac));
            case CONSTANT:
                return target.heading;
            case FACE_POINT: {
                Point2 p = pointAt(s);
                if (p.distanceTo(facePoint) < TINY) {
                    return from.heading;
                }
                double toPoint = Math.atan2(facePoint.y - p.y, facePoint.x - p.x);
                return Angles.normalize(faceWithBack ? toPoint + Math.PI : toPoint);
            }
            default:
                throw new IllegalStateException("unhandled heading mode " + mode);
        }
    }

    /**
     * Share (0-1) of a LINEAR leg's turn done at {@code frac} (0-1) of the leg: the turn ends at AutoPlanning.Run.LINEAR_TURN_DONE_SHARE
     * of the leg, then the heading holds. The robot (PedroDrive) and the plan use the same.
     */
    /** Smallest turn-done share (0-1) used, so a bad setting never asks for the whole turn at the start. */
    private static final double MIN_TURN_DONE_SHARE = 0.05;

    public static double linearTurnShare(double frac) {
        double done = Math.max(MIN_TURN_DONE_SHARE, Math.min(1.0, AutoPlanning.Run.LINEAR_TURN_DONE_SHARE));
        return Math.max(0.0, Math.min(1.0, frac / done));
    }

    public Pose2 poseAt(double s) {
        Point2 p = pointAt(s);
        return new Pose2(p.x, p.y, headingAt(s));
    }

    /** The start pose of the leg: the start point with the heading the leg wants there. */
    public Pose2 start() {
        return poseAt(0.0);
    }

    /** The pose at the end of the leg (the end heading follows from the heading mode). */
    public Pose2 end() {
        return poseAt(length);
    }

    /** Size of the turn in place before the leg starts moving (radians, no sign): previous heading to heading at s = 0. */
    public double preTurnRadians() {
        return Math.abs(Angles.error(from.heading, headingAt(0.0)));
    }

    /** Poses at the start point while the robot turns in place, every {@code stepRadians}; empty if no turn is needed. */
    public List<Pose2> turnInPlaceSamples(double stepRadians) {
        List<Pose2> out = new ArrayList<Pose2>();
        double total = preTurnSignedRadians();
        if (Math.abs(total) < TINY) {
            return out;
        }
        int n = (int) Math.ceil(Math.abs(total) / stepRadians);
        Point2 p0 = pointAt(0.0);
        for (int i = 1; i <= n; i++) {
            out.add(new Pose2(p0.x, p0.y, from.heading + total * i / n));
        }
        return out;
    }

    /** Turn in place before the leg (radians, positive = counter-clockwise). Zero if the robot already faces the right way. */
    public double preTurnSignedRadians() {
        return Angles.error(from.heading, headingAt(0.0));
    }

    /** The pose at the start point after {@code turned} radians of the pre-turn (0 = not yet). */
    public Pose2 turnPoseAt(double turned) {
        Point2 p0 = pointAt(0.0);
        double total = preTurnSignedRadians();
        return new Pose2(p0.x, p0.y, from.heading + Math.copySign(turned, total));
    }

    /** All the turning of the leg (radians): the turn in place plus every heading change along the way. */
    public double totalTurnRadians() {
        double total = preTurnRadians();
        double prev = headingAt(0.0);
        List<Pose2> samples = sample(1.0);
        for (Pose2 p : samples) {
            total += Math.abs(Angles.error(prev, p.heading));
            prev = p.heading;
        }
        return total;
    }

    /** Poses along the path every {@code stepIn} inches of arc length, including the start and end. A zero-length path gives one pose. */
    public List<Pose2> sample(double stepIn) {
        if (!(stepIn > 0.0)) {
            throw new IllegalArgumentException("sample step must be > 0");
        }
        return posesAt(sampleArcLengths(stepIn));
    }

    /** Arc lengths (inches) belonging to {@link #sample}, same order. */
    public List<Double> sampleArcLengths(double stepIn) {
        List<Double> out = new ArrayList<Double>();
        if (length < TINY) {
            out.add(0.0);
            return out;
        }
        int n = (int) Math.floor(length / stepIn + 1e-9);
        for (int i = 0; i <= n; i++) {
            out.add(Math.min(length, i * stepIn));
        }
        if (length - n * stepIn > 1e-6) {
            out.add(length);
        }
        return out;
    }

    /**
     * As {@link #sampleArcLengths(double)}, and ALSO cut wherever the heading changes by more than {@code maxHeadingStepRad} (radians).
     * Neighbours are at most {@code stepIn} apart and at most {@code maxHeadingStepRad} apart in heading. Start and end are included.
     */
    public List<Double> sampleArcLengths(double stepIn, double maxHeadingStepRad) {
        if (!(maxHeadingStepRad > 0.0)) {
            throw new IllegalArgumentException("heading step must be > 0");
        }
        List<Double> base = sampleArcLengths(stepIn);
        List<Double> out = new ArrayList<Double>();
        out.add(base.get(0));
        for (int i = 1; i < base.size(); i++) {
            cut(base.get(i - 1), base.get(i), maxHeadingStepRad, out, 0);
            out.add(base.get(i));
        }
        return out;
    }

    /**
     * The arc length (inches) where the heading JUMPS, or NaN if it never does. Cutting cannot fix a jump (a tangent cusp, or driving
     * through the point it must face): nothing can follow such a path.
     */
    public double headingJumpArc() {
        if (!jumpKnown) {
            jumpKnown = true;
            double maxStep = Math.toRadians(AutoPlanning.Checker.TURN_SAMPLE_STEP_DEG);
            List<Double> arcs = sampleArcLengths(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN, maxStep);
            for (int i = 1; i < arcs.size(); i++) {
                double turn = Math.abs(Angles.error(headingAt(arcs.get(i - 1)), headingAt(arcs.get(i))));
                if (turn > maxStep + TINY_ANGLE) {
                    jumpArc = arcs.get(i);
                    break;
                }
            }
        }
        return jumpArc;
    }

    /** Poses at the arc lengths of {@link #sampleArcLengths(double, double)}. */
    public List<Pose2> sample(double stepIn, double maxHeadingStepRad) {
        return posesAt(sampleArcLengths(stepIn, maxHeadingStepRad));
    }

    private List<Pose2> posesAt(List<Double> arcs) {
        List<Pose2> out = new ArrayList<Pose2>();
        for (double s : arcs) {
            out.add(poseAt(s));
        }
        return out;
    }

    /** Adds the arc lengths strictly between a and b so that every gap turns by at most {@code maxStep}. */
    private void cut(double a, double b, double maxStep, List<Double> out, int depth) {
        if (depth >= MAX_CUT_DEPTH || b - a < TINY) {
            return;
        }
        double m = (a + b) / 2.0;
        double first = Angles.error(headingAt(a), headingAt(m));
        double second = Angles.error(headingAt(m), headingAt(b));
        boolean tooBig = Math.abs(first + second) > maxStep || Math.abs(first) > maxStep || Math.abs(second) > maxStep;
        // the heading went one way and came back inside the gap: the ends alone would hide the swing
        boolean wiggle = first * second < 0.0 && Math.abs(first) + Math.abs(second) > maxStep;
        if (!tooBig && !wiggle) {
            return;
        }
        cut(a, m, maxStep, out, depth + 1);
        out.add(m);
        cut(m, b, maxStep, out, depth + 1);
    }
}
