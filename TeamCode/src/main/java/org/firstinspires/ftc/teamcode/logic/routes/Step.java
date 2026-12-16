package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * One immutable AUTO step, written in the RED frame; {@link AutoRoute#forAlliance} makes BLUE by a half turn ({@link Alliance#fromRed}).
 * Pure Java (no FTC or Pedro imports). Create steps with {@link AutoRoute#builder(String)}; the constructors are public only for tests.
 */
public abstract class Step {
    private final StepKind kind;
    private final String note;

    Step(StepKind kind, String note) {
        this.kind = kind;
        this.note = note == null ? "" : note;
    }

    public final StepKind kind() {
        return kind;
    }

    /** Free text for people ("" if none, never null). */
    public final String note() {
        return note;
    }

    /** The same step with a different note. */
    public abstract Step withNote(String note);

    /** The half-turn image of this step about the field center (red <-> blue). */
    abstract Step halfTurn(double fieldSize);

    /** One-line description for lists and tooltips. */
    public abstract String describe();

    private static String fmt(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }

    private static String fmt(Pose2 p) {
        return String.format(Locale.ROOT, "(%.1f, %.1f, %.0f deg)", p.x, p.y, p.headingDegrees());
    }

    private static Pose2 rotate(Pose2 p, double size) {
        return Alliance.BLUE.fromRed(p, size);
    }

    private static Point2 rotate(Point2 p, double size) {
        return p.fromRed(Alliance.BLUE, size);
    }

    /** Where the robot is placed before the match (rule G304 decides which places are legal). */
    public static final class Start extends Step {
        private final Pose2 pose;

        public Start(Pose2 pose, String note) {
            super(StepKind.START, note);
            if (pose == null) {
                throw new IllegalArgumentException("start pose must not be null");
            }
            this.pose = pose;
        }

        public Pose2 pose() {
            return pose;
        }

        @Override
        public Step withNote(String note) {
            return new Start(pose, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            return new Start(rotate(pose, fieldSize), note());
        }

        @Override
        public String describe() {
            return "START at " + fmt(pose);
        }
    }

    /** Follow a path to {@link #target()} (line or Bezier curve). Via points pull the robot toward them but are NOT passed through. */
    public static final class Drive extends Step {
        private final List<Point2> via;
        private final Pose2 target;
        private final HeadingMode mode;
        private final Point2 facePoint;
        private final boolean faceWithBack;
        private final double speedFraction;
        private final String label;
        private final boolean wallContact;
        private final boolean allowUnderHive;
        private final LegStop stop;
        private final PathPlan plan;

        public Drive(List<Point2> via, Pose2 target, HeadingMode mode, Point2 facePoint, boolean faceWithBack,
                     double speedFraction, String label, boolean wallContact, String note) {
            this(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, false, note);
        }

        /** @param allowUnderHive true if this leg may drive UNDER the HIVE between its two foot bars (see {@link #allowsUnderHive()}) */
        public Drive(List<Point2> via, Pose2 target, HeadingMode mode, Point2 facePoint, boolean faceWithBack,
                     double speedFraction, String label, boolean wallContact, boolean allowUnderHive, String note) {
            this(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allowUnderHive, LegStop.AUTO, note);
        }

        /** @param stop how the leg brakes at its end (see {@link #stop()}) */
        public Drive(List<Point2> via, Pose2 target, HeadingMode mode, Point2 facePoint, boolean faceWithBack,
                     double speedFraction, String label, boolean wallContact, boolean allowUnderHive, LegStop stop, String note) {
            this(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allowUnderHive, stop, PathPlan.NONE, note);
        }

        /** @param plan PathPlanner extras: rotation targets, point-towards zones, speed zones, event markers (see {@link #plan()}) */
        public Drive(List<Point2> via, Pose2 target, HeadingMode mode, Point2 facePoint, boolean faceWithBack,
                     double speedFraction, String label, boolean wallContact, boolean allowUnderHive, LegStop stop, PathPlan plan,
                     String note) {
            super(StepKind.DRIVE, note);
            if (target == null || mode == null) {
                throw new IllegalArgumentException("a DRIVE needs a target pose and a heading mode");
            }
            if (mode == HeadingMode.FACE_POINT && facePoint == null) {
                throw new IllegalArgumentException("FACE_POINT needs the point to face");
            }
            if (!(speedFraction > 0.0 && speedFraction <= 1.0)) {
                throw new IllegalArgumentException("speed fraction must be in (0, 1], got " + speedFraction);
            }
            this.via = Collections.unmodifiableList(new ArrayList<Point2>(via));
            this.target = target;
            this.mode = mode;
            this.facePoint = facePoint;
            this.faceWithBack = faceWithBack;
            this.speedFraction = speedFraction;
            this.label = label == null ? "" : label;
            this.wallContact = wallContact;
            this.allowUnderHive = allowUnderHive;
            this.stop = stop == null ? LegStop.AUTO : stop;
            this.plan = plan == null ? PathPlan.NONE : plan;
        }

        /** PathPlanner extras of the leg: where to face on the way, where to slow down, what to start on the way. */
        public PathPlan plan() {
            return plan;
        }

        public Drive withPlan(PathPlan newPlan) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allowUnderHive, stop, newPlan, note());
        }

        /** Bezier control points between the previous end pose and the target (empty = straight line). */
        public List<Point2> via() {
            return via;
        }

        /** Where the leg ends. The heading is used only by LINEAR and CONSTANT; the other modes derive it (Pedro ignores it too). */
        public Pose2 target() {
            return target;
        }

        public HeadingMode mode() {
            return mode;
        }

        /** The point to keep facing, for FACE_POINT only (else null). */
        public Point2 facePoint() {
            return facePoint;
        }

        /** FACE_POINT only: true when the robot's BACK (shooter) keeps pointing at the point. */
        public boolean faceWithBack() {
            return faceWithBack;
        }

        /** Fraction (0, 1] of the cruise speed to drive at. */
        public double speedFraction() {
            return speedFraction;
        }

        /** Optional name of the leg ("" if none). */
        public String label() {
            return label;
        }

        /** True if the leg touches a field wall on purpose (a note only; the wall rule is the same for every leg). */
        public boolean isWallContact() {
            return wallContact;
        }

        /**
         * True if the leg may drive UNDER the HIVE between its foot bars (default false). Never in a spill zone while POLLEN fall (G409).
         * Checked against the exact solid ({@code Checker.HIVE_LANE_MARGIN_IN} to spare). Under a tipping HIVE is fine (user, 2026-12-05).
         */
        public boolean allowsUnderHive() {
            return allowUnderHive;
        }

        /** How the leg brakes at its end: AUTO (gently if it backs with POLLEN), GENTLE (M^2's creep to its hold) or QUICK (out of a partner's way). */
        public LegStop stop() {
            return stop;
        }

        public Drive withStop(LegStop newStop) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allowUnderHive, newStop, plan, note());
        }

        public Drive withVia(List<Point2> newVia) {
            return new Drive(newVia, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allowUnderHive, stop, plan, note());
        }

        public Drive withSpeed(double fraction) {
            return new Drive(via, target, mode, facePoint, faceWithBack, fraction, label, wallContact, allowUnderHive, stop, plan, note());
        }

        public Drive withLabel(String newLabel) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, newLabel, wallContact, allowUnderHive, stop, plan, note());
        }

        public Drive withWallContact(boolean contact) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, label, contact, allowUnderHive, stop, plan, note());
        }

        public Drive withAllowUnderHive(boolean allow) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allow, stop, plan, note());
        }

        @Override
        public Step withNote(String note) {
            return new Drive(via, target, mode, facePoint, faceWithBack, speedFraction, label, wallContact, allowUnderHive, stop, plan, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            List<Point2> v = new ArrayList<Point2>();
            for (Point2 p : via) {
                v.add(rotate(p, fieldSize));
            }
            return new Drive(v, rotate(target, fieldSize), mode, facePoint == null ? null : rotate(facePoint, fieldSize),
                    faceWithBack, speedFraction, label, wallContact, allowUnderHive, stop, plan.halfTurn(fieldSize), note());
        }

        @Override
        public String describe() {
            String name = label.isEmpty() ? "" : " " + label;
            String curve = via.isEmpty() ? "" : " curve(" + via.size() + ")";
            return "DRIVE" + name + " " + mode.name().toLowerCase(Locale.ROOT).replace('_', ' ') + curve
                    + " to " + fmt(target.x) + ", " + fmt(target.y) + (allowUnderHive ? " (may go under the HIVE)" : "")
                    + (plan.isEmpty() ? "" : " " + plan.describe());
        }
    }

    /**
     * Take POLLEN from a source. GARDEN or floor: line up in front of {@link #robotPose()}, drive straight in with the intake on (a GARDEN
     * pick-up of all 4 backs up and drives in again at the wall, no stop), back straight out ({@link StraightPickup}). FLOWER: the
     * shovel COLLECT ({@link FlowerCollectPlan}): centered on the FLOWER, shovel out, straight in, wait with the intake on, straight out.
     * The program derives the FLOWER poses. A FLOWER collect needs an EMPTY robot (G407).
     */
    public static final class Intake extends Step {
        private final IntakeSource source;
        private final Point2 target;
        private final Pose2 robotPose;
        private final double dwellSec;
        private final int expectedCount;

        /**
         * @param robotPose GARDEN or floor: where the robot stands to take the POLLEN. FLOWER: ignored (derived, {@link FlowerCollectPlan})
         * @param dwellSec  GARDEN or floor: seconds at the pose with the intake on. FLOWER: ignored (Shovel.COLLECT_SEC)
         */
        public Intake(IntakeSource source, Point2 target, Pose2 robotPose, double dwellSec, int expectedCount,
                      String note) {
            super(StepKind.INTAKE, note);
            if (source == null || target == null) {
                throw new IllegalArgumentException("an INTAKE needs a source and a target point");
            }
            if (source != IntakeSource.FLOWER && robotPose == null) {
                throw new IllegalArgumentException("a GARDEN or floor INTAKE needs the robot pose to take the POLLEN from");
            }
            if (!(dwellSec >= 0.0)) {
                throw new IllegalArgumentException("dwell seconds must be >= 0, got " + dwellSec);
            }
            if (expectedCount < 1) {
                throw new IllegalArgumentException("expected POLLEN count must be >= 1, got " + expectedCount);
            }
            this.source = source;
            this.target = target;
            this.robotPose = source == IntakeSource.FLOWER ? null : robotPose;
            this.dwellSec = source == IntakeSource.FLOWER ? 0.0 : dwellSec;
            this.expectedCount = expectedCount;
        }

        /** A FLOWER collect at the FLOWER center {@code target}, expecting {@code expectedCount} POLLEN. */
        public static Intake flower(Point2 target, int expectedCount, String note) {
            return new Intake(IntakeSource.FLOWER, target, null, 0.0, expectedCount, note);
        }

        public IntakeSource source() {
            return source;
        }

        /** The point being taken from: a POLLEN, the FLOWER center, or the middle of the GARDEN POLLEN line. */
        public Point2 target() {
            return target;
        }

        /** GARDEN or floor: the robot pose to take it from. FLOWER: null (derived, {@link FlowerCollectPlan}). */
        public Pose2 robotPose() {
            return robotPose;
        }

        /** Seconds at the pose with the intake running (GARDEN or floor). 0 for a FLOWER: its time comes from the collect. */
        public double dwellSec() {
            return dwellSec;
        }

        /**
         * How many POLLEN this step is expected to add to what the robot holds. A FLOWER collect takes what the FLOWER still holds,
         * up to 4 ({@link RouteAnalysis}); this number only feeds the "too few left there" check.
         */
        public int expectedCount() {
            return expectedCount;
        }

        @Override
        public Step withNote(String note) {
            return new Intake(source, target, robotPose, dwellSec, expectedCount, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            return new Intake(source, rotate(target, fieldSize), robotPose == null ? null : rotate(robotPose, fieldSize), dwellSec,
                    expectedCount, note());
        }

        @Override
        public String describe() {
            if (source == IntakeSource.FLOWER) {
                return "INTAKE FLOWER: collect its POLLEN with the shovel (come empty)";
            }
            return "INTAKE " + source + " +" + expectedCount + " from " + fmt(robotPose);
        }
    }

    /** Launch POLLEN at a cell of the own HIVE. Pose null = AUTO: the runtime solver picks it (diagrams use the nominal standoff pose). */
    public static final class Shoot extends Step {
        private final ShootTarget target;
        private final Pose2 pose;
        private final int count;
        private final double fixedSeconds;
        /** Route clock time (s) the volley must be over by, whatever is left to fire; NaN = only the usual limits. */
        private final double endBySec;

        /**
         * @param pose         the shooting pose, or null to let the solver choose (AUTO)
         * @param fixedSeconds if not NaN, how long the whole step takes, s (overrides the timing model)
         */
        public Shoot(ShootTarget target, Pose2 pose, int count, double fixedSeconds, String note) {
            this(target, pose, count, fixedSeconds, Double.NaN, note);
        }

        private Shoot(ShootTarget target, Pose2 pose, int count, double fixedSeconds, double endBySec, String note) {
            super(StepKind.SHOOT, note);
            if (!Double.isNaN(endBySec) && !(endBySec > 0.0)) {
                throw new IllegalArgumentException("the end-by time of a SHOOT is a route-clock time and must be > 0 s, got " + endBySec);
            }
            this.endBySec = endBySec;
            if (target == null) {
                throw new IllegalArgumentException("a SHOOT needs a target");
            }
            if (count < 1) {
                throw new IllegalArgumentException("a SHOOT must fire at least 1 POLLEN, got " + count);
            }
            if (!Double.isNaN(fixedSeconds) && !(fixedSeconds >= 0.0)) {
                throw new IllegalArgumentException("fixed seconds must be >= 0 or NaN, got " + fixedSeconds);
            }
            this.target = target;
            this.pose = pose;
            this.count = count;
            this.fixedSeconds = fixedSeconds;
        }

        public ShootTarget target() {
            return target;
        }

        /** The explicit shooting pose, or null when the solver chooses it at runtime. */
        public Pose2 poseOrNull() {
            return pose;
        }

        public boolean isAutoPose() {
            return pose == null;
        }

        /** Number of POLLEN fired. */
        public int count() {
            return count;
        }

        /** True if the step has a fixed duration that overrides the timing model. */
        public boolean hasFixedSeconds() {
            return !Double.isNaN(fixedSeconds);
        }

        /** The fixed duration in seconds, or NaN if the timing model decides. */
        public double fixedSeconds() {
            return fixedSeconds;
        }

        public Shoot withFixedSeconds(double seconds) {
            return new Shoot(target, pose, count, seconds, endBySec, note());
        }

        /** True if the volley has its own end-by time ({@link #endBySec()}). */
        public boolean hasEndBy() {
            return !Double.isNaN(endBySec);
        }

        /** Route clock time (s) the robot stops this volley, even with POLLEN left to fire; NaN = none. */
        public double endBySec() {
            return endBySec;
        }

        /** The same volley, stopped at {@code routeSec} on the route clock at the latest. */
        public Shoot withEndBy(double routeSec) {
            return new Shoot(target, pose, count, fixedSeconds, routeSec, note());
        }

        @Override
        public Step withNote(String note) {
            return new Shoot(target, pose, count, fixedSeconds, endBySec, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            // A fixed side flips (red audience cell <-> blue rear cell).
            return new Shoot(target.halfTurn(), pose == null ? null : rotate(pose, fieldSize), count, fixedSeconds,
                    endBySec, note());
        }

        @Override
        public String describe() {
            return "SHOOT " + count + " at " + target + (pose == null ? " from the solver's pose" : " from " + fmt(pose))
                    + (hasEndBy() ? ", over by " + fmt(endBySec) + " s on the route clock" : "");
        }
    }

    /** Do nothing for a while (e.g. to let the launcher finish). */
    public static final class Wait extends Step {
        private final double seconds;
        /** Route clock time (s) the wait ends at, or NaN for a plain wait of {@link #seconds}. */
        private final double untilSec;

        public Wait(double seconds, String note) {
            this(seconds, Double.NaN, note);
        }

        private Wait(double seconds, double untilSec, String note) {
            super(StepKind.WAIT, note);
            if (!(seconds >= 0.0)) {
                throw new IllegalArgumentException("wait seconds must be >= 0, got " + seconds);
            }
            if (!Double.isNaN(untilSec) && !(untilSec >= 0.0)) {
                throw new IllegalArgumentException("wait-until time must be >= 0 s, got " + untilSec);
            }
            this.seconds = seconds;
            this.untilSec = untilSec;
        }

        /** Waits until the route clock reads {@code routeSec} (s); no wait if it is already later. */
        public static Wait until(double routeSec, String note) {
            return new Wait(0.0, routeSec, note);
        }

        /** Seconds of a plain wait (0 for a wait-until). */
        public double seconds() {
            return seconds;
        }

        /** True if the wait ends at a route clock time ({@link #untilSec}), not after a number of seconds. */
        public boolean isUntil() {
            return !Double.isNaN(untilSec);
        }

        /** Route clock time (s) a wait-until ends at; NaN for a plain wait. */
        public double untilSec() {
            return untilSec;
        }

        /** Seconds this wait takes if it starts at route time {@code nowSec} (s). */
        public double secondsFrom(double nowSec) {
            return isUntil() ? Math.max(0.0, untilSec - nowSec) : seconds;
        }

        @Override
        public Step withNote(String note) {
            return new Wait(seconds, untilSec, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            return this;
        }

        @Override
        public String describe() {
            return isUntil() ? "WAIT until " + fmt(untilSec) + " s" : "WAIT " + fmt(seconds) + " s";
        }
    }

    /**
     * Stand still until the camera sees the HIVE tip UP and steady (partner tips first, {@link FirstTip#PARTNER}).
     * {@code giveUpSec} is a DEADLINE (s on the route clock): then it skips the volleys that need the tip. Time alone never shoots (G417).
     */
    public static final class WaitForTip extends Step {
        private final double giveUpSec;
        /** True = the latest give-up counts to the end of AUTO, not to the time budget (see {@link #giveUpByAutoEnd()}). */
        private final boolean byAutoEnd;
        /** Route time (s) after which a confirmed tip takes the LATE branch (see {@link #lateAfterSec()}); NaN = no late branch. */
        private final double lateAfterSec;

        public WaitForTip(double giveUpSec, String note) {
            this(giveUpSec, false, Double.NaN, note);
        }

        private WaitForTip(double giveUpSec, boolean byAutoEnd, double lateAfterSec, String note) {
            super(StepKind.WAIT_FOR_TIP, note);
            this.byAutoEnd = byAutoEnd;
            if (!(giveUpSec > 0.0)) {
                throw new IllegalArgumentException("the give-up time of a WAIT_FOR_TIP is a route-clock time and must be > 0 s, got "
                        + giveUpSec);
            }
            if (!Double.isNaN(lateAfterSec) && !(lateAfterSec > 0.0)) {
                throw new IllegalArgumentException("the late-branch time of a WAIT_FOR_TIP must be > 0 s, got " + lateAfterSec);
            }
            this.giveUpSec = giveUpSec;
            this.lateAfterSec = lateAfterSec;
        }

        /**
         * Route-clock time (s) at which the robot stops waiting for the tip and skips the volleys that need it.
         * The checker warns if it is later than {@link RouteAnalysis#latestGiveUpSec}.
         */
        public double giveUpSec() {
            return giveUpSec;
        }

        /**
         * True = the latest give-up counts to the end of AUTO (30 s), not to the 28 s budget. A late tip still gets the volley:
         * the runner then skips the FLOWER collect after it if it no longer fits, so the robot still parks.
         */
        public boolean giveUpByAutoEnd() {
            return byAutoEnd;
        }

        /**
         * Route time (s): a tip the camera confirms AFTER this takes the LATE branch: the runner skips the steps marked
         * {@link AutoRoute.Builder#fullPlanOnly()} ({@link RouteAnalysis#latePlan()}), so the robot still parks. NaN = no late branch.
         */
        public double lateAfterSec() {
            return lateAfterSec;
        }

        /** True if this wait has a late branch ({@link #lateAfterSec()} is set). */
        public boolean hasLateBranch() {
            return !Double.isNaN(lateAfterSec);
        }

        /** The same wait, with its latest give-up counted to the end of AUTO. */
        public WaitForTip withGiveUpByAutoEnd() {
            return new WaitForTip(giveUpSec, true, lateAfterSec, note());
        }

        /** The same wait, with a late branch for a tip confirmed after {@code sec} (route clock, s). */
        public WaitForTip withLateAfter(double sec) {
            return new WaitForTip(giveUpSec, byAutoEnd, sec, note());
        }

        @Override
        public Step withNote(String note) {
            return new WaitForTip(giveUpSec, byAutoEnd, lateAfterSec, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            return this;
        }

        @Override
        public String describe() {
            return "WAIT_FOR_TIP until the camera sees the HIVE tipped, giving up at " + fmt(giveUpSec) + " s on the route clock"
                    + (hasLateBranch() ? " (a tip seen after " + fmt(lateAfterSec) + " s takes the late branch)" : "");
        }
    }

    /** Finish partly inside the own LOADING ZONE (AUTO PARK, 5 points). */
    public static final class Park extends Step {
        private final Pose2 pose;

        public Park(Pose2 pose, String note) {
            super(StepKind.PARK, note);
            if (pose == null) {
                throw new IllegalArgumentException("park pose must not be null");
            }
            this.pose = pose;
        }

        public Pose2 pose() {
            return pose;
        }

        @Override
        public Step withNote(String note) {
            return new Park(pose, note);
        }

        @Override
        Step halfTurn(double fieldSize) {
            return new Park(rotate(pose, fieldSize), note());
        }

        @Override
        public String describe() {
            return "PARK at " + fmt(pose);
        }
    }
}
