package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * An autonomous route as DATA: an id, a title and a list of {@link Step}s. To add an auto, add ONE entry to {@link RouteCatalog}.
 * Written for RED; {@link #forAlliance} gives BLUE (turned half a turn, NOT mirrored). Headings: DEGREES, counter-clockwise, 0 = +x.
 */
public final class AutoRoute {
    private final String id;
    private final String title;
    private final String description;
    private final String startTile;
    private final Alliance alliance;
    private final FirstTip firstTip;
    /** Partner tip time this route assumes (s), or NaN for {@code Auto.PARTNER_FIRST_TIP_DONE_SEC}. */
    private final double partnerTipDoneSec;
    private final List<Step> steps;
    /** Indexes of the steps the LATE branch skips ({@link Builder#fullPlanOnly()}); empty for most routes. */
    private final Set<Integer> fullPlanOnly;
    /** Indexes of the steps that run only when no tip is seen ({@link Builder#giveUpOnly()}); empty for most routes. */
    private final Set<Integer> giveUpOnly;
    /** Indexes of the steps skipped when no tip is seen ({@link Builder#skippedOnGiveUp()}); empty for most routes. */
    private final Set<Integer> skippedOnGiveUp;

    private AutoRoute(String id, String title, String description, String startTile, Alliance alliance,
                      FirstTip firstTip, double partnerTipDoneSec, List<Step> steps, Set<Integer> fullPlanOnly,
                      Set<Integer> giveUpOnly, Set<Integer> skippedOnGiveUp) {
        this.id = id;
        this.title = title;
        this.description = description;
        this.startTile = startTile;
        this.alliance = alliance;
        this.firstTip = firstTip;
        this.partnerTipDoneSec = partnerTipDoneSec;
        this.steps = Collections.unmodifiableList(new ArrayList<Step>(steps));
        this.fullPlanOnly = Collections.unmodifiableSet(new TreeSet<Integer>(fullPlanOnly));
        this.giveUpOnly = Collections.unmodifiableSet(new TreeSet<Integer>(giveUpOnly));
        this.skippedOnGiveUp = Collections.unmodifiableSet(new TreeSet<Integer>(skippedOnGiveUp));
    }

    /** True if step {@code index} runs only in the full plan: the LATE branch skips it ({@link RouteAnalysis#latePlan()}). */
    public boolean fullPlanOnly(int index) {
        return fullPlanOnly.contains(index);
    }

    /** True if some step runs only in the full plan (the route has a LATE branch). */
    public boolean hasFullPlanOnlySteps() {
        return !fullPlanOnly.isEmpty();
    }

    /** True if step {@code index} runs only when no tip is seen: the full plan and the LATE branch skip it ({@link RouteAnalysis#giveUpPlan()}). */
    public boolean giveUpOnly(int index) {
        return giveUpOnly.contains(index);
    }

    /** True if some step runs only when no tip is seen. */
    public boolean hasGiveUpOnlySteps() {
        return !giveUpOnly.isEmpty();
    }

    /** True if step {@code index} is skipped when no tip is seen (the give-up plan leaves it out). */
    public boolean skippedOnGiveUp(int index) {
        return skippedOnGiveUp.contains(index);
    }

    /** Stable machine name, e.g. "self_garden3_no_park". Never changes once a route is in use. */
    public String id() {
        return id;
    }

    public String title() {
        return title;
    }

    public String description() {
        return description;
    }

    /** The START tile in THIS route's alliance frame, e.g. "B1" (column A-F, row 1-6). A name for people only; the pose is the truth. */
    public String startTile() {
        return startTile;
    }

    /** The alliance whose frame the poses are in: RED for authored routes, BLUE for derived ones. */
    public Alliance alliance() {
        return alliance;
    }

    /** Who shoots the first tip: this robot ({@link FirstTip#SELF}, default) or the partner ({@link FirstTip#PARTNER}). */
    public FirstTip firstTip() {
        return firstTip;
    }

    /**
     * Route time (s) when the partner's tip is assumed done: {@code Auto.PARTNER_FIRST_TIP_DONE_SEC}, or the route's own time
     * ({@link Builder#partnerTipsFirst(double)}); NaN for SELF.
     */
    public double partnerTipSec() {
        if (firstTip != FirstTip.PARTNER) {
            return Double.NaN;
        }
        return Double.isNaN(partnerTipDoneSec) ? BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC : partnerTipDoneSec;
    }

    /** Words for a route that never shoots (a NO TIP route): it makes no tip at all. */
    public static final String NO_SHOT_SUMMARY = "none: this route never shoots";

    /**
     * One line for people: "we shoot the first tip", "partner tips first, assumed at 12.0 s", or {@link #NO_SHOT_SUMMARY} for a route
     * of ours with no SHOOT step.
     */
    public String firstTipSummary() {
        if (firstTip == FirstTip.SELF && !shoots()) {
            return NO_SHOT_SUMMARY;
        }
        return firstTip.summary(partnerTipSec());
    }

    /** True if the route has at least one SHOOT step. */
    public boolean shoots() {
        for (Step s : steps) {
            if (s instanceof Step.Shoot) {
                return true;
            }
        }
        return false;
    }

    public List<Step> steps() {
        return steps;
    }

    public Step step(int index) {
        return steps.get(index);
    }

    public int size() {
        return steps.size();
    }

    /** The start pose (the first step is always a START). */
    public Pose2 startPose() {
        return ((Step.Start) steps.get(0)).pose();
    }

    /** The same route from another start pose (own alliance frame); all other steps stay. For "what if we are placed a bit off?". */
    public AutoRoute withStartPose(Pose2 start) {
        List<Step> moved = new ArrayList<Step>(steps);
        moved.set(0, new Step.Start(start, steps.get(0).note()));
        return new AutoRoute(id, title, description, startTile, alliance, firstTip, partnerTipDoneSec, moved, fullPlanOnly, giveUpOnly, skippedOnGiveUp);
    }

    /** The same route with step {@code index} replaced (for "what if this leg bent differently?"). */
    public AutoRoute withStep(int index, Step step) {
        List<Step> changed = new ArrayList<Step>(steps);
        changed.set(index, step);
        return withSteps(changed);
    }

    /** The same route with other steps (the first must still be the START). */
    public AutoRoute withSteps(List<Step> newSteps) {
        // the step marks only fit a route with the same number of steps
        boolean same = newSteps.size() == steps.size();
        Set<Integer> none = Collections.<Integer>emptySet();
        return new AutoRoute(id, title, description, startTile, alliance, firstTip, partnerTipDoneSec, new ArrayList<Step>(newSteps),
                same ? fullPlanOnly : none, same ? giveUpOnly : none, same ? skippedOnGiveUp : none);
    }

    /** This route in the given alliance's frame (the other alliance: poses turn half a turn about the field center, HIVE sides flip). */
    public AutoRoute forAlliance(Alliance target) {
        if (target == alliance) {
            return this;
        }
        List<Step> turned = new ArrayList<Step>();
        for (Step s : steps) {
            turned.add(s.halfTurn(FieldGeometry.SIZE_IN));
        }
        // the tile name says WHERE the robot starts, so it turns with the pose (B1 for red is E6 for blue)
        Pose2 turnedStart = ((Step.Start) turned.get(0)).pose();
        String turnedTile = startTile.isEmpty() ? "" : TileGrid.nameAt(turnedStart.x, turnedStart.y);
        return new AutoRoute(id, title, description, turnedTile, target, firstTip, partnerTipDoneSec, turned, fullPlanOnly, giveUpOnly, skippedOnGiveUp);
    }

    /** Plays the route through (poses, times, POLLEN, HIVE state) in its own alliance's frame. */
    public RouteAnalysis analyze() {
        return RouteAnalysis.of(this);
    }

    /** Estimated duration in seconds, from the placeholder {@link TimingModel}. */
    public double estimatedSeconds() {
        return analyze().totalSeconds();
    }

    /**
     * AUTO points we can claim: LEAVE 3 (end off every wall), PARK 5 (end in the own LOADING ZONE), 20 per HIVE TIP our volleys cause.
     * A tip the partner is assumed to shoot ({@link FirstTip#PARTNER}) does not count ({@link RouteAnalysis#partnerTipPoints()}).
     */
    public int claimablePoints() {
        return analyze().points();
    }

    /** POLLEN taken in minus POLLEN fired over the whole route. */
    public int pollenBalance() {
        return analyze().pollenBalance();
    }

    /** The robot pose after each step (with the effective end heading of every DRIVE). */
    public List<Pose2> endPoses() {
        List<Pose2> out = new ArrayList<Pose2>();
        for (RouteAnalysis.StepInfo info : analyze().steps()) {
            out.add(info.to);
        }
        return out;
    }

    @Override
    public String toString() {
        return "AutoRoute{" + id + ", " + alliance + ", " + steps.size() + " steps}";
    }

    public static Builder builder(String id) {
        return new Builder(id);
    }

    /**
     * Fluent builder. Step methods add a step; modifier methods ({@link #via}, {@link #speed}, {@link #label}, {@link #wallContact},
     * {@link #allowUnderHive}, {@link #launchSeconds}, {@link #note}) change the step added last. {@link #build()} checks the structure.
     */
    public static final class Builder {
        private final String id;
        private String title;
        private String description = "";
        private String startTile = "";
        private FirstTip firstTip = FirstTip.SELF;
        private double partnerTipDoneSec = Double.NaN;
        private final List<Step> steps = new ArrayList<Step>();
        private final Set<Integer> fullPlanOnly = new TreeSet<Integer>();
        private final Set<Integer> giveUpOnly = new TreeSet<Integer>();
        private final Set<Integer> skippedOnGiveUp = new TreeSet<Integer>();

        private Builder(String id) {
            if (id == null || id.trim().isEmpty()) {
                throw new IllegalArgumentException("a route needs an id");
            }
            this.id = id.trim();
            this.title = this.id;
        }

        public Builder title(String title) {
            this.title = title;
            return this;
        }

        public Builder description(String description) {
            this.description = description;
            return this;
        }

        public Builder startTile(String startTile) {
            this.startTile = startTile;
            return this;
        }

        /** Says who shoots the first tip. The default is {@link FirstTip#SELF}; see {@link #partnerTipsFirst()}. */
        public Builder firstTip(FirstTip firstTip) {
            if (firstTip == null) {
                throw new IllegalArgumentException("firstTip must not be null");
            }
            this.firstTip = firstTip;
            return this;
        }

        /**
         * The PARTNER shoots the first tip: the HIVE tips at {@code Auto.PARTNER_FIRST_TIP_DONE_SEC} and the OTHER cell comes up then.
         * Do not launch into that cell before then (use {@link #waitForTip}). Agree the time with the partner team.
         */
        public Builder partnerTipsFirst() {
            return firstTip(FirstTip.PARTNER);
        }

        /**
         * As {@link #partnerTipsFirst()}, with this route's own assumed tip time (s from AUTO start) instead of
         * {@code Auto.PARTNER_FIRST_TIP_DONE_SEC}. For a route that only works with an early partner: say so in its title.
         */
        public Builder partnerTipsFirst(double tipDoneSec) {
            if (!(tipDoneSec > 0.0)) {
                throw new IllegalArgumentException("the partner's tip time must be more than 0 s, not " + tipDoneSec);
            }
            this.partnerTipDoneSec = tipDoneSec;
            return firstTip(FirstTip.PARTNER);
        }

        /** The start pose in the RED frame (inches, heading in degrees). Must be the first step. */
        public Builder start(double x, double y, double headingDeg) {
            steps.add(new Step.Start(Pose2.ofDegrees(x, y, headingDeg), ""));
            return this;
        }

        /** Drive with the FRONT of the robot along the travel direction (heading ignored). */
        public Builder driveTangent(double x, double y) {
            return driveTangent(x, y, 0.0);
        }

        /** As {@link #driveTangent(double, double)}; the heading is ignored. */
        public Builder driveTangent(double x, double y, double nominalHeadingDeg) {
            return addDrive(x, y, nominalHeadingDeg, HeadingMode.TANGENT, null, false);
        }

        /** Drive backwards: the BACK (shooter) of the robot along the travel direction (heading ignored). */
        public Builder driveReverseTangent(double x, double y) {
            return driveReverseTangent(x, y, 0.0);
        }

        /** As {@link #driveReverseTangent(double, double)}; the heading is ignored. */
        public Builder driveReverseTangent(double x, double y, double nominalHeadingDeg) {
            return addDrive(x, y, nominalHeadingDeg, HeadingMode.REVERSE_TANGENT, null, false);
        }

        /** Turn evenly from the heading the leg starts with to the given heading. */
        public Builder driveLinear(double x, double y, double headingDeg) {
            return addDrive(x, y, headingDeg, HeadingMode.LINEAR, null, false);
        }

        /** Turn to the given heading at the start and hold it along the leg (strafes if needed). */
        public Builder driveConstant(double x, double y, double headingDeg) {
            return addDrive(x, y, headingDeg, HeadingMode.CONSTANT, null, false);
        }

        /** Keep the FRONT of the robot facing the point (px, py) along the whole leg. */
        public Builder driveFacing(double x, double y, double px, double py) {
            return addDrive(x, y, 0.0, HeadingMode.FACE_POINT, new Point2(px, py), false);
        }

        /** Keep the BACK (shooter) of the robot facing the point (px, py) along the whole leg. */
        public Builder driveBackFacing(double x, double y, double px, double py) {
            return addDrive(x, y, 0.0, HeadingMode.FACE_POINT, new Point2(px, py), true);
        }

        private Builder addDrive(double x, double y, double headingDeg, HeadingMode mode, Point2 face, boolean back) {
            steps.add(new Step.Drive(Collections.<Point2>emptyList(), Pose2.ofDegrees(x, y, headingDeg), mode, face,
                    back, 1.0, "", false, ""));
            return this;
        }

        /** Adds a Bezier control point to the DRIVE added last: the path bends toward (x, y) without passing through it. */
        public Builder via(double x, double y) {
            Step.Drive d = lastDrive("via");
            List<Point2> v = new ArrayList<Point2>(d.via());
            v.add(new Point2(x, y));
            return replaceLast(d.withVia(v));
        }

        /**
         * PathPlanner rotation target on the DRIVE added last: the robot faces {@code headingDeg} (field deg) when it is {@code at}
         * (0 = leg start, 1 = leg end) along the leg, and turns evenly between targets.
         */
        public Builder rotationTarget(double at, double headingDeg) {
            Step.Drive d = lastDrive("rotationTarget");
            return replaceLast(d.withPlan(d.plan().withRotationTarget(at, headingDeg)));
        }

        /** PathPlanner point-towards zone on the DRIVE added last: from {@code from} to {@code to} the BACK (shooter) faces (px, py). */
        public Builder backTowards(double from, double to, double px, double py) {
            Step.Drive d = lastDrive("backTowards");
            return replaceLast(d.withPlan(d.plan().withPointTowards(from, to, new Point2(px, py), true)));
        }

        /** PathPlanner speed zone on the DRIVE added last: from {@code from} to {@code to} at most {@code fraction} of full speed. */
        public Builder speedZone(double from, double to, double fraction) {
            Step.Drive d = lastDrive("speedZone");
            return replaceLast(d.withPlan(d.plan().withSpeedZone(from, to, fraction)));
        }

        /** PathPlanner event marker on the DRIVE added last: {@code event} happens {@code at} (0-1) along the leg. */
        public Builder event(double at, PathPlan.Event event) {
            Step.Drive d = lastDrive("event");
            return replaceLast(d.withPlan(d.plan().withEvent(at, event)));
        }

        /** Drives the DRIVE added last at this fraction (0, 1] of the cruise speed. */
        public Builder speed(double fraction) {
            return replaceLast(lastDrive("speed").withSpeed(fraction));
        }

        /** Makes the DRIVE added last brake gently at its end (M^2's creep to its hold), so it stops on the spot. */
        public Builder gentleStop() {
            return replaceLast(lastDrive("gentleStop").withStop(LegStop.GENTLE));
        }

        /** Makes the DRIVE added last brake at the normal rate even with POLLEN held: it must get out of a partner's way in time. */
        public Builder quickStop() {
            return replaceLast(lastDrive("quickStop").withStop(LegStop.QUICK));
        }

        /** Names the DRIVE added last. */
        public Builder label(String label) {
            return replaceLast(lastDrive("label").withLabel(label));
        }

        /** Marks the last DRIVE as touching a wall on purpose (a note only). It gives NO extra room: a wall push is still an ERROR. */
        public Builder wallContact() {
            return replaceLast(lastDrive("wallContact").withWallContact(true));
        }

        /**
         * Lets the DRIVE added last go UNDER the HIVE, along the open lane between its foot bars (saves about 20 in).
         * Being under the HIVE while it tips is allowed; the robot only must not be in a spill zone while POLLEN fall (G409, checked).
         */
        public Builder allowUnderHive() {
            return replaceLast(lastDrive("allowUnderHive").withAllowUnderHive(true));
        }

        /** Picks up loose POLLEN from the tiles at the target point, robot standing at the given pose; done straight like the GARDEN. */
        public Builder intakeFloor(double targetX, double targetY, double robotX, double robotY, double robotHeadingDeg,
                                   int count) {
            return intake(IntakeSource.FLOOR, targetX, targetY, robotX, robotY, robotHeadingDeg,
                    BioBuzzConstants.Auto.INTAKE_DWELL_FLOOR_SEC, count);
        }

        /**
         * Collects a FLOWER with the shovel ({@link FlowerCollectPlan}): centered on it, shovel out, straight in, wait with the intake on,
         * straight out. Give the FLOWER center and how many POLLEN it should still hold. The robot must come EMPTY (G407).
         * The robot reaches the collect spot by an implicit straight move: put a DRIVE before this step if that line would hit something.
         */
        public Builder intakeFlower(double targetX, double targetY, int count) {
            steps.add(Step.Intake.flower(new Point2(targetX, targetY), count, ""));
            return this;
        }

        /**
         * Takes POLLEN from a GARDEN line at the target point, robot standing at the given pose. The robot lines up in front of that pose,
         * drives straight in with the intake on until the wall, backs up and drives in again ({@code Auto.GARDEN_WIGGLE_COUNT}, no stop
         * when it takes all 4; it stands for the dwell when it takes fewer) and ends backed out at the line-up pose ({@link StraightPickup}).
         */
        public Builder intakeGarden(double targetX, double targetY, double robotX, double robotY, double robotHeadingDeg,
                                    int count) {
            return intake(IntakeSource.GARDEN, targetX, targetY, robotX, robotY, robotHeadingDeg,
                    BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC, count);
        }

        /** General INTAKE: source, target point, robot pose, dwell (s) and POLLEN count. A FLOWER ignores the robot pose and dwell. */
        public Builder intake(IntakeSource source, double targetX, double targetY, double robotX, double robotY,
                              double robotHeadingDeg, double dwellSec, int count) {
            if (source == IntakeSource.FLOWER) {
                return intakeFlower(targetX, targetY, count);
            }
            steps.add(new Step.Intake(source, new Point2(targetX, targetY),
                    Pose2.ofDegrees(robotX, robotY, robotHeadingDeg), dwellSec, count, ""));
            return this;
        }

        /** Fire {@code count} POLLEN at the UP cell from the pose the solver picks at runtime (AUTO pose). */
        public Builder shootUp(int count) {
            steps.add(new Step.Shoot(ShootTarget.upCell(), null, count, Double.NaN, ""));
            return this;
        }

        /** Fire {@code count} POLLEN at the UP cell from an explicit pose. */
        public Builder shootUp(double x, double y, double headingDeg, int count) {
            steps.add(new Step.Shoot(ShootTarget.upCell(), Pose2.ofDegrees(x, y, headingDeg), count, Double.NaN, ""));
            return this;
        }

        /** Fire at a fixed side of the own HIVE (it must be the UP side then, rule G417). */
        public Builder shootSide(Side side, int count) {
            steps.add(new Step.Shoot(ShootTarget.fixedSide(side), null, count, Double.NaN, ""));
            return this;
        }

        /** As {@link #shootSide(Side, int)}, from an explicit pose. */
        public Builder shootSide(Side side, double x, double y, double headingDeg, int count) {
            steps.add(new Step.Shoot(ShootTarget.fixedSide(side), Pose2.ofDegrees(x, y, headingDeg), count, Double.NaN, ""));
            return this;
        }

        /** Makes the SHOOT added last take exactly this long (seconds) instead of the timing model's estimate. */
        public Builder launchSeconds(double seconds) {
            Step last = last("launchSeconds");
            if (!(last instanceof Step.Shoot)) {
                throw new IllegalStateException("launchSeconds() applies to a SHOOT, but the last step is " + last.kind());
            }
            return replaceLast(((Step.Shoot) last).withFixedSeconds(seconds));
        }

        /** Waits this many seconds. */
        public Builder waitSeconds(double seconds) {
            steps.add(new Step.Wait(seconds, ""));
            return this;
        }

        /** Waits until the route clock reads {@code routeSec} (s), wherever the robot is then; no wait if it is already later. */
        public Builder waitUntil(double routeSec) {
            steps.add(Step.Wait.until(routeSec, ""));
            return this;
        }

        /**
         * Wait until the camera sees the HIVE tip, or give up at {@code giveUpSec} (route clock, s; latest that still fits).
         * A SHOOT at the cell that comes up with the partner's tip needs this first, else ERROR (G417). If time runs out: LEAVE and PARK.
         */
        public Builder waitForTip(double giveUpSec) {
            steps.add(new Step.WaitForTip(giveUpSec, ""));
            return this;
        }

        /**
         * The WAIT_FOR_TIP added last may give up as late as the end of AUTO allows (30 s), not just the 28 s budget: a late tip
         * still gets the volley, and the runner skips the FLOWER collect after it if it no longer fits, so the robot still parks.
         */
        public Builder giveUpByAutoEnd() {
            Step last = last("giveUpByAutoEnd");
            if (!(last instanceof Step.WaitForTip)) {
                throw new IllegalStateException("giveUpByAutoEnd() applies to a WAIT_FOR_TIP, but the last step is " + last.kind());
            }
            return replaceLast(((Step.WaitForTip) last).withGiveUpByAutoEnd());
        }

        /**
         * The WAIT_FOR_TIP added last has a LATE branch: a tip confirmed after {@code routeSec} (route clock, s) skips the steps marked
         * {@link #fullPlanOnly()}, so the robot still parks. Use the latest time the full plan still fits.
         */
        public Builder lateAfter(double routeSec) {
            Step last = last("lateAfter");
            if (!(last instanceof Step.WaitForTip)) {
                throw new IllegalStateException("lateAfter() applies to a WAIT_FOR_TIP, but the last step is " + last.kind());
            }
            return replaceLast(((Step.WaitForTip) last).withLateAfter(routeSec));
        }

        /** The step added last runs only in the full plan: the LATE branch of the wait skips it ({@link #lateAfter}). */
        public Builder fullPlanOnly() {
            last("fullPlanOnly");
            fullPlanOnly.add(steps.size() - 1);
            return this;
        }

        /**
         * The step added last runs only when NO tip is seen (the WAIT_FOR_TIP gave up, or the camera is dead): the full plan and the
         * LATE branch skip it ({@link RouteAnalysis#giveUpPlan()}). A volley marked so fires only after the camera sees its cell UP.
         */
        public Builder giveUpOnly() {
            last("giveUpOnly");
            giveUpOnly.add(steps.size() - 1);
            return this;
        }

        /** The step added last is skipped when NO tip is seen: the give-up plan leaves it out (no drive, no time). */
        public Builder skippedOnGiveUp() {
            last("skippedOnGiveUp");
            skippedOnGiveUp.add(steps.size() - 1);
            return this;
        }

        /** The SHOOT added last stops at {@code routeSec} on the route clock at the latest, even with POLLEN left to fire. */
        public Builder endBy(double routeSec) {
            Step last = last("endBy");
            if (!(last instanceof Step.Shoot)) {
                throw new IllegalStateException("endBy() applies to a SHOOT, but the last step is " + last.kind());
            }
            return replaceLast(((Step.Shoot) last).withEndBy(routeSec));
        }

        /** Finish partly inside the own LOADING ZONE at this pose. */
        public Builder park(double x, double y, double headingDeg) {
            steps.add(new Step.Park(Pose2.ofDegrees(x, y, headingDeg), ""));
            return this;
        }

        /** Sets the free-text note of the step added last. */
        public Builder note(String note) {
            return replaceLast(last("note").withNote(note));
        }

        public AutoRoute build() {
            if (steps.isEmpty()) {
                throw new IllegalStateException("route " + id + " has no steps");
            }
            if (steps.get(0).kind() != StepKind.START) {
                throw new IllegalStateException("route " + id + " must begin with a START step");
            }
            for (int i = 1; i < steps.size(); i++) {
                if (steps.get(i).kind() == StepKind.START) {
                    throw new IllegalStateException("route " + id + " has a second START at step " + (i + 1));
                }
            }
            return new AutoRoute(id, title == null ? id : title, description == null ? "" : description,
                    startTile == null ? "" : startTile, Alliance.RED, firstTip, partnerTipDoneSec, steps, fullPlanOnly, giveUpOnly, skippedOnGiveUp);
        }

        private Step last(String what) {
            if (steps.isEmpty()) {
                throw new IllegalStateException(what + "() needs a step to apply to, but none was added yet");
            }
            return steps.get(steps.size() - 1);
        }

        private Step.Drive lastDrive(String what) {
            Step last = last(what);
            if (!(last instanceof Step.Drive)) {
                throw new IllegalStateException(what + "() applies to a DRIVE, but the last step is " + last.kind());
            }
            return (Step.Drive) last;
        }

        private Builder replaceLast(Step replacement) {
            steps.set(steps.size() - 1, replacement);
            return this;
        }
    }
}
