package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.field.Side;

/**
 * Plays a route step by step WITHOUT physics: pose after each step, step time ({@link TimingModel}), POLLEN held, UP cell and score.
 * Read by the validator, the {@link AutoRoute} summaries and the diagram renderer, in the frame of the route's alliance.
 */
public final class RouteAnalysis {

    /** What the simulation knows about one step. */
    public static final class StepInfo {
        public final int index;
        public final Step step;
        /** Robot pose before the step. */
        public final Pose2 from;
        /** Robot pose after the step. */
        public final Pose2 to;
        /** The DRIVE leg's path, else null. */
        public final DrivePath path;
        /** The implicit straight move to the pose of an INTAKE, SHOOT or PARK step (any INTAKE: its line-up pose); null if already there. */
        public final DrivePath approach;
        public final double startSec;
        public final double durationSec;
        public final int pollenBefore;
        public final int pollenAfter;
        public final Side upSideBefore;
        public final Side upSideAfter;

        /** SHOOT: the cell side fired at (the UP side for an UP-cell target). Else null. */
        public final Side targetSide;
        /** SHOOT: true if the targeted cell was UP at the moment the first POLLEN left ({@link #launchSec}). */
        public final boolean targetWasUp;
        /** SHOOT: the shooting pose used (explicit, or the nominal standoff pose for an AUTO pose). Else null. */
        public final Pose2 shootPose;
        /** SHOOT: true if {@link #shootPose} is the nominal pose because the step leaves it to the solver. */
        public final boolean shootPoseIsNominal;
        /** SHOOT: true if this volley tipped the HIVE. */
        public final boolean tipped;
        /** SHOOT: POLLEN in the targeted cell after this volley (0 right after a tip). */
        public final int pollenInCellAfter;
        /** SHOOT: route time in s when the first POLLEN leaves the shooter; NaN otherwise. */
        public final double launchSec;
        /** SHOOT that tipped the HIVE: time in s when the tipping POLLEN LANDS ({@code Auto.BALL_FLIGHT_SEC} after launch); else NaN. */
        public final double tipSec;
        /**
         * SHOOT that tipped the HIVE: POLLEN of this volley launched AFTER the tip, into a cell already tipping (0 if none).
         * A TIMED volley fires all spares; a camera-gated one stops later ({@link TipModel#launchedBeforeTheFeederStops}).
         */
        public final int firedAfterTip;
        /** SHOOT that tipped the HIVE: how many POLLEN of this volley the cell needed (earlier volleys count); 0 if it did not tip. */
        public final int tipNeeded;
        /**
         * SHOOT that tipped the HIVE: POLLEN planned beyond what the cell needed (the route's SPARE); 0 = exactly the minimum.
         * POLLEN still in the robot afterwards = this minus {@link #firedAfterTip}.
         */
        public final int tipSpare;
        /** SHOOT: NECTAR sitting in the targeted cell when the volley starts (3 in the starting UP cell, else 0). */
        public final int nectarInCellBefore;
        /** SHOOT: POLLEN of this route that are already in the targeted cell when the volley starts (0 for a cell that is DOWN). */
        public final int pollenInCellBefore;
        /** SHOOT: seconds the robot waits at its pose for the camera to confirm OUR earlier tip; 0 if not needed. */
        public final double confirmWaitSec;
        /**
         * SHOOT: true if the cell is UP only because of a tip (ours or the partner's assumed one). The robot needs the CAMERA
         * to confirm it first and skips the volley otherwise ({@link #giveUpPlan()}).
         */
        public final boolean tipDependent;
        /**
         * True in a {@link #giveUpPlan()} for a volley the robot skips because its tip is never confirmed, and for a FLOWER collect it
         * skips because it still holds those POLLEN (a collect needs an empty robot).
         */
        public final boolean skipped;
        /** WAIT_FOR_TIP: route time in s of the partner's ASSUMED tip (a guess; the robot goes on when its camera sees it); NaN if none. */
        public final double tipWaitSec;

        /** INTAKE: what the robot takes from: "FLOWER n", "own GARDEN", "other GARDEN" or "FLOOR"; null if nothing matched. */
        public final String sourceName;
        /** INTAKE: POLLEN left in the source before this step (-1 if there is no source or it is the floor). */
        public final int sourceRemainingBefore;
        /** INTAKE: true if the source belongs to the other alliance (off limits in AUTO, rule G402). */
        public final boolean sourceOffLimits;
        /** FLOWER INTAKE: the shovel collect (spot, drive in, back-out, see {@link FlowerCollectPlan}); null otherwise. */
        public final FlowerCollectPlan collect;
        /**
         * INTAKE: seconds of the pick-up without the move to the line-up pose (FLOWER: shovel out, drive in, wait, back out; GARDEN or floor:
         * straight drive in, the dwell or the GARDEN wiggles, straight back-out); 0 otherwise.
         */
        public final double pickupSec;
        /** GARDEN or floor INTAKE: the straight pick-up (line-up pose, drive in, back-out); null otherwise. */
        public final StraightPickup straightPickup;
        /**
         * SHOOT: seconds the flywheel already spun for this volley before the step started (the DRIVE and WAIT_FOR_TIP right before
         * it, see {@link RouteAnalysis#preSpinVolleyIndex}); 0 = it spins up from a stop. Else 0.
         */
        public final double preSpunSec;
        /**
         * SHOOT: seconds the robot stood still at its shooting pose with the flywheel pre-spinning right before it aims (the
         * WAIT_FOR_TIP steps just before it and its own camera wait). The gate may already open then. 0 = none, or the pose is aimed
         * so far off that the camera turns the robot after the wait (the gate closes again). Else 0.
         */
        public final double stillWaitSec;
        /**
         * SHOOT: true if the pose is aimed so far off the cell that the camera turns the robot before it shoots. Then the gate stays
         * closed in the wait before it (it would only close again for the turn). Else false.
         */
        public final boolean cameraTurnsAfterWait;

        StepInfo(int index, Step step, Pose2 from, Pose2 to, DrivePath path, DrivePath approach, double startSec,
                 double durationSec, int pollenBefore, int pollenAfter, Side upSideBefore, Side upSideAfter,
                 Side targetSide, boolean targetWasUp, Pose2 shootPose, boolean shootPoseIsNominal, boolean tipped,
                 int pollenInCellAfter, String sourceName, int sourceRemainingBefore, boolean sourceOffLimits,
                 double launchSec, double tipSec, int firedAfterTip, int nectarInCellBefore, double tipWaitSec,
                 int pollenInCellBefore, int tipNeeded, int tipSpare, double confirmWaitSec, boolean tipDependent, boolean skipped,
                 FlowerCollectPlan collect, double pickupSec, StraightPickup straightPickup, double preSpunSec,
                 double stillWaitSec, boolean cameraTurnsAfterWait) {
            this.index = index;
            this.step = step;
            this.from = from;
            this.to = to;
            this.path = path;
            this.approach = approach;
            this.startSec = startSec;
            this.durationSec = durationSec;
            this.pollenBefore = pollenBefore;
            this.pollenAfter = pollenAfter;
            this.upSideBefore = upSideBefore;
            this.upSideAfter = upSideAfter;
            this.targetSide = targetSide;
            this.targetWasUp = targetWasUp;
            this.shootPose = shootPose;
            this.shootPoseIsNominal = shootPoseIsNominal;
            this.tipped = tipped;
            this.pollenInCellAfter = pollenInCellAfter;
            this.sourceName = sourceName;
            this.sourceRemainingBefore = sourceRemainingBefore;
            this.sourceOffLimits = sourceOffLimits;
            this.launchSec = launchSec;
            this.tipSec = tipSec;
            this.firedAfterTip = firedAfterTip;
            this.tipNeeded = tipNeeded;
            this.tipSpare = tipSpare;
            this.confirmWaitSec = confirmWaitSec;
            this.tipDependent = tipDependent;
            this.skipped = skipped;
            this.nectarInCellBefore = nectarInCellBefore;
            this.tipWaitSec = tipWaitSec;
            this.pollenInCellBefore = pollenInCellBefore;
            this.collect = collect;
            this.pickupSec = pickupSec;
            this.straightPickup = straightPickup;
            this.preSpunSec = preSpunSec;
            this.stillWaitSec = stillWaitSec;
            this.cameraTurnsAfterWait = cameraTurnsAfterWait;
        }

        /** FLOWER step in plain words, e.g. "FLOWER collect: 4 POLLEN in about 5.2 s with the shovel". Empty for any other step. */
        public String pickupText() {
            if (collect == null || skipped) {
                return "";
            }
            return "FLOWER collect: " + (pollenAfter - pollenBefore) + " POLLEN in about " + one(pickupSec) + " s with the shovel";
        }

        public double endSec() {
            return startSec + durationSec;
        }
    }

    /** One HIVE tip during the route: when, which cell tipped down, and who caused it. */
    public static final class TipEvent {
        /** Route time in seconds at which the tip happens. */
        public final double timeSec;
        /** The cell that WAS up and tips down now: what it holds spills out on its side of the HIVE (rule G409). */
        public final Side releasingSide;
        /** The cell that is UP from now on. */
        public final Side newUpSide;
        /** True for the alliance partner's assumed tip, false for a tip caused by a volley of this route. */
        public final boolean byPartner;
        /** The SHOOT step that tipped the HIVE; -1 for the partner's tip. */
        public final int stepIndex;

        TipEvent(double timeSec, Side releasingSide, Side newUpSide, boolean byPartner, int stepIndex) {
            this.timeSec = timeSec;
            this.releasingSide = releasingSide;
            this.newUpSide = newUpSide;
            this.byPartner = byPartner;
            this.stepIndex = stepIndex;
        }
    }

    /**
     * The HIVE while a route is played: which cell is UP, its NECTAR (only the start UP cell holds the staged ones), our POLLEN in it,
     * and the partner's assumed tip ({@link FirstTip#PARTNER}) if it has not happened yet.
     */
    private static final class Hive {
        Side up;
        int nectar = GameRules.NECTAR_STAGED_IN_UP_CELL;
        int pollen;
        final double partnerSec;
        boolean partnerPending;
        boolean partnerVoided;
        /** Route time in s when the camera has confirmed OUR latest tip (tip plus settle time); NaN if we have not tipped. */
        double ownConfirmedSec = Double.NaN;
        final List<TipEvent> events = new ArrayList<TipEvent>();

        Hive(Side up, double partnerSec) {
            this.up = up;
            this.partnerSec = partnerSec;
            this.partnerPending = !Double.isNaN(partnerSec);
        }

        /** Lets time pass: the partner's tip happens when the clock reaches it. */
        void advanceTo(double sec) {
            if (partnerPending && sec >= partnerSec - 1e-9) {
                events.add(new TipEvent(partnerSec, up, up.opposite(), true, -1));
                flip();
                partnerPending = false;
                ownConfirmedSec = Double.NaN;      // the partner's tip is confirmed by a WAIT_FOR_TIP, not by us
            }
        }

        /** A tip: the other cell comes up empty (NECTAR only starts in the UP cell, Fig 10-2). */
        void flip() {
            up = up.opposite();
            nectar = 0;
            pollen = 0;
        }
    }

    private final AutoRoute route;
    private final AllianceField field;
    private final TimingModel timing;
    private final List<StepInfo> infos;
    private final double totalSeconds;
    private final int pollenGained;
    private final int pollenShot;
    private final int tips;
    private final List<TipEvent> tipEvents;
    private final boolean partnerTipVoided;
    private final double partnerTipSec;
    private final boolean leave;
    private final boolean park;
    private final double parkOverlapIn;
    private final double endWallGapIn;
    private final String endNearestWall;
    /** The plan for "the tip is never confirmed", built on first request (see {@link #giveUpPlan()}). */
    private RouteAnalysis giveUp;
    private boolean giveUpBuilt;
    /** The plan for "the tip came after the switch time", built on first request (see {@link #latePlan()}). */
    private RouteAnalysis late;
    private boolean lateBuilt;
    /** True for a {@link #latePlan()} itself (it has no late branch of its own). */
    private boolean isLatePlan;
    /** True for a {@link #latePlan()} or {@link #giveUpPlan()} (a branch has no branches of its own). */
    private boolean isBranch;
    /** Latest give-up (s) the no-tip branch allows, built on first request (see {@link #giveUpBranchLatestSec}). */
    private double giveUpBranchLatest = Double.NaN;

    private RouteAnalysis(AutoRoute route, AllianceField field, TimingModel timing, List<StepInfo> infos, double totalSeconds,
                          int pollenGained, int pollenShot, int tips, Hive hive, double partnerTipSec) {
        this.route = route;
        this.partnerTipSec = partnerTipSec;
        this.field = field;
        this.timing = timing;
        this.infos = Collections.unmodifiableList(infos);
        this.totalSeconds = totalSeconds;
        this.pollenGained = pollenGained;
        this.pollenShot = pollenShot;
        this.tips = tips;
        this.tipEvents = Collections.unmodifiableList(new ArrayList<TipEvent>(hive.events));
        this.partnerTipVoided = hive.partnerVoided;

        Pose2 end = infos.get(infos.size() - 1).to;
        Footprint fp = Footprint.of(end);
        Rect b = fp.bounds();
        double m = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN;
        double s = field.fieldRect().maxX;
        this.leave = b.minX >= m && b.minY >= m && b.maxX <= s - m && b.maxY <= s - m;
        // gaps from the robot's edge to the red, blue, audience and rear walls
        double[] gaps = {b.minX, s - b.maxX, b.minY, s - b.maxY};
        String[] walls = {"red wall (x = 0)", "blue wall (x = " + one(s) + ")", "audience wall (y = 0)", "rear wall (y = " + one(s) + ")"};
        int nearest = 0;
        for (int i = 1; i < gaps.length; i++) {
            nearest = gaps[i] < gaps[nearest] ? i : nearest;
        }
        this.endWallGapIn = gaps[nearest];
        this.endNearestWall = walls[nearest];
        Rect clipped = fp.clippedBounds(field.ownLoadingZone());
        this.park = clipped != null;
        this.parkOverlapIn = clipped == null ? 0.0 : Math.min(clipped.maxX - clipped.minX, clipped.maxY - clipped.minY);
    }

    /** Analyses a route with the default field model and timing model. */
    public static RouteAnalysis of(AutoRoute route) {
        return of(route, new FieldModel(), new TimingModel());
    }

    public static RouteAnalysis of(AutoRoute route, FieldModel model, TimingModel timing) {
        return play(route, model, timing, route.partnerTipSec(), noTipStepsLeftOut(route), null, false);
    }

    /** A "what if": the route with the partner's tip at {@code partnerTipSec} (s) instead of the default; NaN = nobody tips. */
    public static RouteAnalysis ofWithPartnerTipAt(AutoRoute route, double partnerTipSec) {
        return play(route, new FieldModel(), new TimingModel(), partnerTipSec, noTipStepsLeftOut(route), null, false);
    }

    /** The full plan leaves out the steps for "no tip seen" ({@link AutoRoute#giveUpOnly}); null if the route has none. */
    private static boolean[] noTipStepsLeftOut(AutoRoute route) {
        if (!route.hasGiveUpOnlySteps()) {
            return null;
        }
        boolean[] skip = new boolean[route.size()];
        for (int i = 0; i < skip.length; i++) {
            skip[i] = route.giveUpOnly(i);
        }
        return skip;
    }

    /**
     * Plays the route through. {@code skip[i]} (null = none) leaves step i out. A {@code branch} is the LATE or the "tip never
     * confirmed" plan: {@code waitUntil[i]} (route clock) ends a WAIT_FOR_TIP, an INTAKE stops at 4 (G407) and a FLOWER collect is
     * skipped while the robot still holds POLLEN (the runner skips it too: a collect needs an empty robot).
     */
    private static RouteAnalysis play(AutoRoute route, FieldModel model, TimingModel timing, double partnerTipSec, boolean[] skip,
                                      double[] waitUntil, boolean branch) {
        Alliance alliance = route.alliance();
        AllianceField field = new AllianceField(model, alliance);
        List<StepInfo> out = new ArrayList<StepInfo>();

        Pose2 pose = route.startPose();
        double t = 0.0;
        int held = GameRules.PRELOAD_POLLEN;
        Hive hive = new Hive(field.initialUpSide(), partnerTipSec);
        int gained = 0;
        int shot = 0;
        int tips = 0;
        int[] flowerLeft = new int[FieldGeometry.FLOWER_CENTERS_IN.length];
        for (int i = 0; i < flowerLeft.length; i++) {
            flowerLeft[i] = GameRules.FLOWER_POLLEN;
        }
        int[] gardenLeft = new int[Alliance.values().length];      // indexed by alliance ordinal
        for (int i = 0; i < gardenLeft.length; i++) {
            gardenLeft[i] = GameRules.GARDEN_POLLEN;
        }

        for (int i = 0; i < route.size(); i++) {
            hive.advanceTo(t);      // the partner's tip happens on time, whatever the robot does
            Step step = route.step(i);
            boolean fullCollect = branch && held > 0 && step instanceof Step.Intake
                    && ((Step.Intake) step).source() == IntakeSource.FLOWER;
            if (skip != null && skip[i] || fullCollect) {
                // a volley whose tip is never confirmed, a step of the full plan only (late branch), a step for "no tip seen" (full
                // plan) or one it leaves out, or a FLOWER collect the robot comes to still holding POLLEN: skipped
                boolean volley = step instanceof Step.Shoot && !fullCollect && !route.giveUpOnly(i);
                out.add(new StepInfo(i, step, pose, pose, null, null, t, 0.0, held, held, hive.up, hive.up, null, false, null, false,
                        false, hive.pollen, null, -1, false, Double.NaN, Double.NaN, 0, 0, Double.NaN, 0, 0, 0, 0.0, volley, true, null, 0.0, null, 0.0, 0.0, false));
                continue;
            }
            Pose2 from = pose;
            Pose2 to = pose;
            DrivePath path = null;
            DrivePath approach = null;
            double duration = 0.0;
            int heldBefore = held;
            Side upBefore = hive.up;
            Side targetSide = null;
            boolean targetWasUp = false;
            Pose2 shootPose = null;
            boolean nominal = false;
            boolean tipped = false;
            String sourceName = null;
            int sourceLeft = -1;
            boolean offLimits = false;
            double launchSec = Double.NaN;
            double tipSec = Double.NaN;
            int firedAfterTip = 0;
            int tipNeeded = 0;
            int tipSpare = 0;
            double confirmWait = 0.0;
            boolean tipDependent = false;
            int nectarBefore = 0;
            int pollenBeforeInCell = 0;
            double tipWaitSec = Double.NaN;
            FlowerCollectPlan collect = null;
            double pickupSec = 0.0;
            StraightPickup straight = null;
            double preSpun = 0.0;
            double stillWait = 0.0;
            boolean cameraTurns = false;

            switch (step.kind()) {
                case START:
                    to = ((Step.Start) step).pose();
                    break;
                case DRIVE: {
                    Step.Drive d = (Step.Drive) step;
                    path = DrivePath.of(from, d);
                    duration = timing.legSeconds(path, d.speedFraction(), held > 0);
                    // a leg followed by another drive flows into it without the stop and settle (Run.PASS_THROUGH_IN)
                    boolean passThrough = AutoPlanning.Run.PASS_THROUGH_IN > 0.0 && i + 1 < route.size() && route.step(i + 1) instanceof Step.Drive
                            && (skip == null || !skip[i + 1]) && !timing.motion(path, d.speedFraction(), held > 0).gentleStop
                            && Math.abs(DrivePath.of(path.end(), (Step.Drive) route.step(i + 1)).preTurnSignedRadians())
                            <= Math.toRadians(AutoPlanning.Run.PRE_TURN_MIN_DEG);   // the runner stops before a leg that turns first
                    if (passThrough && duration > 0.0) {
                        duration = Math.max(0.0, duration - timing.settleSec());
                    }
                    to = path.end();
                    break;
                }
                case INTAKE: {
                    Step.Intake in = (Step.Intake) step;
                    int flowerIndex = in.source() == IntakeSource.FLOWER ? field.nearestFlower(in.target()) : -1;
                    if (flowerIndex >= 0) {
                        // FLOWER collect: move to the spot, shovel out, straight in, wait, straight out (the step ends at the clear pose).
                        // Its time follows below, once the POLLEN taken are known.
                        collect = FlowerCollectPlan.plan(field, flowerIndex);
                        approach = approachOrNull(from, collect.spot);
                        to = collect.clear;
                    } else if (in.source() == IntakeSource.FLOWER) {
                        // no FLOWER near the target: nothing to collect (the validator warns)
                        to = from;
                    } else {
                        // GARDEN or floor: line up in front, straight in with the intake on, dwell (a GARDEN always wiggles, no dwell), straight back out to the line-up pose.
                        // A robot already on the straight line in drives in from where it stands (the runner does the same).
                        straight = StraightPickup.of(in);
                        if (straight.onLine(from, ON_LINE_TOL_IN, ON_LINE_TOL_RAD)) {
                            straight = straight.startingAt(from);
                        } else {
                            approach = approachOrNull(from, straight.lineUp);
                        }
                        to = straight.lineUp;       // its time follows below, once the POLLEN taken are known
                    }
                    // a FLOWER collect takes what the FLOWER still holds, up to 4 (G407); none if no FLOWER is near
                    int delivers = in.source() == IntakeSource.FLOWER
                            ? (flowerIndex >= 0 ? Math.min(flowerLeft[flowerIndex], GameRules.POLLEN_CAPACITY - Math.min(held, GameRules.POLLEN_CAPACITY)) : 0)
                            : in.expectedCount();
                    if (in.source() == IntakeSource.GARDEN) {
                        // at most GARDEN_REACHABLE_POLLEN (4: the wedges funnel the corner one in)
                        delivers = Math.min(delivers, BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN);
                    }
                    // in the give-up plan the robot may hold more than planned: it stops at 4 (G407)
                    int taken = !branch ? delivers : Math.min(delivers, Math.max(0, GameRules.POLLEN_CAPACITY - held));
                    held += taken;
                    gained += taken;
                    if (straight != null) {
                        // the drive in with the POLLEN held before, the back-out with those held after (gentle push toward the front)
                        pickupSec = timing.straightPickupSeconds(straight, in, heldBefore > 0, held > 0);
                        duration = (approach == null ? 0.0 : timing.moveSeconds(from, straight.lineUp, heldBefore > 0)) + pickupSec;
                    }
                    if (collect != null) {
                        // the move and drive in with the POLLEN held before (none), the back-out with those collected (gentle)
                        pickupSec = timing.collectSeconds(collect, held > 0);
                        duration = (approach == null ? 0.0 : timing.moveSeconds(from, collect.spot, heldBefore > 0)) + pickupSec;
                    }
                    switch (in.source()) {
                        case FLOWER:
                            if (flowerIndex >= 0) {
                                sourceName = "FLOWER " + (flowerIndex + 1);
                                sourceLeft = flowerLeft[flowerIndex];
                                offLimits = !field.isOwnFlower(flowerIndex);
                                flowerLeft[flowerIndex] = Math.max(0, flowerLeft[flowerIndex] - taken);
                            }
                            break;
                        case GARDEN: {
                            Alliance g = field.nearestGarden(in.target());
                            if (g != null) {
                                sourceName = g == alliance ? "own GARDEN" : "other GARDEN";
                                sourceLeft = gardenLeft[g.ordinal()];
                                offLimits = g != alliance;
                                gardenLeft[g.ordinal()] = Math.max(0, gardenLeft[g.ordinal()] - in.expectedCount());
                            }
                            break;
                        }
                        default:
                            sourceName = "FLOOR";
                            offLimits = !field.isOwnSide(in.target().x);
                            break;
                    }
                    break;
                }
                case SHOOT: {
                    Step.Shoot sh = (Step.Shoot) step;
                    targetSide = targetSide(sh, hive);
                    if (sh.isAutoPose()) {
                        shootPose = field.nominalShootPose(targetSide);
                        nominal = true;
                    } else {
                        shootPose = sh.poseOrNull();
                    }
                    to = shootPose;
                    approach = approachOrNull(from, to);
                    double approachSec = approach == null ? 0.0 : timing.moveSeconds(from, to, held > 0);
                    // the flywheel spun up during the drive and wait right before, if the robot is already at the shooting pose
                    preSpun = approach == null ? preSpunBefore(out, timing) : 0.0;
                    launchSec = t + approachSec;
                    // the partner's tip may happen while the robot drives; the cell must still be UP to launch (G417)
                    hive.advanceTo(launchSec);
                    // a cell that came up with OUR tip is shot at only after the camera has seen it steady; the robot waits at its pose
                    if (targetSide == hive.up && !Double.isNaN(hive.ownConfirmedSec) && launchSec < hive.ownConfirmedSec) {
                        confirmWait = hive.ownConfirmedSec - launchSec;
                        launchSec = hive.ownConfirmedSec;
                        hive.advanceTo(launchSec);
                    }
                    // a volley for "no tip seen" waits at its pose until the camera sees its cell UP and steady (never a blind shot)
                    if (route.giveUpOnly(i)) {
                        confirmWait += timing.tipSettleSec();
                        launchSec += timing.tipSettleSec();
                        hive.advanceTo(launchSec);
                    }
                    // the robot stood still at this pose with the flywheel spinning: the tip waits just before and the camera wait. Not if
                    // the pose is aimed so far off that the camera turns the robot after the wait (that closes the gate again).
                    cameraTurns = timing.cameraTurnsAt(Math.toDegrees(RouteShotGeometry.aimError(shootPose, field.cell(targetSide))));
                    stillWait = approach == null && preSpunAtPose(out) && !cameraTurns ? waitsBefore(out) + confirmWait : 0.0;
                    double shootSec = timing.shootSeconds(sh, sh.count(), preSpun, stillWait);
                    targetWasUp = targetSide == hive.up;
                    // the camera must confirm when the cell is UP only because of a tip, or the partner's tip is still to come
                    tipDependent = (targetWasUp && !hive.events.isEmpty()) || (hive.partnerPending && targetSide == hive.up.opposite());
                    nectarBefore = targetWasUp ? hive.nectar : 0;
                    pollenBeforeInCell = targetWasUp ? hive.pollen : 0;
                    int fired = sh.count();
                    if (targetWasUp) {
                        // POLLEN of this volley the cell needs (see TipModel); at least 1
                        int needed = Math.max(1, TipModel.pollenStillNeeded(hive.nectar, hive.pollen));
                        // the tip happens when the needed POLLEN LANDS (after aim, spin-up, the gate wait, one shot per timePerShot and the ball flight)
                        double wouldTipAt = launchSec + timing.shootSeconds(sh, needed, preSpun, stillWait) + timing.ballFlightSec();
                        boolean partnerFirst = hive.partnerPending && hive.partnerSec <= wouldTipAt;
                        if (sh.count() >= needed && !partnerFirst) {
                            tipped = true;
                            tips++;
                            tipSec = wouldTipAt;
                            tipNeeded = needed;
                            tipSpare = sh.count() - needed;
                            if (sh.hasFixedSeconds()) {
                                // a timed volley cannot stop
                                firedAfterTip = tipSpare;
                            } else {
                                // a camera-gated volley stops late (the tipping POLLEN is still in the air),
                                // so some spare POLLEN still go into the cell
                                firedAfterTip = TipModel.launchedBeforeTheFeederStops(tipSpare, timing.timePerShotSec(), timing.ballFlightSec(),
                                        timing.tipStopLatencySec());
                                fired = needed + firedAfterTip;
                                shootSec = timing.shootSeconds(sh, fired, preSpun, stillWait);
                            }
                            hive.events.add(new TipEvent(tipSec, hive.up, hive.up.opposite(), false, i));
                            hive.ownConfirmedSec = tipSec + timing.tipSettleSec();
                            if (hive.partnerPending) {
                                // we tipped first: the partner's tip no longer comes
                                hive.partnerPending = false;
                                hive.partnerVoided = true;
                            }
                            hive.flip();
                        } else {
                            hive.pollen += sh.count();
                        }
                    }
                    duration = approachSec + confirmWait + shootSec;
                    held -= fired;
                    shot += fired;
                    break;
                }
                case WAIT:
                    duration = timing.waitSeconds((Step.Wait) step, t);
                    break;
                case WAIT_FOR_TIP: {
                    // with no partner tip to wait for, the wait takes no time; a partner tip that came before the wait still costs the
                    // camera's steady count, which starts when the wait starts
                    boolean partnerTipCame = !hive.partnerPending && !hive.partnerVoided && !Double.isNaN(hive.partnerSec);
                    tipWaitSec = hive.partnerPending || partnerTipCame ? hive.partnerSec : Double.NaN;
                    duration = timing.waitForTipSeconds(t, tipWaitSec, ((Step.WaitForTip) step).giveUpSec());
                    if (waitUntil != null && !Double.isNaN(waitUntil[i])) {
                        // the tip never comes: wait until the deadline
                        duration = Math.max(0.0, waitUntil[i] - t);
                    }
                    break;
                }
                case PARK: {
                    to = ((Step.Park) step).pose();
                    approach = approachOrNull(from, to);
                    duration = approach == null ? 0.0 : timing.moveSeconds(from, to, held > 0);
                    break;
                }
                default:
                    throw new IllegalStateException("unhandled step kind " + step.kind());
            }

            hive.advanceTo(t + duration);
            out.add(new StepInfo(i, step, from, to, path, approach, t, duration, heldBefore, held, upBefore, hive.up,
                    targetSide, targetWasUp, shootPose, nominal, tipped, hive.pollen, sourceName, sourceLeft, offLimits,
                    launchSec, tipSec, firedAfterTip, nectarBefore, tipWaitSec, pollenBeforeInCell, tipNeeded, tipSpare, confirmWait,
                    tipDependent, false, collect, pickupSec, straight, preSpun, stillWait, cameraTurns));
            t += duration;
            pose = to;
        }
        // a partner tip assumed after the route ended still happens
        hive.advanceTo(Double.POSITIVE_INFINITY);
        return new RouteAnalysis(route, field, timing, out, t, gained, shot, tips, hive, partnerTipSec);
    }

    /**
     * Seconds of pre-spin before a volley that starts now, s: the WAIT_FOR_TIP steps just played, plus the DRIVE leg before them
     * when it is pre-spun too. The runner spins the flywheel during exactly these steps ({@link #preSpinVolleyIndex}).
     */
    private static double preSpunBefore(List<StepInfo> played, TimingModel timing) {
        double waits = 0.0;
        int k = played.size() - 1;
        while (k >= 0 && played.get(k).step instanceof Step.WaitForTip) {
            waits += played.get(k).durationSec;
            k--;
        }
        double sec = waits;
        if (k >= 0 && played.get(k).step instanceof Step.Drive && drivePreSpun(k == played.size() - 1, waits, timing)) {
            sec += played.get(k).durationSec;
        }
        return sec;
    }

    /** Seconds of the WAIT_FOR_TIP steps just played (right before a volley), s. */
    private static double waitsBefore(List<StepInfo> played) {
        double waits = 0.0;
        for (int k = played.size() - 1; k >= 0 && played.get(k).step instanceof Step.WaitForTip; k--) {
            waits += played.get(k).durationSec;
        }
        return waits;
    }

    /**
     * True if the runner pre-spins the flywheel right before a volley that needs no move ({@link #preSpinVolleyIndex}): the step
     * just played is a WAIT_FOR_TIP, or a DRIVE with no wait after it.
     */
    private static boolean preSpunAtPose(List<StepInfo> played) {
        if (played.isEmpty()) {
            return false;
        }
        Step last = played.get(played.size() - 1).step;
        return last instanceof Step.WaitForTip || last instanceof Step.Drive;
    }

    /**
     * True if the DRIVE right before the volley (only WAIT_FOR_TIP steps between) spins the flywheel up. With no wait it does. Before
     * waits that are long enough to spin up (s) it does not: the flywheel then starts only once the robot stands still, so POLLEN that
     * roll back while it drives are not launched.
     */
    private static boolean drivePreSpun(boolean noWait, double waitsSec, TimingModel timing) {
        return noWait || waitsSec < timing.preSpinSavingSec();
    }

    /**
     * PRE-SPIN: the SHOOT step (0-based) whose flywheel speed the runner sets while step {@code i} runs, or -1 for none. Only a
     * WAIT_FOR_TIP right before a volley (only WAIT_FOR_TIP steps between), or the DRIVE leg ending at the shooting pose right before
     * them. A DRIVE before waits long enough to spin up is not pre-spun (see {@link #drivePreSpun}). The feeder stays off, so nothing
     * is launched.
     */
    public int preSpinVolleyIndex(int i) {
        if (i < 0 || i >= infos.size()) {
            return -1;
        }
        Step s = infos.get(i).step;
        if (!(s instanceof Step.Drive) && !(s instanceof Step.WaitForTip)) {
            return -1;
        }
        int j = i + 1;
        double waits = 0.0;
        while (j < infos.size() && infos.get(j).step instanceof Step.WaitForTip) {
            waits += infos.get(j).durationSec;
            j++;
        }
        if (s instanceof Step.Drive && !drivePreSpun(j == i + 1, waits, timing)) {
            return -1;
        }
        if (j >= infos.size()) {
            return -1;
        }
        StepInfo next = infos.get(j);
        // a volley that starts with its own move is not pre-spun: the robot is not at the shooting pose yet
        return next.step instanceof Step.Shoot && next.approach == null && !next.skipped ? j : -1;
    }

    /** The cell a SHOOT fires at: the one UP now, or the fixed side the route names. */
    private static Side targetSide(Step.Shoot sh, Hive hive) {
        return sh.target().isUpCell() ? hive.up : sh.target().fixedSideOrNull();
    }

    /** A robot this close (in, rad) to the straight line in of a GARDEN or floor pick-up is on it (the route put it there). */
    private static final double ON_LINE_TOL_IN = 1e-6;
    private static final double ON_LINE_TOL_RAD = 1e-9;

    private static DrivePath approachOrNull(Pose2 from, Pose2 to) {
        boolean sameSpot = from.distanceTo(to) < 1e-6;
        boolean sameHeading = Math.abs(Angles.error(from.heading, to.heading)) < 1e-9;
        return sameSpot && sameHeading ? null : DrivePath.straight(from, to);
    }

    // ---- where is the robot at a given time? ----

    private static final double TINY = 1e-9;

    /**
     * The poses of one step between two route times (both inclusive); empty if the step is not running then.
     * While driving they follow the speed profile of {@link TimingModel}, sampled every {@code PATH_SAMPLE_STEP_IN}.
     */
    public List<Pose2> posesDuring(StepInfo info, double fromSec, double toSec) {
        List<Pose2> out = new ArrayList<Pose2>();
        double a = Math.max(fromSec, info.startSec);
        double b = Math.min(toSec, info.endSec());
        if (a > b + TINY) {
            return out;
        }
        DrivePath leg = info.path != null ? info.path : info.approach;
        if (leg == null) {
            addPickupPoses(info, out);
            out.add(info.to);
            return out;
        }
        double speed = info.step instanceof Step.Drive ? ((Step.Drive) info.step).speedFraction() : 1.0;
        boolean heldOn = info.pollenBefore > 0;
        double travel = timing.legTravelSeconds(leg, speed, heldOn);
        // a turn on the spot first: the robot stays at the start point for that time
        double pre = timing.preTurnSeconds(leg);
        double tauA = a - info.startSec;
        double tauB = b - info.startSec;
        if (tauA <= pre + TINY) {
            out.add(info.from);
            out.addAll(leg.turnInPlaceSamples(Math.toRadians(AutoPlanning.Checker.TURN_SAMPLE_STEP_DEG)));
        }
        if (tauA < travel && tauB > pre - TINY) {
            double arcA = arcAfter(leg, speed, heldOn, travel - pre, tauA - pre);
            double arcB = arcAfter(leg, speed, heldOn, travel - pre, Math.min(tauB, travel) - pre);
            for (double s = arcA; s < arcB; s += AutoPlanning.Checker.PATH_SAMPLE_STEP_IN) {
                out.add(leg.poseAt(s));
            }
            out.add(leg.poseAt(arcB));
        }
        if (tauB >= travel - TINY) {
            addPickupPoses(info, out);
            out.add(info.to);
        }
        return out;
    }

    /** INTAKE: every pose of the straight drive in and the back-out (a check that uses them errs on the safe side). */
    private static void addPickupPoses(StepInfo info, List<Pose2> out) {
        if (info.straightPickup != null) {
            out.addAll(info.straightPickup.approach.sample(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN));
            out.addAll(info.straightPickup.retreatPath.sample(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN));
        }
        if (info.collect != null) {
            out.addAll(info.collect.driveIn.sample(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN));
            out.addAll(info.collect.backOut.sample(AutoPlanning.Checker.PATH_SAMPLE_STEP_IN));
        }
    }

    /** Arc length in inches reached {@code tau} s into a leg whose movement takes {@code travelSec}, turning included. */
    private double arcAfter(DrivePath leg, double speed, boolean pollenHeld, double travelSec, double tau) {
        LegMotion motion = timing.motion(leg, speed, pollenHeld);
        double driveSec = motion.seconds(leg.length());
        if (travelSec <= TINY || driveSec <= TINY) {
            return tau <= TINY ? 0.0 : leg.length();
        }
        // when turning takes longer than driving, the driving is spread over the whole travel time
        return motion.distanceAfter(leg.length(), tau * driveSec / travelSec);
    }

    // ---- results ----

    public AutoRoute route() {
        return route;
    }

    public AllianceField field() {
        return field;
    }

    public List<StepInfo> steps() {
        return infos;
    }

    public StepInfo step(int index) {
        return infos.get(index);
    }

    /**
     * Step {@code index} as the robot plays it when it runs: a step only for "no tip seen" ({@link AutoRoute#giveUpOnly}, skipped in
     * the full plan) as the give-up plan plays it; any other step as this plan has it. For pictures and step lists.
     */
    public StepInfo stepAsPlayed(int index) {
        RouteAnalysis g = !isBranch && route.giveUpOnly(index) ? giveUpPlan() : null;
        return g == null ? infos.get(index) : g.step(index);
    }

    /** The volley only for "no tip seen" ({@link AutoRoute#giveUpOnly}) as the give-up plan plays it, or null if the route has none. */
    public StepInfo noTipVolley() {
        for (StepInfo info : infos) {
            if (info.step instanceof Step.Shoot && route.giveUpOnly(info.index)) {
                return stepAsPlayed(info.index);
            }
        }
        return null;
    }

    /** The time model the plan was made with. */
    public TimingModel timing() {
        return timing;
    }

    /** Estimated duration of the whole route in seconds. */
    public double totalSeconds() {
        return totalSeconds;
    }

    /** The robot pose after the last step. */
    public Pose2 endPose() {
        return infos.get(infos.size() - 1).to;
    }

    /** POLLEN the route takes in (sum of the INTAKE counts). */
    public int pollenGained() {
        return pollenGained;
    }

    /** POLLEN the route fires (sum of the SHOOT counts). */
    public int pollenShot() {
        return pollenShot;
    }

    /** POLLEN held after the last step (starts at the 4 pre-loads). */
    public int pollenEnd() {
        return infos.get(infos.size() - 1).pollenAfter;
    }

    /** Net change in POLLEN held over the route: taken in minus fired. */
    public int pollenBalance() {
        return pollenGained - pollenShot;
    }

    /**
     * Number of HIVE TIPs the route's own volleys cause (not the partner's, see {@link #partnerTips()}).
     * By {@link TipModel}: the first tip needs 3 POLLEN (with the 3 staged NECTAR), every later tip 8 POLLEN.
     */
    public int tips() {
        return tips;
    }

    /** The smallest SPARE ({@link StepInfo#tipSpare}) of the route's own tips; 0 = exactly the minimum; -1 if none. */
    public int minimumTipSpare() {
        int smallest = -1;
        for (StepInfo info : infos) {
            if (info.tipped && (smallest < 0 || info.tipSpare < smallest)) {
                smallest = info.tipSpare;
            }
        }
        return smallest;
    }

    /** True if one of the route's own tips has less spare than planned ({@link TipModel#planningMargin}: 1 with NECTAR, 0 empty). WARN. */
    public boolean tipBelowPlan() {
        for (StepInfo info : infos) {
            if (info.tipped && info.tipSpare < TipModel.planningMargin(info.nectarInCellBefore)) {
                return true;
            }
        }
        return false;
    }

    /** Every HIVE tip in time order: this route's own and the partner's assumed tip (unless our volleys tipped first). */
    public List<TipEvent> tipEvents() {
        return tipEvents;
    }

    /** True if the route assumes the alliance partner shoots the first tip ({@link FirstTip#PARTNER}). */
    public boolean partnerTipAssumed() {
        return !Double.isNaN(partnerTipSec);
    }

    /** Route time in seconds at which the partner's tip is assumed to be done; NaN if the route assumes SELF. */
    public double partnerTipSec() {
        return partnerTipSec;
    }

    /**
     * Seconds the camera must see the tipped cell steadily before the HIVE counts as FULLY tipped ({@code Tags.HIVE_STABLE_SEEN_SEC}).
     * Team camera rule built on the TIPPED definition (manual 10.5.1): a launch at a rocking HIVE can stop the TIP.
     */
    public double tipSettleSec() {
        return timing.tipSettleSec();
    }

    /** Seconds between two POLLEN of a volley, as this analysis counted them. */
    public double timePerShotSec() {
        return timing.timePerShotSec();
    }

    /** Seconds a POLLEN is in the air between the shooter and the cell, as this analysis counted them. */
    public double ballFlightSec() {
        return timing.ballFlightSec();
    }

    /** Seconds from the tipping POLLEN landing until the camera-gated feeder has stopped, as this analysis counted them. */
    public double tipStopLatencySec() {
        return timing.tipStopLatencySec();
    }

    /** Route time in s when the robot is SURE the partner's tip is done (assumed tip plus settle time); NaN if the route assumes SELF. */
    public double partnerTipConfirmedSec() {
        return Double.isNaN(partnerTipSec) ? Double.NaN : timing.confirmedAtSec(partnerTipSec);
    }

    /** The last moment, on the route clock, by which the route must be over: the AUTO limit minus the safety margin. */
    public static double timeBudgetSec() {
        return GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC;
    }

    /** Steps (0-based) of volleys that need the camera to confirm a tip first (the cell is UP only because of a tip). */
    public List<Integer> tipDependentSteps() {
        List<Integer> out = new ArrayList<Integer>();
        for (StepInfo info : infos) {
            if (info.step instanceof Step.Shoot && info.tipDependent) {
                out.add(info.index);
            }
        }
        return out;
    }

    /** True if some volley needs the camera to confirm a tip first. */
    public boolean dependsOnTipConfirmation() {
        return !tipDependentSteps().isEmpty();
    }

    /**
     * WAIT_FOR_TIP: route time in s when the robot stops waiting if the tip is not confirmed (the earlier of the give-up time
     * and {@link #latestGiveUpSec}). NaN otherwise.
     */
    public double effectiveGiveUpSec(StepInfo wait) {
        if (!(wait.step instanceof Step.WaitForTip)) {
            return Double.NaN;
        }
        double giveUp = Math.min(((Step.WaitForTip) wait.step).giveUpSec(), giveUpBranchLatestSec(wait));
        RouteAnalysis l = hasLateBranch(wait) ? latePlan() : null;
        if (l != null) {
            // a wait with a late branch may wait as long as the SHORTER late branch still ends in time
            return Math.min(giveUp, l.latestGiveUpSec(l.step(wait.index)));
        }
        return Math.min(giveUp, latestGiveUpSec(wait));
    }

    /**
     * WAIT_FOR_TIP of a route with steps for "no tip seen" ({@link AutoRoute#giveUpOnly}): the latest give-up (s, route clock) that still
     * lets that branch end in time, with the runner's park margin (Run.LATE_VOLLEY_PARK_MARGIN_SEC). +infinity for any other route,
     * and in a branch plan.
     */
    public double giveUpBranchLatestSec(StepInfo wait) {
        if (!(wait.step instanceof Step.WaitForTip) || isBranch || !route.hasGiveUpOnlySteps()) {
            return Double.POSITIVE_INFINITY;
        }
        if (Double.isNaN(giveUpBranchLatest)) {
            // the steps after the wait do not depend on when it ends, so the branch is played once with the waits ending at their give-up
            double[] waitUntil = new double[infos.size()];
            for (StepInfo info : infos) {
                waitUntil[info.index] = info.step instanceof Step.WaitForTip ? ((Step.WaitForTip) info.step).giveUpSec() : Double.NaN;
            }
            RouteAnalysis draft = play(route, field.model(), timing, Double.NaN, giveUpSkip(), waitUntil, true);
            draft.isBranch = true;
            giveUpBranchLatest = draft.latestGiveUpSec(draft.step(wait.index)) - AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC;
        }
        return giveUpBranchLatest;
    }

    /** True if {@code wait} is a WAIT_FOR_TIP with a late branch, in a plan that is not itself the late plan. */
    private boolean hasLateBranch(StepInfo wait) {
        return !isLatePlan && wait.step instanceof Step.WaitForTip && ((Step.WaitForTip) wait.step).hasLateBranch()
                && route.hasFullPlanOnlySteps();
    }

    /**
     * WAIT_FOR_TIP with a late branch: the switch time (s, {@link Step.WaitForTip#lateAfterSec()}). A tip the camera confirms after it
     * takes the late branch. NaN otherwise.
     */
    public double lateAfterSec(StepInfo wait) {
        return hasLateBranch(wait) ? ((Step.WaitForTip) wait.step).lateAfterSec() : Double.NaN;
    }

    /** The first WAIT_FOR_TIP with a late branch, or null. */
    public StepInfo lateBranchWait() {
        for (StepInfo info : infos) {
            if (hasLateBranch(info)) {
                return info;
            }
        }
        return null;
    }

    /**
     * The LATE branch: the tip is confirmed right after the switch time ({@link #lateAfterSec}), so the robot skips every step marked
     * {@link AutoRoute#fullPlanOnly} and goes on with the rest (it must still park). {@code null} if the route has no late branch.
     */
    public RouteAnalysis latePlan() {
        if (!lateBuilt) {
            lateBuilt = true;
            StepInfo wait = lateBranchWait();
            if (wait != null) {
                boolean[] skip = new boolean[infos.size()];
                for (StepInfo info : infos) {
                    // the steps for "no tip seen" are left out too: the tip came
                    skip[info.index] = route.fullPlanOnly(info.index) || route.giveUpOnly(info.index);
                }
                late = play(route, field.model(), timing, lateAfterSec(wait) - timing.tipSettleSec(), skip, null, true);
                late.isLatePlan = true;
                late.isBranch = true;
            }
        }
        return late;
    }

    /** True if this is the {@link #latePlan()} of a route. */
    public boolean isLatePlan() {
        return isLatePlan;
    }

    /**
     * The worst case when the tip it depends on is NEVER confirmed: each WAIT_FOR_TIP waits until {@link #effectiveGiveUpSec},
     * tip-dependent volleys are left out, an INTAKE takes only what fits (G407) and a FLOWER collect the robot comes to still holding
     * POLLEN is skipped. Steps marked {@link AutoRoute#skippedOnGiveUp} are left out, steps marked {@link AutoRoute#giveUpOnly} run.
     * {@code null} if no volley needs a tip.
     */
    public RouteAnalysis giveUpPlan() {
        if (!giveUpBuilt) {
            giveUpBuilt = true;
            double[] waitUntil = new double[infos.size()];
            boolean any = false;
            for (StepInfo info : infos) {
                any |= info.step instanceof Step.Shoot && info.tipDependent;
                waitUntil[info.index] = partnerTipAssumed() ? effectiveGiveUpSec(info) : Double.NaN;
            }
            giveUp = any ? play(route, field.model(), timing, Double.NaN, giveUpSkip(), waitUntil, true) : null;
            if (giveUp != null) {
                giveUp.isBranch = true;
            }
        }
        return giveUp;
    }

    /** The steps the give-up plan leaves out: tip-dependent volleys, the late branch's skips, and the steps marked skippedOnGiveUp. */
    private boolean[] giveUpSkip() {
        boolean[] skip = new boolean[infos.size()];
        boolean lateBranch = lateBranchWait() != null;
        for (StepInfo info : infos) {
            skip[info.index] = info.step instanceof Step.Shoot && info.tipDependent;
            // a give-up comes after the switch time, so the robot takes the late branch too
            skip[info.index] |= lateBranch && route.fullPlanOnly(info.index);
            skip[info.index] |= route.skippedOnGiveUp(info.index);
        }
        return skip;
    }

    /**
     * WAIT_FOR_TIP: the latest route time in s to stop waiting and still finish inside {@link #giveUpLimitSec}. NaN otherwise.
     * A WAIT until a clock time after it soaks up that much lateness: a late robot waits less there and the route still ends on time.
     */
    public double latestGiveUpSec(StepInfo wait) {
        if (!(wait.step instanceof Step.WaitForTip)) {
            return Double.NaN;
        }
        return giveUpLimitSec(wait) - (totalSeconds - wait.endSec()) + clockWaitAfter(wait);
    }

    /** Seconds (s) of planned waiting in the WAIT-until-a-clock-time steps after {@code from}: lateness they soak up. */
    private double clockWaitAfter(StepInfo from) {
        double sum = 0.0;
        for (StepInfo info : infos) {
            if (info.index > from.index && info.step instanceof Step.Wait && ((Step.Wait) info.step).isUntil()) {
                sum += info.durationSec;
            }
        }
        return sum;
    }

    /**
     * WAIT_FOR_TIP: the route time (s) the route must be over by after a give-up this late: {@link #timeBudgetSec()}, or the end of
     * AUTO for a wait marked {@link Step.WaitForTip#giveUpByAutoEnd()} (after its late volley the runner skips a FLOWER collect that no
     * longer fits). NaN otherwise.
     */
    public double giveUpLimitSec(StepInfo wait) {
        if (!(wait.step instanceof Step.WaitForTip)) {
            return Double.NaN;
        }
        return ((Step.WaitForTip) wait.step).giveUpByAutoEnd() ? GameRules.AUTO_DURATION_SEC : timeBudgetSec();
    }

    /**
     * Latest route time in s of the partner's tip so the route does all it plans: no give-up, and it ends inside {@link #timeBudgetSec()}.
     * {@code +infinity}: no dependence on the partner's tip. NaN: none assumed. No WAIT_FOR_TIP (an ERROR): the volley's start time.
     * A wait with a late branch: never later than its switch time minus the camera's settle (a later tip gets the late branch).
     */
    public double latestPartnerTipSec() {
        if (!partnerTipAssumed()) {
            return Double.NaN;
        }
        TipEvent partner = null;
        for (TipEvent e : tipEvents) {
            if (e.byPartner) {
                partner = e;
            }
        }
        if (partner == null) {
            return Double.POSITIVE_INFINITY;
        }
        StepInfo wait = null;
        StepInfo dependent = null;
        for (StepInfo info : infos) {
            if (wait == null && info.step instanceof Step.WaitForTip) {
                wait = info;
            }
            if (dependent == null && info.step instanceof Step.Shoot && info.targetSide == partner.newUpSide) {
                dependent = info;
            }
        }
        if (wait == null) {
            return dependent == null ? Double.POSITIVE_INFINITY : dependent.launchSec - timing.tipSettleSec();
        }
        double giveUp = ((Step.WaitForTip) wait.step).giveUpSec();
        double latest = Math.min(giveUp, latestGiveUpSec(wait));
        if (hasLateBranch(wait)) {
            // the full plan needs the tip confirmed by the switch time; later it takes the late branch
            latest = Math.min(latest, lateAfterSec(wait));
        }
        return latest - timing.tipSettleSec();
    }

    /**
     * Slack in s: the latest partner tip that still works minus the assumed one (below zero the route fails even with the assumed time).
     * {@code +infinity} if the route does not depend on the partner's tip; NaN if none is assumed.
     */
    public double partnerTipSlackSec() {
        return latestPartnerTipSec() - partnerTipSec;
    }

    /** True if the partner's tip is assumed but never happens because this route tipped the HIVE first. */
    public boolean partnerTipVoided() {
        return partnerTipVoided;
    }

    /** 1 if the partner's tip happens in the simulation (assumed, and not pre-empted by this route's own tip), else 0. */
    public int partnerTips() {
        int n = 0;
        for (TipEvent e : tipEvents) {
            if (e.byPartner) {
                n++;
            }
        }
        return n;
    }

    /**
     * LEAVE: the whole robot ends off every wall by {@code Checker.LEAVE_WALL_MARGIN_IN} at the END of AUTO (10.5.4, QA21).
     * Touching ANY wall (also in the LOADING ZONE) loses it, PARK is kept ({@link #park()}). Only the robot counts, not a POLLEN (QA47).
     */
    public boolean leave() {
        return leave;
    }

    /** Distance (in) from the footprint to the NEAREST wall at the end: 0 = touching, negative = through the wall. */
    public double endWallGapIn() {
        return endWallGapIn;
    }

    /** The wall {@link #endWallGapIn()} is measured to, in words, e.g. "red wall (x = 0)". */
    public String endNearestWall() {
        return endNearestWall;
    }

    /** PARK: the robot ends overlapping the own LOADING ZONE. */
    public boolean park() {
        return park;
    }

    /** How far into the zone the end pose reaches (smaller side of the overlap box, inches); 0 if not parked. */
    public double parkOverlapIn() {
        return parkOverlapIn;
    }

    public int leavePoints() {
        return leave ? GameRules.LEAVE_POINTS : 0;
    }

    public int parkPoints() {
        return park ? GameRules.PARK_POINTS : 0;
    }

    /** Points of the HIVE tips OUR volleys cause. */
    public int tipPoints() {
        return tips * GameRules.TIP_POINTS;
    }

    /** Points the alliance gets from the partner's assumed tip. Shown next to the route's points but NOT part of {@link #points()}. */
    public int partnerTipPoints() {
        return partnerTips() * GameRules.TIP_POINTS;
    }

    /**
     * The AUTO points OUR robot can claim if all goes to plan: LEAVE and PARK from the end pose plus 20 per HIVE TIP its own volleys cause.
     * A ceiling, not a forecast. The partner's tip is in {@link #partnerTipPoints()}.
     */
    public int points() {
        return leavePoints() + parkPoints() + tipPoints();
    }

    // ---- expected points: the ceiling weighed by how likely each POLLEN lands ----

    /**
     * Chance that this volley tips the HIVE if each POLLEN lands with {@code Auto.PLAN_SHOT_SUCCESS} ({@link TipModel#chanceAtLeast}).
     * At least {@code pollenInCellBefore + tipNeeded} of the {@code pollenInCellBefore + count} POLLEN must land. 0 if no tip.
     */
    public double tipChance(StepInfo info) {
        return tipChance(info, BioBuzzConstants.Auto.PLAN_SHOT_SUCCESS);
    }

    /** The same with another chance for one POLLEN to land (a "what if" for a better or worse shooter). */
    public double tipChance(StepInfo info, double chanceEachLands) {
        if (!info.tipped || !(info.step instanceof Step.Shoot)) {
            return 0.0;
        }
        int fired = info.pollenInCellBefore + ((Step.Shoot) info.step).count();
        return TipModel.chanceAtLeast(fired, info.pollenInCellBefore + info.tipNeeded, chanceEachLands);
    }

    /** Chance that this volley's tip AND every earlier tip of ours happen (a volley is skipped if the camera never sees an earlier tip). */
    public double tipChanceWithEarlierTips(StepInfo info, double chanceEachLands) {
        double chance = 1.0;
        for (StepInfo other : infos) {
            if (other.tipped) {
                chance *= tipChance(other, chanceEachLands);
            }
            if (other == info) {
                return chance;
            }
        }
        return 0.0;
    }

    /** The HIVE TIPs our volleys are expected to cause: the sum of the chance of each tip and every tip before it. */
    public double expectedTips(double chanceEachLands) {
        double expected = 0.0;
        for (StepInfo info : infos) {
            if (info.tipped) {
                expected += tipChanceWithEarlierTips(info, chanceEachLands);
            }
        }
        return expected;
    }

    /** Expected AUTO points of our HIVE tips: {@code GameRules.TIP_POINTS} per expected tip (the partner's tip is not counted). */
    public double expectedTipPoints() {
        return expectedTipPoints(BioBuzzConstants.Auto.PLAN_SHOT_SUCCESS);
    }

    /** The same with another chance for one POLLEN to land. */
    public double expectedTipPoints(double chanceEachLands) {
        return expectedTips(chanceEachLands) * GameRules.TIP_POINTS;
    }

    /** The AUTO points our robot can EXPECT (an estimate): LEAVE and PARK in full, HIVE TIPs by chance. {@link #points()}: the ceiling. */
    public double expectedPoints() {
        return expectedPoints(BioBuzzConstants.Auto.PLAN_SHOT_SUCCESS);
    }

    /** The same with another chance for one POLLEN to land. */
    public double expectedPoints(double chanceEachLands) {
        return leavePoints() + parkPoints() + expectedTipPoints(chanceEachLands);
    }

    /** The expected points in plain words, labelled as an estimate. */
    public String expectedPointsText() {
        double each = BioBuzzConstants.Auto.PLAN_SHOT_SUCCESS;
        StringBuilder s = new StringBuilder();
        s.append("about ").append(one(expectedPoints(each))).append(" (an estimate, not a promise): LEAVE ").append(leavePoints()).append(" + PARK ")
                .append(parkPoints()).append(" are certain if the route gets there");
        if (tips == 0) {
            s.append("; no volley of this route tips the HIVE by itself (a partner's assumed tip is never counted), so no tip is counted");
        } else {
            s.append(", plus ").append(one(expectedTipPoints(each))).append(" for the HIVE ").append(tips == 1 ? "TIP" : "TIPs").append(": ");
            int n = 0;
            for (StepInfo info : infos) {
                if (!info.tipped) {
                    continue;
                }
                n++;
                int fired = info.pollenInCellBefore + ((Step.Shoot) info.step).count();
                if (n > 1) {
                    s.append("; ");
                }
                s.append(tips == 1 ? "the tip" : "tip " + n).append(" needs ").append(info.pollenInCellBefore + info.tipNeeded).append(" of the ")
                        .append(fired).append(" POLLEN fired at the ").append(n == 1 ? "UP cell" : "cell that came up").append(" to land, which is ")
                        .append(percent(tipChance(info, each)));
                if (n > 1) {
                    s.append(" if the tips before it happened, ").append(percent(tipChanceWithEarlierTips(info, each))).append(" in all");
                }
            }
            s.append("; each tip is worth ").append(GameRules.TIP_POINTS).append(" points");
        }
        s.append(". Each POLLEN is assumed to land with the chance ").append(percent(each))
                .append(" (Auto.PLAN_SHOT_SUCCESS: the team measured 100% in AUTO on 2026-12-15)");
        return s.toString();
    }

    /**
     * Route time in s when the LAST own HIVE tip is planned complete: {@code Auto.TIP_SETTLE_PLAN_SEC} after the tipping POLLEN leaves.
     * NaN if the route tips nothing itself.
     */
    public double lastTipCompleteSec() {
        double last = Double.NaN;
        for (TipEvent e : tipEvents) {
            if (!e.byPartner) {
                double done = timing.tipCompleteAtSec(e.timeSec);
                last = Double.isNaN(last) ? done : Math.max(last, done);
            }
        }
        return last;
    }

    /**
     * When the last own tip is planned complete, in plain words: a tip complete before TELEOP starts (AUTO plus transition) counts as AUTO
     * (manual 10.5), even after the buzzer. Empty if the route tips nothing.
     */
    public String lastTipCompleteText() {
        double done = lastTipCompleteSec();
        if (Double.isNaN(done)) {
            return "";
        }
        double buzzer = GameRules.AUTO_DURATION_SEC;
        double teleop = buzzer + GameRules.TRANSITION_SEC;
        String when = "the last tip of ours is planned complete at " + one(done) + " s (" + one(BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC)
                + " s after its POLLEN leaves the shooter, Auto.TIP_SETTLE_PLAN_SEC)";
        if (done <= buzzer) {
            return when + ", before the " + one(buzzer) + " s buzzer";
        }
        if (done < teleop) {
            return when + ", after the " + one(buzzer) + " s buzzer but before TELEOP starts at " + one(teleop)
                    + " s, so it still counts as AUTO (manual 10.5); FIRST does not write down how a scorer treats a tip that is still swinging at the buzzer";
        }
        return when + ", AFTER TELEOP starts at " + one(teleop) + " s, so it would count as TELEOP, not AUTO";
    }

    private static String one(double value) {
        return String.format(Locale.ROOT, "%.1f", value);
    }

    private static String percent(double chance) {
        return one(chance * 100.0) + " percent";
    }
}
