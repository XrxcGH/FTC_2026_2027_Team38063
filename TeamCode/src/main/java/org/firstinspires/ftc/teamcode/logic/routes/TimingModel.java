package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Estimates the time of each route step (a PLAN, never a promise) from the placeholder numbers in {@link BioBuzzConstants.Auto}.
 * A leg speeds up, cruises and brakes; turning happens while driving, so a leg costs the longer of the two, plus a settle time.
 * A leg that starts with a big turn first turns on the spot (like the robot does), then drives.
 * While POLLEN are held, a push toward the front is gentle ({@link LegMotion}): the robot drives with the same limits.
 */
public final class TimingModel {

    /** All inputs of the model. Defaults come from {@link BioBuzzConstants.Auto}. */
    public static final class Params {
        public double cruiseInPerSec = BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC;
        public double accelInPerSec2 = BioBuzzConstants.Auto.ACCEL_IN_PER_SEC2;
        /** Gentle stop and gentle start, in/s^2 ({@link LegMotion}). */
        public double gentleStopInPerSec2 = BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2;
        public double gentleStartInPerSec2 = BioBuzzConstants.Auto.GENTLE_START_IN_PER_SEC2;
        public double turnRateDegPerSec = BioBuzzConstants.Auto.TURN_RATE_DEG_PER_SEC;
        /** Extra time (s) of a leg that turns 60 deg or more while driving ({@code Auto.TURN_WHILE_DRIVING_PLAN_SEC}). */
        public double turnWhileDrivingSec = BioBuzzConstants.Auto.TURN_WHILE_DRIVING_PLAN_SEC;
        public double settleSec = BioBuzzConstants.Auto.SETTLE_SEC;
        public double aimSpinUpSec = BioBuzzConstants.Auto.AIM_SPINUP_SEC;
        /** Aim time (s) once the flywheel already spun up during the drive or wait before the volley; never more than aimSpinUpSec. */
        public double aimAfterPreSpinSec = BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC;
        public double timePerShotSec = BioBuzzConstants.Auto.TIME_PER_SHOT_SEC;
        /** Gate arm opening time (s, {@code Gate.OPEN_SEC}): the feeder waits for it, once per volley. */
        public double gateOpenSec = Math.max(0.0, BioBuzzConstants.Gate.OPEN_SEC);
        /** Time (s) the robot must stand still before the gate starts to open early ({@code Gate.STILL_SEC}). */
        public double gateStillSec = Math.max(0.0, BioBuzzConstants.Gate.STILL_SEC);
        /**
         * Still time (s) at the end of the aim: the ALIGN settle ({@code AutoShoot.ALIGN_SETTLE_SEC}), but only if the gate counts a
         * settled robot as still (its still limits are at least the ALIGN speed and turn limits); else 0.
         */
        public double alignSettleStillSec = alignSettleStillSecFromConstants();
        /**
         * True if a still wait at the shooting pose right before the volley (tip wait, camera wait, flywheel pre-spinning) hides gate
         * opening time too: only if a settled ALIGN also counts as still for the gate (else the aim could close it again).
         */
        public boolean gateOpensInWait = settledIsStillFromConstants();
        /**
         * Aim error (deg) the camera accepts without turning the robot (AUTO turn-only: inside the ALIGN heading tolerance, never past
         * the shot tolerance). A shooting pose aimed worse than this gets a camera turn after the wait, which closes the gate again.
         */
        public double aimedWithoutTurnDeg = Math.min(AutoAimSettings.AutoShoot.ALIGN_HEADING_TOL_DEG, AutoAimSettings.AutoShoot.SHOT_HEADING_TOL_DEG);
        /** Seconds from a POLLEN leaving the shooter to landing in the HIVE cell (a tip happens when it lands). */
        public double ballFlightSec = BioBuzzConstants.Auto.BALL_FLIGHT_SEC;
        /** Seconds from the tipping POLLEN landing until the feeder has stopped (the camera has seen the tip). */
        public double tipStopLatencySec = BioBuzzConstants.Auto.TIP_STOP_LATENCY_SEC;
        /** Fraction of the cruise speed for the FLOWER collect's straight drive in and back-out ({@code Shovel.COLLECT_DRIVE_POWER}). */
        public double collectSpeedFraction = BioBuzzConstants.Shovel.COLLECT_DRIVE_POWER;
        /** Fraction of the cruise speed for the collect's first drive in ({@code Shovel.COLLECT_DRIVE_IN_POWER}). */
        public double collectInSpeedFraction = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_POWER;
        /** FLOWER collect: seating on the FLOWER before the shovel goes out (s, {@code Shovel.COLLECT_SEAT_PLAN_SEC}). */
        public double collectSeatSec = BioBuzzConstants.Shovel.COLLECT_SEAT_PLAN_SEC;
        /** FLOWER collect: shovel out, standing still at the spot (s, {@code Shovel.EXTEND_SEC}). */
        public double shovelExtendSec = BioBuzzConstants.Shovel.EXTEND_SEC;
        /** FLOWER collect: wait at the end of the drive in with the intake on (s, {@code Shovel.COLLECT_SEC}). */
        public double collectSec = BioBuzzConstants.Shovel.COLLECT_SEC;
        /** FLOWER collect: the shovel jogs at the back wall (s); the wait lasts at least this long. */
        public double collectJogSec = FlowerCollect.jogSec(BioBuzzConstants.Shovel.COLLECT_JOG_COUNT,
                BioBuzzConstants.Shovel.COLLECT_JOG_HALF_SEC);
        /** FLOWER collect: wiggles (back and in again) after the wait. */
        public int collectWiggleCount = BioBuzzConstants.Shovel.COLLECT_WIGGLE_COUNT;
        /** FLOWER collect: one wiggle at least this long (s, {@code Shovel.COLLECT_WIGGLE_PLAN_SEC}, measured). */
        public double collectWiggleSec = BioBuzzConstants.Shovel.COLLECT_WIGGLE_PLAN_SEC;
        /** FLOWER collect: the first drive in takes this much more than its travel (s, {@code Shovel.COLLECT_DRIVE_IN_PLAN_EXTRA_SEC}). */
        public double collectDriveInExtraSec = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_PLAN_EXTRA_SEC;
        /** Fraction of the cruise speed for the straight drive into a GARDEN or floor pick-up and the back-out. */
        public double intakeSpeedFraction = BioBuzzConstants.Auto.INTAKE_APPROACH_SPEED_FRACTION;
        /** GARDEN: the stop (s) at the wall each time before it backs up ({@code Auto.GARDEN_WALL_PAUSE_SEC}). */
        public double gardenWallPauseSec = BioBuzzConstants.Auto.GARDEN_WALL_PAUSE_SEC;
        /** Seconds the camera must see the tipped cell steady before the HIVE counts as FULLY tipped (team camera rule, built on the TIPPED definition in manual 10.5.1). */
        public double tipSettleSec = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
        /** Seconds from the tipping POLLEN leaving the shooter until the tip is complete ({@code Auto.TIP_SETTLE_PLAN_SEC}). */
        public double tipCompletePlanSec = BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC;
        /** A leg that starts with a turn bigger than this (deg) turns on the spot first, then drives ({@code Run.PRE_TURN_MIN_DEG}). */
        public double preTurnMinDeg = AutoPlanning.Run.PRE_TURN_MIN_DEG;

        /** A copy of these inputs that can be changed without touching the original. */
        public Params copy() {
            Params c = new Params();
            c.cruiseInPerSec = cruiseInPerSec;
            c.accelInPerSec2 = accelInPerSec2;
            c.gentleStopInPerSec2 = gentleStopInPerSec2;
            c.gentleStartInPerSec2 = gentleStartInPerSec2;
            c.turnRateDegPerSec = turnRateDegPerSec;
            c.settleSec = settleSec;
            c.aimSpinUpSec = aimSpinUpSec;
            c.aimAfterPreSpinSec = aimAfterPreSpinSec;
            c.timePerShotSec = timePerShotSec;
            c.gateOpenSec = gateOpenSec;
            c.gateStillSec = gateStillSec;
            c.alignSettleStillSec = alignSettleStillSec;
            c.gateOpensInWait = gateOpensInWait;
            c.aimedWithoutTurnDeg = aimedWithoutTurnDeg;
            c.ballFlightSec = ballFlightSec;
            c.tipStopLatencySec = tipStopLatencySec;
            c.collectSpeedFraction = collectSpeedFraction;
            c.collectInSpeedFraction = collectInSpeedFraction;
            c.collectSeatSec = collectSeatSec;
            c.turnWhileDrivingSec = turnWhileDrivingSec;
            c.shovelExtendSec = shovelExtendSec;
            c.collectSec = collectSec;
            c.collectJogSec = collectJogSec;
            c.collectWiggleCount = collectWiggleCount;
            c.collectWiggleSec = collectWiggleSec;
            c.collectDriveInExtraSec = collectDriveInExtraSec;
            c.intakeSpeedFraction = intakeSpeedFraction;
            c.gardenWallPauseSec = gardenWallPauseSec;
            c.tipSettleSec = tipSettleSec;
            c.tipCompletePlanSec = tipCompletePlanSec;
            c.preTurnMinDeg = preTurnMinDeg;
            return c;
        }
    }

    private static final double TINY = 1e-9;

    /**
     * ALIGN_SETTLE_SEC (s) if a settled robot also counts as still for the gate, else 0. The gate's limits (Gate.STILL_*, never above
     * AutoShoot.SHOT_MAX_*, as BallGate uses them) must be at least the ALIGN limits.
     */
    static double alignSettleStillSecFromConstants() {
        return settledIsStillFromConstants() ? Math.max(0.0, AutoAimSettings.AutoShoot.ALIGN_SETTLE_SEC) : 0.0;
    }

    /** True if a robot settled by the ALIGN limits also counts as still for the gate (Gate.STILL_*, capped as BallGate caps them). */
    static boolean settledIsStillFromConstants() {
        double stillSpeed = Math.min(BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_SPEED_IN_S);
        double stillTurn = Math.min(BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_OMEGA_DEG_S);
        return stillSpeed >= AutoAimSettings.AutoShoot.ALIGN_SPEED_TOL_IN_S && stillTurn >= AutoAimSettings.AutoShoot.ALIGN_OMEGA_TOL_DEG_S;
    }

    private final Params p;
    /** A leg that turns this much (deg) or more while driving costs the whole {@code turnWhileDrivingSec}. */
    private static final double FULL_TURN_COST_DEG = 60.0;

    public TimingModel() {
        this(new Params());
    }

    public TimingModel(Params params) {
        this.p = params;
    }

    /** The settle time after a stop (s): a leg that flows into the next one skips it. */
    public double settleSec() {
        return p.settleSec;
    }

    /** Time to travel {@code distanceIn} inches from rest to rest at the given fraction of the cruise speed. */
    public double translationSeconds(double distanceIn, double speedFraction) {
        if (distanceIn <= TINY) {
            return 0.0;
        }
        double v = p.cruiseInPerSec * speedFraction;
        double a = p.accelInPerSec2;
        double rampDistance = v * v / a;          // distance used to reach v and to brake again
        if (distanceIn >= rampDistance) {
            return distanceIn / v + v / a;
        }
        return 2.0 * Math.sqrt(distanceIn / a);   // never reaches cruise speed
    }

    /**
     * The speed limits of a leg ({@link LegMotion}): its share of the cruise speed, lower if it turns a lot on the way, and a gentle
     * push toward the front while {@code pollenHeld}. The runner gives the robot exactly these.
     */
    public LegMotion motion(DrivePath path, double speedFraction, boolean pollenHeld) {
        double pre = preTurnSeconds(path);
        double turnAlong = path.totalTurnRadians() - (pre > 0.0 ? path.preTurnRadians() : 0.0);
        return LegMotion.of(path, pollenHeld, p.cruiseInPerSec * speedFraction, p.accelInPerSec2, p.gentleStartInPerSec2, p.gentleStopInPerSec2,
                p.turnRateDegPerSec, turnAlong);
    }

    /** Time to turn through {@code radians}. */
    public double turnSeconds(double radians) {
        return Math.abs(radians) / Math.toRadians(p.turnRateDegPerSec);
    }

    /**
     * Time the robot spends moving along a DRIVE leg (no settle time): the turn on the spot first if the leg starts with one
     * ({@link #preTurnSeconds}), then the longer of driving and the turning along the way. {@code pollenHeld} makes a push toward
     * the front gentle ({@link #motion}).
     */
    public double legTravelSeconds(DrivePath path, double speedFraction, boolean pollenHeld) {
        double pre = preTurnSeconds(path);
        double turnAlong = path.totalTurnRadians() - (pre > 0.0 ? path.preTurnRadians() : 0.0);
        // turning while driving slows the drive (the wheels share their power): measured on the field and in the simulation
        double turnCost = p.turnWhileDrivingSec * Math.min(1.0, Math.toDegrees(Math.abs(turnAlong)) / FULL_TURN_COST_DEG);
        return pre + Math.max(motion(path, speedFraction, pollenHeld).seconds(path.length()), turnSeconds(turnAlong)) + turnCost;
    }

    /** Time of the turn on the spot before a leg, s: the robot turns first when the leg starts more than {@code preTurnMinDeg} off. */
    public double preTurnSeconds(DrivePath path) {
        double turn = path.preTurnRadians();
        return Math.toDegrees(turn) > p.preTurnMinDeg ? turnSeconds(turn) : 0.0;
    }

    /** Duration of a DRIVE leg: the longer of driving and turning, plus the settle if the robot moved at all. */
    public double legSeconds(DrivePath path, double speedFraction) {
        return legSeconds(path, speedFraction, false);
    }

    /** As {@link #legSeconds(DrivePath, double)}; {@code pollenHeld} makes a push toward the front gentle. */
    public double legSeconds(DrivePath path, double speedFraction, boolean pollenHeld) {
        double travel = legTravelSeconds(path, speedFraction, pollenHeld);
        if (travel <= TINY) {
            return 0.0;
        }
        return travel + p.settleSec;
    }

    /**
     * Distance covered, in, {@code seconds} after a path of {@code distanceIn} in starts (profile of {@link #translationSeconds}).
     * Kept for its tests; the plan's leg sampling uses {@link LegMotion#distanceAfter}.
     */
    public double distanceAfter(double distanceIn, double speedFraction, double seconds) {
        if (seconds <= 0.0 || distanceIn <= TINY) {
            return 0.0;
        }
        double total = translationSeconds(distanceIn, speedFraction);
        if (seconds >= total) {
            return distanceIn;
        }
        double v = p.cruiseInPerSec * speedFraction;
        double a = p.accelInPerSec2;
        boolean reachesCruise = distanceIn >= v * v / a;
        double rampSec = reachesCruise ? v / a : total / 2.0;
        if (seconds <= rampSec) {
            return 0.5 * a * seconds * seconds;                  // speeding up
        }
        double left = total - seconds;
        if (!reachesCruise || left <= rampSec) {
            return distanceIn - 0.5 * a * left * left;           // braking
        }
        return 0.5 * a * rampSec * rampSec + v * (seconds - rampSec);     // cruising
    }

    /** Duration of the implicit straight move to an INTAKE, SHOOT or PARK pose (0 if the robot is already there). */
    public double moveSeconds(Pose2 from, Pose2 to) {
        return moveSeconds(from, to, false);
    }

    /** As {@link #moveSeconds(Pose2, Pose2)}; {@code pollenHeld} makes a push toward the front gentle. */
    public double moveSeconds(Pose2 from, Pose2 to, boolean pollenHeld) {
        double drive = from.distanceTo(to) <= TINY ? 0.0 : motion(DrivePath.straight(from, to), 1.0, pollenHeld).seconds(from.distanceTo(to));
        double turn = turnSeconds(Angles.error(from.heading, to.heading));
        if (drive <= TINY && turn <= TINY) {
            return 0.0;
        }
        return Math.max(drive, turn) + p.settleSec;
    }

    /** Time standing at the intake pose with the intake running (a standing pick-up; a FLOWER uses {@link #collectSeconds}). */
    public double intakeSeconds(Step.Intake step) {
        return step.dwellSec();
    }

    /**
     * Time of a GARDEN or floor pick-up after the line-up pose: slow straight drive in, the time at the pick-up ({@link #atPickupSeconds}),
     * slow straight back-out (s).
     */
    public double straightPickupSeconds(StraightPickup pickup, Step.Intake step) {
        return straightPickupSeconds(pickup, step, false, false);
    }

    /** As above; {@code heldIn} / {@code heldOut}: POLLEN held on the drive in / on the back-out (gentle push toward the front). */
    public double straightPickupSeconds(StraightPickup pickup, Step.Intake step, boolean heldIn, boolean heldOut) {
        return legSeconds(pickup.approach, p.intakeSpeedFraction, heldIn) + atPickupSeconds(pickup, step, heldIn)
                + legSeconds(pickup.retreatPath, p.intakeSpeedFraction, heldOut);
    }

    /**
     * Time between the drive in and the back-out (s). A standing pick-up (floor): the dwell. A GARDEN pick-up: its wiggles and a stop
     * at the wall before each back-up ({@link #gardenWallPauseSeconds}). The runner does the same.
     */
    public double atPickupSeconds(StraightPickup pickup, Step.Intake step, boolean pollenHeld) {
        return pickup.dwells ? intakeSeconds(step) : gardenWiggleSeconds(pickup, pollenHeld) + gardenWallPauseSeconds(pickup);
    }

    /** GARDEN: the stops at the wall (s), one before each back-up: after the drive in and after each wiggle's drive in again. */
    public double gardenWallPauseSeconds(StraightPickup pickup) {
        return (pickup.wiggles + 1) * Math.max(0.0, p.gardenWallPauseSec);
    }

    /**
     * Time of the GARDEN front-back wiggles (s): each one backs up and drives in again at the intake speed, each a leg with its
     * settle. {@code pollenHeld}: POLLEN held before the pick-up (the runner counts the new ones only after it). 0 with no wiggle.
     */
    public double gardenWiggleSeconds(StraightPickup pickup, boolean pollenHeld) {
        if (pickup.wiggles <= 0) {
            return 0.0;
        }
        return pickup.wiggles * (legSeconds(pickup.wiggleOut, p.intakeSpeedFraction, pollenHeld)
                + legSeconds(pickup.wiggleIn, p.intakeSpeedFraction, pollenHeld));
    }

    /**
     * Time of a FLOWER collect after the move to its spot (s): shovel out standing still, the slow straight drive in (the whole
     * {@code COLLECT_DRIVE_IN_MAX_IN}), the wait with the intake on, the wiggle (out and in again), the slow straight back-out. {@code heldOut}: the robot holds the
     * collected POLLEN on the way out (gentle). The move in is made empty (a collect needs an empty robot).
     */
    public double collectSeconds(FlowerCollectPlan plan, boolean heldOut) {
        // the drive in, the wiggles and the back-out flow on with no stop (no settle); times from the field logs (2026-12-16)
        double wiggle = plan.wiggleBack == null ? 0.0 : Math.max(1, p.collectWiggleCount) * collectWiggleSeconds(plan, heldOut);
        return p.collectSeatSec + p.shovelExtendSec + legTravelSeconds(plan.driveIn, p.collectInSpeedFraction, false) + p.collectDriveInExtraSec
                + Math.max(p.collectSec, p.collectJogSec) + wiggle + legTravelSeconds(plan.backOut, p.collectSpeedFraction, heldOut);
    }

    /** Time (s) of one FLOWER collect wiggle (back and in again): the travel, at least the measured {@code collectWiggleSec}. */
    public double collectWiggleSeconds(FlowerCollectPlan plan, boolean heldOut) {
        if (plan.wiggleBack == null) {
            return 0.0;
        }
        return Math.max(p.collectWiggleSec, 2.0 * legTravelSeconds(plan.wiggleBack, p.collectSpeedFraction, heldOut));
    }

    /** Time (s) of a FLOWER collect's slow straight back-out, holding the POLLEN. */
    public double collectBackOutSeconds(FlowerCollectPlan plan) {
        return legTravelSeconds(plan.backOut, p.collectSpeedFraction, true);
    }

    /**
     * Time (s) a SHORT FLOWER collect saves (one wiggle and one shovel jog instead of all of them): the runner does that rather than
     * skip a collect that does not fit. Counted on the fast side (empty legs), so the short collect is never planned too short.
     */
    public double collectShortSavingSec(FlowerCollectPlan plan) {
        double wiggles = plan.wiggleBack == null ? 0.0 : (Math.max(1, p.collectWiggleCount) - 1) * collectWiggleSeconds(plan, false);
        double oneJog = Math.min(p.collectJogSec, 2.0 * org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel.COLLECT_JOG_HALF_SEC);
        return wiggles + Math.max(p.collectSec, p.collectJogSec) - Math.max(p.collectSec, oneJog);
    }

    /** Aim and spin-up, the gate wait, one feed time per POLLEN, or the step's fixed duration (flywheel starts from a stop). */
    public double shootSeconds(Step.Shoot step) {
        return shootSeconds(step, step.count());
    }

    /** Volley time for only {@code shots} POLLEN: aim and spin-up, the gate wait, one feed time per POLLEN (a fixed time is scaled). */
    public double shootSeconds(Step.Shoot step, int shots) {
        return shootSeconds(step, shots, 0.0);
    }

    /**
     * Volley time for {@code shots} POLLEN when the flywheel already spun for {@code preSpunSec} (s) before the volley
     * (the drive or wait right before it): {@link #aimSeconds}, then the part of the gate opening the robot could not hide
     * ({@link #gateWaitSeconds}), then one feed time per POLLEN. A fixed time is scaled.
     */
    public double shootSeconds(Step.Shoot step, int shots, double preSpunSec) {
        return shootSeconds(step, shots, preSpunSec, 0.0);
    }

    /**
     * As {@link #shootSeconds(Step.Shoot, int, double)}, after the robot already stood still at the shooting pose for
     * {@code stillWaitSec} (s) with the flywheel pre-spinning (tip wait, camera wait): the gate may open during that wait
     * ({@link #gateWaitSeconds(double, double)}).
     */
    public double shootSeconds(Step.Shoot step, int shots, double preSpunSec, double stillWaitSec) {
        if (step.hasFixedSeconds()) {
            return step.fixedSeconds() * shots / step.count();
        }
        return aimSeconds(preSpunSec) + gateWaitSeconds(preSpunSec, stillWaitSec) + shots * p.timePerShotSec;
    }

    /**
     * Seconds the robot stands still in the aim and spin-up, before the feeder may run: the ALIGN settle at the end of the aim
     * ({@code alignSettleStillSec}, at most the aim time), then the spin-up still left after the aim (the robot waits in place).
     * The turn of the aim itself is not still, so it is never counted.
     */
    public double stillBeforeFeedSeconds(double preSpunSec) {
        double aim = Math.max(0.0, Math.min(p.aimAfterPreSpinSec, p.aimSpinUpSec));
        double settle = Math.min(Math.max(0.0, p.alignSettleStillSec), aim);
        double spinUpLeft = Math.max(0.0, (p.aimSpinUpSec - aim) - Math.max(0.0, preSpunSec));
        return settle + spinUpLeft;
    }

    /**
     * The part of the gate opening ({@code gateOpenSec}) the volley still waits for, s. The gate opens early once the robot was still
     * for {@code gateStillSec}, so the rest of the still time ({@link #stillBeforeFeedSeconds}) hides that much of it.
     */
    public double gateWaitSeconds(double preSpunSec) {
        return gateWaitSeconds(preSpunSec, 0.0);
    }

    /**
     * As {@link #gateWaitSeconds(double)}, plus a still wait (s) at the shooting pose right before the volley with the flywheel
     * pre-spinning (tip wait, camera wait): the gate may already open there, so that wait hides opening time too. Only a wait the plan
     * really has: 0 (an on-time tip with no wait, or a move or turn after the wait) adds nothing. If the plan says the camera turns the robot
     * after the wait (RouteAnalysis: timing.cameraTurnsAt), the caller passes 0, because the turn closes the gate again.
     */
    public double gateWaitSeconds(double preSpunSec, double stillWaitSec) {
        double wait = p.gateOpensInWait ? Math.max(0.0, stillWaitSec) : 0.0;
        double hidden = Math.max(0.0, wait + stillBeforeFeedSeconds(preSpunSec) - p.gateStillSec);
        return Math.max(0.0, p.gateOpenSec - hidden);
    }

    /**
     * Aim and spin-up time of a volley, s. From a stop: aimSpinUpSec. After {@code preSpunSec} s of pre-spin: aimAfterPreSpinSec plus
     * whatever spin-up is still left, (aimSpinUpSec - aimAfterPreSpinSec) - preSpunSec, at least 0. So the saving is capped.
     */
    public double aimSeconds(double preSpunSec) {
        double aim = Math.max(0.0, Math.min(p.aimAfterPreSpinSec, p.aimSpinUpSec));
        double spinUp = p.aimSpinUpSec - aim;
        return aim + Math.max(0.0, spinUp - Math.max(0.0, preSpunSec));
    }

    /** Spin-up time (s) a pre-spin can still save: aimSpinUpSec minus the aim time after a pre-spin. */
    public double preSpinSavingSec() {
        return p.aimSpinUpSec - Math.max(0.0, Math.min(p.aimAfterPreSpinSec, p.aimSpinUpSec));
    }

    public double waitSeconds(Step.Wait step) {
        return step.seconds();
    }

    /** Duration of a WAIT that starts at route time {@code nowSec}, s: a wait-until ends at its clock time. */
    public double waitSeconds(Step.Wait step, double nowSec) {
        return step.secondsFrom(nowSec);
    }

    /**
     * Duration of a WAIT_FOR_TIP that starts at {@code nowSec}, s (route clock): the camera must see the cell steady for
     * {@code tipSettleSec} (team camera rule, manual 10.5.1 TIPPED), counted from the tip or from the start of the wait, whichever is later (the robot starts a new
     * count at each wait), never past {@code giveUpSec}. NaN {@code tipSec} (no tip): no wait.
     */
    public double waitForTipSeconds(double nowSec, double tipSec, double giveUpSec) {
        if (Double.isNaN(tipSec)) {
            return 0.0;
        }
        double endSec = Math.min(giveUpSec, confirmedAtSec(Math.max(nowSec, tipSec)));
        return Math.max(0.0, endSec - nowSec);
    }

    /** The route time at which the camera has confirmed a tip that is complete at {@code tipSec}: the tip plus the settle time. */
    public double confirmedAtSec(double tipSec) {
        return tipSec + p.tipSettleSec;
    }

    /**
     * Route time, s, when a tip is planned COMPLETE, if the tipping POLLEN lands at {@code landSec}. It left {@code ballFlightSec} earlier
     * and settles {@code Auto.TIP_SETTLE_PLAN_SEC} after leaving. A tip complete before TELEOP counts as AUTO (manual 10.5).
     */
    public double tipCompleteAtSec(double landSec) {
        return landSec - p.ballFlightSec + p.tipCompletePlanSec;
    }

    /** Seconds the camera needs before it calls a tipped HIVE fully tipped. */
    public double tipSettleSec() {
        return p.tipSettleSec;
    }

    /**
     * True if the camera turns the robot after a wait at a shooting pose aimed {@code aimErrorDeg} (deg) off the aim point: then the
     * gate closes again and the wait hides none of its opening.
     */
    public boolean cameraTurnsAt(double aimErrorDeg) {
        return !(Math.abs(aimErrorDeg) <= p.aimedWithoutTurnDeg);
    }

    /** Seconds the gate arm needs to open ({@code Gate.OPEN_SEC}). */
    public double gateOpenSec() {
        return p.gateOpenSec;
    }

    /** Seconds between two POLLEN of a volley (feeding one through the shooter). */
    public double timePerShotSec() {
        return p.timePerShotSec;
    }

    /** Seconds from a POLLEN leaving the shooter to landing in the HIVE cell. */
    public double ballFlightSec() {
        return p.ballFlightSec;
    }

    /** Seconds from the tipping POLLEN landing until the feeder has stopped because the camera has seen the tip. */
    public double tipStopLatencySec() {
        return p.tipStopLatencySec;
    }

    /** A new model with another feeder-stop latency, s; this one is unchanged. */
    public TimingModel withTipStopLatencySec(double seconds) {
        Params c = p.copy();
        c.tipStopLatencySec = seconds;
        return new TimingModel(c);
    }

    /** Full drive speed, in/s (the cruise speed at speed fraction 1). */
    public double fullSpeedInPerSec() {
        return p.cruiseInPerSec;
    }

    /**
     * Planned speed (in/s) {@code s} inches along a leg: it speeds up, cruises and brakes, like {@link #translationSeconds}.
     * The diagrams color the line by it.
     */
    public double speedAt(DrivePath path, double speedFraction, double s) {
        double d = path.length();
        double a = p.accelInPerSec2;
        double up = Math.sqrt(2.0 * a * Math.max(0.0, s));
        double down = Math.sqrt(2.0 * a * Math.max(0.0, d - s));
        return Math.min(p.cruiseInPerSec * speedFraction, Math.min(up, down));
    }
}
