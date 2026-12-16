package org.firstinspires.ftc.teamcode.logic.routes;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * A GARDEN or floor pick-up done STRAIGHT: line up in front of the POLLEN (same x side and heading as the pick-up pose, backed off
 * {@code Auto.INTAKE_LINEUP_STANDOFF_IN}), drive straight in slowly with the intake on, then back straight out to the line-up pose.
 * A floor pick-up stands at the pick-up pose for its dwell first ({@link #dwells}).
 * A GARDEN pick-up ALWAYS wiggles and never stands still: as soon as the drive in reaches the wall it backs up
 * {@code Auto.GARDEN_WIGGLE_BACK_IN} and drives in again until the wall, {@code Auto.GARDEN_WIGGLE_COUNT} times, intake on, to knock
 * the POLLEN off the wall; then it backs out. Never deeper than the pick-up pose, never behind the line-up pose. Taking fewer than 4,
 * the runner's G407 clock turns the intake off in time while the wiggle goes on.
 * A sideways move into the POLLEN row would knock the POLLEN away. Used by {@link RouteAnalysis}, the validator and the runner.
 */
public final class StraightPickup {
    /** Where the straight drive in starts: the pick-up pose backed off along its heading. The INTAKE step ends here too. */
    public final Pose2 lineUp;
    /** Where the robot takes the POLLEN (the step's robot pose). */
    public final Pose2 pickUp;
    /** How far the line-up pose is behind the pick-up pose (in). */
    public final double standoffIn;
    /** The straight drive in: from the line-up pose (or the point of the line the robot already stands on) to the pick-up pose. */
    public final DrivePath approach;
    /** The straight back-out: pick-up pose to line-up pose. */
    public final DrivePath retreatPath;
    /**
     * True = the robot stands at the pick-up pose for the step's dwell (floor). False = a GARDEN pick-up: no standing, it backs up as
     * soon as it reaches the wall.
     */
    public final boolean dwells;
    /** Front-back wiggles after the drive in (GARDEN pick-up only; 0 = none). */
    public final int wiggles;
    /** How far (in) one wiggle backs up from the pick-up pose; never more than the standoff, so it stays on the line in. */
    public final double wiggleBackIn;
    /** One wiggle: the back-up from the pick-up pose, and the drive in again to it (null if no wiggle). */
    public final DrivePath wiggleOut;
    public final DrivePath wiggleIn;

    private StraightPickup(Pose2 pickUp, double standoffIn, Pose2 approachStart, boolean dwells, int wiggles, double wiggleBackIn) {
        this.pickUp = pickUp;
        this.standoffIn = standoffIn;
        this.dwells = dwells;
        this.lineUp = pointBehind(pickUp, standoffIn);
        this.approach = DrivePath.straight(approachStart == null ? lineUp : approachStart, pickUp);
        this.retreatPath = DrivePath.straight(pickUp, lineUp);
        double back = Math.max(0.0, Math.min(wiggleBackIn, standoffIn));
        this.wiggles = back > 0.0 && !dwells ? Math.max(0, wiggles) : 0;
        this.wiggleBackIn = this.wiggles > 0 ? back : 0.0;
        Pose2 backed = pointBehind(pickUp, this.wiggleBackIn);
        this.wiggleOut = this.wiggles > 0 ? DrivePath.straight(pickUp, backed) : null;
        this.wiggleIn = this.wiggles > 0 ? DrivePath.straight(backed, pickUp) : null;
    }

    /** The pose {@code in} inches behind {@code p} along its heading, same heading. */
    public static Pose2 pointBehind(Pose2 p, double in) {
        return new Pose2(p.x - in * Math.cos(p.heading), p.y - in * Math.sin(p.heading), p.heading);
    }

    /** The straight pick-up of a GARDEN or floor INTAKE with the robot's standoff; null for a FLOWER (it has its own, {@link FlowerCollectPlan}). */
    public static StraightPickup of(Step.Intake step) {
        return of(step, BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN);
    }

    /** As {@link #of(Step.Intake)} with another standoff (in). */
    public static StraightPickup of(Step.Intake step, double standoffIn) {
        if (step.source() == IntakeSource.FLOWER || step.robotPose() == null) {
            return null;
        }
        boolean garden = step.source() == IntakeSource.GARDEN;
        return new StraightPickup(step.robotPose(), standoffIn, null, !garden, garden ? BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT : 0,
                BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN);
    }

    /** The same pick-up done the old way: it stands at the pick-up pose for the dwell, no wiggle (no route uses it for a GARDEN now). */
    public StraightPickup standing() {
        return dwells ? this : new StraightPickup(pickUp, standoffIn, approach.start(), true, 0, 0.0);
    }

    /** The same pick-up, but the drive in starts where {@code p} stands on the line (for a robot that is already on it). */
    public StraightPickup startingAt(Pose2 p) {
        return new StraightPickup(pickUp, standoffIn, pointOnLine(p), dwells, wiggles, wiggleBackIn);
    }

    /**
     * The same pick-up moved sideways onto a parallel line through {@code p}, drive in starting where {@code p} stands. For a robot that
     * stopped a little beside the line (a wall, or a small error the drive will not fix): it still drives in straight, never sideways.
     */
    public StraightPickup alongside(Pose2 p) {
        double left = lineUp.leftOf(p.x, p.y);   // + = robot is left of the line (in)
        double h = pickUp.heading;
        Pose2 moved = new Pose2(pickUp.x - left * Math.sin(h), pickUp.y + left * Math.cos(h), h);
        return new StraightPickup(moved, standoffIn, null, dwells, wiggles, wiggleBackIn).startingAt(p);
    }

    /** How far (in) {@code p} is past the line-up pose toward the pick-up pose: 0 at the line-up, {@link #standoffIn} at the pick-up. */
    public double alongIn(Pose2 p) {
        return lineUp.forwardOf(p.x, p.y);
    }

    /** How far (in) {@code p} is beside the straight line in (either side). */
    public double offLineIn(Pose2 p) {
        return Math.abs(lineUp.leftOf(p.x, p.y));
    }

    /**
     * True if the robot at {@code p} is on the straight line in: between the line-up and pick-up poses (give or take {@code tolIn}),
     * at most {@code tolIn} beside it, and turned to the pick-up heading within {@code headingTolRad}.
     */
    public boolean onLine(Pose2 p, double tolIn, double headingTolRad) {
        double along = alongIn(p);
        return along >= -tolIn && along <= standoffIn + tolIn && offLineIn(p) <= tolIn
                && Angles.distance(p.heading, pickUp.heading) <= headingTolRad;
    }

    /** The point of the line (line-up to pick-up) nearest to {@code p}, with the pick-up heading. */
    public Pose2 pointOnLine(Pose2 p) {
        double along = Math.max(0.0, Math.min(standoffIn, alongIn(p)));
        return new Pose2(lineUp.x + along * Math.cos(pickUp.heading), lineUp.y + along * Math.sin(pickUp.heading), pickUp.heading);
    }
}
