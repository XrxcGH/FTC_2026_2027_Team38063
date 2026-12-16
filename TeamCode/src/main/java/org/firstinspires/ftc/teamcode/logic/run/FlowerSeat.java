package org.firstinspires.ftc.teamcode.logic.run;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * Seats the robot on the AUTO FLOWER collect spot with slow robot power (forward +, strafe + = left, turn + = counter-clockwise), so it
 * stands centered on the FLOWER before the shovel goes out. Pure Java, so a unit test can run it.
 * Robot reports (2026-12-09): plain "at least 0.25 power until inside the tolerance" overshot about 1.4 in. Here each axis slows down
 * near its target and brakes on the robot's own speed (measured from the pose), so it stops on the spot; a robot stopped short
 * (friction) gets a push that grows to {@link #STUCK_PUSH_POWER}.
 */
public final class FlowerSeat {
    /** Slower than this (in/s) counts as stopped. */
    private static final double STOPPED_IN_S = 2.0;
    /** A stuck robot's push grows to {@link #STUCK_PUSH_POWER} over this long (s). */
    private static final double PUSH_RAMP_SEC = 0.5;
    /** The most a stuck robot's push grows to (0-1). */
    static final double STUCK_PUSH_POWER = 0.25;
    /** Seated only after this long (s) on the spot and stopped: the pose is a few loops old, so one loop could still be moving. */
    private static final double SEATED_HOLD_SEC = 0.1;
    /** The seating: braking power per in/s of speed, and the most power on each axis (0-1). */
    private static final double SEAT_KD_PER_IN_S = 0.01;
    private static final double SEAT_MAX_POWER = 0.3;
    /** Turning back to the target heading: power per rad off, braking per rad/s, the most and (off by more than the tolerance) least power. */
    private static final double TURN_KP_PER_RAD = 2.5;
    private static final double TURN_KD_PER_RAD_S = 0.1;
    private static final double MAX_TURN = 0.3;
    private static final double MIN_TURN = 0.1;

    /** The numbers of one use: per axis, power per inch to go, braking per in/s, most power, least push, and forward tolerance. */
    public static final class Gains {
        final double sideKp;
        final double sideKd;
        final double sideMax;
        final double sidePush;
        final double forwardKp;
        final double forwardKd;
        final double forwardMax;
        final double forwardPush;
        /** Forward tolerance (in); NaN = the same as the sideways one passed to {@link #power}. */
        final double forwardTolIn;

        Gains(double sideKp, double sideKd, double sideMax, double sidePush, double forwardKp, double forwardKd, double forwardMax,
              double forwardPush, double forwardTolIn) {
            this.sideKp = sideKp;
            this.sideKd = sideKd;
            this.sideMax = sideMax;
            this.sidePush = sidePush;
            this.forwardKp = forwardKp;
            this.forwardKd = forwardKd;
            this.forwardMax = forwardMax;
            this.forwardPush = forwardPush;
            this.forwardTolIn = forwardTolIn;
        }
    }

    /** The seating on the collect spot: slow and gentle on both axes (Auto.FLOWER_SEAT_*). */
    public static FlowerSeat seat() {
        double kp = BioBuzzConstants.Auto.FLOWER_SEAT_KP_PER_IN;
        double push = BioBuzzConstants.Auto.FLOWER_SEAT_MIN_POWER;
        return new FlowerSeat(new Gains(kp, SEAT_KD_PER_IN_S, SEAT_MAX_POWER, push, kp, SEAT_KD_PER_IN_S, SEAT_MAX_POWER, push, Double.NaN));
    }

    private final Gains g;
    // Last loop: time (s) and pose; the robot's speed ahead and to its left (in/s), from the pose change.
    private double lastSec = Double.NaN;
    private Pose2 lastPose;
    private double speedAhead;
    private double speedLeft;
    private double turnRate;
    // When the robot stopped short of the target (s), NaN while it moves or is on it.
    private double stuckSince = Double.NaN;
    // Since when (s) it has stood on the target, stopped and turned to it; NaN while it does not.
    private double onSpotSince = Double.NaN;

    FlowerSeat(Gains gains) {
        this.g = gains;
    }

    /** The seating gains (the same as {@link #seat()}). */
    public FlowerSeat() {
        this(seat().g);
    }

    /** Power {forward, strafe, turn} (each -1..1) toward {@code target} from {@code pose} at time {@code nowSec} (s). Call every loop. */
    public double[] power(double nowSec, Pose2 pose, Pose2 target, double toleranceIn) {
        if (lastPose != null && nowSec > lastSec) {
            // the speed from the pose change, in the robot's frame: right even when the target just changed (the next slide)
            double vx = (pose.x - lastPose.x) / (nowSec - lastSec);
            double vy = (pose.y - lastPose.y) / (nowSec - lastSec);
            speedAhead = vx * Math.cos(pose.heading) + vy * Math.sin(pose.heading);
            speedLeft = -vx * Math.sin(pose.heading) + vy * Math.cos(pose.heading);
            turnRate = Angles.error(lastPose.heading, pose.heading) / (nowSec - lastSec);
        }
        lastSec = nowSec;
        lastPose = pose;
        double ahead = pose.forwardOf(target.x, target.y);
        double left = pose.leftOf(target.x, target.y);
        double forwardTol = Double.isNaN(g.forwardTolIn) ? toleranceIn : g.forwardTolIn;
        boolean off = Math.abs(ahead) > forwardTol || Math.abs(left) > toleranceIn;
        boolean stopped = Math.abs(speedAhead) < STOPPED_IN_S && Math.abs(speedLeft) < STOPPED_IN_S;
        if (off && stopped) {
            if (Double.isNaN(stuckSince)) {
                stuckSince = nowSec;
            }
        } else {
            stuckSince = Double.NaN;
        }
        boolean onSpot = !off && stopped
                && Math.toDegrees(Angles.distance(pose.heading, target.heading)) <= BioBuzzConstants.Auto.FLOWER_SEAT_HEADING_TOLERANCE_DEG;
        if (!onSpot) {
            onSpotSince = Double.NaN;
        } else if (Double.isNaN(onSpotSince)) {
            onSpotSince = nowSec;
        }
        // the error shrinks at minus the speed: braking power = kd * (rate of the error)
        double forward = axis(ahead, -speedAhead, forwardTol, g.forwardKp, g.forwardKd, g.forwardMax, push(nowSec, g.forwardPush));
        double strafe = axis(left, -speedLeft, toleranceIn, g.sideKp, g.sideKd, g.sideMax, push(nowSec, g.sidePush));
        return new double[] {forward, strafe, turnPower(pose, target, turnRate)};
    }

    /**
     * True when the robot has stood on the target for SEATED_HOLD_SEC: within the tolerances, stopped and turned to it (as judged by
     * the last {@link #power} call; call that first in the same loop).
     */
    public boolean seated() {
        return !Double.isNaN(onSpotSince) && lastSec - onSpotSince >= SEATED_HOLD_SEC;
    }

    // Turn power back to the target heading, braked on the turn rate (rad/s); off by more than the tolerance: at least MIN_TURN.
    private static double turnPower(Pose2 pose, Pose2 target, double omegaRadS) {
        double headingError = Angles.error(pose.heading, target.heading);
        double turn = Math.max(-MAX_TURN, Math.min(MAX_TURN, TURN_KP_PER_RAD * headingError - TURN_KD_PER_RAD_S * omegaRadS));
        if (Math.abs(headingError) > Math.toRadians(BioBuzzConstants.Auto.FLOWER_SEAT_HEADING_TOLERANCE_DEG)) {
            turn = Math.copySign(Math.max(Math.abs(turn), MIN_TURN), headingError);
        }
        return turn;
    }

    // The least push (0-1) for a robot stopped short: from {@code base}, growing while it stays stuck.
    private double push(double nowSec, double base) {
        double high = Math.max(base, STUCK_PUSH_POWER);
        if (Double.isNaN(stuckSince)) {
            return base;
        }
        return Math.min(high, base + (high - base) * (nowSec - stuckSince) / PUSH_RAMP_SEC);
    }

    // One axis: inches to go {@code e}, their change per second {@code rate} (negative while closing in).
    private static double axis(double e, double rate, double toleranceIn, double kp, double kd, double max, double push) {
        if (Math.abs(e) <= toleranceIn && Math.abs(rate) < STOPPED_IN_S) {
            return 0.0;
        }
        double p = kp * e + kd * rate;
        p = Math.max(-max, Math.min(max, p));
        // stopped short and the push points at the target: at least the least push, or friction holds the robot
        if (Math.abs(e) > toleranceIn && Math.abs(rate) < STOPPED_IN_S && p * e >= 0.0 && Math.abs(p) < push) {
            p = Math.copySign(push, e);
        }
        return p;
    }
}
