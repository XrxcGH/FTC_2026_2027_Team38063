package org.firstinspires.ftc.teamcode.logic.driving;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;

/**
 * The FLOWER collect geometry and the straight drive in and out, shared by the TeleOp assist ({@link FlowerAssist}) and the AUTO
 * collect (RouteExecutor). The robot stands CENTERED on the FLOWER, front (the intake) toward it. Pure Java, no hardware.
 * Units: in, rad, s, power 0-1.
 */
public final class FlowerCollect {
    private FlowerCollect() {
    }

    /**
     * The collect pose for FLOWER {@code flower}: robot center on the FLOWER's centerline, facing it squarely, the front edge
     * {@code gapIn} (in) out from the plate's outer edge ({@code plateEdgeFromWallIn} from the wall). {@code frontExtentIn}: robot
     * center to its front edge (in).
     */
    public static Pose2 spot(AllianceField field, int flower, double frontExtentIn, double plateEdgeFromWallIn, double gapIn) {
        return field.flowerPose(flower, plateEdgeFromWallIn + gapIn + frontExtentIn, 0.0, Math.PI);
    }

    /** Gap (in) between the robot's front edge and FLOWER {@code flower}'s plate (negative = the front edge is over the plate). */
    public static double gapIn(AllianceField field, int flower, Pose2 robot, double frontExtentIn, double plateEdgeFromWallIn) {
        return depthIn(field, flower, robot) - frontExtentIn - plateEdgeFromWallIn;
    }

    /** Robot center out from FLOWER {@code flower}'s wall (in). */
    public static double depthIn(AllianceField field, int flower, Pose2 robot) {
        return field.flowerWallDistance(flower, new Point2(robot.x, robot.y));
    }

    /** The pose on FLOWER {@code flower}'s centerline at the depth of {@code robot}, facing the FLOWER: where the straight drive aims. */
    public static Pose2 onLine(AllianceField field, int flower, Pose2 robot) {
        return onLine(field, flower, robot, 0.0);
    }

    /** As {@link #onLine(AllianceField, int, Pose2)} on a line {@code rightIn} (in) to the robot's right of the centerline. */
    public static Pose2 onLine(AllianceField field, int flower, Pose2 robot, double rightIn) {
        // along the wall, + is 90 deg counter-clockwise from inward: the right of a robot that faces the FLOWER
        return field.flowerPose(flower, depthIn(field, flower, robot), rightIn, Math.PI);
    }

    /**
     * Robot-centric power {forward, strafe (+ = left), turn (+ = counter-clockwise)} for the straight drive: {@code forward}
     * (+ = toward the FLOWER), with sideways power back onto the centerline ({@code centerKpPerIn} per in) and turn power back to
     * facing it ({@code headingKpPerDeg} per deg), each no bigger than the drive power.
     */
    public static double[] straightPower(AllianceField field, int flower, Pose2 robot, double forward, double centerKpPerIn,
                                         double headingKpPerDeg) {
        return straightPower(field, flower, robot, forward, centerKpPerIn, headingKpPerDeg, 0.0);
    }

    /** As above, centered on a line {@code rightIn} (in) to the robot's right of the centerline. */
    public static double[] straightPower(AllianceField field, int flower, Pose2 robot, double forward, double centerKpPerIn,
                                         double headingKpPerDeg, double rightIn) {
        return straightPower(field, flower, robot, forward, centerKpPerIn, headingKpPerDeg, rightIn, 0.0);
    }

    /** Off the line by more than this (in), the sideways power is at least the minimum. */
    private static final double CENTER_MIN_FROM_IN = 0.2;

    /** As above, with at least {@code minStrafe} sideways power (0-1) while more than 0.2 in off the line. */
    public static double[] straightPower(AllianceField field, int flower, Pose2 robot, double forward, double centerKpPerIn,
                                         double headingKpPerDeg, double rightIn, double minStrafe) {
        double[] p = straightPowerRaw(field, flower, robot, forward, centerKpPerIn, headingKpPerDeg, rightIn);
        Pose2 line = onLine(field, flower, robot, rightIn);
        double off = Math.hypot(line.x - robot.x, line.y - robot.y);
        if (off > CENTER_MIN_FROM_IN && p[1] != 0.0 && Math.abs(p[1]) < minStrafe) {
            p[1] = Math.copySign(Math.min(minStrafe, Math.abs(forward)), p[1]);
        }
        return p;
    }

    /** Depth (in, robot center from the wall) where the first drive in ends at the latest: the front edge at standoff - driveInMax from the plate. */
    public static double plannedEndDepthIn(double frontExtentIn, double plateEdgeFromWallIn, double standoffIn, double driveInMaxIn) {
        return frontExtentIn + plateEdgeFromWallIn + standoffIn - driveInMaxIn;
    }

    private static double[] straightPowerRaw(AllianceField field, int flower, Pose2 robot, double forward, double centerKpPerIn,
                                             double headingKpPerDeg, double rightIn) {
        Pose2 line = onLine(field, flower, robot, rightIn);
        double ex = line.x - robot.x;
        double ey = line.y - robot.y;
        double left = -ex * Math.sin(robot.heading) + ey * Math.cos(robot.heading);
        double turnDeg = Math.toDegrees(Angles.error(robot.heading, line.heading));
        double limit = Math.abs(forward);
        return new double[] {forward, clamp(centerKpPerIn * left, limit), clamp(headingKpPerDeg * turnDeg, limit)};
    }

    private static double clamp(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }

    /** Time (s) of the shovel jogs at the back wall: {@code count} x (up + down), each half {@code halfSec}. */
    public static double jogSec(int count, double halfSec) {
        return Math.max(0, count) * 2.0 * halfSec;
    }

    /** True while a jog has the shovel lifted, {@code sinceSec} (s) after the robot reached the back wall: up first, then down. */
    public static boolean jogLifted(double sinceSec, int count, double halfSec) {
        if (sinceSec < 0.0 || halfSec <= 0.0 || sinceSec >= jogSec(count, halfSec)) {
            return false;
        }
        return ((int) Math.floor(sinceSec / halfSec)) % 2 == 0;
    }

    /**
     * Stall check for the straight drive: less than {@code progressIn} (in) of progress for {@code stallSec} (s) = stopped against
     * the FLOWER's back wall (driving in) or stuck (backing out).
     */
    public static final class Stall {
        private final double progressIn;
        private final double stallSec;
        private double bestDepthIn;
        private double progressSince;

        public Stall(double progressIn, double stallSec) {
            this.progressIn = progressIn;
            this.stallSec = stallSec;
        }

        /** Starts a straight move at {@code depthIn} (in from the wall) at time {@code nowSec} (s): progress counts from here. */
        public void start(double depthIn, double nowSec) {
            bestDepthIn = depthIn;
            progressSince = nowSec;
        }

        /**
         * True if the robot made less than progressIn of progress for stallSec. {@code direction}: -1 = in (depth falls),
         * +1 = out (depth grows). Call once per loop.
         */
        public boolean stalled(double nowSec, double depthIn, double direction) {
            if ((depthIn - bestDepthIn) * direction >= progressIn) {
                bestDepthIn = depthIn;
                progressSince = nowSec;
            }
            return nowSec - progressSince >= stallSec;
        }
    }

    /**
     * How close (in) to the collect spot the shovel may start out while the robot still seats: the swing reaches
     * Robot.SHOVEL_SWING_REACH_IN - front (4.42 in) past the front, so the gap to the plate keeps 0.5 in spare; at most 1.5 in.
     */
    public static double earlyOutIn(double standoffIn, double frontExtentIn) {
        double swing = BioBuzzConstants.Robot.SHOVEL_SWING_REACH_IN - frontExtentIn;
        return Math.max(0.0, Math.min(EARLY_OUT_MAX_IN, standoffIn - swing - EARLY_OUT_SPARE_IN));
    }

    /** The shovel starts out at most this far (in) before the collect spot. */
    private static final double EARLY_OUT_MAX_IN = 1.5;
    /** Gap (in) the swinging shovel keeps from the plate when it starts out early. */
    private static final double EARLY_OUT_SPARE_IN = 0.5;
}
