package org.firstinspires.ftc.teamcode.logic.driving;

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
        return field.flowerPose(flower, depthIn(field, flower, robot), 0.0, Math.PI);
    }

    /**
     * Robot-centric power {forward, strafe (+ = left), turn (+ = counter-clockwise)} for the straight drive: {@code forward}
     * (+ = toward the FLOWER), with sideways power back onto the centerline ({@code centerKpPerIn} per in) and turn power back to
     * facing it ({@code headingKpPerDeg} per deg), each no bigger than the drive power.
     */
    public static double[] straightPower(AllianceField field, int flower, Pose2 robot, double forward, double centerKpPerIn,
                                         double headingKpPerDeg) {
        Pose2 line = onLine(field, flower, robot);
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
}
