package org.firstinspires.ftc.teamcode.logic.geometry;

import java.util.Arrays;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * Distances (in) from the robot's POSITION to its front (8.639, the wedge tips), rear (8.228), left and right (8.996 each) edges. Forward = intake end.
 * Left = 90 deg counter-clockwise from forward. The POSITION is the center of rotation, NOT the middle: never use half the length or width.
 */
public final class RobotShape {
    private static final RobotShape REAL = new RobotShape(BioBuzzConstants.Robot.FRONT_EXTENT_IN,
            BioBuzzConstants.Robot.REAR_EXTENT_IN, BioBuzzConstants.Robot.LEFT_EXTENT_IN,
            BioBuzzConstants.Robot.RIGHT_EXTENT_IN);

    private final double frontIn;
    private final double rearIn;
    private final double leftIn;
    private final double rightIn;

    /** Each distance is from the position to that edge, in inches, and must be greater than 0. */
    public RobotShape(double frontIn, double rearIn, double leftIn, double rightIn) {
        if (!(positive(frontIn) && positive(rearIn) && positive(leftIn) && positive(rightIn))) {
            throw new IllegalArgumentException("every distance from the robot's position to its edge must be a positive number of inches: "
                    + "front " + frontIn + ", rear " + rearIn + ", left " + leftIn + ", right " + rightIn);
        }
        this.frontIn = frontIn;
        this.rearIn = rearIn;
        this.leftIn = leftIn;
        this.rightIn = rightIn;
    }

    /** True for a finite number above 0 (false for NaN and infinity). */
    private static boolean positive(double v) {
        return v > 0.0 && !Double.isInfinite(v);
    }

    /** The real robot, from {@link BioBuzzConstants.Robot}. */
    public static RobotShape fromConstants() {
        return REAL;
    }

    /** A rectangle centered on the position. For tests only. */
    public static RobotShape centered(double lengthIn, double widthIn) {
        return new RobotShape(lengthIn / 2.0, lengthIn / 2.0, widthIn / 2.0, widthIn / 2.0);
    }

    /** Distance from the position to the front edge, inches. */
    public double frontIn() {
        return frontIn;
    }

    /** Distance from the position to the rear edge, inches. */
    public double rearIn() {
        return rearIn;
    }

    /** Distance from the position to the left edge, inches. */
    public double leftIn() {
        return leftIn;
    }

    /** Distance from the position to the right edge, inches. */
    public double rightIn() {
        return rightIn;
    }

    /** Front to back size of the perimeter, inches (front plus rear). */
    public double lengthIn() {
        return frontIn + rearIn;
    }

    /** Side to side size of the perimeter, inches (left plus right). */
    public double widthIn() {
        return leftIn + rightIn;
    }

    /**
     * Radius (in) of the smallest circle around the position that holds the whole robot: the distance to the farthest
     * corner (12.47 in for the real robot). Spinning in place sweeps the robot out to this radius.
     */
    public double reachIn() {
        return Math.hypot(Math.max(frontIn, rearIn), Math.max(leftIn, rightIn));
    }

    /**
     * The smallest of the four distances, in (8.228 in for the real robot: the rear): how close to a wall the position
     * can be, whichever way the robot faces.
     */
    public double smallestExtentIn() {
        return Math.min(Math.min(frontIn, rearIn), Math.min(leftIn, rightIn));
    }

    /**
     * How far (in) the perimeter reaches from the position toward a field direction: the distance to keep from a wall there.
     * Facing the audience wall front-first it is 8.639 in; back-first, 8.228 in.
     *
     * @param headingRad   the way the robot faces (0 = +x, counter-clockwise positive)
     * @param directionRad the field direction to look in (for example 0 for the wall at the +x end)
     */
    public double reachTowardIn(double headingRad, double directionRad) {
        double a = directionRad - headingRad;      // the direction in the robot's own frame
        double forward = Math.cos(a);
        double left = Math.sin(a);
        // farthest corner: front or rear edge for the forward part, left or right for the side part
        return Math.max(frontIn * forward, -rearIn * forward) + Math.max(leftIn * left, -rightIn * left);
    }

    @Override
    public boolean equals(Object o) {
        if (!(o instanceof RobotShape)) {
            return false;
        }
        RobotShape s = (RobotShape) o;
        return frontIn == s.frontIn && rearIn == s.rearIn && leftIn == s.leftIn && rightIn == s.rightIn;
    }

    @Override
    public int hashCode() {
        return Arrays.hashCode(new double[] {frontIn, rearIn, leftIn, rightIn});
    }

    @Override
    public String toString() {
        return String.format(Locale.ROOT, "robot edges from its position: front %.2f in, rear %.2f in, left %.2f in, right %.2f in",
                frontIn, rearIn, leftIn, rightIn);
    }
}
