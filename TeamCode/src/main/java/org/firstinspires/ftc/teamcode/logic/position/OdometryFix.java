package org.firstinspires.ftc.teamcode.logic.position;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * AUTO: the robot's field position from the HIVE AprilTags while it stands still to shoot, to reset the odometry. Each new camera
 * image with 2+ tags of one cell gives a position (at the odometry's heading: the Pinpoint heading is trusted, but only if the tags'
 * own heading agrees within {@code headingDeg}: a wrong heading moves the position about 0.7 in per deg at 40 in). Once
 * {@code frames} images in a row agree within {@code agreeIn}, {@link #add} returns their mean. Pure Java. Inches, radians.
 * The TeleOp builds it with {@link #OdometryFix(FieldModel)}: then all Auto.ODOMETRY_FIX_* settings are read live, so a Kinetic edit
 * counts at once (as MAX_IN and STILL_* already do there). The AUTO passes the values it copied at the start (all six).
 */
public final class OdometryFix {
    /** 2+ tags of one cell: one tag alone leans too much on the heading. */
    private static final int MIN_TAGS = 2;

    private final TagPoseSolver solver;
    private final int frames;
    private final double agreeIn;
    private final double headingRad;
    /** True = frames, agreeIn and headingRad come from Auto.ODOMETRY_FIX_* at every image (not the copies above). */
    private final boolean live;
    private final List<Pose2> run = new ArrayList<Pose2>();

    /** Fixed settings, copied now (AUTO, tests). */
    public OdometryFix(FieldModel field, int frames, double agreeIn, double headingDeg) {
        this(field, frames, agreeIn, headingDeg, false);
    }

    /** Live settings: reads Auto.ODOMETRY_FIX_FRAMES, AGREE_IN and HEADING_DEG at every image (TeleOp). */
    public OdometryFix(FieldModel field) {
        this(field, 1, 0.0, 0.0, true);
    }

    private OdometryFix(FieldModel field, int frames, double agreeIn, double headingDeg, boolean live) {
        this.headingRad = Math.toRadians(headingDeg);
        this.solver = new TagPoseSolver(field, TagPoseSolver.Config.fromConstants());
        this.frames = Math.max(1, frames);
        this.agreeIn = agreeIn;
        this.live = live;
    }

    private int frames() {
        return live ? Math.max(1, BioBuzzConstants.Auto.ODOMETRY_FIX_FRAMES) : frames;
    }

    private double agreeIn() {
        return live ? BioBuzzConstants.Auto.ODOMETRY_FIX_AGREE_IN : agreeIn;
    }

    private double headingRad() {
        return live ? Math.toRadians(BioBuzzConstants.Auto.ODOMETRY_FIX_HEADING_DEG) : headingRad;
    }

    /** Starts over (a new stop). */
    public void reset() {
        run.clear();
    }

    /**
     * One loop while the robot stands still: {@code odom} = odometry pose now (field frame). Returns the camera's position (with the
     * odometry heading) once enough images agree, else null.
     */
    public Pose2 add(VisionFrame frame, Pose2 odom) {
        if (frame == null || odom == null || !frame.usable() || !frame.newFrame) {
            return null;
        }
        TagPoseSolver.Fix fix = TagPoseSolver.best(solver.solve(frame.tags, odom.heading));
        if (fix == null || fix.tagCount < MIN_TAGS || !fix.hasHeading
                || Angles.distance(fix.robot.heading, odom.heading) > headingRad()) {
            run.clear();
            return null;
        }
        Pose2 p = fix.atHeading(odom.heading);
        if (!run.isEmpty() && mean().distanceTo(p) > agreeIn()) {
            run.clear();
        }
        run.add(p);
        if (run.size() < frames()) {
            return null;
        }
        Pose2 m = mean();
        run.clear();
        return m;
    }

    private Pose2 mean() {
        double x = 0.0;
        double y = 0.0;
        for (Pose2 p : run) {
            x += p.x;
            y += p.y;
        }
        return new Pose2(x / run.size(), y / run.size(), run.get(run.size() - 1).heading);
    }
}
