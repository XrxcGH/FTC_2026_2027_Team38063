package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * The odometry reset from the HIVE AprilTags while the robot stands to shoot: {@link OdometryFix} (which camera images count) and
 * {@link FieldPoseEstimator#snapPosition} (TeleOp: the estimator takes that position, keeps its heading). A perfect camera on a robot
 * at a known pose reports the RED audience cell's tags. Inches, degrees in the names.
 */
public class OdometryFixTest {
    /** Rounding only (in, rad). */
    private static final double EXACT = 1e-6;

    private final FieldModel field = new FieldModel();
    private final CameraModel camera = CameraModel.fromConstants();
    private final CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);

    /** 36 in in front of the RED audience (UP) cell, facing the audience wall: the camera sees its tags. */
    private static final Pose2 TRUTH = Pose2.ofDegrees(58.0, 22.0, -90.0);

    private int savedFrames;
    private double savedAgreeIn;
    private double savedHeadingDeg;

    @Before
    public void save() {
        savedFrames = BioBuzzConstants.Auto.ODOMETRY_FIX_FRAMES;
        savedAgreeIn = BioBuzzConstants.Auto.ODOMETRY_FIX_AGREE_IN;
        savedHeadingDeg = BioBuzzConstants.Auto.ODOMETRY_FIX_HEADING_DEG;
    }

    @After
    public void restore() {
        BioBuzzConstants.Auto.ODOMETRY_FIX_FRAMES = savedFrames;
        BioBuzzConstants.Auto.ODOMETRY_FIX_AGREE_IN = savedAgreeIn;
        BioBuzzConstants.Auto.ODOMETRY_FIX_HEADING_DEG = savedHeadingDeg;
    }

    // ---- helpers ----

    /** A new camera image: the chosen tags (0-3) of the RED audience UP cell, seen from {@code from}. */
    private VisionFrame image(Pose2 from, int... indexes) {
        List<TagObservation> tags = new ArrayList<TagObservation>();
        for (int i : indexes) {
            double x = cell.tagFieldX(i);
            double y = cell.tagRowY;
            double z = cell.tagRowZ;
            double f = from.forwardOf(x, y);
            double l = from.leftOf(x, y);
            double[] tt = camera.txTyOf(f, l, z);
            tags.add(TagObservation.withPosition(cell.baseTagId + i, tt[0], tt[1], 0.5, camera.azimuthOf(tt[0], tt[1]), f, l, z));
        }
        return new VisionFrame(VisionFrame.Status.OK, true, 0.05, 0.0, tags);
    }

    /** Two tags: the least that counts. */
    private VisionFrame image(Pose2 from) {
        return image(from, 1, 2);
    }

    /** The same loop's snapshot again (no new camera image). */
    private static VisionFrame sameImage(VisionFrame f) {
        return new VisionFrame(f.status, false, f.ageSec, f.nowSec, f.tags);
    }

    /** {@code p} moved by (dx, dy) in. */
    private static Pose2 shifted(Pose2 p, double dx, double dy) {
        return new Pose2(p.x + dx, p.y + dy, p.heading);
    }

    // ---- OdometryFix ----

    /**
     * Situation: 3 new images with 2 tags each (0.3 in apart), odometry heading = the tags' heading.
     * Expected: nothing after 1 and 2; the third gives their mean, at the odometry heading.
     */
    @Test
    public void agreeingImagesGiveTheirMean() {
        OdometryFix fix = new OdometryFix(field, 3, 1.0, 3.0);
        assertNull(fix.add(image(shifted(TRUTH, 0.3, 0.0)), TRUTH));
        assertNull(fix.add(image(shifted(TRUTH, -0.3, 0.0)), TRUTH));
        Pose2 p = fix.add(image(TRUTH), TRUTH);
        assertNotNull("3 agreeing images give a position", p);
        assertEquals(TRUTH.x, p.x, EXACT);
        assertEquals(TRUTH.y, p.y, EXACT);
        assertEquals("the odometry heading is kept", TRUTH.heading, p.heading, EXACT);
    }

    /** Situation: a reset was given, then more images. Expected: a new run: again only on the third. */
    @Test
    public void aGivenResetStartsANewRun() {
        OdometryFix fix = new OdometryFix(field, 3, 1.0, 3.0);
        for (int i = 0; i < 3; i++) {
            fix.add(image(TRUTH), TRUTH);
        }
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNotNull(fix.add(image(TRUTH), TRUTH));
    }

    /** Situation: 2 images, then old snapshots (no new image), camera problems and no odometry, then 1 new image. Expected: only new images count. */
    @Test
    public void onlyNewUsableImagesCount() {
        OdometryFix fix = new OdometryFix(field, 3, 1.0, 3.0);
        VisionFrame f = image(TRUTH);
        assertNull(fix.add(f, TRUTH));
        assertNull(fix.add(f, TRUTH));
        for (int i = 0; i < 5; i++) {
            assertNull("an old image", fix.add(sameImage(f), TRUTH));
            assertNull("no camera", fix.add(VisionFrame.unavailable(VisionFrame.Status.STALE, 0.0), TRUTH));
            assertNull("no odometry", fix.add(f, null));
        }
        assertNotNull("the third NEW image (the others neither counted nor restarted the run)", fix.add(f, TRUTH));
    }

    /** Situation: 2 images at A, then 1 at B (2 in away, more than agreeIn 1 in), then B again. Expected: B starts a new run of 3. */
    @Test
    public void aDisagreeingImageRestartsTheRun() {
        OdometryFix fix = new OdometryFix(field, 3, 1.0, 3.0);
        Pose2 b = shifted(TRUTH, 2.0, 0.0);
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNull("B disagrees: the run starts over", fix.add(image(b), TRUTH));
        assertNull(fix.add(image(b), TRUTH));
        Pose2 p = fix.add(image(b), TRUTH);
        assertNotNull(p);
        assertEquals("only B's images", b.x, p.x, EXACT);
        assertEquals(b.y, p.y, EXACT);
    }

    /** Situation: the odometry heading is 5 deg off the tags' (limit 3 deg). Expected: never a reset; one such image also restarts the run. */
    @Test
    public void aHeadingOffByMoreThanTheLimitIsRefused() {
        OdometryFix fix = new OdometryFix(field, 3, 1.0, 3.0);
        Pose2 odomOff = new Pose2(TRUTH.x, TRUTH.y, TRUTH.heading + Math.toRadians(5.0));
        for (int i = 0; i < 10; i++) {
            assertNull("heading 5 deg off", fix.add(image(TRUTH), odomOff));
        }
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNull("restarts the run", fix.add(image(TRUTH), odomOff));
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNotNull(fix.add(image(TRUTH), TRUTH));
        // within the limit: 2 deg off counts
        OdometryFix wide = new OdometryFix(field, 1, 1.0, 3.0);
        Pose2 odom2 = new Pose2(TRUTH.x, TRUTH.y, TRUTH.heading + Math.toRadians(2.0));
        Pose2 p = wide.add(image(TRUTH), odom2);
        assertNotNull("2 deg off is inside 3 deg", p);
        assertEquals("the odometry heading is kept", odom2.heading, p.heading, EXACT);
    }

    /** Situation: images with only 1 tag (no heading of their own to check). Expected: never a reset; one such image also restarts the run. */
    @Test
    public void oneTagImagesDoNotCount() {
        OdometryFix fix = new OdometryFix(field, 3, 1.0, 3.0);
        for (int i = 0; i < 10; i++) {
            assertNull("1 tag", fix.add(image(TRUTH, 1), TRUTH));
        }
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNull("restarts the run", fix.add(image(TRUTH, 2), TRUTH));
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNull(fix.add(image(TRUTH), TRUTH));
        assertNotNull(fix.add(image(TRUTH), TRUTH));
    }

    /**
     * Situation: the TeleOp's fix (live settings) and the AUTO's (copied at the start); Auto.ODOMETRY_FIX_FRAMES, AGREE_IN and HEADING_DEG
     * are changed while they run (a Kinetic edit). Expected: the live one uses the new values at once, the copied one keeps its own.
     */
    @Test
    public void theTeleOpFixReadsItsSettingsLive() {
        BioBuzzConstants.Auto.ODOMETRY_FIX_FRAMES = 3;
        BioBuzzConstants.Auto.ODOMETRY_FIX_AGREE_IN = 1.0;
        BioBuzzConstants.Auto.ODOMETRY_FIX_HEADING_DEG = 3.0;
        OdometryFix live = new OdometryFix(field);
        OdometryFix copied = new OdometryFix(field, 3, 1.0, 3.0);
        assertNull(live.add(image(TRUTH), TRUTH));
        assertNull(copied.add(image(TRUTH), TRUTH));

        BioBuzzConstants.Auto.ODOMETRY_FIX_FRAMES = 2;
        assertNotNull("frames 2 counts at once", live.add(image(TRUTH), TRUTH));
        assertNull("the copy still needs 3", copied.add(image(TRUTH), TRUTH));

        BioBuzzConstants.Auto.ODOMETRY_FIX_FRAMES = 1;
        BioBuzzConstants.Auto.ODOMETRY_FIX_HEADING_DEG = 6.0;
        Pose2 odomOff = new Pose2(TRUTH.x, TRUTH.y, TRUTH.heading + Math.toRadians(5.0));
        assertNotNull("heading limit 6 deg counts at once", live.add(image(TRUTH), odomOff));
        assertNull("the copy keeps 3 deg", copied.add(image(TRUTH), odomOff));

        BioBuzzConstants.Auto.ODOMETRY_FIX_FRAMES = 2;
        BioBuzzConstants.Auto.ODOMETRY_FIX_AGREE_IN = 3.0;
        assertNull(live.add(image(TRUTH), TRUTH));
        assertNotNull("agree 3 in counts at once: 2 in apart still agree", live.add(image(shifted(TRUTH, 2.0, 0.0)), TRUTH));
    }

    // ---- FieldPoseEstimator.snapPosition ----

    /** The estimator with the shipped settings, start pose {@code start} at odometry pose {@code odom}. */
    private FieldPoseEstimator seeded(Pose2 start, Pose2 odom) {
        FieldPoseEstimator est = new FieldPoseEstimator(field, null, FieldPoseEstimator.Config.fromConstants());
        est.seedStart(start, odom);
        return est;
    }

    /**
     * Situation: the estimator puts the robot at (58, 22) facing -90 deg (odometry in its own frame); the tags put it at (61, 20).
     * Expected: the field position is (61, 20) at once, the heading stays -90 deg (the camera position's own heading is ignored),
     * and a later odometry move of 10 in goes the same field direction as before.
     */
    @Test
    public void snapPositionMovesXYAndKeepsTheHeading() {
        Pose2 odom = new Pose2(10.0, 5.0, 0.3);
        FieldPoseEstimator est = seeded(TRUTH, odom);
        Pose2 before = est.fieldPose();
        assertEquals(TRUTH.x, before.x, EXACT);

        est.snapPosition(new Pose2(61.0, 20.0, 1.0), odom);
        Pose2 now = est.fieldPose();
        assertEquals(61.0, now.x, EXACT);
        assertEquals(20.0, now.y, EXACT);
        assertEquals("heading kept", 0.0, Angles.distance(TRUTH.heading, now.heading), EXACT);
        assertEquals("heading kept", 0.0, Angles.distance(TRUTH.heading, est.fieldHeading()), EXACT);

        // 10 in forward in the odometry: 10 in along the field heading (-90 deg = -y)
        Pose2 odomLater = new Pose2(odom.x + 10.0 * Math.cos(odom.heading), odom.y + 10.0 * Math.sin(odom.heading), odom.heading);
        Pose2 later = est.toField(odomLater);
        assertEquals(61.0, later.x, EXACT);
        assertEquals(10.0, later.y, EXACT);
    }

    /** Situation: no heading known yet, or no camera position. Expected: snapPosition changes nothing. */
    @Test
    public void snapPositionNeedsAHeadingAndAPosition() {
        FieldPoseEstimator est = new FieldPoseEstimator(field, null, FieldPoseEstimator.Config.fromConstants());
        Pose2 odom = new Pose2(10.0, 5.0, 0.3);
        est.snapPosition(new Pose2(61.0, 20.0, 0.0), odom);
        assertFalse("no heading: no position either", est.positionKnown());

        FieldPoseEstimator seededEst = seeded(TRUTH, odom);
        seededEst.snapPosition(null, odom);
        assertEquals(TRUTH.x, seededEst.fieldPose().x, EXACT);
        assertEquals(TRUTH.y, seededEst.fieldPose().y, EXACT);
        assertTrue(seededEst.poseKnown());
    }
}
