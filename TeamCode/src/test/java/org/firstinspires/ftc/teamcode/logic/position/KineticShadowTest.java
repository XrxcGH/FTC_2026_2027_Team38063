package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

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
 * Kinetic's pose filter run next to ours ({@link KineticShadow}): it follows the odometry, an odometry reset or a gyro turn does
 * not look like the robot moved, and camera images pull it to where the tags put the robot. A perfect camera reports the RED
 * audience cell's tags. Inches, seconds.
 */
public class KineticShadowTest {
    /** Rounding only (in, rad). */
    private static final double EXACT = 1e-6;
    /** One loop (s). */
    private static final double DT = 0.02;

    private final FieldModel field = new FieldModel();
    private final CameraModel camera = CameraModel.fromConstants();
    private final CellSpec cell = field.cell(Alliance.RED, Side.AUDIENCE);

    /** 36 in in front of the RED audience (UP) cell, facing the audience wall: the camera sees its tags. */
    private static final Pose2 TRUTH = Pose2.ofDegrees(58.0, 22.0, -90.0);

    private KineticShadow shadow() {
        return org.firstinspires.ftc.teamcode.dashboard.KineticFusedPose.shadow(field);
    }

    /** A new camera image (0.05 s old) of the chosen tags (0-3) of the RED audience UP cell, seen from {@code from}. */
    private VisionFrame image(Pose2 from, double nowSec, int... indexes) {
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
        return new VisionFrame(VisionFrame.Status.OK, true, 0.05, nowSec, tags);
    }

    private static VisionFrame none(double nowSec) {
        return VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, nowSec);
    }

    private static Pose2 shifted(Pose2 p, double dx, double dy) {
        return new Pose2(p.x + dx, p.y + dy, p.heading);
    }

    private static void assertPose(String what, Pose2 want, Pose2 got, double tolIn) {
        assertNotNull(what, got);
        assertEquals(what + " x", want.x, got.x, tolIn);
        assertEquals(what + " y", want.y, got.y, tolIn);
        assertEquals(what + " heading", 0.0, Angles.error(want.heading, got.heading), Math.max(EXACT, tolIn * 0.01));
    }

    /** Situation: started at the AUTO start pose, the odometry drives 10 in, no camera. Expected: the filter moves the same 10 in. */
    @Test
    public void followsTheOdometryWithoutCamera() {
        KineticShadow s = shadow();
        assertNull("nothing before a start", s.pose());
        s.start(TRUTH, TRUTH, TRUTH, true, "test");
        double t = 0.0;
        for (int i = 0; i <= 50; i++) {
            t = i * DT;
            s.update(t, shifted(TRUTH, 0.2 * i, 0.0), 10.0, 0.0, none(t), null);
        }
        assertPose("10 in on", shifted(TRUTH, 10.0, 0.0), s.pose(), EXACT);
    }

    /**
     * Situation: AUTO's shooting-stop reset sets the odometry 5 in over while the robot stands still; the Pinpoint shows it one loop
     * late. Expected: the filter does not move at all (the jump is not motion), and it follows the odometry from there.
     */
    @Test
    public void anOdometryResetIsNotMotion() {
        KineticShadow s = shadow();
        s.start(TRUTH, TRUTH, TRUTH, true, "test");
        s.update(0.0, TRUTH, 0.0, 0.0, none(0.0), null);
        Pose2 after = shifted(TRUTH, 5.0, -2.0);
        s.odometrySet(TRUTH, after);
        s.update(DT, TRUTH, 0.0, 0.0, none(DT), null);                // still the old pose: one loop late
        assertPose("late loop", TRUTH, s.pose(), EXACT);
        s.update(2 * DT, after, 0.0, 0.0, none(2 * DT), null);
        assertPose("after the set", TRUTH, s.pose(), EXACT);
        s.update(3 * DT, shifted(after, 1.0, 0.0), 50.0, 0.0, none(3 * DT), null);
        assertPose("then 1 in on", shifted(TRUTH, 1.0, 0.0), s.pose(), EXACT);
    }

    /** Situation: the gyro check turns our heading by 3 degrees. Expected: the filter turns the same, about the robot (no move). */
    @Test
    public void followsTheGyroCheckAboutTheRobot() {
        KineticShadow s = shadow();
        s.start(TRUTH, TRUTH, TRUTH, true, "test");
        s.followGyro(0.0);
        s.update(0.0, TRUTH, 0.0, 0.0, none(0.0), null);
        s.followGyro(Math.toRadians(3.0));
        s.update(DT, TRUTH, 0.0, 0.0, none(DT), null);
        boolean tick = false;
        for (String line : s.drainLines()) {
            assertFalse("no line per gyro turn", line.startsWith("GYRO"));
            tick |= line.startsWith("TICK") && line.contains(" gyro=");
        }
        assertTrue("the gyro turn is in the TICK line", tick);
        Pose2 p = s.pose();
        assertEquals(TRUTH.x, p.x, EXACT);
        assertEquals(TRUTH.y, p.y, EXACT);
        assertEquals(Math.toRadians(3.0), Angles.error(TRUTH.heading, p.heading), EXACT);
    }

    /**
     * Situation: TeleOp with no start pose; the odometry starts at (0, 0, 0). One-tag images, then 4-tag images (3 must agree,
     * FIRST_LOCK_FRAMES), first while turning fast.
     * Expected: one tag never starts it; 4 tags while turning 150 deg/s do not; standing still, the third agreeing one does.
     */
    @Test
    public void startsFromItsOwnAgreeingMultiTagImages() {
        KineticShadow s = shadow();
        Pose2 odom = new Pose2(0.0, 0.0, 0.0);
        s.update(0.0, odom, 0.0, 0.0, none(0.0), null);
        int i = 1;
        for (; i <= 5; i++) {
            s.update(i * DT, odom, 0.0, 0.0, image(TRUTH, i * DT, 1), null);
            assertFalse("one tag", s.started());
        }
        for (; i <= 10; i++) {
            s.update(i * DT, odom, 0.0, Math.toRadians(150.0), image(TRUTH, i * DT, 0, 1, 2, 3), null);
            assertFalse("turning fast", s.started());
        }
        s.update(i * DT, odom, 0.0, 0.0, image(TRUTH, i * DT, 0, 1, 2, 3), null);
        i++;
        s.update(i * DT, odom, 0.0, 0.0, image(TRUTH, i * DT, 0, 1, 2, 3), null);
        i++;
        assertFalse("2 agreeing images", s.started());
        s.update(i * DT, odom, 0.0, 0.0, image(TRUTH, i * DT, 0, 1, 2, 3), null);
        assertTrue("3 agreeing images", s.started());
        assertPose("at the tags' pose", TRUTH, s.pose(), 0.05);
    }

    /**
     * Situation: TeleOp carried a start pose 5 deg and 3 in off (heading not trusted); the Pinpoint shows the new pose one loop
     * late. Then 3 agreeing 4-tag images taken after the start.
     * Expected: the stale first loop is not taken as the start; the images replace the carried pose whole (heading included).
     */
    @Test
    public void aCarriedStartWaitsForTheOdometryAndTheCameraReplacesIt() {
        KineticShadow s = shadow();
        Pose2 carried = new Pose2(TRUTH.x + 3.0, TRUTH.y, TRUTH.heading + Math.toRadians(5.0));
        Pose2 odomStart = new Pose2(10.0, 20.0, 0.3);
        s.startWhenOdometryShows(carried, odomStart, false, "start pose");
        s.update(0.0, new Pose2(0.0, 0.0, 0.0), 0.0, 0.0, none(0.0), null);
        assertFalse("the old Pinpoint pose is not the start", s.started());
        s.update(DT, odomStart, 0.0, 0.0, none(DT), null);
        assertPose("started at the carried pose", carried, s.pose(), EXACT);
        for (int i = 3; i <= 5; i++) {      // (an image taken before the start counts for nothing)
            s.update(i * DT, odomStart, 0.0, 0.0, image(TRUTH, i * DT, 0, 1, 2, 3), null);
        }
        assertPose("the camera's pose, heading too", TRUTH, s.pose(), 0.05);
    }

    /**
     * Situation: started with the heading 3 deg off (trusted, as in AUTO), the camera corrects it while standing still, then the
     * robot drives 60 in straight along its odometry with no camera.
     * Expected: the drive goes along the corrected heading: within 1 in of where the robot really is (3 deg uncorrected = 3.1 in).
     */
    @Test
    public void aCameraHeadingCorrectionTurnsTheDriveToo() {
        KineticShadow s = shadow();
        Pose2 wrong = new Pose2(TRUTH.x, TRUTH.y, TRUTH.heading + Math.toRadians(3.0));
        Pose2 odom0 = new Pose2(0.0, 0.0, 0.0);
        s.start(wrong, odom0, odom0, true, "test");
        int i = 0;
        for (; i <= 150; i++) {
            s.update(i * DT, odom0, 0.0, 0.0, image(TRUTH, i * DT, 0, 1, 2, 3), null);
        }
        assertEquals("heading corrected", 0.0, Math.toDegrees(Angles.error(TRUTH.heading, s.pose().heading)), 0.5);
        for (int k = 1; k <= 60; k++, i++) {
            s.update(i * DT, new Pose2(k, 0.0, 0.0), 50.0, 0.0, none(i * DT), null);
        }
        Pose2 real = new Pose2(TRUTH.x + 60.0 * Math.cos(TRUTH.heading), TRUTH.y + 60.0 * Math.sin(TRUTH.heading), TRUTH.heading);
        assertEquals("along the corrected heading", 0.0, s.pose().distanceTo(real), 1.0);
    }

    /** Situation: the driver's View hold says the robot faces 90 deg; it drives 10 in. Expected: the 10 in go along 90 deg. */
    @Test
    public void aDriverHeadingTurnsTheDriveToo() {
        KineticShadow s = shadow();
        Pose2 odom0 = new Pose2(0.0, 0.0, 0.0);
        s.start(new Pose2(0.0, 0.0, 0.0), odom0, odom0, true, "test");
        s.update(0.0, odom0, 0.0, 0.0, none(0.0), null);
        s.setHeading(Math.toRadians(90.0));
        s.update(DT, new Pose2(10.0, 0.0, 0.0), 10.0, 0.0, none(DT), null);
        assertPose("10 in along +y", new Pose2(0.0, 10.0, Math.toRadians(90.0)), s.pose(), 1e-6);
    }

    /**
     * Situation: started 4 in off (the odometry is off by that), the robot stands still and sees 4 tags every loop for 2 s.
     * Expected: the filter moves to where the tags put the robot (within 0.5 in), and writes FIX lines with the decision.
     */
    @Test
    public void cameraImagesPullItToTheTruth() {
        KineticShadow s = shadow();
        Pose2 wrong = shifted(TRUTH, 4.0, 0.0);
        s.start(wrong, TRUTH, TRUTH, true, "test");
        for (int i = 0; i <= 100; i++) {
            double t = i * DT;
            s.update(t, TRUTH, 0.0, 0.0, image(TRUTH, t, 0, 1, 2, 3), wrong);
        }
        assertTrue("images taken", s.acceptedCount() > 0);
        assertEquals(0.0, s.pose().distanceTo(TRUTH), 0.5);
        boolean fix = false;
        for (String line : s.drainLines()) {
            fix |= line.startsWith("FIX tags=4") && line.contains("kin=");
        }
        assertTrue("FIX lines for the hub log", fix);
        assertTrue("drained", s.drainLines().isEmpty());
    }

    /** Situation: 10 s of loops nobody drains. Expected: at most 200 lines are kept (the oldest go). */
    @Test
    public void theLogLinesAreCapped() {
        KineticShadow s = shadow();
        s.start(TRUTH, TRUTH, TRUTH, true, "test");
        for (int i = 0; i <= 500; i++) {
            double t = i * DT;
            s.update(t, TRUTH, 0.0, 0.0, image(TRUTH, t, 0, 1, 2, 3), null);
        }
        assertTrue(s.drainLines().size() <= 200);
    }

    /**
     * Situation: POSE_FILTER = KINETIC in TeleOp: our estimator follows the Kinetic pose (no camera lock of its own yet).
     * Expected: its field pose is the Kinetic pose, and odometry motion after that maps on from there.
     */
    @Test
    public void ourEstimatorCanFollowTheKineticPose() {
        FieldPoseEstimator e = new FieldPoseEstimator(field, new org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver(field,
                org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver.Config.fromConstants()), FieldPoseEstimator.Config.fromConstants());
        Pose2 odom = new Pose2(3.0, -4.0, 0.5);
        e.followPose(TRUTH, odom, 1.0, true);
        assertTrue(e.poseKnown());
        assertPose("follows", TRUTH, e.fieldPose(), EXACT);
        Pose2 on = e.toField(new Pose2(odom.x + 2.0 * Math.cos(odom.heading), odom.y + 2.0 * Math.sin(odom.heading), odom.heading));
        assertEquals("2 in forward in the odometry = 2 in forward on the field", 2.0, on.distanceTo(TRUTH), EXACT);
        assertEquals(TRUTH.x + 2.0 * Math.cos(TRUTH.heading), on.x, EXACT);
    }

    /** Situation: bad inputs (null or NaN odometry, time going back). Expected: ignored, no exception, the pose stays. */
    @Test
    public void badInputsAreIgnored() {
        KineticShadow s = shadow();
        s.start(TRUTH, TRUTH, TRUTH, true, "test");
        s.update(1.0, TRUTH, 0.0, 0.0, none(1.0), null);
        s.update(1.1, null, 0.0, 0.0, null, null);
        s.update(1.2, new Pose2(Double.NaN, 0.0, 0.0), 0.0, 0.0, none(1.2), null);
        s.update(0.5, shifted(TRUTH, 9.0, 0.0), 0.0, 0.0, none(0.5), null);
        s.odometrySet(null, TRUTH);
        s.followGyro(Double.NaN);
        s.setHeading(Double.NaN);
        assertPose("unchanged", TRUTH, s.pose(), EXACT);
    }
}
