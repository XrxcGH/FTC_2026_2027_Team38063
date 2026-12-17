package org.firstinspires.ftc.teamcode.logic.position;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/** The TeleOp tag reset ({@link FieldPoseEstimator#snapPosition}) counts as a camera fix on the screen. */
public class FieldPoseEstimatorSnapTest {
    /**
     * Situation: a start pose only (not camera-checked, "?" on screen), then the AprilTag reset at 12 s.
     * Expected: the position is camera-checked now and the camera age starts at 12 s (it showed the old age before).
     */
    @Test
    public void aTagResetIsACameraFix() {
        FieldPoseEstimator est = new FieldPoseEstimator(new FieldModel(), null, FieldPoseEstimator.Config.fromConstants());
        Pose2 odom = new Pose2(10.0, 5.0, 0.3);
        est.seedStart(Pose2.ofDegrees(58.0, 22.0, -90.0), odom);
        assertFalse(est.cameraConfirmed());
        est.snapPosition(new Pose2(61.0, 20.0, 0.0), odom, 12.0);
        assertTrue(est.cameraConfirmed());
        assertEquals(0.5, est.secondsSinceCamera(12.5), 1e-9);
        assertEquals(FieldPoseEstimator.Source.CAMERA, est.source());
    }
}
