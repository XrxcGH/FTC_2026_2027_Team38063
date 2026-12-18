package org.firstinspires.ftc.teamcode.dashboard;

import com.kinetic.KineticPoseEstimator;

import org.firstinspires.ftc.teamcode.logic.position.FusedPoseFilter;
import org.firstinspires.ftc.teamcode.logic.position.KineticShadow;

/**
 * Kinetic's KineticPoseEstimator (a Kalman-style filter) behind {@link FusedPoseFilter}, for {@link KineticShadow}. APPLY mode: its
 * corrections go to KineticShadow's own odometry copy, never to the robot. Both frames "pedro": our field frame. Inches, radians.
 */
public final class KineticFusedPose implements FusedPoseFilter {
    /** The odometry kept to match an image to where the robot was: at least this long (s; Kinetic's default 1.5). */
    private static final double MIN_BUFFER_SEC = 1.5;
    /** Kept this much (s) longer than the oldest image used. */
    private static final double BUFFER_MARGIN_SEC = 0.5;
    private static final double MS_PER_SEC = 1000.0;

    private final KineticPoseEstimator est;

    public KineticFusedPose(KineticShadow.Config cfg) {
        est = new KineticPoseEstimator(KineticShadow.NAME).mode(KineticPoseEstimator.APPLY).frame("pedro").visionFrame("pedro")
                .bufferSeconds(Math.max(MIN_BUFFER_SEC, cfg.historySec + BUFFER_MARGIN_SEC))
                .maxAgeMs(cfg.historySec * MS_PER_SEC)
                .odometryStdDevs(cfg.odometryStdIn, cfg.odometryStdIn, Math.toRadians(cfg.odometryStdDeg))
                .visionStdDevs(cfg.visionStdIn, cfg.visionStdIn, Math.toRadians(cfg.visionStdDeg))
                .multiTagScale(cfg.multiTagScale)
                .distanceScaleIn2(cfg.distanceScaleIn2)
                .maxJumpIn(cfg.maxJumpIn, cfg.jumpRecoverFrames)
                .maxSpinDegPerSec(cfg.maxTurnDegS)
                .maxSpeedInPerSec(cfg.maxSpeedInS);
    }

    /** A Kinetic-backed shadow with the settings from config/. */
    public static KineticShadow shadow(org.firstinspires.ftc.teamcode.logic.field.FieldModel field) {
        KineticShadow.Config cfg = KineticShadow.Config.fromConstants();
        return new KineticShadow(field, cfg, new KineticFusedPose(cfg));
    }

    @Override
    public void addOdometry(double x, double y, double heading, long nanos) {
        est.addOdometry(x, y, heading, nanos);
    }

    @Override
    public String addVision(double x, double y, double heading, long captureNanos, int tagCount, double rangeIn) {
        int d = est.addVision(x, y, heading, captureNanos, tagCount, rangeIn, 0.0);
        return d == KineticPoseEstimator.ACCEPTED ? KineticShadow.ACCEPTED : String.valueOf(KineticPoseEstimator.reasonName(d));
    }

    @Override
    public boolean correctedThisLoop() {
        return est.correctedThisLoop();
    }

    @Override
    public double correctionX() {
        return est.correctionX();
    }

    @Override
    public double correctionY() {
        return est.correctionY();
    }

    @Override
    public double correctionHeading() {
        return est.correctionHeading();
    }

    @Override
    public void reset(double x, double y, double heading) {
        est.reset(x, y, heading);
    }

    @Override
    public double x() {
        return est.x();
    }

    @Override
    public double y() {
        return est.y();
    }

    @Override
    public double heading() {
        return est.heading();
    }

    @Override
    public void send() {
        est.send();
    }
}
