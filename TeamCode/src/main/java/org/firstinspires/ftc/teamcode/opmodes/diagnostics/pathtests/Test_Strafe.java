package org.firstinspires.ftc.teamcode.opmodes.diagnostics.pathtests;

import static com.pedropathing.api.Paths.line;

import java.util.Locale;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Pedro path test: strafes (slides sideways) 48 in to the robot's RIGHT, then 48 in back. Needs the Pinpoint strafe pod.
 * Starts at (0, 0) facing +y wherever placed; keep 4 ft clear on the RIGHT. If it turns or drifts, retune {@code pedro/Constants.java}.
 */
@Autonomous(name = "PedroPathingAuto_Strafe", group = "Autonomous")
public class Test_Strafe extends OpMode {
    // Pedro's Follower: drives the robot along paths and tracks its position.
    private Follower follower;
    // Step: 0 = ready to slide out, 1 = sliding out, 2 = slide back started.
    private int pathState;

    // Safety stop: one leg takes about 2 s, so 6 s means the robot is not stopping; 60 in is 12 in past the turn-around.
    private static final double LEG_TIMEOUT_SEC = 6.0;
    private static final double MAX_FROM_START_IN = 60.0;
    // pathState value after a safety stop.
    private static final int STOPPED = 9;
    // When the current leg started (nanoseconds), and why the robot was stopped ("" = it was not).
    private long legStartNanos;
    private String stopReason = "";

    // Builds Poses from x and y in inches and a heading in DEGREES.
    private final PoseFactory poses = PoseFactory.degrees();
    // Start (0, 0) and turn-around point (48, 0), in inches, both facing +y (heading 90 degrees): +x is the robot's right.
    private final Pose pose1 = poses.of(0, 0, 90);
    private final Pose pose2 = poses.of(48, 0, 90);
    // The two paths: out to pose2 and back to pose1.
    private Path outbound;
    private Path inbound;

    // Runs once at INIT: builds the Follower, sets its start pose and builds the two paths.
    @Override
    public void init() {
        DashboardHooks.tab(DashboardHooks.TAB_DRIVE);   // Kinetic laptop: open our "Drive" tab
        pathState = 0;
        follower = Constants.create(hardwareMap);
        follower.setPose(pose1);
        // The heading goes from the first pose's to the second's (both 90), so the robot keeps facing +y and slides sideways.
        outbound = line(pose1, pose2).linear(pose1, pose2);
        inbound = line(pose2, pose1).linear(pose2, pose1);
    }

    // After PLAY, every loop: safety check, then start the next path when the follower is idle.
    @Override
    public void loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms)
        if (pathState == STOPPED) {
            follower.update();            // stopped (idle): update() is what sends zero power to the wheels
            telemetry.addLine("SAFETY STOP: " + stopReason);
            telemetry.addLine("Press STOP on the Driver Station.");
            telemetry.update();
            return;
        }
        // Must run every loop, or Pedro does nothing.
        follower.update();
        // Safety: stop at once if a leg runs too long or the robot is far past the turn-around point.
        Pose current = follower.pose();
        // Kinetic laptop: the robot outline on the Drive tab's field (speed not sent: NaN).
        DashboardHooks.pose(new Pose2(current.x(), current.y(), current.heading()), Double.NaN, Double.NaN, Double.NaN, 0);
        double movedIn = Math.hypot(current.x() - pose1.x(), current.y() - pose1.y());
        double legSec = (System.nanoTime() - legStartNanos) / 1.0e9;
        if ((pathState == 1 || pathState == 2) && follower.isBusy() && (legSec > LEG_TIMEOUT_SEC || movedIn > MAX_FROM_START_IN)) {
            stopReason = String.format(Locale.US, "leg ran %.1f s and the position says %.0f in from the start", legSec, movedIn);
            follower.stop();
            pathState = STOPPED;
            return;
        }
        // Show where Pedro thinks the robot is: compare it with a tape measure (x and y in inches).
        telemetry.addData("Pose x, y (in)", String.format(Locale.US, "%.1f, %.1f", current.x(), current.y()));
        telemetry.addData("Leg time (s)", String.format(Locale.US, "%.1f", legSec));
        telemetry.update();
        switch (pathState) {
            case 0:
                // The follower is idle at first: slide out.
                if (!follower.isBusy()) {
                    follower.follow(outbound);
                    legStartNanos = System.nanoTime();
                    pathState = 1;
                }
                break;
            case 1:
                // Outbound is done: slide back.
                if (!follower.isBusy()) {
                    follower.follow(inbound);
                    legStartNanos = System.nanoTime();
                    pathState = 2;
                }
                break;
            default:
                break;
        }
    }
}
