package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * "Pedro Pose Live": shows where Pedro thinks the robot is. Motors stay OFF (no drive is built, so nothing to stop).
 * Uses the same Pinpoint settings as every Pedro run ({@code Constants.localizerConfig}), so it shows the signs Pedro really sees.
 * Push the robot by hand: FORWARD = x up, LEFT = y up, turn LEFT (counter-clockwise) = heading up.
 * A sign that goes the other way is a wrong pod direction in {@code Constants.localizerConfig} (that makes a strafe run away).
 */
@TeleOp(name = "Pedro Pose Live", group = "1 Start here")
public class PedroPoseLive extends OpMode {
    // Pedro's localizer (the Pinpoint with the settings from Constants). Only reads; never drives.
    private PinpointLocalizer localizer;

    @Override
    public void init() {
        DashboardHooks.tab(DashboardHooks.TAB_DRIVE);   // Kinetic laptop: open our "Drive" tab
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        localizer.setPose(new Pose(0, 0, 0));
        telemetry.addLine("PLAY, then push by hand. Motors stay off.");
    }

    @Override
    public void start() {
        // The start spot is x 0, y 0, heading 0.
        localizer.setPose(new Pose(0, 0, 0));
    }

    @Override
    public void loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms)
        localizer.update();
        Pose p = localizer.pose();
        // x forward, y left (in); heading left = up (deg)
        telemetry.addData("x / y / heading", String.format("%.1f / %.1f in / %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading())));
        // Kinetic laptop: the robot outline on the Drive tab's field (speed unknown here: NaN).
        DashboardHooks.pose(new Pose2(p.x(), p.y(), p.heading()), Double.NaN, Double.NaN, Double.NaN, 0);
        telemetry.update();
    }
}
