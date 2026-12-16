package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import java.util.List;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.hardware.LimelightVision;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterAnalyzer;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Shows what the Limelight sees and what auto-shoot makes of it. The robot stands still on the stated pose. D-pad left = RED, right = BLUE.
 * Checks (guide steps 39 to 43): tag IDs 30-45; tx positive = right, ty positive = up; UP/DOWN correct; implied position = stated pose.
 */
@TeleOp(name = "Limelight Diagnostic", group = "AutoShoot")
public class LimelightDiagnostic extends OpMode {
    // Field map (HIVE cells, walls, obstacles).
    private final FieldModel field = new FieldModel();
    // Camera mount on the robot (BioBuzzConstants.Vision): turns what the camera sees into robot-relative positions.
    private final CameraModel camera = CameraModel.fromConstants();
    // Groups tags by HIVE cell; works out UP / DOWN, range, turn needed and implied robot position.
    private ClusterAnalyzer analyzer;
    // The Limelight adapter; null if the camera was not found ("problem" says why).
    private LimelightVision vision;
    // Alliance whose HIVE to look at; set in INIT.
    private Alliance alliance = Alliance.RED;
    // System.nanoTime() (ns) at PLAY.
    private long startNanos;
    // Message shown when there is no Limelight.
    private String problem = "";

    // INIT: build the analyzer and start the camera (AprilTag pipeline, polling).
    @Override
    public void init() {
        DashboardHooks.tab(DashboardHooks.TAB_VISION);   // Kinetic laptop: open our "Vision" tab
        analyzer = new ClusterAnalyzer(field, ClusterAnalyzer.Config.fromConstants());
        try {
            vision = new LimelightVision(hardwareMap, camera);
            vision.start();
        } catch (RuntimeException e) {
            problem = "No Limelight: " + e.getMessage()
                    + "  (add it in Configure Robot: scan for devices, it may be listed under Ethernet devices, and rename it '" + HardwareNames.LIMELIGHT + "')";
        }
    }

    // INIT loop: pick the alliance and watch the camera status.
    @Override
    public void init_loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms) and the tab resend
        if (GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_RED_BUTTON)) {
            alliance = Alliance.RED;
        } else if (GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_BLUE_BUTTON)) {
            alliance = Alliance.BLUE;
        }
        telemetry.addData("Alliance", alliance + " (" + Controls.ALLIANCE_RED_BUTTON.label() + " red, "
                + Controls.ALLIANCE_BLUE_BUTTON.label() + " blue)");
        if (vision != null) {
            vision.maintainPipeline();  // re-ask for pipeline 0 if the camera was still booting (blocking: fine in init_loop)
            // Camera status: connection, pipeline, frames per second, temperature, CPU load.
            telemetry.addData("Limelight", vision.statusText() + (vision.pipelineSelected() ? "" : "  starting"));
        } else {
            telemetry.addLine(problem);
        }
    }

    // PLAY: start the clock.
    @Override
    public void start() {
        startNanos = System.nanoTime();
    }

    // PLAY loop: read the camera and show what it sees.
    @Override
    public void loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms) and the tab resend
        double now = (System.nanoTime() - startNanos) / 1.0e9;
        // The pose we TELL the code the robot has (default start pose, turned for BLUE). The robot must really stand there.
        Pose2 stated = alliance.fromRed(Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG),
                field.size());
        telemetry.addData("Place robot at", alliance + " " + stated);
        if (vision == null) {
            telemetry.addLine(problem);
            return;
        }

        // This loop's camera snapshot, converted to inches, degrees and the robot frame.
        VisionFrame frame = vision.read(now);
        // frame age (ms)
        telemetry.addData("Frame", frame.status + String.format("  %.0f ms  tags %d", frame.ageSec * 1000, frame.tags.size()));
        if (!vision.lastProblem().isEmpty()) {
            telemetry.addData("Problem", vision.lastProblem());
        }
        if (vision.wrongTagFamily()) {
            telemetry.addLine("WRONG TAG FAMILY: set " + HardwareNames.EXPECTED_TAG_FAMILY + " in the pipeline");
        }
        for (TagObservation t : frame.tags) {
            if (!t.hasPosition) {
                telemetry.addLine("tag " + t.id + ": no 3D (turn on Full 3D)");
            }
        }

        // Group the tags into HIVE cells. No odometry here, so the stated heading is used.
        List<ClusterView> views = analyzer.analyze(alliance, stated.heading, frame.tags);
        if (views.isEmpty()) {
            telemetry.addLine("No HIVE cell in view");
        }
        for (ClusterView v : views) {
            telemetry.addData("Cell " + v.cell.side, v.orientation + "  " + v.tagCount + " tags");
            // hasGeometry: an UP cell with 3D tag positions (needed for range and implied position).
            if (v.hasGeometry) {
                telemetry.addData("  range / aim", String.format("%.1f in / %.1f deg", v.rangeIn, Math.toDegrees(v.aimErrorRad)));
                // camera's robot position minus the placed one (in): small = mount constants right
                telemetry.addData("  dx / dy", String.format("%.1f / %.1f in", v.impliedX - stated.x, v.impliedY - stated.y));
            }
        }
    }

    // STOP: stop polling the camera.
    @Override
    public void stop() {
        if (vision != null) {
            vision.stop();
        }
    }
}
