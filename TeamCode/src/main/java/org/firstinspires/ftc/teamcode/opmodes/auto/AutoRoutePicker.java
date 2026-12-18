package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.dashboard.RouteMenuSync;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.hardware.IndicatorLight;
import org.firstinspires.ftc.teamcode.hardware.LimelightVision;
import org.firstinspires.ftc.teamcode.hardware.PedroDrive;
import org.firstinspires.ftc.teamcode.hardware.RouteRunnerHardware;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.light.LightPattern;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;
import org.firstinspires.ftc.teamcode.logic.run.RunSettingsCheck;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * Autonomous OpMode. In INIT, gamepad 1 picks the set of routes (LB / RB), the route in it (D-pad up/down), the alliance
 * (left = RED, right = BLUE) and the end of the LOADING ZONE to park at (X: LEFT / RIGHT as the drive team sees it); PLAY runs it.
 * A route with a checker ERROR, or one that waits for the HIVE tip while the Limelight is down, is REFUSED (the robot stays still).
 * So is every route while the Pinpoint is not READY (a loose cable still builds the drive, but the pose would freeze).
 */
@Autonomous(name = "Auto Route Picker", group = "2 Autonomous", preselectTeleOp = "BioBuzzRobot")
public class AutoRoutePicker extends OpMode {
    private PedroDrive drive;
    private String driveNote = "";
    private GoBildaPinpointDriver pinpoint;
    private LimelightVision vision;
    private String visionNote = "";
    private RouteRunnerHardware hardware;
    // The FLOWER shovel: powered and held STOWED from INIT; out only at a FLOWER collect; null until INIT found the hardware.
    private Shovel shovel;

    private RoutePicker picker;
    private RouteMenuSync menuSync;
    private ConstantsCheck.Report constantsReport;
    private Alliance shownAlliance;
    private RouteExecutor executor;
    private boolean running;
    private boolean savedAtEnd;
    /** Loops in a row that threw (a library glitch is skipped; this many in a row stops the robot). */
    private static final int MAX_FAILED_LOOPS = 5;
    private int failedLoops;
    /** Runner events already written to the match log. */
    private int loggedEvents;
    // Driver Station: the newest runner event, and when the AprilTags last reset the odometry
    private String lastEventLine = "";
    private String lastResetLine = "no AprilTag reset yet";
    /** The last exception a loop threw, for the screen (empty = none). */
    private String lastLoopError = "";
    /** True once the camera range note went to the Kinetic event log (once per run). */
    private boolean rangeNoteLogged;
    private String refusedBecause = "";
    // goBILDA RGB indicator light (optional)
    private IndicatorLight light;
    /** INIT clock times (s) the camera was last OK and the Pinpoint last READY; NaN = never. */
    private double lastCameraOkSec = Double.NaN;
    private double lastPinpointReadySec = Double.NaN;

    // Clock start times, in nanoseconds (System.nanoTime()).
    private long initNanos;
    private long startNanos;

    // What the laptop dashboard status line was last built from; a new line is built only when one of these changes.
    private int statusRouteIndex = -1;
    private Alliance statusAlliance;
    private ParkSide statusParkSide;
    private VisionFrame.Status statusCamera;
    private boolean statusOdometryOk;
    private int statusStep = -1;
    private int statusProblems;
    private boolean statusStopped;
    private boolean statusFinished;

    /** INIT: checks the settings, finds the hardware and builds the menu. */
    @Override
    public void init() {
        ActionLog.start("Auto Route Picker: INIT");
        DashboardHooks.tab(DashboardHooks.TAB_ROUTE);   // Kinetic laptop: open our "Route" tab
        constantsReport = ConstantsCheck.run();
        ConstantsCheck.Report runReport = RunSettingsCheck.run();
        if (!constantsReport.ok() || !runReport.ok()) {
            throw new IllegalStateException("BioBuzzConstants has errors: " + constantsReport.errors + " " + runReport.errors);
        }
        constantsReport.warnings.addAll(runReport.warnings);
        initNanos = System.nanoTime();
        light = new IndicatorLight(hardwareMap);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        Launcher launcher = new Launcher();
        launcher.init(hardwareMap);
        Intake intake = new Intake();
        intake.init(hardwareMap);
        shovel = new Shovel();
        shovel.init(hardwareMap);             // STOWED and held from INIT on (out only at a FLOWER collect after PLAY); missing = INIT warns

        // Odometry is required: no route can run without it.
        try {
            drive = new PedroDrive(Constants.create(hardwareMap)).withAutoLimits(Constants.foresightConfig.maxVelocityConstraint);
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);   // the same device Pedro reads
            driveNote = "Pedro + Pinpoint";
        } catch (RuntimeException e) {
            drive = null;
            driveNote = "NO DRIVE (Pedro/Pinpoint failed: " + e.getMessage() + ")";
        }
        try {
            vision = new LimelightVision(hardwareMap, CameraModel.fromConstants());
            vision.start();
            visionNote = "Limelight started";
        } catch (RuntimeException e) {
            vision = null;
            visionNote = "NO Limelight (" + e.getMessage() + ")";
        }
        if (drive != null) {
            hardware = new RouteRunnerHardware(drive, launcher, intake, shovel, vision, pinpoint);
        }
        picker = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        menuSync = new RouteMenuSync(RouteCatalog.all());
        DashboardHooks.routeStep(-1);         // the route plan on the dashboard is not running yet
        showAllianceColor();
    }

    /** INIT loop: reads the menu buttons and shows the choice on the screen. */
    @Override
    public void init_loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms)
        picker.buttons(
                GamepadButtons.pressed(gamepad1, Controls.MENU_PREVIOUS_SET_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_NEXT_SET_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_PREVIOUS_ROUTE_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_NEXT_ROUTE_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_RED_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_BLUE_BUTTON),
                GamepadButtons.pressed(gamepad1, Controls.MENU_PARK_SIDE_BUTTON));
        // The laptop dashboard can pick the route and alliance too (whichever changed last wins).
        menuSync.sync(picker);
        ActionLog.gamepad("gamepad1", gamepad1);
        ActionLog.change("menu", picker.choice().route.id() + ", " + picker.alliance() + ", park " + picker.parkSide());
        if (picker.alliance() != shownAlliance) {
            showAllianceColor();
        }
        if (vision != null) {
            vision.maintainPipeline();        // re-send pipeline 0 if the camera was still booting
        }
        VisionFrame.Status camera = visionStatus();
        if (camera == VisionFrame.Status.OK) {
            lastCameraOkSec = secondsSince(initNanos);
        }
        String odometry = odometryProblem();
        if (odometry == null) {
            lastPinpointReadySec = secondsSince(initNanos);
        }
        menuStatus(camera, odometry == null);
        // Light: alliance color when READY, orange flashing when REFUSED.
        light.show(LightPattern.init(picker.alliance(), odometry == null && picker.readiness(camera).canStart()), secondsSince(initNanos));
        // First line: READY or REFUSED (no odometry = every route refused). The drive and camera only when they failed.
        for (String line : picker.screen(camera, odometry)) {
            telemetry.addLine(line);
        }
        // the AUTO settings changed on the field: the AprilTag odometry reset and any FLOWER side trim
        telemetry.addLine(org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Auto.ODOMETRY_FIX_MAX_IN > 0.0
                ? "Odometry: AprilTags reset x, y at each shooting stop" : "Odometry: AprilTag reset OFF (Auto.ODOMETRY_FIX_MAX_IN = 0)");
        double trim1 = org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel.COLLECT_FLOWER1_RIGHT_TRIM_IN;
        double trim2 = org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Shovel.COLLECT_FLOWER2_RIGHT_TRIM_IN;
        if (trim1 != 0.0 || trim2 != 0.0) {
            telemetry.addLine(String.format(java.util.Locale.ROOT, "FLOWER side trim (in, + = robot's right): FLOWER 1 %+.2f, FLOWER 2 %+.2f", trim1, trim2));
        }
        if (drive == null) {
            telemetry.addData("Drive", driveNote);
        }
        if (vision == null) {
            telemetry.addData("Vision", visionNote);
        }
        if (!shovel.present()) {
            telemetry.addLine("NO SHOVEL SERVO: add a \"Servo\" named \"" + HardwareNames.SHOVEL + "\" on Control Hub servo port 3 (the auto still runs).");
        }
        for (String w : constantsReport.warnings) {
            telemetry.addLine("Constants WARNING: " + w);
        }
        if (kineticLinkOn()) {
            telemetry.addLine(DiagnosticsSettings.KINETIC_LINK_ON_LINE);
        }
        telemetry.update();
    }

    /**
     * Laptop dashboard status line in INIT: the route, the alliance and READY or REFUSED. Built only when one of them changes.
     * Never throws.
     */
    private void menuStatus(VisionFrame.Status camera, boolean odometryOk) {
        if (!kineticLinkOn()) {
            return;                           // competition mode: nothing is sent, so nothing is built
        }
        try {
            if (picker.routeIndex() == statusRouteIndex && picker.alliance() == statusAlliance && picker.parkSide() == statusParkSide
                    && camera == statusCamera && odometryOk == statusOdometryOk) {
                return;
            }
            statusRouteIndex = picker.routeIndex();
            statusAlliance = picker.alliance();
            statusParkSide = picker.parkSide();
            statusCamera = camera;
            statusOdometryOk = odometryOk;
            boolean ready = odometryOk && picker.readiness(camera).canStart();
            String text = picker.choice().menuName + " (" + statusAlliance + "): " + (ready ? "READY" : "REFUSED, see DS");
            if (!constantsReport.warnings.isEmpty()) {
                text += ", " + constantsReport.warnings.size() + " constant warnings";
            }
            DashboardHooks.status(ready && constantsReport.warnings.isEmpty() ? "ok" : "warn", text);
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** PLAY: if the choice is allowed, builds the runner and starts the clock. */
    @Override
    public void start() {
        startNanos = System.nanoTime();
        DashboardHooks.tab(DashboardHooks.TAB_AUTO);   // Kinetic laptop: open our "Auto" tab
        ActionLog.start("Auto Route Picker: PLAY " + picker.choice().route.id() + ", " + picker.alliance() + ", park " + picker.parkSide());
        // One bad read right at PLAY must not refuse the route: OK within the grace time counts as OK.
        // A Pinpoint that really died is still caught: the route stops if it never shows the start pose or stays not READY.
        double initSec = secondsSince(initNanos);
        VisionFrame.Status camera = RoutePicker.playCamera(visionStatus(), initSec, lastCameraOkSec, AutoPlanning.Run.PLAY_GRACE_SEC);
        RoutePicker.Readiness ready = picker.readiness(camera);
        String odometry = odometryProblem();
        if (odometry != null && drive != null && RoutePicker.okRecently(initSec, lastPinpointReadySec, AutoPlanning.Run.PLAY_GRACE_SEC)) {
            odometry = null;
        }
        if (odometry != null) {
            refusedBecause = "there is no working odometry: " + odometry;
        } else if (!ready.canStart()) {
            refusedBecause = ready.refusal;
        } else {
            refusedBecause = settingsRefusal();   // the laptop can edit settings after INIT
        }
        // The plan the robot runs (or refuses), on the dashboard's field once more at PLAY.
        DashboardHooks.plan(picker.choice(), picker.alliance());
        if (refusedBecause.isEmpty()) {
            try {
                picker.choice().analysis.latePlan();     // built now, not in the middle of the route (slow loop)
                picker.choice().analysis.giveUpPlan();   // the same for the no-tip plan
                executor = new RouteExecutor(picker.choice().analysis);
            } catch (IllegalArgumentException e) {
                refusedBecause = "a setting edited after INIT is invalid: " + e.getMessage();
            }
        }
        if (executor != null && refusedBecause.isEmpty()) {
            try {
                // Kinetic's pose filter next to the odometry, for the hub log (PoseCmp); the route runs without it if it fails
                executor.useShadow(org.firstinspires.ftc.teamcode.dashboard.KineticFusedPose.shadow(picker.choice().analysis.field().model()));
            } catch (RuntimeException e) {
                ActionLog.log("Kinetic shadow not started: " + e);
            }
        }
        if (!refusedBecause.isEmpty()) {
            running = false;
            ActionLog.log("REFUSED: " + refusedBecause);
            DashboardHooks.routeStep(-1);
            DashboardHooks.status("error", "REFUSED, the robot stays still: see DS");
            return;
        }
        running = true;
    }

    /** "shovel OUT (jog)  intake IN  feeder creep  gate closed  flywheel 1125": what the runner asks of the mechanisms now. */
    private static String mechanismsLine(RouteExecutor.Outputs out) {
        return "shovel " + (out.shovelOut ? (out.shovelLift ? "OUT (jog)" : "OUT") : "in")
                + "  intake " + (out.intakeOn ? "IN" : "off")
                + "  feeder " + (out.feederOn ? "FEED" : out.feederCreep ? "creep" : "off")
                + "  gate " + (out.gateOpen ? "OPEN" : "closed")
                + "  flywheel " + (out.flywheelTps > 0.0 ? String.format(java.util.Locale.ROOT, "%.0f", out.flywheelTps) : "off");
    }

    /** The action log: what the runner decided this loop (only changes are written) and every new runner event. */
    private void logActions(RouteExecutor.Outputs out) {
        RouteExecutor.Status s = out.status;
        ActionLog.change("step", s.stepNumber + "/" + s.stepCount + " " + s.stepText);
        ActionLog.change("phase", String.valueOf(s.phase));
        ActionLog.changeWords("doing", s.doing);
        ActionLog.change("POLLEN held", String.valueOf(s.pollenHeld));
        String drive = out.drive == null ? "none (stopped)" : out.drive.kind == org.firstinspires.ftc.teamcode.logic.run.DriveCommand.Kind.ROBOT
                ? "robot power" : String.valueOf(out.drive.kind);
        if (out.drive != null && out.drive.leg != null) {
            drive += String.format(java.util.Locale.ROOT, " to (%.1f, %.1f, %.0f deg) at %.0f%%", out.drive.leg.end().x, out.drive.leg.end().y,
                    Math.toDegrees(out.drive.leg.end().heading), 100.0 * out.drive.speedFraction);
        } else if (out.drive != null && out.drive.kind == org.firstinspires.ftc.teamcode.logic.run.DriveCommand.Kind.HOLD && out.drive.pose != null) {
            // whole inches: small camera trims of the hold must not write a line every frame
            drive += String.format(java.util.Locale.ROOT, " at (%.0f, %.0f, %.0f deg)", out.drive.pose.x, out.drive.pose.y,
                    Math.toDegrees(out.drive.pose.heading));
        }
        ActionLog.change("drive", drive);
        ActionLog.change("feeder asked", out.feederOn ? "feed" : out.feederCreep ? "creep (FLOWER)" : "off");
        if (!s.stoppedBy.isEmpty()) {
            ActionLog.change("stopped by", s.stoppedBy);
        }
        while (loggedEvents < executor.events().size()) {
            RouteExecutor.Event e = executor.events().get(loggedEvents++);
            lastEventLine = String.format(java.util.Locale.ROOT, "%.1f s: %s%s", e.timeSec, e.failure ? "PROBLEM: " : "", e.text);
            if (e.text.startsWith("odometry reset")) {
                lastResetLine = String.format(java.util.Locale.ROOT, "AprilTag reset at %.1f s", e.timeSec);
            }
            ActionLog.log(String.format(java.util.Locale.ROOT, "event (runner %.2f s, step %d)%s: %s", e.timeSec, e.stepNumber,
                    e.failure ? " PROBLEM" : "", e.text));
        }
    }

    /**
     * Runs the INIT checks again at PLAY: "" if they pass, else why the route is refused. A table edited on the laptop after INIT
     * (for example a shot table row {0, 1300}) is caught here instead of crashing PLAY.
     */
    static String settingsRefusal() {
        ConstantsCheck.Report constants = ConstantsCheck.run();
        ConstantsCheck.Report run = RunSettingsCheck.run();
        if (constants.ok() && run.ok()) {
            return "";
        }
        return "settings edited after INIT are invalid: " + constants.errors + " " + run.errors;
    }

    /** The loop: sense, decide, act, report. */
    @Override
    public void loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms)
        if (!running) {
            light.show(LightPattern.auto(picker.alliance(), RouteExecutor.Phase.STOPPED), secondsSince(initNanos));
            telemetry.addLine(">>> REFUSED, THE ROBOT STAYS STILL: " + refusedBecause);
            if (!lastLoopError.isEmpty()) {
                telemetry.addData("Error", lastLoopError);
            }
            telemetry.update();
            return;
        }
        RouteExecutor.Inputs in;
        RouteExecutor.Outputs out;
        try {
            in = hardware.sense(secondsSince(startNanos), secondsSince(initNanos));
            ActionLog.pose(in.pose);
            out = executor.update(in);
            for (String line : executor.poseCompareLines()) {
                ActionLog.poseCompare(line);        // Kinetic filter vs odometry vs camera
            }
            executor.sendShadow();
            logActions(out);
            hardware.act(out);
            failedLoops = 0;
        } catch (RuntimeException e) {
            // Never crash the OpMode: skip this loop and try again. Too many in a row: stop everything and stay still.
            failedLoops++;
            lastLoopError = e.toString();
            RobotLog.ee("AutoRoutePicker", e, "loop failed (" + failedLoops + " in a row)");   // in the match log
            if (failedLoops >= MAX_FAILED_LOOPS) {
                running = false;
                refusedBecause = "the route stopped after " + failedLoops + " failed loops in a row";
                try {
                    hardware.stopAll();
                } catch (RuntimeException ignored) {
                    // already stopping
                }
                logEvent("error", refusedBecause + ": " + lastLoopError);
            }
            telemetry.addData("Loop error", failedLoops + " in a row: " + lastLoopError);
            telemetry.update();
            return;
        }
        DashboardHooks.routeProgress(executor);   // the plan step running now (sent only when it changes)
        routeStatus(out.status);
        light.show(LightPattern.auto(picker.alliance(), out.status.phase), secondsSince(initNanos));

        if (out.finished && !savedAtEnd) {
            executor.saveForTeleOp(System.nanoTime());
            savedAtEnd = true;
        }
        RouteExecutor.Status s = out.status;
        telemetry.addData("Route", picker.choice().menuName + " (" + picker.alliance() + ")");
        telemetry.addLine(String.format(java.util.Locale.ROOT, "Step %d/%d: %s  |  POLLEN %d  |  %.1f s left", s.stepNumber, s.stepCount,
                s.stepText, s.pollenHeld, s.timeLeftSec));
        telemetry.addData("Doing", s.doing);
        if (!lastEventLine.isEmpty()) {
            telemetry.addData("Last", lastEventLine);   // the newest runner event (a FLOWER stage with depth and offset, a reset, a volley)
        }
        telemetry.addData("Robot", mechanismsLine(out));
        String shooter = executor.shooterLine();
        if (!shooter.isEmpty()) {
            telemetry.addData("Shooter", shooter);      // during a volley: measured / target tps, at speed, gate
        }
        String rangeNote = executor.cameraRangeNote();
        if (!rangeNote.isEmpty()) {
            telemetry.addData("CHECK", rangeNote);      // the camera's range was more than 3 in from the route's
            if (!rangeNoteLogged) {
                rangeNoteLogged = true;
                logEvent("warn", rangeNote);            // once, for the review afterwards (nothing in competition mode)
            }
        }
        telemetry.addData("Pose", (in.pose == null ? "none" : String.format(java.util.Locale.ROOT, "x %.1f  y %.1f  heading %.0f deg",
                in.pose.x, in.pose.y, Math.toDegrees(in.pose.heading))) + "  |  " + lastResetLine);
        telemetry.addData("HIVE up side", executor.tracker().upSide() + (executor.tracker().confirmed() ? " (seen)" : " (not confirmed)")
                + "   camera: " + in.frame.status);
        if (!out.status.stoppedBy.isEmpty()) {
            telemetry.addData("STOPPED", out.status.stoppedBy);
        }
        for (String problem : out.status.problems) {
            telemetry.addLine("PROBLEM: " + problem);
        }
        telemetry.update();
    }

    /**
     * STOP: everything off, and the pose saved for the TeleOp: the last pose the route runner took from a READY Pinpoint,
     * not a new read (none after an odometry fault).
     */
    @Override
    public void stop() {
        ActionLog.log("STOP");
        DashboardHooks.routeStep(-1);         // the route is not running any more
        if (hardware != null) {
            hardware.stopAll();               // also ends the drive's move, so its speed limit comes off Pedro
        }
        if (vision != null) {
            vision.stop();                    // stop the camera thread even without a drive
        }
        if (running && executor != null) {
            executor.saveForTeleOp(System.nanoTime());
        }
        // Shovel left out in a FLOWER (stopAll keeps it out): the TeleOp must not swing it up at INIT.
        PoseStore.saveShovelOut(hardware != null && hardware.shovelOut(), System.nanoTime());
    }

    /**
     * Laptop dashboard status line while the route runs: the step (info), a new problem (warn), or why it stopped (error).
     * Text is built only when the step, the problem count or the end state changes. Never throws.
     */
    private void routeStatus(RouteExecutor.Status s) {
        if (!kineticLinkOn()) {
            return;                           // competition mode: nothing is sent, so nothing is built
        }
        try {
            if (!s.stoppedBy.isEmpty()) {
                if (!statusStopped) {
                    statusStopped = true;
                    String text = "Stopped: " + s.stoppedBy;
                    DashboardHooks.status("error", text);
                    logEvent("warn", text);   // once, for the review afterwards
                }
                return;
            }
            if (s.finished) {
                if (!statusFinished) {
                    statusFinished = true;
                    DashboardHooks.status("ok", "Route finished");
                }
                return;
            }
            if (s.stepNumber != statusStep) {
                statusStep = s.stepNumber;
                DashboardHooks.status("info", "Step " + s.stepNumber + "/" + s.stepCount + ": " + s.stepText);
            }
            if (s.problems.size() != statusProblems) {
                statusProblems = s.problems.size();
                if (statusProblems > 0) {
                    DashboardHooks.status("warn", "Problem: " + s.problems.get(statusProblems - 1));
                }
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** One line in the Kinetic event log (source "auto"). Nothing in competition mode; never throws. */
    private static void logEvent(String level, String text) {
        try {
            if (!Kinetic.isCompetitionMode()) {
                Kinetic.log(level, "auto", text);
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** True while Kinetic competition mode is OFF (the laptop link is on). False if Kinetic cannot answer. */
    private static boolean kineticLinkOn() {
        try {
            return !Kinetic.isCompetitionMode();
        } catch (Throwable ignored) {
            return false;
        }
    }

    /** Why no route can run on this odometry (null if it can): no drive, or a Pinpoint that is not READY. Reads it once. */
    private String odometryProblem() {
        if (drive == null) {
            return driveNote;
        }
        try {
            pinpoint.update();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            return RoutePicker.pinpointProblem(status == null ? "no status" : status.name());
        } catch (RuntimeException e) {
            return "the Pinpoint cannot be read: " + e.getMessage();
        }
    }

    /** What the Limelight reports right now (a missing camera reports NOT_CONNECTED). */
    private VisionFrame.Status visionStatus() {
        VisionFrame frame = hardware != null ? hardware.camera(secondsSince(initNanos))
                : VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, secondsSince(initNanos));
        return frame.status;
    }

    private static double secondsSince(long nanos) {
        return (System.nanoTime() - nanos) / 1.0e9;
    }

    /** Lights the gamepad light bar in the alliance color. */
    private void showAllianceColor() {
        shownAlliance = picker.alliance();
        double[] c = shownAlliance == Alliance.RED ? Controls.RED_LED : Controls.BLUE_LED;
        try {
            gamepad1.setLedColor(c[0], c[1], c[2], Gamepad.LED_DURATION_CONTINUOUS);
        } catch (RuntimeException ignored) {
            // not every controller has a light
        }
    }
}
