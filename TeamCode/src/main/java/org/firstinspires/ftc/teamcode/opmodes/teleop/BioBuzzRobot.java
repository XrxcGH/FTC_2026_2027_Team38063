package org.firstinspires.ftc.teamcode.opmodes.teleop;

import java.util.Collections;
import java.util.List;
import java.util.Locale;

import com.kinetic.Kinetic;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.hardware.HubImu;
import org.firstinspires.ftc.teamcode.hardware.LimelightVision;
import org.firstinspires.ftc.teamcode.hardware.PedroDrive;
import org.firstinspires.ftc.teamcode.logic.driving.FieldCentric;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.light.LightPattern;
import org.firstinspires.ftc.teamcode.hardware.IndicatorLight;
import org.firstinspires.ftc.teamcode.logic.driving.ParkAssist;
import org.firstinspires.ftc.teamcode.logic.driving.ParkCue;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.position.FieldPoseEstimator;
import org.firstinspires.ftc.teamcode.logic.position.KineticShadow;
import org.firstinspires.ftc.teamcode.logic.position.OdomTargets;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.position.StartChoice;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.HiveFill;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckText;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.Debounce;
import org.firstinspires.ftc.teamcode.logic.shooting.PreSpin;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterAnalyzer;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * The COMPETITION TeleOp (gamepad 1): sticks drive, hold RT to auto-shoot, hold LT at a FLOWER to collect its POLLEN with the shovel, hold D-pad down
 * to park, D-pad up shoots by hand, Menu switches field/robot-centric. Logic: {@code logic}.
 * Buttons: {@code Controls}. Auto-shooting turns off the intake and manual buttons (the robot holds at most 4 POLLEN).
 * Pre-spin ({@link PreSpin}): while RT is not held and nothing else uses the flywheel, it spins up whenever the camera sees the UP cell
 * close enough (gate closed, feeder off), so RT starts with a fast wheel.
 * Position: {@link FieldPoseEstimator} keeps the robot's FIELD pose from the Pinpoint, both gyros and every HIVE tag the camera sees.
 * Odometry is set once at PLAY and never written again: field targets are turned into odometry targets ({@link OdomTargets}).
 */
@TeleOp(name = "BioBuzzRobot", group = "0 Competition")
public class BioBuzzRobot extends OpMode {
    /** The Driver Station reminder for a FLOWER collect: this TeleOp does not count the POLLEN on board (rule G407). */
    static final String FLOWER_EMPTY_NOTE = "FLOWER collect: come EMPTY (no POLLEN counter here; at most 4 balls under control, rule G407).";
    /** INIT and PLAY line while the shovel AUTO left in a FLOWER is held out. */
    static final String SHOVEL_FROM_AUTO_LINE = "SHOVEL OUT from AUTO (in a FLOWER): drive straight back first, it stows when clear";
    // ---- mechanisms
    // Flywheel and the feeder servo that pushes a POLLEN into it.
    private Launcher launcher;
    private Intake intake;
    // The FLOWER shovel at the front: held STOWED from INIT, out only for a FLOWER collect (does nothing if the servo is missing).
    private Shovel shovel;
    // Rules for the manual shoot, intake and jam buttons (shared with the Manual TeleOp).
    private ManualMechanisms mechanisms;

    // ---- drive (Pedro owns the motors; if Pedro fails, MecanumDrive does)
    // Pedro/Pinpoint drive; null if Pedro could not start (then auto-shoot is off).
    private PedroDrive drive;
    // The Pinpoint Pedro reads (only its status is read here); null if missing. Not READY = its speeds are not trusted by the gate.
    private GoBildaPinpointDriver pinpoint;
    // Fallback drive without odometry; only made if Pedro failed.
    private MecanumDrive legacyDrive;
    private String driveNote = "";
    // The Control Hub's own gyro, compared with the Pinpoint's (yaw is NaN if it is missing).
    private HubImu imu;

    // ---- vision
    // Limelight camera; null if not found.
    private LimelightVision vision;
    private String visionNote = "";

    // ---- logic
    // Field map: HIVE cells, walls, obstacles.
    private final FieldModel field = new FieldModel();
    // Distance to the HIVE (in) -> flywheel speed (ticks/s).
    private ShotTable table;
    // Constants check from INIT: errors, warnings and the ADD placeholders.
    private ConstantsCheck.Report constantsReport;
    // Camera mount on the robot (BioBuzzConstants.Vision).
    private final CameraModel camera = CameraModel.fromConstants();
    // Turns the AprilTags in a frame into facts per HIVE cell (up/down, range, turn needed).
    private ClusterAnalyzer analyzer;
    // Auto-aim's planner: the closest safe point on the scoring arc. Park assist's planner: the normal settings.
    private ScoringPlanner arcPlanner;
    private ScoringPlanner parkPlanner;
    // Turns the HIVE tags of one image into a field pose; the estimator keeps the field pose between images.
    private TagPoseSolver solver;
    private FieldPoseEstimator estimator;
    // Field targets of auto-aim and park assist, turned into the odometry frame for the drive.
    private final OdomTargets shootTargets = OdomTargets.fromConstants();
    private final OdomTargets parkTargets = OdomTargets.fromConstants();
    private final OdomTargets flowerTargets = OdomTargets.fromConstants();
    // FLOWER assist: the camera correction frozen when the button was pressed (null while it is not held and the shovel is not waiting to stow).
    private double[] flowerT;
    // Park assist: the same, frozen while the park button is held.
    private double[] parkT;
    // Optional start pose, chosen at INIT. It reads the Auto Route Picker's pose again every INIT loop and at PLAY.
    private final StartChoice startChoice = new StartChoice();
    // Our alliance; RED until changed in INIT.
    private Alliance alliance = Alliance.RED;
    // Which cell of our HIVE we believe is tipped UP.
    private HiveTracker tracker;
    // Hold-to-shoot state machine (plan, drive, align, feed).
    private AutoShootController controller;
    // Spins the flywheel up before RT while the camera sees the UP cell close enough (gate closed, feeder off).
    private PreSpin preSpin;
    private ParkAssist parkAssist;
    // End game: "PARK: leave in X s" and one rumble (no takeover); parkCueLine is its Driver Hub line ("" before the end game).
    private ParkCue parkCue;
    private String parkCueLine = "";
    // The park cue's own ParkAssist: a smaller road search (ParkCue.ROUTE_CHECKS), so a search never holds up a loop for long.
    private ParkAssist cueAssist;
    // What the UP cell holds (NECTAR + our POLLEN), from AUTO's hand-off; the tracker's change count and confirmed flag last loop.
    private HiveFill hiveFill;
    private int hiveChanges;
    private boolean hiveWasConfirmed;
    // Shots of the RT press running now and the cell they go to (counted into hiveFill when the press ends).
    private int pressShots;
    private Side pressTarget;
    // Shots of this press fired before a tip was seen: they went into the old cell, so the new UP cell does not get them.
    private int pressShotsBeforeTip;
    // True = RT (or D-pad down) was held while the FLOWER collect had the shovel out: it needs a new press once clear.
    private boolean shootBlocked;
    private boolean parkBlocked;
    // Pinpoint not READY for PINPOINT_LOST_SEC: field-centric falls back to robot-centric (one long rumble, the Sticks line says so).
    private final Debounce pinpointLost = new Debounce(PINPOINT_LOST_SEC, PINPOINT_LOST_SEC);
    private boolean pinpointLostNow;
    /** Seconds (s) the Pinpoint must be not READY (or READY again) before field-centric switches off (or back on). */
    static final double PINPOINT_LOST_SEC = 0.3;
    // AUTO left the shovel out in a FLOWER (PoseStore): held out from INIT until the robot has backed clear (autoShovelHold).
    private boolean shovelFromAuto;
    private boolean autoShovelHold;
    // Odometry pose (in) when that hold started (see backOutStart): driving back autoShovelBackOutIn() from it counts as clear.
    private Pose2 autoHoldOdom;
    // Odometry pose (in) last loop during that hold, and the most one loop may move (in): more is a jump, not driving.
    private Pose2 autoHoldLastOdom;
    static final double AUTO_HOLD_JUMP_IN = 6.0;
    // Last loop: auto-score held a PLANNED field spot (not "stay here"): a tag reset would move that spot, so no reset then.
    private boolean holdSpotMovable;
    // Hold the FLOWER button: line up on the nearest FLOWER and collect its POLLEN with the shovel.
    private FlowerAssist flowerAssist;
    // goBILDA RGB indicator light (optional)
    private IndicatorLight light;

    // ---- state
    // System.nanoTime() (ns) at PLAY; nowSec() counts from it.
    private long startNanos;
    // The start choice used at PLAY, for the screen.
    private String startNote = "";
    // HIVE toggle button: a press counts once.
    // Start-choice button in INIT; held at first, so a button held when INIT begins needs a release.
    private final ButtonPress startPress = new ButtonPress(true);
    // True = the sticks mean field directions; Menu switches it (fieldPress catches a new press).
    private boolean fieldCentric = BioBuzzConstants.Driving.FIELD_CENTRIC_START;
    private final ButtonPress fieldPress = new ButtonPress();
    // nowSec time (s) when the heading button was first held; NaN = not held. zeroLatched = it already fired for this hold.
    private double zeroHeldSinceSec = Double.NaN;
    private boolean zeroLatched;
    // Auto-shoot state on the previous loop (to catch the shoot button release).
    private AutoShootController.State prevState = AutoShootController.State.IDLE;
    // The reset from the AprilTags while standing to shoot: once per auto-score press (null until start()).
    private org.firstinspires.ftc.teamcode.logic.position.OdometryFix tagReset;
    private boolean tagResetDone;
    // Kinetic's pose filter, run next to the estimator for the hub log (PoseCmp); it steers only with POSE_FILTER = KINETIC.
    private org.firstinspires.ftc.teamcode.logic.position.KineticShadow shadow;
    // Both filters' poses when the robot first stood still for this AprilTag reset (PoseCmp RESET line); null = not standing.
    private Pose2 curAtStill;
    private Pose2 shadowAtStill;
    // Both filters' poses before this loop's camera image (null = unknown).
    private Pose2 curBeforeLoop;
    private Pose2 shadowBeforeLoop;
    private String lastTagReset = "no AprilTag reset yet";
    /** Flywheel speed (ticks/s) read this loop for the auto-score; the telemetry reuses it (no second hub read). */
    private double flywheelTpsNow;
    // True while the hub IMU is not read because auto-aim owns the wheels (shorter loop = steadier camera aim).
    private boolean imuSkipped;
    // True while a jam-clearing button is held (shown on screen).
    private boolean unjamIndexerNow;
    private boolean unjamShooterNow;
    // Latest park-assist output; null before the first loop or without Pedro.
    private ParkAssist.Outputs lastPark;
    // Latest FLOWER-assist output; null before the first loop or without Pedro.
    private FlowerAssist.Outputs lastFlower;
    private List<ClusterView> lastViews = Collections.emptyList();
    private VisionFrame lastFrame;
    // Latest odometry pose (Pinpoint frame), for the screen.
    private Pose2 lastOdom;
    // Auto-shoot state and fault last shown on the laptop dashboard status line (a new line only when one changes).
    private AutoShootController.State shownState = AutoShootController.State.IDLE;
    private AutoShootController.Fault shownFault = AutoShootController.Fault.NONE;

    /** INIT: checks the constants, finds the hardware and builds the logic objects. */
    @Override
    public void init() {
        ActionLog.start("BioBuzzRobot: INIT");
        constantsReport = ConstantsCheck.runBioBuzz();
        if (!constantsReport.ok()) {
            throw new IllegalStateException("BioBuzzConstants has errors: " + constantsReport.errors);
        }
        table = ShotTable.fromConstants();

        // Bulk caching: the hub sends all encoder/sensor reads in one batch; AUTO refreshes it by itself.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        launcher = new Launcher();
        launcher.init(hardwareMap);
        intake = new Intake();
        intake.init(hardwareMap);
        shovel = new Shovel();
        // STOWED and held from INIT on; held OUT if AUTO left it in a FLOWER (stowing there would hit the plate)
        shovelFromAuto = PoseStore.shovelLeftOut(System.nanoTime(), AutoAimSettings.Positioning.START_CARRYOVER_MAX_AGE_SEC);
        shovel.init(hardwareMap, shovelFromAuto);
        autoShovelHold = shovelFromAuto;
        mechanisms = new ManualMechanisms(launcher, intake);

        // Pedro builds the Pinpoint localizer first, so a failure leaves the drive motors untouched.
        try {
            // This OpMode draws the FIELD pose on the dashboard itself (PedroDrive only knows odometry).
            drive = new PedroDrive(Constants.create(hardwareMap)).withoutDashboard();
            pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);   // the same device Pedro reads
            driveNote = "Pedro + Pinpoint";
        } catch (RuntimeException e) {
            drive = null;
            driveNote = "LEGACY drive (Pedro/Pinpoint failed: " + e.getMessage() + ")";
            legacyDrive = new MecanumDrive();
            legacyDrive.init(hardwareMap);
        }
        // Second gyro; it never throws (missing = NaN). The fallback MecanumDrive sets up the same IMU for itself.
        imu = new HubImu(hardwareMap);
        light = new IndicatorLight(hardwareMap);

        // The camera is optional: without it the robot cannot find its field position or confirm which cell is up.
        try {
            vision = new LimelightVision(hardwareMap, camera);
            vision.start();
            visionNote = "Limelight started";
        } catch (RuntimeException e) {
            vision = null;
            visionNote = "NO Limelight (" + e.getMessage() + ")";
        }

        analyzer = new ClusterAnalyzer(field, ClusterAnalyzer.Config.fromConstants());
        arcPlanner = new ScoringPlanner(field, ScoringPlanner.Config.scoringArc(table));
        parkPlanner = new ScoringPlanner(field, ScoringPlanner.Config.fromConstants(table));
        solver = new TagPoseSolver(field, TagPoseSolver.Config.fromConstants());
        estimator = new FieldPoseEstimator(field, solver, FieldPoseEstimator.Config.fromConstants());
        // reads the Auto.ODOMETRY_FIX_* settings live, so a Kinetic edit counts at once
        tagReset = new org.firstinspires.ftc.teamcode.logic.position.OdometryFix(field);
        shadow = org.firstinspires.ftc.teamcode.dashboard.KineticFusedPose.shadow(field);
        // id: tells runs apart in the log (every run's MODE line is written at about the same time)
        shadow.note("MODE where=teleop filter=" + AutoAimSettings.Positioning.POSE_FILTER + " id=" + System.currentTimeMillis());

        // If a recent OpMode saved its pose, start with the same alliance.
        long nowNanos = System.nanoTime();
        PoseStore.Snapshot snap = PoseStore.load(nowNanos, AutoAimSettings.Positioning.POSE_CARRYOVER_MAX_AGE_SEC);
        if (snap != null) {
            alliance = snap.alliance;
        }
        updateStartChoice();
        showAllianceColor();
        // Laptop dashboard status line: sent once here, never built every loop.
        if (drive == null) {
            DashboardHooks.status("warn", "No Pedro/Pinpoint: legacy drive, no auto-shoot");
        } else if (vision == null) {
            DashboardHooks.status("warn", "No Limelight: no field position");
        } else if (!constantsReport.warnings.isEmpty()) {
            DashboardHooks.status("warn", constantsReport.warnings.size() + " constant warnings: see DS");
        } else {
            DashboardHooks.status("ok", "Ready");
        }
    }

    /** INIT loop: lets the driver pick the alliance and the start pose, and shows the pre-match checks. */
    @Override
    public void init_loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms)
        // Only on a change, so the light is not rewritten every loop.
        if (GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_RED_BUTTON) && alliance != Alliance.RED) {
            alliance = Alliance.RED;
            showAllianceColor();
        } else if (GamepadButtons.pressed(gamepad1, Controls.ALLIANCE_BLUE_BUTTON) && alliance != Alliance.BLUE) {
            alliance = Alliance.BLUE;
            showAllianceColor();
        }
        updateStartChoice();
        light.show(LightPattern.init(alliance, true), System.nanoTime() / 1.0e9);
        if (launcher != null && !launcher.hasGate()) {
            telemetry.addLine("NO GATE SERVO (port 4)");
        }
        if (shovel != null && !shovel.present()) {
            telemetry.addLine("NO SHOVEL SERVO (port 3)");
        }
        if (shovelFromAuto) {
            telemetry.addLine(SHOVEL_FROM_AUTO_LINE);
        }
        // The shoot button does nothing else before PLAY: a press steps through the start choices.
        if (startPress.pressed(GamepadButtons.pressed(gamepad1, Controls.SHOOT_BUTTON))) {
            startChoice.next();
        }

        telemetry.addData("Alliance", alliance + " (" + Controls.ALLIANCE_RED_BUTTON.label() + " red, "
                + Controls.ALLIANCE_BLUE_BUTTON.label() + " blue)");
        telemetry.addData("Start", startChoice.describe() + " (" + Controls.SHOOT_BUTTON.label() + " next)");
        telemetry.addData("Drive", driveNote);
        if (!constantsReport.warnings.isEmpty()) {
            telemetry.addData("WARN", constantsReport.warnings);
        }
        if (kineticLinkOn()) {
            telemetry.addLine(DiagnosticsSettings.KINETIC_LINK_ON_LINE);
        }
        if (vision != null) {
            vision.maintainPipeline();        // camera may still be booting: ask again for pipeline 0
        }
        // link = whether the Control Hub can reach the camera.
        telemetry.addData("Camera", visionNote + (vision != null ? (vision.connected() ? "" : "  NO LINK")
                + (vision.pipelineSelected() ? "" : "  starting") : ""));
    }

    /**
     * Gives the start choice this alliance's poses: the autonomous one (same alliance only) and the start place. The autonomous pose
     * is read again each time: only one saved moments ago may be offered (an older one is a held-over pose), however long INIT lasts.
     */
    private void updateStartChoice() {
        startChoice.refresh(System.nanoTime(), AutoAimSettings.Positioning.START_CARRYOVER_MAX_AGE_SEC, alliance, startPlace());
    }

    /** The start place for the chosen alliance (Positioning.DEFAULT_START_*, RED; BLUE is turned half a turn about the field center). */
    private Pose2 startPlace() {
        Pose2 red = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN,
                AutoAimSettings.Positioning.DEFAULT_START_Y_IN, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG);
        return alliance.fromRed(red, field.size());
    }

    /** PLAY: starts the clock, builds the alliance-dependent logic and sets odometry once. */
    @Override
    public void start() {
        startNanos = System.nanoTime();
        ActionLog.start("BioBuzzRobot: PLAY, " + alliance);
        // These need the final alliance.
        tracker = new HiveTracker(field, alliance, HiveTracker.Config.fromConstants());
        AutoShootController.Config cc = AutoShootController.Config.fromConstants();
        // Fused: the camera steers whenever it sees the UP cell; with a known field pose the planner drives to the arc first.
        cc.fused = true;
        cc.cameraOnly = false;
        cc.servoLeashTurnDeg = Double.POSITIVE_INFINITY;
        cc.servoLeashMoveIn = Double.POSITIVE_INFINITY;
        // The camera servo owns the aim: no vision-trim integrator on top of a Pedro hold (it fought the camera).
        cc.visionTrim = false;
        // TeleOp: the flywheel and feeder keep going until RT is let go (no shot limit, no time limits). The intake is off meanwhile.
        cc.feedUntilRelease = true;
        controller = new AutoShootController(alliance, field, arcPlanner, table, tracker, cc);
        preSpin = new PreSpin(PreSpin.Config.fromConstants(), table);
        parkAssist = new ParkAssist(alliance, field, parkPlanner, ParkAssist.Config.fromConstants());
        flowerAssist = new FlowerAssist(new AllianceField(field, alliance), FlowerAssist.Config.fromConstants());

        // Read the autonomous' pose once more: AUTO is dropped (NONE) if it got too old while INIT lasted. This run uses it up, so a
        // restarted TeleOp is never offered it again.
        Pose2 start = startChoice.atPlay(System.nanoTime(), AutoAimSettings.Positioning.START_CARRYOVER_MAX_AGE_SEC, alliance,
                startPlace());
        startNote = startChoice.option() == StartChoice.Option.NONE ? "NONE (the camera finds the position)" : startChoice.describe();
        // The HIVE belief and fill come from AUTO whatever start pose was chosen (even NONE, or no AUTO pose): they do not depend on it.
        PoseStore.Snapshot autoSnap = startChoice.autoSnapshotAnyOption();
        if (autoSnap != null) {
            tracker.reset(autoSnap.hiveUpSide, autoSnap.hiveConfirmed);     // the autonomous' belief about which cell is up
        }
        // what the UP cell holds: from AUTO if it said so, else unknown ("?") until the camera sees a tip
        hiveFill = autoSnap != null && autoSnap.hasHiveFill()
                ? HiveFill.of(autoSnap.hiveUpSide, autoSnap.hiveNectar, autoSnap.hivePollenOurs) : HiveFill.unknown(tracker.upSide());
        hiveChanges = tracker.changeCount();
        hiveWasConfirmed = tracker.confirmed();
        parkCue = new ParkCue(ParkCue.Config.fromConstants(), new TimingModel());
        cueAssist = new ParkAssist(alliance, field, parkPlanner, ParkCue.assistConfig());
        if (autoShovelHold) {
            // Keep the shovel out until the robot is clear of the FLOWER: AUTO's pose names it, else only odometry tells (see runLoop).
            flowerAssist.holdShovelFromAuto(autoSnap != null && autoSnap.pose != null ? flowerAssist.nearestFlower(autoSnap.pose) : -1);
        }
        if (drive != null) {
            // Odometry is set here ONCE and never again. Without a start pose it starts at its own origin, facing "away from the
            // driver"; the field pose then stays unknown until the camera sees HIVE tags.
            Pose2 odomStart = start != null ? start : new Pose2(0.0, 0.0, awayFromDriverRad());
            drive.setPose(odomStart);
            if (start != null) {
                estimator.seedStart(start, odomStart);     // a first guess only: the camera replaces it
                shadow.startWhenOdometryShows(start, odomStart, false, "start pose");   // the Pinpoint may show it a loop late
            }
        }
    }

    /** True while Kinetic competition mode is off (the laptop link is on). Never throws. */
    private static boolean kineticLinkOn() {
        try {
            return !Kinetic.isCompetitionMode();
        } catch (Throwable ignored) {
            return false;
        }
    }

    /** Lights the gamepad light bar in the alliance color. */
    private void showAllianceColor() {
        double[] c = alliance == Alliance.RED ? Controls.RED_LED : Controls.BLUE_LED;
        try {
            gamepad1.setLedColor(c[0], c[1], c[2], Gamepad.LED_DURATION_CONTINUOUS);
        } catch (RuntimeException ignored) {
            // not every controller has a light
        }
    }

    /** Seconds since PLAY (the auto-shoot clock). */
    private double nowSec() {
        return (System.nanoTime() - startNanos) / 1.0e9;
    }

    /** After PLAY, many times a second: sense, read the driver, decide, act, report. */
    @Override
    public void loop() {
        try {
            runLoop();
            failedLoops = 0;
        } catch (RuntimeException e) {
            // Never end the TeleOp: the assists and the feeder stop, and the driver keeps plain stick driving (robot-centric).
            failedLoops++;
            RobotLog.ee("BioBuzzRobot", e, "loop failed (" + failedLoops + " in a row)");   // in the match log
            ActionLog.log("LOOP FAILED (" + failedLoops + " in a row): " + e);
            try {
                shovel.stow();                    // never left out by a broken loop
            } catch (RuntimeException ignored) {
                // keep going: the feeder and the drive below
            }
            try {
                launcher.stop();                      // feeder off, gate closed, flywheel brakes (also a backward unjam; ends a pre-spin)
                intake.stopIntake();                  // never left pulling POLLEN in (max 4 held)
                if (preSpin != null) {
                    preSpin.reset();
                }
            } catch (RuntimeException ignored) {
                // the drive below still gets the sticks
            }
            try {
                if (drive != null) {
                    double[] sticks = readSticks();
                    mixTurn(sticks);
                    drive.manualPower(sticks[0], sticks[1], sticks[2]);   // first: a broken update() must not keep the last power
                    drive.update();
                }
            } catch (RuntimeException ignored) {
                // nothing more to do this loop
            }
            try {
                light.show(LightPattern.loopError(), nowSec());   // never a stale "shooting" light
            } catch (RuntimeException ignored) {
                // the light is optional
            }
            telemetry.addData("Loop error", failedLoops + " in a row, sticks only: " + e);
            telemetry.update();
        }
    }

    /** Loops in a row that threw (0 = the last loop was fine). */
    private int failedLoops;

    /** One TeleOp loop: sense, decide, act, report. */
    private void runLoop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms)
        double now = nowSec();

        // 1. Sense.
        // Drive update first, once per loop: reads odometry and powers the motors.
        if (drive != null) {
            drive.update();
        }
        // Odometry pose (in, rad, the Pinpoint's own frame); null without a Pedro drive.
        Pose2 odom = drive != null ? drive.pose() : null;
        lastOdom = odom;
        // The robot's measured speeds count only while the Pinpoint is READY (a faulted one can report 0 while the robot moves).
        boolean motionKnown = drive != null && pinpointReady();
        // Camera snapshot; without a Limelight an "unavailable" frame avoids special cases.
        VisionFrame frame = vision != null ? vision.read(now)
                : VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, now);
        // The field pose: odometry + both gyros + every HIVE tag in view. It never writes odometry.
        if (odom != null) {
            // While auto-aim aligns or feeds, skip the hub IMU read (a slow I2C read every loop delays the camera aim), but only while
            // the heading follows the Pinpoint anyway. With HUB_IMU, or after the gyros disagree, the IMU is read every loop. The
            // estimator takes NaN as "no IMU this loop": heading by the Pinpoint alone, and the gyro comparison starts over afterwards.
            imuSkipped = skipImuRead(prevState, estimator.needsImuEveryLoop());
            double imuYaw = imuSkipped ? Double.NaN : imu.yawRad();
            Pose2 curBefore = estimator.poseKnown() ? estimator.toField(odom) : null;    // before it takes this image (for the log)
            curBeforeLoop = curBefore;
            shadowBeforeLoop = shadow.pose();
            estimator.update(now, odom, drive.speedInPerSec(), drive.omegaRadPerSec(), imuYaw, frame);
            updateShadow(now, odom, frame, curBefore);
        }
        snapToTagsWhileShooting(odom, frame, now);
        boolean fieldKnown = odom != null && estimator.poseKnown();
        Pose2 fieldPose = fieldKnown ? estimator.fieldPose() : null;
        // Auto-aim and park assist get the FIELD pose when it is known, else the plain odometry pose (auto-aim then steers by the
        // camera alone; park assist refuses).
        Pose2 pose = fieldKnown ? fieldPose : odom;
        ActionLog.pose(fieldPose);           // field frame only: "@?" while it is unknown (odometry has its own frame)
        ActionLog.gamepad("gamepad1", gamepad1);
        ActionLog.gamepad("gamepad2", gamepad2);
        ActionLog.change("field pose", fieldKnown ? "known" : odom != null ? "odometry only" : "none");
        // The heading the camera math uses: the field heading when known, else the odometry heading.
        double heading = odom == null ? Double.NaN : estimator.headingKnown() ? estimator.fieldHeading() : odom.heading;
        if (!fieldKnown) {
            shootTargets.reset();          // targets are already in the odometry frame
            parkTargets.reset();
            flowerTargets.reset();
        }
        if (fieldPose != null) {
            sendFieldPose(fieldPose, odom, now);     // the robot and its speed on the laptop dashboard's field
        }
        // What the camera says about each cell of our HIVE.
        List<ClusterView> views = odom != null ? analyzer.analyze(alliance, heading, frame.tags)
                : Collections.<ClusterView>emptyList();
        if (odom != null) {
            // No tip guess from vanished tags in TeleOp: a blocked or turned-away camera is not a tip. The camera's UP / DOWN reading
            // and D-pad down still change the belief.
            tracker.updateNoTipGuess(now, frame, views);
        }
        lastFrame = frame;
        lastViews = views;

        // 2. Driver inputs.
        double[] sticks = readSticks();
        applyFieldCentric(sticks, odom, driveHeadingRad(odom, estimator), now);
        mixTurn(sticks);                  // after the field-centric turn, so the wheels never get more than full power
        // A jam button (either gamepad) cancels auto-shoot, as if shoot was released, so the driver can clear a jam.
        boolean unjamRequested = ManualMechanisms.jamButtonHeld(gamepad1, gamepad2);
        // Not while the FLOWER assist drives or the shovel is still in a FLOWER: auto-score would pull the shovel in there. RT held
        // then stays blocked until it is let go: it starts on the next press once the robot is clear.
        boolean shootButton = GamepadButtons.pressed(gamepad1, Controls.SHOOT_BUTTON);
        shootBlocked = blockedUntilRelease(shootButton, shootBlocked, flowerBusy());
        boolean shootHeld = shootButton && !unjamRequested && !shootBlocked;

        // 3. Decide. Without Pedro there is no pose, so no auto-shoot and out stays null.
        AutoShootController.Outputs out = null;
        double[] correction = estimator.correction();
        if (drive != null) {
            // The camera moved the field pose under a route being driven: plan the route again from the new pose.
            if (fieldKnown && shootTargets.routeShifted(correction)) {
                controller.replan();
            }
            AutoShootController.Inputs in = new AutoShootController.Inputs();
            in.nowSec = now;                             // s since PLAY
            in.shootHeld = shootHeld;
            in.pose = pose;                              // field pose when known, else odometry
            in.speedInS = drive.speedInPerSec();         // in/s
            in.omegaRadS = drive.omegaRadPerSec();       // rad/s
            in.poseTrusted = fieldKnown;
            in.flywheelTps = launcher.velocity();        // ticks/s
            flywheelTpsNow = in.flywheelTps;
            in.frame = frame;
            in.views = views;
            in.stickMagnitude = sticks[3];               // 0..1; lets the controller see the driver taking over
            in.odomHeadingRad = odom.heading;            // rad, plain odometry: the camera delay fix (the field heading can jump)
            in.motionKnown = motionKnown;                // false: the gate does not trust the speeds (opens only at speed)
            out = controller.update(in);
        }

        // Any auto-shoot state except IDLE (FEED and FAULT last until the shoot button is released).
        boolean automatic = out != null && out.state != AutoShootController.State.IDLE;

        // Park assist (hold the park button). Shoot, jam buttons and a running auto-shoot take priority and stop it.
        ParkAssist.Outputs park = null;
        if (drive != null) {
            // Freeze the camera correction while the park button is held: when the camera sees HIVE tags, each jump re-planned the
            // park (or moved its target), so the robot wandered near where it was. Odometry alone is smooth for the drive.
            // Not while the shovel may be in a FLOWER; held then = blocked until let go (a new press once clear).
            boolean parkButton = GamepadButtons.pressed(gamepad1, Controls.PARK_BUTTON);
            parkBlocked = blockedUntilRelease(parkButton, parkBlocked, flowerBusy());
            boolean parkHeld = parkButton && !parkBlocked;
            if (fieldKnown && parkHeld) {
                if (parkT == null) {
                    parkT = estimator.correction();
                }
            } else {
                parkT = null;
            }
            ParkAssist.Inputs pin = new ParkAssist.Inputs();
            pin.nowSec = now;
            pin.parkHeld = parkHeld;
            pin.otherFeatureActive = ParkAssist.otherFeatureActive(
                    GamepadButtons.pressed(gamepad1, Controls.SHOOT_BUTTON), unjamRequested, automatic || flowerAssist.driving());
            pin.pose = parkT != null ? OdomTargets.toField(odom, parkT) : pose;
            pin.speedInS = drive.speedInPerSec();
            // Park assist drives a field route, so it needs the field pose (it refuses until the camera or a start pose gives one).
            pin.poseTrusted = fieldKnown;
            pin.stickMagnitude = sticks[3];
            park = parkAssist.update(pin);
            lastPark = park;
        }
        boolean parkDriving = park != null && (park.state == ParkAssist.State.PLAN || park.state == ParkAssist.State.DRIVING
                || park.state == ParkAssist.State.PARKED);

        // FLOWER assist (hold the FLOWER button next to a FLOWER): the shovel collect. Shoot, jam buttons, auto-shoot and park take
        // priority. Without Pedro there is no pose: the button just puts the shovel out by hand with the intake on.
        boolean flowerHeld = GamepadButtons.pressed(gamepad1, Controls.FLOWER_BUTTON);
        FlowerAssist.Outputs flower = null;
        if (drive != null) {
            FlowerAssist.Inputs fin = new FlowerAssist.Inputs();
            fin.nowSec = now;
            fin.held = flowerHeld;
            fin.otherFeatureActive = FlowerAssist.otherFeatureActive(
                    GamepadButtons.pressed(gamepad1, Controls.SHOOT_BUTTON), unjamRequested, automatic, parkDriving);
            // Freeze the camera correction while the button is held (line-up, drive in, collect, back out): when the camera sees HIVE
            // tags, each update moved the target, so the robot rocked. Odometry alone is smooth for the short collect. Kept frozen
            // while the shovel waits to stow, so the "clear of the FLOWER" check does not jump either.
            Pose2 flowerPose = pose;
            if (fieldKnown && (fin.held || flowerAssist.waitingToStow())) {
                if (flowerT == null) {
                    flowerT = estimator.correction();
                    // In the match log: the frozen correction and how fresh the camera was (to check a FLOWER line-up later).
                    RobotLog.ii("FlowerAssist", String.format(Locale.US,
                            "press: T=(%.2f in, %.2f in, %.2f deg) camera %.1f s ago, %d tags, pose %s",
                            flowerT[0], flowerT[1], Math.toDegrees(flowerT[2]), estimator.secondsSinceCamera(now),
                            estimator.lastTagCount(), pose));
                }
                flowerPose = OdomTargets.toField(odom, flowerT);
            } else {
                flowerT = null;
            }
            fin.pose = flowerPose;
            fin.speedInS = drive.speedInPerSec();
            // The FLOWERS are field places: it needs the field pose (it refuses until the camera or a start pose gives one).
            fin.poseTrusted = fieldKnown;
            fin.stickMagnitude = sticks[3];
            flower = flowerAssist.update(fin);
            lastFlower = flower;
        }
        boolean flowerDriving = flower != null && flowerAssist.driving();
        updateAutoShovelHold(odom, flowerHeld);
        // The shovel: out only for the FLOWER collect (or by hand, or left out by AUTO); auto-score and park force it STOWED.
        boolean shovelOut = (flower != null ? flower.shovelOut : flowerHeld) || autoShovelHold;
        boolean shovelIntake = flower != null ? flower.intakeOn : flowerHeld;
        if (automatic || parkDriving) {
            shovelOut = false;
            shovelIntake = false;
            if (flower != null) {
                flowerAssist.forceStowed();       // so it does not swing back out by itself when they end
            }
        }
        // lifted a little while the collect jogs it at the FLOWER's back wall
        shovel.setExtended(shovelOut, shovelOut && flower != null && flower.shovelLift);

        // Pre-spin: with RT up and nothing else using the flywheel, spin it to the shot-table speed while the camera sees the UP cell
        // close enough. The hand controls below keep that speed with the gate closed and the feeder off (0 = the flywheel brakes).
        boolean preSpinBusy = PreSpin.flywheelInUse(GamepadButtons.pressed(gamepad1, Controls.SHOOT_BUTTON),
                ManualMechanisms.held(gamepad1, gamepad2, Controls.HAND_SHOOT_BUTTON), unjamRequested,
                parkAssist.state() != ParkAssist.State.IDLE, flowerAssist.driving(), automatic);   // LT still held after a collect: pre-spin may run
        double preSpinTps = preSpin.update(now, preSpinBusy || out == null, out == null ? Double.NaN : controller.upCellRangeSeenLately(now));
        mechanisms.setIdleSpeed(preSpinTps);

        // 4. Act.
        // Park and FLOWER assist drive while they work; after a refusal the driver has the sticks.
        if (automatic) {
            intake.stopIntake();                    // no intake while shooting: max 4 held
            launcher.reverseFlywheel(false);        // a backward unjam just let go: the flywheel never stays backward
            launcher.setTargetVelocity(out.flywheelTargetTps);   // ticks/s
            launcher.setGateOpen(out.gateOpen);                  // opens early only while the robot stands still, closes when shooting ends
            launcher.setFeederOn(out.feederOn);                  // controller decides when to feed (after the gate is fully open)
            // Do the controller's drive command: follow a route, hold a pose, camera steering, or (FAULT) the sticks.
            drive.apply(toOdometry(out, shootTargets, fieldKnown, fieldPose), sticks[0], sticks[1], sticks[2]);
            unjamIndexerNow = false;
            unjamShooterNow = false;
            mechanisms.clearStatus();                // manual buttons are off: clear old status
        } else {
            if (prevState != AutoShootController.State.IDLE && preSpinTps <= 0.0) {
                launcher.stop();                    // shoot button just released (a pre-spin keeps the wheel; the gate and feeder stop below)
            }
            if (drive != null) {
                // Parking and the FLOWER assist use the same drive code as shooting; the mechanisms stay manual.
                AutoShootController.Outputs cmd = parkDriving ? toOdometry(park.toDriveCommand(), parkTargets, fieldKnown, fieldPose, parkT)
                        : flowerDriving ? toOdometry(flower.toDriveCommand(), flowerTargets, fieldKnown, fieldPose, flowerT) : out;
                drive.apply(cmd, sticks[0], sticks[1], sticks[2]);
            } else {
                // Legacy drive takes raw stick values (signs: see MecanumDrive.drive). Robot-centric only; slow mode still works.
                double slow = GamepadButtons.pressed(gamepad1, Controls.SLOW_MODE_BUTTON) ? BioBuzzConstants.Driving.SLOW_MODE_SCALE : 1.0;
                legacyDrive.driveRobotCentricFromSticks(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, slow);
            }
            // Hand shoot gate: the robot's motion (in/s, deg/s; NaN without working odometry) and whether the sticks or an assist drive it.
            boolean driveCommanded = parkDriving || flowerDriving || sticks[0] != 0.0 || sticks[1] != 0.0 || sticks[2] != 0.0;
            // The FLOWER collect runs the intake like the intake button (jam and reverse buttons still win).
            manualControls(motionKnown ? drive.speedInPerSec() : Double.NaN,
                    motionKnown ? Math.toDegrees(Math.abs(drive.omegaRadPerSec())) : Double.NaN, driveCommanded, shovelIntake);
        }
        if (out != null) {
            trackHiveFill(out);               // before prevState changes: it catches the end of an RT press
            prevState = out.state;
            holdSpotMovable = !tagResetKeepsHold(out);
            giveFeedback(out.cue);
            autoShootStatus(out);
        }
        if (park != null) {
            giveFeedback(park.cue);
        }
        if (flower != null) {
            giveFeedback(flower.cue);
        }
        // End game park cue: no new road while an assist drives (the road search is slow); the last road is still timed from here.
        boolean assistBusy = automatic || parkDriving || flowerDriving;
        parkCueLine = parkCue.update(now, fieldPose, cueAssist, assistBusy);
        if (parkCue.rumbleNow() && !parkDriving) {
            gamepad1.rumble(Controls.RUMBLE_ARRIVED_MS);     // once: leave for PARK now (not while park assist already drives)
        }

        // The action log: every state change of the assists and the drive (only changes are written).
        ActionLog.change("auto-score", out == null ? "off" : String.valueOf(out.state));
        if (out != null) {
            ActionLog.changeWords("auto-score says", out.message);
            // the code name behind the words (the Driver Hub shows only the words)
            ActionLog.change("auto-score code",
                    out.fault != AutoShootController.Fault.NONE ? controller.faultText() : String.valueOf(out.refusal));
        }
        ActionLog.change("park assist", park == null ? "off" : String.valueOf(park.state));
        // each FLOWER assist stage with the gap to the plate (in), as AUTO logs its collect stages
        ActionLog.change("FLOWER assist", (flower == null ? (flowerHeld ? "LT by hand (no pose)" : "off") : String.valueOf(flowerAssist.state())),
                flower != null && !Double.isNaN(flower.gapIn) ? String.format(java.util.Locale.ROOT, " (gap %.1f in)", flower.gapIn) : "");
        ActionLog.change("drive by", automatic ? "auto-score" : parkDriving ? "park assist" : flowerDriving ? "FLOWER assist" : "sticks");
        ActionLog.change("drive mode", fieldCentric ? "field-centric" : "robot-centric");
        ActionLog.change("pre-spin", preSpin.active() ? "on" : "off");
        ActionLog.change("HIVE fill", hiveFill.toString());

        // 5. Report.
        LightPattern.TeleOpState ls = new LightPattern.TeleOpState();
        ls.nowSec = now;
        ls.fieldKnown = fieldKnown;
        ls.shoot = out != null ? out.state : null;
        ls.flower = flower != null ? flowerAssist.state() : null;
        ls.park = park != null ? park.state : null;
        light.show(LightPattern.teleOp(ls), now);
        telemetry.addData("Light", light.status());
        report(out, now);
    }

    /**
     * The drive command in the odometry frame. A command made from the FIELD pose has its route or hold turned into odometry
     * (the same converted route is kept while it is unchanged); one made from odometry (field pose unknown) is used as it is.
     * New field targets are drawn on the dashboard.
     */
    private AutoShootController.Outputs toOdometry(AutoShootController.Outputs cmd, OdomTargets targets, boolean fieldKnown,
                                                   Pose2 fieldPose) {
        return toOdometry(cmd, targets, fieldKnown, fieldPose, null);
    }

    /** As above with a frozen correction {@code frozenT} (null = the estimator's correction now). */
    private AutoShootController.Outputs toOdometry(AutoShootController.Outputs cmd, OdomTargets targets, boolean fieldKnown,
                                                   Pose2 fieldPose, double[] frozenT) {
        if (!fieldKnown) {
            return cmd;
        }
        AutoShootController.Outputs odomCmd = targets.convert(cmd, frozenT != null ? frozenT : estimator.correction());
        if (targets.changed() && cmd.holdPose != null) {
            if (cmd.driveMode == AutoShootController.DriveMode.FOLLOW) {
                DashboardHooks.route(fieldPose, cmd.waypoints);
            }
            DashboardHooks.target(cmd.holdPose);
        }
        return odomCmd;
    }

    /**
     * Reads the sticks into {forward, strafe, turn, push}: each -1..1 (forward +, strafe + = left, turn + = counter-clockwise).
     * Push is the left stick's size, 0..1. Applies deadband and scale; {@link #mixTurn} shares the power out afterwards.
     */
    private double[] readSticks() {
        double lx = -gamepad1.left_stick_x;       // stick right = negative strafe (+ is LEFT)
        double ly = -gamepad1.left_stick_y;       // SDK stick up is negative; forward is +
        double rx = -gamepad1.right_stick_x;      // stick right = clockwise = negative turn
        double mag = Math.hypot(lx, ly);
        double db = BioBuzzConstants.Driving.BIOBUZZROBOT_STICK_DEADBAND;
        // Deadband: tiny stick values count as zero; the rest is stretched back to 0..1 so there is no jump.
        double scale = deadbandScale(mag, db);
        // Left bumper held = slow mode (left hand: stick + bumper), so the right hand can take POLLEN in at the same time.
        double slow = GamepadButtons.pressed(gamepad1, Controls.SLOW_MODE_BUTTON) ? BioBuzzConstants.Driving.SLOW_MODE_SCALE : 1.0;
        double fwd = ly * scale * sign(BioBuzzConstants.Driving.BIOBUZZROBOT_FORWARD_REVERSED)
                * BioBuzzConstants.Driving.BIOBUZZROBOT_DRIVE_SCALE * slow;
        double str = lx * scale * sign(BioBuzzConstants.Driving.BIOBUZZROBOT_STRAFE_REVERSED)
                * BioBuzzConstants.Driving.BIOBUZZROBOT_DRIVE_SCALE * slow;
        double turn = Math.abs(rx) < db ? 0.0
                : rx * sign(BioBuzzConstants.Driving.BIOBUZZROBOT_TURN_REVERSED) * BioBuzzConstants.Driving.BIOBUZZROBOT_TURN_SCALE * slow;
        return new double[]{fwd, str, turn, Math.min(1.0, mag)};
    }

    /**
     * The stick's size {@code mag} (0..1) times this = its size after the dead zone {@code db} (0..1): 0 inside it, then stretched
     * back to 0..1. A centered stick gives 0 (never 0/0), even with no dead zone.
     */
    static double deadbandScale(double mag, double db) {
        return mag <= db || mag < 1e-9 ? 0.0 : (mag - db) / (1.0 - db) / mag;
    }

    /** Shares the power between drive and turn ({@link #driveFirst}) in place. Call after the field-centric turn of the sticks. */
    static void mixTurn(double[] sticks, double minTurn) {
        double[] mixed = driveFirst(sticks[0], sticks[1], sticks[2], minTurn);
        sticks[0] = mixed[0];
        sticks[1] = mixed[1];
        sticks[2] = mixed[2];
    }

    private static void mixTurn(double[] sticks) {
        mixTurn(sticks, BioBuzzConstants.Driving.BIOBUZZROBOT_TURN_WHILE_DRIVING);
    }

    /**
     * Turns the stick push (sticks[0] forward, sticks[1] strafe + = left) into the robot frame for field-centric drive, in place.
     * {@code headingFromUpRad} = the robot's heading measured from "stick up" (rad).
     */
    static void rotateToField(double[] sticks, double headingFromUpRad) {
        // stick right = -strafe because strafe + is LEFT
        FieldCentric.Push push = FieldCentric.toRobotFrame(-sticks[1], sticks[0], headingFromUpRad);
        sticks[0] = push.forward;
        sticks[1] = -push.right;
    }

    /**
     * A button that must not start its feature while {@code busy} (the shovel may be in a FLOWER): true = blocked. Held while busy =
     * blocked until it is let go, so it never starts by itself when busy ends; a new press then works.
     */
    static boolean blockedUntilRelease(boolean held, boolean wasBlocked, boolean busy) {
        return held && (wasBlocked || busy);
    }

    /**
     * True if a tag reset now keeps auto-score where it is: it is not holding a planned field spot ({@code out} = last loop's output).
     * A planned spot moves with the reset (the robot would drive up to 4 in while standing to shoot); a "stay here" hold does not.
     */
    static boolean tagResetKeepsHold(AutoShootController.Outputs out) {
        return out == null || out.driveMode != AutoShootController.DriveMode.HOLD || out.holdInPlace;
    }

    /**
     * How far (in) the robot drives back from where AUTO left the shovel in a FLOWER before it counts as clear without a field pose:
     * CLEAR_BEFORE_STOW_IN plus how far the deepest collect puts the front past the plate edge (0 in today), so enough from anywhere.
     */
    static double autoShovelBackOutIn() {
        return BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN
                + Math.max(0.0, BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN - BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN);
    }

    /**
     * Forward, strafe, turn (each -1..1) that fit the wheels (|f| + |s| + |t| at most 1): the drive keeps its power and the turn gets
     * what is left, but at least {@code minTurn} (0-1) of its stick. Asking for less than full power changes nothing. minTurn 1 =
     * the old even split (the wheels scale everything down alike).
     */
    static double[] driveFirst(double f, double s, double t, double minTurn) {
        double drive = Math.abs(f) + Math.abs(s);
        double sum = drive + Math.abs(t);
        if (sum <= 1.0 || minTurn >= 1.0) {
            return new double[]{f, s, t};
        }
        double turn = Math.min(Math.abs(t), Math.max(minTurn * Math.abs(t), 1.0 - drive));   // what the drive leaves, at least the kept share
        double d = drive > 1e-9 ? Math.min(1.0, (1.0 - turn) / drive) : 0.0;
        return new double[]{f * d, s * d, Math.copySign(turn, t)};
    }

    /**
     * The heading for field-centric drive (rad): the drive heading set by AUTO or the View hold, else the odometry heading (it
     * starts facing away from the driver). The camera never changes it, so an auto-shoot cannot turn the driver's "up".
     */
    static double driveHeadingRad(Pose2 odom, FieldPoseEstimator est) {
        if (odom == null) {
            return Double.NaN;
        }
        return est.driveHeadingKnown() ? est.driveHeading() : odom.heading;
    }

    /**
     * The "Sticks" line. {@code legacy} = the backup drive (no odometry): always robot-centric, so the field-centric and
     * heading hints would be wrong there. {@code assistDriving} = an assist drives the robot: a hard stick push is robot-centric
     * then; after a take-over the sticks are field-centric again (if on), so the line says FIELD.
     */
    static String sticksLine(boolean legacy, boolean fieldCentric, boolean assistDriving, boolean headingKnown,
                             Button modeButton, Button headingButton, Button slowButton) {
        return sticksLine(legacy, fieldCentric, assistDriving, headingKnown, false, modeButton, headingButton, slowButton);
    }

    /** As above; {@code pinpointLost} = the Pinpoint is not READY, so field-centric fell back to robot-centric. */
    static String sticksLine(boolean legacy, boolean fieldCentric, boolean assistDriving, boolean headingKnown, boolean pinpointLost,
                             Button modeButton, Button headingButton, Button slowButton) {
        if (legacy) {
            return "robot-centric, LEGACY (" + slowButton.label() + " slow)";
        }
        if (fieldCentric && assistDriving) {
            return "robot-centric (assist)";
        }
        if (fieldCentric && pinpointLost) {
            return "robot-centric: Pinpoint NOT READY (field-centric is back when it is)";
        }
        if (fieldCentric) {
            return "FIELD (" + modeButton.label() + " robot)" + (headingKnown ? "" : "  hold " + headingButton.label() + " to set heading");
        }
        return "robot (" + modeButton.label() + " field)";
    }

    /**
     * True = skip the hub IMU read this loop: auto-aim aligns or feeds ({@code prev}) and the heading follows the Pinpoint anyway.
     * {@code imuNeeded} = the heading may follow the IMU (HUB_IMU, or the gyros disagreed): then it is read every loop.
     */
    static boolean skipImuRead(AutoShootController.State prev, boolean imuNeeded) {
        return (prev == AutoShootController.State.ALIGN || prev == AutoShootController.State.FEED) && !imuNeeded;
    }

    /** -1 for a reversed stick, otherwise +1. */
    private static double sign(boolean reversed) {
        return reversed ? -1.0 : 1.0;
    }

    /** True if the Pinpoint reports READY (status from Pedro's read this loop, no extra I2C read). */
    private boolean pinpointReady() {
        if (pinpoint == null) {
            return false;
        }
        try {
            return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        } catch (RuntimeException e) {
            return false;
        }
    }

    /**
     * Manual shoot, intake and jam controls ({@link ManualMechanisms}); used only when not auto-shooting. The robot's speed (in/s),
     * turn rate (deg/s) and drive command decide when the hand shoot gate may open.
     */
    private void manualControls(double speedInPerSec, double turnDegPerSec, boolean driveCommanded, boolean shovelIntake) {
        mechanisms.update(gamepad1, gamepad2, BioBuzzConstants.Shooter.MANUAL_TARGET_TPS, speedInPerSec, turnDegPerSec, driveCommanded,
                shovelIntake, Controls.HAND_SHOOT_BUTTON);
        unjamIndexerNow = mechanisms.unjammingIndexer();
        unjamShooterNow = mechanisms.unjammingShooter();
    }

    /** True while the FLOWER assist drives or its shovel may still be in a FLOWER (also the shovel put out by hand, or left by AUTO). */
    private boolean flowerBusy() {
        return flowerBusy(flowerAssist);
    }

    /** As above for {@code fa} (null = no FLOWER assist: never busy). */
    static boolean flowerBusy(FlowerAssist fa) {
        return fa != null && (fa.driving() || fa.waitingToStow() || fa.state() == FlowerAssist.State.HAND || fa.handOutNow());
    }

    /**
     * The shovel AUTO left in a FLOWER: it stays out (FlowerAssist's wait to stow) until the robot is clear. FlowerAssist ends it
     * from the field pose; here odometry ends it after the robot drove autoShovelBackOutIn() (in). Without Pedro: LT takes it over
     * (out while held, stowed on release). Clears the PoseStore note once done, so a restarted TeleOp does not hold it out again.
     */
    private void updateAutoShovelHold(Pose2 odom, boolean flowerHeld) {
        if (!autoShovelHold) {
            return;
        }
        if (drive == null) {
            autoShovelHold = !flowerHeld;
            if (!autoShovelHold) {
                flowerAssist.clearOfFlower();     // without Pedro no pose ever ends the wait to stow
            }
        } else {
            autoHoldOdom = backOutStart(autoHoldOdom, autoHoldLastOdom, odom, AUTO_HOLD_JUMP_IN);
            if (odom != null) {
                autoHoldLastOdom = odom;
            }
            if (odom != null && flowerAssist.state() == FlowerAssist.State.IDLE
                    && odom.distanceTo(autoHoldOdom) >= autoShovelBackOutIn()) {
                flowerAssist.clearOfFlower();
            }
            autoShovelHold = flowerAssist.waitingToStow();
        }
        if (!autoShovelHold) {
            PoseStore.clearShovelOut();
            ActionLog.log("shovel from AUTO: clear of the FLOWER");
        }
    }

    /**
     * Where the back-out from AUTO's FLOWER is measured from (odometry, in): the first pose, and again after a jump of more than
     * {@code jumpIn} (in) in one loop. That is no drive: the first read after PLAY can still be AUTO's old pose (see RouteExecutor).
     */
    static Pose2 backOutStart(Pose2 start, Pose2 last, Pose2 odom, double jumpIn) {
        if (odom == null) {
            return start;
        }
        if (start == null || (last != null && odom.distanceTo(last) > jumpIn)) {
            return odom;
        }
        return start;
    }

    /**
     * True while an assist drives the robot (auto-score PLAN to FEED, park PLAN to PARKED, the FLOWER assist driving). After a
     * refusal or a take-over (FAULT, DONE, HAND) the driver has the sticks, field-centric if it is on.
     */
    private boolean assistDriving() {
        AutoShootController.State s = controller != null ? controller.state() : AutoShootController.State.IDLE;
        ParkAssist.State p = parkAssist != null ? parkAssist.state() : ParkAssist.State.IDLE;
        return s == AutoShootController.State.PLAN || s == AutoShootController.State.APPROACH || s == AutoShootController.State.ALIGN
                || s == AutoShootController.State.FEED
                || p == ParkAssist.State.PLAN || p == ParkAssist.State.DRIVING || p == ParkAssist.State.PARKED
                || (flowerAssist != null && flowerAssist.driving());
    }

    /** True while auto-aim / auto-shoot, park assist or the FLOWER assist is doing something (state not IDLE). */
    private boolean autoActive() {
        return (controller != null && controller.state() != AutoShootController.State.IDLE)
                || (parkAssist != null && parkAssist.state() != ParkAssist.State.IDLE)
                || (flowerAssist != null && flowerAssist.state() != FlowerAssist.State.IDLE);
    }

    /** "Away from the driver" in field radians: away from our alliance wall, where the drive team stands (RED frame; BLUE + half a turn). */
    private double awayFromDriverRad() {
        return Angles.normalize(Math.toRadians(BioBuzzConstants.Driving.FIELD_CENTRIC_FORWARD_DEG)
                + (alliance == Alliance.BLUE ? Math.PI : 0.0));
    }

    /**
     * Field-centric drive: Menu (Controls.DRIVE_MODE_BUTTON) switches it on or off (one buzz = field-centric, two blips = robot-centric). When on, the stick
     * push is turned by {@code headingRad} (the drive heading when known, else odometry) so "up" always means the same field
     * direction. Changes sticks[0] (forward) and sticks[1] (strafe, + = left) in place. Also handles the View hold.
     */
    private void applyFieldCentric(double[] sticks, Pose2 odom, double headingRad, double now) {
        boolean auto = autoActive();
        if (fieldPress.pressed(GamepadButtons.pressed(gamepad1, Controls.DRIVE_MODE_BUTTON))) {
            fieldCentric = !fieldCentric;
            if (fieldCentric) {
                gamepad1.rumble(Controls.RUMBLE_STARTED_MS);
            } else {
                gamepad1.rumbleBlips(Controls.RUMBLE_DONE_BLIPS);
            }
        }
        // Hold View with the robot's front facing away from you (away from your alliance wall): the robot then knows its field heading
        // (only when not auto-shooting).
        // Odometry is not touched: the estimator turns its correction about the robot. The camera never changes this drive heading.
        if (odom != null && !auto && GamepadButtons.pressed(gamepad1, Controls.HEADING_RESET_BUTTON)) {
            if (Double.isNaN(zeroHeldSinceSec)) {
                zeroHeldSinceSec = now;
            }
            if (!zeroLatched && now - zeroHeldSinceSec >= BioBuzzConstants.Driving.HEADING_RESET_HOLD_SEC) {
                estimator.setHeading(awayFromDriverRad(), odom);
                shadow.setHeading(awayFromDriverRad());
                zeroLatched = true;
                gamepad1.rumbleBlips(Controls.RUMBLE_DONE_BLIPS);
            }
        } else {
            zeroHeldSinceSec = Double.NaN;
            zeroLatched = false;
        }
        // A Pinpoint that is not READY can freeze its heading: field-centric would then push the wrong way, so robot-centric. Only after
        // PINPOINT_LOST_SEC (one bad read does not flip the sticks), with one long rumble; back after PINPOINT_LOST_SEC of READY.
        boolean lost = pinpointLost.update(odom != null && !pinpointReady(), now);
        if (lost && !pinpointLostNow && fieldCentric) {
            gamepad1.rumble(Controls.RUMBLE_FAULT_MS);
        }
        if (lost != pinpointLostNow) {
            ActionLog.log(lost ? "Pinpoint NOT READY: sticks robot-centric" : "Pinpoint READY again");
        }
        pinpointLostNow = lost;
        // While auto-aim, auto-shoot or auto-park is active the sticks stay robot-centric (only a driver takeover or a fault uses
        // them), so the field-centric heading can never skew the alignment. Field-centric returns when it ends.
        if (!fieldCentric || odom == null || assistDriving() || pinpointLostNow) {
            return;
        }
        // The direction "stick up" means, in field radians (BLUE is the RED field turned half a turn); the heading is measured from it.
        rotateToField(sticks, headingRad - awayFromDriverRad());
    }

    /**
     * While auto-score has the robot standing to shoot (ALIGN, still, Pinpoint READY, no FLOWER or park assist frozen), once per press: the
     * field position is reset to where the AprilTags put it (Auto.ODOMETRY_FIX_*, as in AUTO). Only the estimator's correction changes
     * (the Pinpoint is not written). Only while auto-score holds "stay here" (or the camera steers), so the robot does not move: a
     * planned hold spot would move with the reset. {@code now} = s since PLAY.
     */
    private void snapToTagsWhileShooting(Pose2 odom, VisionFrame frame, double now) {
        // ALIGN only: once it feeds, a moved field pose would make the feed hold look pushed and close the gate
        boolean standing = prevState == AutoShootController.State.ALIGN;
        if (!standing) {
            tagResetDone = false;
            curAtStill = null;
            if (tagReset != null) {
                tagReset.reset();
            }
            return;
        }
        if (tagResetDone || tagReset == null || odom == null || BioBuzzConstants.Auto.ODOMETRY_FIX_MAX_IN <= 0.0
                || !estimator.poseKnown() || flowerT != null || parkT != null || !pinpointReady() || holdSpotMovable) {
            return;               // not READY: a faulted Pinpoint reads 0 speed while moving; a planned hold spot would move
        }
        double speed = drive.speedInPerSec();
        double omega = drive.omegaRadPerSec();
        if (!(Math.abs(speed) <= BioBuzzConstants.Auto.ODOMETRY_FIX_STILL_IN_S)
                || !(Math.abs(omega) <= Math.toRadians(BioBuzzConstants.Auto.ODOMETRY_FIX_STILL_DEG_S))) {
            tagReset.reset();
            curAtStill = null;
            return;
        }
        Pose2 before = estimator.fieldPose();
        if (curAtStill == null) {
            curAtStill = curBeforeLoop;       // both filters' poses as the robot stops (before this stop's images)
            shadowAtStill = shadowBeforeLoop;
        }
        Pose2 camera = tagReset.add(frame, before);
        if (camera == null) {
            return;
        }
        tagResetDone = true;
        double moved = camera.distanceTo(before);
        boolean kinetic = AutoAimSettings.Positioning.POSE_FILTER == AutoAimSettings.Positioning.PoseFilter.KINETIC && shadow.started();
        String applied = moved > BioBuzzConstants.Auto.ODOMETRY_FIX_MAX_IN ? "skipped-too-far" : kinetic ? "skipped-kinetic" : "camera";
        shadow.note(String.format(java.util.Locale.ROOT, "RESET where=teleop filter=%s applied=%s moved=%.2f cam=%s cur=%s shadow=%s curAtStill=%s shadowAtStill=%s",
                AutoAimSettings.Positioning.POSE_FILTER, applied, moved, KineticShadow.fmt(camera), KineticShadow.fmt(before),
                KineticShadow.fmt(shadow.pose()), KineticShadow.fmt(curAtStill), KineticShadow.fmt(shadowAtStill)));
        if (moved > BioBuzzConstants.Auto.ODOMETRY_FIX_MAX_IN) {
            ActionLog.log(String.format(java.util.Locale.ROOT, "AprilTag reset skipped: %.1f in from the pose (too far)", moved));
            return;
        }
        if (kinetic) {
            return;           // the field pose follows Kinetic's filter, which already took these images
        }
        estimator.snapPosition(camera, odom, now);
        lastTagReset = String.format(java.util.Locale.ROOT, "AprilTag reset at %.0f s: moved %.1f in", nowSec(), moved);
        ActionLog.log(String.format(java.util.Locale.ROOT, "AprilTag reset while shooting: moved %.1f in (x %+.1f, y %+.1f)", moved,
                camera.x - before.x, camera.y - before.y));
    }

    /**
     * Kinetic's pose filter next to the estimator: same odometry, gyro and camera; its PoseCmp lines go to the hub log. With
     * POSE_FILTER = KINETIC the field pose follows it (the estimator keeps the drive heading and the gyro check). Never throws.
     */
    private void updateShadow(double now, Pose2 odom, VisionFrame frame, Pose2 curBefore) {
        try {
            shadow.followGyro(estimator.gyroTurnTotal());
            shadow.update(now, odom, drive.speedInPerSec(), drive.omegaRadPerSec(), frame, curBefore);
            if (AutoAimSettings.Positioning.POSE_FILTER == AutoAimSettings.Positioning.PoseFilter.KINETIC && shadow.started()) {
                estimator.followPose(shadow.pose(), odom, now, shadow.acceptedAt(now));
            }
            for (String line : shadow.drainLines()) {
                ActionLog.poseCompare(line);
            }
            shadow.send();
        } catch (RuntimeException e) {
            ActionLog.log("Kinetic shadow failed: " + e);   // never stop the TeleOp for the comparison
        }
    }

    /**
     * Sends the field pose and the robot's speed to the laptop dashboard. Odometry measures the speed in its own frame, so it is
     * turned by the same angle as the pose (field heading minus odometry heading). Nothing in competition mode; never throws.
     * It is a tag fix only if the estimator really used a camera image just now ({@code now} = s since PLAY, its clock).
     */
    private void sendFieldPose(Pose2 fieldPose, Pose2 odom, double now) {
        try {
            if (Kinetic.isCompetitionMode()) {
                return;
            }
            double turn = fieldPose.heading - odom.heading;      // rad
            double cos = Math.cos(turn);
            double sin = Math.sin(turn);
            double vx = drive.vxInPerSec();                      // in/s, odometry frame
            double vy = drive.vyInPerSec();
            int tags = DashboardHooks.tagsUsed(estimator.lastTagCount(), estimator.secondsSinceCamera(now));
            DashboardHooks.pose(fieldPose, cos * vx - sin * vy, sin * vx + cos * vy, drive.omegaRadPerSec(), tags);
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /**
     * Laptop dashboard status line for auto-shoot: its state (info), or the fault that stopped it (warn, also one log line per new
     * fault). Built only when the state or fault changes. Nothing in competition mode; never throws.
     */
    private void autoShootStatus(AutoShootController.Outputs out) {
        if (out.state == shownState && out.fault == shownFault) {
            return;
        }
        boolean newFault = out.fault != shownFault && out.fault != AutoShootController.Fault.NONE;
        shownState = out.state;
        shownFault = out.fault;
        try {
            if (Kinetic.isCompetitionMode()) {
                return;
            }
            if (out.fault != AutoShootController.Fault.NONE) {
                DashboardHooks.status("warn", "Auto-shoot fault: " + out.fault.name());
                if (newFault) {
                    Kinetic.warn("autoshoot", "Fault: " + out.fault.name() + " (" + controller.faultText() + ")");
                }
            } else if (out.state == AutoShootController.State.IDLE) {
                DashboardHooks.status("ok", "Auto-shoot idle");
            } else {
                DashboardHooks.status("info", "Auto-shoot: " + out.state.name());
            }
        } catch (Throwable ignored) {
            // the dashboard is optional
        }
    }

    /** Turns the controller's cue into gamepad rumble (the driver may be watching the field). */
    private void giveFeedback(AutoShootController.Cue cue) {
        switch (cue) {
            case STARTED:
                gamepad1.rumble(Controls.RUMBLE_STARTED_MS);
                break;
            case ARRIVED:
                gamepad1.rumble(Controls.RUMBLE_ARRIVED_MS);
                break;
            case DONE:
                gamepad1.rumbleBlips(Controls.RUMBLE_DONE_BLIPS);
                break;
            case FAULT:
                // Full strength on both motors so a fault is hard to miss.
                gamepad1.rumble(1.0, 1.0, Controls.RUMBLE_FAULT_MS);
                break;
            default:
                break;
        }
    }

    /** Shows the key numbers on the Driver Station. README.md "Waiting and Stopped" explains each "Waiting:" and "Stopped:" line. */
    private void report(AutoShootController.Outputs out, double now) {
        reportPosition(now);
        telemetry.addData("Sticks", sticksLine(drive == null, fieldCentric, assistDriving(), estimator.driveHeadingKnown(), pinpointLostNow,
                Controls.DRIVE_MODE_BUTTON, Controls.HEADING_RESET_BUTTON, Controls.SLOW_MODE_BUTTON));
        if (unjamIndexerNow || unjamShooterNow) {
            telemetry.addLine("CLEARING A JAM");
        }
        if (mechanisms.reversingRoller()) {
            telemetry.addLine("REVERSING intake");
        }
        if (out == null) {
            telemetry.addLine("AUTO-SHOOT OFF: " + driveNote);
        } else {
            telemetry.addData("Shoot", out.message + (preSpin.active() ? "  PRE-SPIN" : ""));
            if (out.state != AutoShootController.State.IDLE) {
                // range (in), aim error (deg), flywheel now / target (ticks/s)
                telemetry.addData("  shot", String.format(Locale.US, "%d/%d  %.0f in  %.1f deg  %.0f/%.0f tps", out.shotsFired,
                        GameRules.POLLEN_CAPACITY, out.rangeIn, out.aimErrorDeg, flywheelTpsNow, out.flywheelTargetTps));
            }
        }
        if (lastPark != null && lastPark.state != ParkAssist.State.IDLE) {
            telemetry.addData("Park", lastPark.message);
        }
        if (!parkCueLine.isEmpty()) {
            telemetry.addLine(parkCueLine);          // end game: "PARK: leave in X s (drive Y s)"
        }
        if (autoShovelHold) {
            telemetry.addLine(SHOVEL_FROM_AUTO_LINE);
        }
        // also while the shovel waits to stow: it says why RT and D-pad down do nothing
        if (lastFlower != null && (lastFlower.state != FlowerAssist.State.IDLE || flowerBusy())) {
            telemetry.addData("FLOWER", lastFlower.message);
        }
        if (!shovel.present()) {
            telemetry.addLine("NO SHOVEL SERVO");
        }
        // e.g. "AUDIENCE ~1 more to tip (ours)": our POLLEN only, so it is the most still needed
        telemetry.addData("HIVE up", tracker.upSide() + (tracker.confirmed() ? "" : " ?") + " " + hiveFill.text());
    }

    /**
     * Keeps the HIVE fill line up to date: a tip the camera saw empties the new UP cell; the POLLEN of an RT press count when it ends
     * (ours only, not the partner's or the hand shots). A belief that was never checked and changes was only a guess: fill unknown.
     */
    private void trackHiveFill(AutoShootController.Outputs out) {
        boolean tipSeen = tracker.changeCount() != hiveChanges;
        if (tipSeen) {
            hiveChanges = tracker.changeCount();
            if (hiveWasConfirmed) {
                hiveFill.flipped(tracker.upSide());
            } else {
                hiveFill = HiveFill.unknown(tracker.upSide());
            }
        }
        hiveWasConfirmed = tracker.confirmed();
        int[] press = pressShots(tipSeen, out.state, prevState, out.shotsFired, pressShots, pressShotsBeforeTip);
        if (out.state != AutoShootController.State.IDLE) {
            pressShots = press[0];
            pressShotsBeforeTip = press[1];
            pressTarget = out.targetSide;
        } else if (prevState != AutoShootController.State.IDLE) {
            hiveFill.fired(pressTarget, pressShots - pressShotsBeforeTip);        // the press just ended
            pressShots = 0;
            pressShotsBeforeTip = 0;
            pressTarget = null;
        }
    }

    /**
     * One RT press's shot count: {shots so far, shots before the last tip seen}. A tip seen mid-press ({@code tipSeen}) means every shot
     * up to now went into the old cell, so only later ones count for the new UP cell. {@code shotsFired} = the controller's count for
     * the whole press; {@code shots} and {@code beforeTip} = last loop's numbers. A new press starts from 0.
     */
    static int[] pressShots(boolean tipSeen, AutoShootController.State state, AutoShootController.State prev, int shotsFired,
                            int shots, int beforeTip) {
        if (state == AutoShootController.State.IDLE) {
            return new int[]{shots, beforeTip};
        }
        if (prev == AutoShootController.State.IDLE) {
            beforeTip = 0;                          // a new press
        }
        if (tipSeen) {
            beforeTip = shotsFired;                 // fired at the old cell (this loop's shot too: aimed before the tip was seen)
        }
        return new int[]{shotsFired, beforeTip};
    }

    /** The position lines: known or not and why, what set it, the last camera fix, the gyros and the start choice. */
    private void reportPosition(double now) {
        if (drive == null) {
            telemetry.addData("Position", "no odometry");
            return;
        }
        String where;
        if (estimator.poseKnown()) {
            Pose2 p = estimator.fieldPose();
            // x, y (in), heading (deg); "?" = start pose not yet checked by the camera
            where = String.format(Locale.US, "%.0f, %.0f, %.0f deg", p.x, p.y, p.headingDegrees())
                    + (estimator.cameraConfirmed() ? "" : " ?");
        } else {
            where = "UNKNOWN: show a HIVE tag";
        }
        telemetry.addData("Position", where + "  |  " + lastTagReset);
        if (estimator.gyrosDisagree()) {
            telemetry.addLine("GYROS DISAGREE: check the Pinpoint cable");
        }
    }

    /** Plain words for what last set the field pose. */
    private static String sourceText(FieldPoseEstimator.Source source) {
        switch (source) {
            case CAMERA:
                return "the camera (HIVE tags)";
            case START_POSE:
                return "the start pose chosen at INIT";
            case DRIVER_HEADING:
                return "your View hold (heading only)";
            case NONE:
            default:
                return "nothing yet";
        }
    }

    /** STOP: switches the mechanisms off, stops the camera and the drive. */
    @Override
    public void stop() {
        ActionLog.log("STOP");
        // null if init() failed, so check first.
        if (shovel != null && !autoShovelHold) {
            shovel.stow();                // never left out, unless AUTO's shovel may still be in the FLOWER (PoseStore keeps that note)
        }
        if (mechanisms != null) {
            mechanisms.stop();            // flywheel brakes; feeder and roller off
        } else {
            if (intake != null) {
                intake.stopIntake();
            }
            if (launcher != null) {
                launcher.stop();
            }
        }
        if (legacyDrive != null) {
            legacyDrive.drive(0.0, 0.0, 0.0);   // fallback drive: wheels off
        }
        if (vision != null) {
            vision.stop();
        }
        if (drive != null) {
            // The end pose is NOT saved here: a run of this OpMode that starts from the pose the last one ended at would be
            // wrong whenever someone picks the robot up and puts it back on the start place. Only the Auto Route Picker saves.
            drive.stop();
        }
    }
}
