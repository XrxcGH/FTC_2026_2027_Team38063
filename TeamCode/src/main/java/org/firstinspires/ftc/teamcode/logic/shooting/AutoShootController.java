package org.firstinspires.ftc.teamcode.logic.shooting;

import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.driving.PathPlanner;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterAnalyzer;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Hold-a-button "drive to the scoring pose and shoot" state machine (pure Java). Each loop: {@link Inputs} in, {@link Outputs} out.
 * Steps: IDLE, PLAN, APPROACH, ALIGN, FEED, DONE; release = IDLE; problem = FAULT. Units: s, in, in/s, radians (Deg = deg), tps = ticks/s.
 */
public final class AutoShootController {

    /**
     * Step of the sequence. IDLE = manual control; DONE = volley (one burst of shots) over; FAULT = gave up ({@link Fault}).
     * DONE and FAULT last until the button is released. A tip (the HIVE tips, the other cell is UP) goes back to PLAN.
     */
    public enum State { IDLE, PLAN, APPROACH, ALIGN, FEED, DONE, FAULT }

    /**
     * Why the sequence gave up (shown on the Driver Station); FAULT = manual drive until the button is released.
     * SPINUP_TIMEOUT: the shot gate never opened in time (see the last refusal; often the flywheel).
     * HIVE_NOT_VISIBLE: UP cell tags never seen. FEED_TIMEOUT: no shot counted.
     */
    public enum Fault {
        NONE(""),
        NO_POSE("position unknown"),
        NO_FEASIBLE_POSE("no safe spot, open floor"),
        APPROACH_TIMEOUT("drive took too long"),
        APPROACH_STALLED("robot blocked"),
        ALIGN_TIMEOUT("could not aim in time"),
        SPINUP_TIMEOUT("shot never ready"),
        DRIVER_OVERRIDE("you pushed the left stick"),
        HIVE_NOT_VISIBLE("camera sees no tags"),
        FEED_TIMEOUT("no shot counted");

        /** Plain words for the Driver Hub line (28 characters at most). The name above goes to the hub log. */
        public final String words;

        Fault(String words) {
            this.words = words;
        }
    }

    /**
     * First reason the shot gate is closed, most basic first; the feeder runs only when this is NONE.
     * TAGS_LOST: UP tags gone too long, may be tipping (G417). OUT_OF_RANGE: outside the shot table. VOLLEY_COMPLETE: shot limit (G407).
     * GATE_OPENING: everything is ready, the gate arm is still swinging open (shown only; the feeder waits for it).
     */
    public enum Refusal {
        NONE(""),
        POSE_UNTRUSTED("position unknown"),
        HIVE_UNCONFIRMED("UP cell not confirmed"),
        TAGS_LOST("HIVE tags lost"),
        OUT_OF_RANGE("too far or too close"),
        ROBOT_MOVING("robot still moving"),
        HEADING_ERROR("not aimed yet"),
        FLYWHEEL_NOT_AT_SPEED("flywheel speeding up"),
        VOLLEY_COMPLETE("shot limit reached"),
        GATE_OPENING("gate opening");

        /** Plain words for the Driver Hub line (28 characters at most). The name above goes to the hub log. */
        public final String words;

        Refusal(String words) {
            this.words = words;
        }
    }

    /**
     * One-shot driver notification (gamepad rumble), sent in one {@link Outputs} and then cleared. ARRIVED = at the scoring pose (ALIGN);
     * DONE = volley finished; FAULT = gave up. STARTED never reaches the driver: PLAN moves on in the same loop and replaces it.
     */
    public enum Cue { NONE, STARTED, ARRIVED, DONE, FAULT }

    /**
     * Who drives this loop: MANUAL = the driver's sticks; FOLLOW = along {@link Outputs#waypoints} to {@link Outputs#holdPose},
     * turning gradually to its heading; HOLD = stay at {@link Outputs#holdPose}, correcting continuously;
     * ROBOT = the camera steers: robot-centric power {@link Outputs#cmdForward}, {@link Outputs#cmdStrafe}, {@link Outputs#cmdTurn}.
     */
    public enum DriveMode { MANUAL, FOLLOW, HOLD, ROBOT }

    /**
     * Every number the sequence uses; {@link #fromConstants()} fills them. Fields are public so a test can change one.
     * Units: inches, degrees, seconds, in/s ("InS"), deg/s ("DegS"), ticks/s ("tps").
     */
    public static final class Config {
        /** Camera-first final alignment: the Limelight steers (aim, move, turn) while it sees the UP cell; else the Pinpoint holds. */
        public boolean cameraServo;
        /** The camera steers only while its newest frame is no older than this (s). */
        public double servoMaxFrameAgeSec;
        /** Dead zones of range error allowed when the ALIGN timer runs out. */
        private static final double TIMEOUT_RANGE_DEADBANDS = 3.0;
        /** The servo's gains and dead zones. */
        public CameraServo.Config servo;
        /** True = no field map and no start pose: the camera finds the cell, the Pinpoint carries the aim point through gaps. */
        public boolean cameraOnly;
        /**
         * TeleOp "fused" mode (default false). Field pose trusted: the planner picks the spot on the scoring arc (route around the HIVE if
         * needed) and the camera steers whenever it sees the UP cell. Field pose not trusted: works like camera-only.
         */
        public boolean fused;
        /** The Pinpoint may carry the aim point this long (s) after the last camera frame. */
        public double gapMaxSec;
        /** The range to stand at (in) in camera-only mode, from ball exit to aim point. */
        public double wantedRangeIn;
        /** False = the camera only TURNS the robot (aim); the position stays where the route put it. Autonomous uses false. */
        public boolean servoMove = true;
        /** AUTO: shoot from this route pose (already checked), not a spot the planner picks. Null = the planner picks (TeleOp). */
        public Pose2 standPose;
        /** With a planned pose (not camera-only): the camera may turn / move the robot at most this far from it (deg, in). */
        public double servoLeashTurnDeg, servoLeashMoveIn;
        /** On an ALIGN time-out the shot is still allowed if the range is this close to the wanted range (in): three dead zones. */
        public double servoRangeToleranceOnTimeoutIn() {
            return servo == null ? 0.0 : TIMEOUT_RANGE_DEADBANDS * servo.rangeDeadbandIn;
        }
        // APPROACH hand-over: ALIGN starts when within handoffIn (in), handoffDeg (deg) and handoffSpeed (in/s) of the scoring pose.
        // Time allowed to arrive = distance / approachTimeoutSpeed (in/s) + approachTimeoutExtra (s).
        public double handoffIn, handoffDeg, handoffSpeed, approachTimeoutSpeed, approachTimeoutExtra;
        // Stall: after stallGraceSec (s), slower than stallSpeed (in/s) for stallSec (s) while more than stallMinDist (in) from the pose.
        public double stallSpeed, stallSec, stallGraceSec, stallMinDist;
        // ALIGN "settled": position error < alignPosTol (in), heading error < alignHeadingTolDeg (deg), speed < alignSpeedTol (in/s),
        // turn rate < alignOmegaTolDegS (deg/s), all held for alignSettleSec (s).
        // After alignTimeoutSec (s): give up, or shoot on relaxed limits.
        public double alignPosTol, alignHeadingTolDeg, alignSpeedTol, alignOmegaTolDegS, alignSettleSec, alignTimeoutSec;
        // Pushed more than reapproachIn (in) or turned more than reapproachHeadingDeg (deg) off the hold pose: plan a new route.
        public double reapproachIn, reapproachHeadingDeg;
        // Master switch for the camera trims in ALIGN.
        public boolean visionTrim;
        // Camera trim: each update moves the hold heading by headingGain (0..1) of the aim error, at most headingStepDeg (deg) per step
        // and headingTrimMaxDeg (deg) in total. Range works the same (rangeGain, rangeStepIn, rangeTrimMaxIn, in inches).
        // trimPeriodSec (s) = time between trims.
        public double headingGain, headingStepDeg, headingTrimMaxDeg, rangeGain, rangeStepIn, rangeTrimMaxIn, trimPeriodSec;
        // Shot gate limits: speed < shotMaxSpeed (in/s), turn rate < shotMaxOmegaDegS (deg/s),
        // shooter within shotHeadingTolDeg (deg) of the aim point. shotRelaxedPosTol (in) = looser position limit after an ALIGN timeout.
        // spinupTimeoutSec (s) = how long FEED waits for the flywheel.
        public double shotMaxSpeed, shotMaxOmegaDegS, shotHeadingTolDeg, shotRelaxedPosTol, spinupTimeoutSec;
        // visionLossPauseSec (s): how long the UP cell's tags may be missing before the feeder pauses.
        // hiveUnseenFlipSec (s): how long to wait without ever seeing the tags before assuming the other cell is up.
        public double visionLossPauseSec, hiveUnseenFlipSec;
        // If true, never feed until the camera or driver has confirmed which cell is UP.
        public boolean requireHiveConfirmation;
        // How many times one press may flip to the other cell because the tags were never seen.
        public int maxUnseenFlips;
        // If true (AUTO first volley only: the start belief is known), a camera that works but sees no tags at all for
        // hiveUnseenFlipSec (s) is treated like "no camera": keep the start belief, do not flip, and shoot. Default false = TeleOp.
        public boolean trustStartBeliefIfBlind;
        // Driver override: translation stick (0..1) held beyond overrideStick for overrideSec (s) cancels the automatic drive.
        public double overrideStick, overrideSec;
        // Ball exit position from the rotation center, in: launchForwardIn (negative = behind it), launchLeftIn (positive = left).
        // idleTps = flywheel speed (tps) when not shooting.
        public double launchForwardIn, launchLeftIn, idleTps;
        // Shot limit for one press (rule G407: at most 4).
        public int maxShots;
        // TeleOp: true = FEED never ends by itself (no shot limit, no time limits); the flywheel and feeder run until the button is
        // let go. False (AUTO) = the volley ends at maxShots, an empty hopper or a time limit.
        public boolean feedUntilRelease;
        // Shot counting: TIMED (by feeder time), DIP (by flywheel speed dips) or HYBRID (dips plus timeouts).
        public BioBuzzConstants.Shooter.ShotCountMode countMode;
        // Feeder: CONTINUOUS (keeps running once started) or GATED_PER_BALL (only while the gate is open).
        public BioBuzzConstants.Shooter.FeedMode feedMode;
        // Feed times (s): per ball feedSecondsPerShot, whole volley volleyMaxSec, hopper empty after emptyAfterLastShotSec with no shot.
        public double feedSecondsPerShot, volleyMaxSec, emptyAfterLastShotSec;
        // Flywheel "at speed" window and dip detection (see FlywheelReady, ShotCounter): atBelow / atAbove = fractions of target speed,
        // atFloor = slack (tps), atRise / atFall = debounce (s), dipFrac = speed drop (fraction of target) that counts as a ball,
        // refractory = quiet time (s) after a ball.
        public double atBelow, atAbove, atFloor, atRise, atFall, dipFrac, refractory;
        // maxLoopDtSec (s): longest loop step added up (feeder-on timer only).
        // Trims start within trimEnterPosFactor x alignPosTol and trimEnterHeadingDeg (deg).
        public double maxLoopDtSec, trimEnterPosFactor, trimEnterHeadingDeg;

        /** A Config with the robot's real values ({@link BioBuzzConstants}, {@link AutoAimSettings}, {@link GameRules}). */
        public static Config fromConstants() {
            Config c = new Config();
            c.handoffIn = AutoAimSettings.AutoShoot.APPROACH_HANDOFF_IN;
            c.handoffDeg = AutoAimSettings.AutoShoot.APPROACH_HANDOFF_DEG;
            c.handoffSpeed = AutoAimSettings.AutoShoot.APPROACH_HANDOFF_SPEED_IN_S;
            c.approachTimeoutSpeed = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S;
            c.approachTimeoutExtra = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC;
            c.stallSpeed = AutoAimSettings.AutoShoot.APPROACH_STALL_SPEED_IN_S;
            c.stallSec = AutoAimSettings.AutoShoot.APPROACH_STALL_SEC;
            c.stallGraceSec = AutoAimSettings.AutoShoot.APPROACH_STALL_GRACE_SEC;
            c.stallMinDist = AutoAimSettings.AutoShoot.APPROACH_STALL_MIN_DIST_IN;
            c.alignPosTol = AutoAimSettings.AutoShoot.ALIGN_POS_TOL_IN;
            c.alignHeadingTolDeg = AutoAimSettings.AutoShoot.ALIGN_HEADING_TOL_DEG;
            c.alignSpeedTol = AutoAimSettings.AutoShoot.ALIGN_SPEED_TOL_IN_S;
            c.alignOmegaTolDegS = AutoAimSettings.AutoShoot.ALIGN_OMEGA_TOL_DEG_S;
            c.alignSettleSec = AutoAimSettings.AutoShoot.ALIGN_SETTLE_SEC;
            c.alignTimeoutSec = AutoAimSettings.AutoShoot.ALIGN_TIMEOUT_SEC;
            c.reapproachIn = AutoAimSettings.AutoShoot.REAPPROACH_IN;
            c.reapproachHeadingDeg = AutoAimSettings.AutoShoot.REAPPROACH_HEADING_DEG;
            c.visionTrim = AutoAimSettings.AutoShoot.VISION_TRIM_ENABLED;
            c.headingGain = AutoAimSettings.AutoShoot.VISION_HEADING_GAIN;
            c.headingStepDeg = AutoAimSettings.AutoShoot.VISION_HEADING_STEP_DEG;
            c.headingTrimMaxDeg = AutoAimSettings.AutoShoot.VISION_HEADING_TRIM_MAX_DEG;
            c.rangeGain = AutoAimSettings.AutoShoot.VISION_RANGE_GAIN;
            c.rangeStepIn = AutoAimSettings.AutoShoot.VISION_RANGE_STEP_IN;
            c.rangeTrimMaxIn = AutoAimSettings.AutoShoot.VISION_RANGE_TRIM_MAX_IN;
            c.trimPeriodSec = AutoAimSettings.AutoShoot.VISION_TRIM_PERIOD_SEC;
            c.shotMaxSpeed = AutoAimSettings.AutoShoot.SHOT_MAX_SPEED_IN_S;
            c.shotMaxOmegaDegS = AutoAimSettings.AutoShoot.SHOT_MAX_OMEGA_DEG_S;
            c.shotHeadingTolDeg = AutoAimSettings.AutoShoot.SHOT_HEADING_TOL_DEG;
            c.shotRelaxedPosTol = AutoAimSettings.AutoShoot.SHOT_RELAXED_POS_TOL_IN;
            c.spinupTimeoutSec = AutoAimSettings.AutoShoot.SPINUP_TIMEOUT_SEC;
            c.visionLossPauseSec = AutoAimSettings.AutoShoot.VISION_LOSS_PAUSE_SEC;
            c.hiveUnseenFlipSec = AutoAimSettings.AutoShoot.HIVE_UNSEEN_FLIP_SEC;
            c.requireHiveConfirmation = AutoAimSettings.AutoShoot.REQUIRE_HIVE_CONFIRMATION;
            c.maxUnseenFlips = AutoAimSettings.AutoShoot.MAX_UNSEEN_FLIPS;
            c.overrideStick = AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_STICK;
            c.overrideSec = AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_SEC;
            c.launchForwardIn = BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;
            c.launchLeftIn = BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN;
            c.idleTps = BioBuzzConstants.Shooter.FLYWHEEL_IDLE_TPS;
            c.maxShots = GameRules.POLLEN_CAPACITY;
            c.countMode = BioBuzzConstants.Shooter.SHOT_COUNT_MODE;
            c.feedMode = BioBuzzConstants.Shooter.FEED_MODE;
            c.feedSecondsPerShot = BioBuzzConstants.Shooter.FEED_SECONDS_PER_SHOT;
            c.volleyMaxSec = BioBuzzConstants.Shooter.VOLLEY_MAX_SEC;
            c.emptyAfterLastShotSec = BioBuzzConstants.Shooter.EMPTY_AFTER_LAST_SHOT_SEC;
            c.atBelow = BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC;
            c.atAbove = BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC;
            c.atFloor = BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS;
            c.atRise = BioBuzzConstants.Shooter.AT_SPEED_RISE_SEC;
            c.atFall = BioBuzzConstants.Shooter.AT_SPEED_FALL_SEC;
            c.dipFrac = BioBuzzConstants.Shooter.SHOT_DIP_FRAC;
            c.refractory = BioBuzzConstants.Shooter.SHOT_REFRACTORY_SEC;
            c.maxLoopDtSec = AutoAimSettings.AutoShoot.MAX_LOOP_DT_SEC;
            c.trimEnterPosFactor = AutoAimSettings.AutoShoot.VISION_TRIM_ENTER_POS_FACTOR;
            c.trimEnterHeadingDeg = AutoAimSettings.AutoShoot.VISION_TRIM_ENTER_HEADING_DEG;
            c.cameraServo = BioBuzzConstants.CameraServo.ENABLED;
            c.servoMaxFrameAgeSec = BioBuzzConstants.CameraServo.MAX_FRAME_AGE_SEC;
            c.servo = CameraServo.Config.fromConstants();
            c.cameraOnly = BioBuzzConstants.CameraServo.ENABLED && BioBuzzConstants.CameraServo.CAMERA_ONLY;
            c.gapMaxSec = BioBuzzConstants.CameraServo.GAP_MAX_SEC;
            c.wantedRangeIn = AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN;
            c.servoLeashTurnDeg = BioBuzzConstants.CameraServo.LEASH_TURN_DEG;
            c.servoLeashMoveIn = BioBuzzConstants.CameraServo.LEASH_MOVE_IN;
            return c;
        }
    }

    /** Everything measured this loop; build a fresh one every loop. Units: s, in, in/s, rad/s, ticks/s. */
    public static final class Inputs {
        /** The logic clock in seconds; only differences between loops matter. */
        public double nowSec;
        /** True while the shoot button is held down. */
        public boolean shootHeld;
        /**
         * The robot's pose from odometry (field frame, see {@link Pose2}); null if there is no odometry.
         * Fused mode: the field pose while {@link #poseTrusted}, else the plain odometry pose.
         */
        public Pose2 pose;
        /** Translation speed, in/s. */
        public double speedInS;
        /** Turn rate, rad/s (absolute value is used). */
        public double omegaRadS;
        /** True once odometry has a trustworthy starting pose (fused mode: while the field pose is known). */
        public boolean poseTrusted;
        /** Measured flywheel speed, ticks/s. */
        public double flywheelTps;
        /** This loop's camera snapshot; the default means no camera. */
        public VisionFrame frame = VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, 0.0);
        /** {@link ClusterAnalyzer} output for this frame (own alliance only). */
        public List<ClusterView> views = Collections.emptyList();
        /** Driver translation stick magnitude, 0 to 1. */
        public double stickMagnitude;
        /**
         * Plain odometry heading (rad, counter-clockwise +) for the camera delay fix; NaN = use {@link #pose}'s heading.
         * Fused TeleOp sets it: the field pose heading can jump when the camera corrects it.
         */
        public double odomHeadingRad = Double.NaN;
        /**
         * True while {@link #speedInS} and {@link #omegaRadS} come from working odometry (Pinpoint READY). False: the gate arm does not
         * trust them and opens only once the flywheel is at speed (the old rule).
         */
        public boolean motionKnown = true;
    }

    /** Everything to command. Defaults are safe: manual drive, flywheel idle, feeder off. */
    public static final class Outputs {
        /** Who drives this loop (see {@link DriveMode}). */
        public DriveMode driveMode = DriveMode.MANUAL;
        /** FOLLOW: points to drive through (x, y in inches); the last is {@link #holdPose}'s position. */
        public List<double[]> waypoints = Collections.emptyList();
        /** FOLLOW: inches of route that keep the starting heading before turning (0 = turn at once); see {@link HeadingProfile}. */
        public double turnHoldIn;
        /** FOLLOW: finish turning to {@link #holdPose}'s heading this many inches before the route ends. */
        public double turnSettleIn;
        /** FOLLOW: the destination. HOLD: the pose to hold. Unused in other modes. */
        public Pose2 holdPose;
        /** HOLD: true = "stay here" (where the camera aligned the robot, or where it stands): a correction change never moves this spot. */
        public boolean holdInPlace;
        /** ROBOT: robot-centric power (0-1, Pedro signs): forward +, strafe + = left, turn + = counter-clockwise. */
        public double cmdForward, cmdStrafe, cmdTurn;
        /** Flywheel speed to command, ticks/s. */
        public double flywheelTargetTps;
        /** True to run the feeder; only ever true in FEED, and only once the gate is fully open. */
        public boolean feederOn;
        /**
         * True to open the gate arm: in ALIGN or FEED once the robot stood still for {@code Gate.STILL_SEC} (no speed reading: in FEED
         * once at speed); false (closed) in every other state.
         */
        public boolean gateOpen;
        /** One-time driver notification this loop (or NONE). */
        public Cue cue = Cue.NONE;
        // For telemetry.
        /** The state after this loop's update. */
        public State state = State.IDLE;
        /** The fault that stopped the sequence (NONE if none). */
        public Fault fault = Fault.NONE;
        /** In FEED, the first closed gate condition (NONE = gate open). */
        public Refusal refusal = Refusal.NONE;
        /** True if the measured flywheel speed is inside the "at speed" window of the target (in FEED: the debounced gate answer). */
        public boolean flywheelAtSpeed;
        /** Shots fired since the button was pressed (kept across a re-plan). */
        public int shotsFired;
        /** The cell side being aimed at (null before the first PLAN). */
        public Side targetSide;
        /** Range from the ball exit to the aim point, inches (NaN until a cell is chosen). */
        public double rangeIn = Double.NaN;
        /** Turn still needed to point the shooter at the aim point, degrees, counter-clockwise positive (NaN: none). */
        public double aimErrorDeg = Double.NaN;
        /** Short status line for the Driver Station. */
        public String message = "";
    }

    // Who we shoot for and the helpers we use (fixed for the life of the controller).
    private final Alliance alliance;
    private final FieldModel field;
    private final ScoringPlanner planner;
    private final ShotTable table;
    private final HiveTracker tracker;
    private final Config cfg;
    private final FlywheelReady ready;
    private final ShotCounter counter;

    // Current state, fault (if any) and button-edge bookkeeping.
    private State state = State.IDLE;
    private Fault fault = Fault.NONE;
    // The cue waiting for delivery: enter() sets it, finish() hands it to the driver and clears it.
    // If a state is entered and left within one loop, only the last cue survives.
    private Cue pendingCue = Cue.NONE;
    // feedUntilRelease: the DONE buzz for maxShots counted shots was already given this press.
    // True when the last volley ended because the hopper ran empty (the feeder ran on with no new shot), whatever the count says.
    private boolean endedEmpty = false;
    private boolean fullCueGiven = false;
    private final ButtonPress shootPress = new ButtonPress();
    // The gate arm between feeder and flywheel: opens early in ALIGN or FEED while the robot stands still, closes when shooting ends.
    // AUTO hands in the route runner's gate (shareGate), so a gate opened in the wait before the volley stays open.
    private BallGate gate = new BallGate();
    /** False until the button has been seen released once, so holding it through INIT cannot auto-start a volley. */
    private boolean releasedSeen = false;
    // Time of the previous update() call (NaN before the first).
    private double lastNow = Double.NaN;
    // Seconds since the previous update(), clamped to 0..maxLoopDtSec; only the feeder-on timer adds it up.
    private double dt;
    // Time the current state was entered.
    private double stateSince;

    // The current target: side, cell and the planner's answer.
    private Side targetSide;
    private CellSpec cell;
    private ScoringPlanner.Solution solution;
    // True while the plan is the route's own pose (AUTO), not a spot the planner picked.
    private boolean onRoutePose;
    /** No ball counted yet: the empty rule waits this much longer (s) for the first ball to reach the flywheel. */
    private static final double FIRST_BALL_EXTRA_SEC = 0.5;
    // The first servo step has no previous loop to measure: assume one typical loop (seconds).
    private static final double FIRST_SERVO_STEP_SEC = 0.02;
    // AUTO turn-only: after the ALIGN time-out, this many more seconds (s) to get the camera aim inside the shot tolerance.
    private static final double TURN_ONLY_TIMEOUT_GRACE_SEC = 1.0;
    // AUTO turn-only: pushed more than this many ALIGN position tolerances off the route pose = the pose hold takes over.
    private static final double TURN_ONLY_DROP_FACTOR = 2.5;
    // Odometry heading history for the camera delay fix: samples kept, and the window (s) the turn rate is measured over.
    private static final int HEADING_HISTORY_SIZE = 64;
    private static final double TURN_RATE_WINDOW_SEC = 0.06;
    private final double[] historySec = new double[HEADING_HISTORY_SIZE];
    private final double[] historyHeading = new double[HEADING_HISTORY_SIZE];   // rad, unwrapped (no jump at +-180 deg)
    private int historyCount;
    private int historyNext;
    private double lastWrappedHeading = Double.NaN;
    // AUTO turn-only ALIGN: true = the pose hold puts the robot back on the route pose (the camera waits); decided on the first loop.
    private boolean turnOnlyGateSet;
    private boolean turnOnlyPoseHold;
    // AUTO turn-only: true while the camera aim is inside the ALIGN heading tolerance (the turn is stopped).
    private boolean turnOnlyAimed;
    // True once the camera steered in this ALIGN; servoAimDeg = the aim error (deg) the servo turned on this loop (NaN: none).
    private boolean cameraSteered;
    private double servoAimDeg = Double.NaN;
    // Camera-first alignment: the servo, the time of its last step, and the pose to hold when the camera is lost (Pinpoint fills the gap).
    private CameraServo servo;
    private double lastServoSec = Double.NaN;
    private Pose2 alignHold;
    private Pose2 feedHold;
    // True once the camera pulled the robot past the leash from the planned pose: it is ignored for the rest of this alignment.
    private boolean servoLeashed;
    // Camera-only mode: the aim point in the Pinpoint's own frame (x, y in), valid once the camera saw the cell; the pose of this loop.
    private boolean latchValid;
    private double latchX;
    private double latchY;
    private double latchSeenSec;
    private Pose2 lastPose;
    // Fused mode: whether the pose was trusted when the current plan was made (a change = the pose is in another frame now), and the
    // cell, time (s) and range (in, from the ball exit) of the camera's last fresh look at the UP cell (the camera can skip a loop
    // between images).
    private boolean plannedTrusted;
    private CellSpec seenCell;
    private double seenCellSec = Double.NEGATIVE_INFINITY;
    private double seenCellRangeIn = Double.NaN;
    // Camera trims on the planned hold pose: heading (radians, counter-clockwise positive) and range (inches, positive = toward the HIVE).
    private double headingTrimRad;
    private double rangeTrimIn;
    // Time of the last trim (at most one per trimPeriodSec).
    private double lastTrimSec = Double.NEGATIVE_INFINITY;
    // Seconds allowed for this approach. A NaN timer means that condition is not true now.
    private double approachTimeout;
    private double stallSince = Double.NaN;
    private double settledSince = Double.NaN;

    // Bookkeeping for the current FEED segment (a press has several if the HIVE tips): shotsBase = shots before this segment,
    // feedStart = when FEED began, feederOnSec = feeder run time, feedLatched = CONTINUOUS mode: the gate has opened,
    // frozenTps / frozenRange = flywheel speed and range locked in when FEED began.
    private int shotsBase;
    private double feedStart;
    private double feederOnSec;
    // Feeder run time (s) when the last shot was counted, and that count: "hopper empty" counts feeder time, not clock time.
    private double feederOnAtLastShot;
    private int dipsAtLastShot;
    private boolean feedLatched;
    private double frozenTps;
    private double frozenRange;
    // The camera's range when FEED began (NaN = none), for the route log; gateRun = the gate has run in this FEED; lastAtSpeed = its answer.
    private double cameraRangeAtFeed = Double.NaN;
    // The odometry range (in) where the robot stood when the camera range was taken (NaN = none), for the route log.
    private double odometryRangeAtFeed = Double.NaN;
    private boolean gateRun;
    private boolean lastAtSpeed;

    // Tag visibility: unseenFlips = flips to the other cell because the tags never showed, unseenSince = since when we stood without
    // seeing them, lastUpClusterSeen = when the UP cell's tags were last seen, everSawCluster = seen at all this press,
    // overrideSince = since the driver pushed the stick hard.
    private int unseenFlips;
    private double unseenSince = Double.NaN;
    private double lastUpClusterSeen = Double.NEGATIVE_INFINITY;
    private boolean everSawCluster;
    private double overrideSince = Double.NaN;
    // everSawAnyView = the camera showed any of our tag clusters this press; blindTrusted = the wait ended blind and the start belief is
    // trusted (trustStartBeliefIfBlind); lastRefusal = last reason the shot gate was shut in this FEED (for the SPINUP_TIMEOUT text).
    private boolean everSawAnyView;
    private boolean blindTrusted;
    private Refusal lastRefusal = Refusal.NONE;

    // Shots fired since the button was pressed (all FEED segments).
    private int pressShots;

    /** Builds a controller. {@code tracker} is owned and updated by the TeleOp; {@code cfg} is normally {@link Config#fromConstants()}. */
    public AutoShootController(Alliance alliance, FieldModel field, ScoringPlanner planner, ShotTable table,
                               HiveTracker tracker, Config cfg) {
        this.alliance = alliance;
        this.field = field;
        this.planner = planner;
        this.table = table;
        this.tracker = tracker;
        this.cfg = cfg;
        this.ready = new FlywheelReady(cfg.atBelow, cfg.atAbove, cfg.atFloor, cfg.atRise, cfg.atFall);
        // arms anywhere in the at-speed window, so an "at speed" flywheel can always feed a ball it counts
        this.counter = new ShotCounter(cfg.dipFrac, cfg.atFloor, cfg.refractory, cfg.atBelow);
    }

    /**
     * AUTO: use the route runner's gate from now on (it may already be open: the robot waited still for the tip with the flywheel
     * spinning). Call it after the first update (the button-up loop) and before the press. The same rules apply to it.
     */
    public void shareGate(BallGate shared) {
        gate = shared;
    }

    /** TeleOp FEED: aim off (HEADING_ERROR) since when (s); NaN = aimed. */
    private double aimLostSince = Double.NaN;
    /** TeleOp FEED: aim off this long (s) goes back to ALIGN to aim again. */
    private static final double REAIM_SEC = 0.3;
    /** TeleOp: this ALIGN is a re-aim from FEED (gate kept open, no ARRIVED cue, no ALIGN time-out fault). */
    private boolean reaiming;

    /** True while it holds a "camera lost, stay here" pose in odometry terms (an odometry reset now would move the robot). */
    public boolean holdingInPlace() {
        return alignHold != null;
    }

    /** The current state (not IDLE = the sequence is running). */
    public State state() {
        return state;
    }

    /** The reason for the last FAULT, or NONE; cleared when the button is released. */
    public Fault fault() {
        return fault;
    }

    /** Shots fired since the button was pressed. */
    public int shotsFired() {
        return pressShots;
    }

    /**
     * True if the last volley ended because the hopper ran empty: the feeder ran {@code emptyAfterLastShotSec} (s) with no new shot,
     * or long enough for one more ball than counted. The shot count can miss a ball (no ball sensor), so the robot then holds none.
     */
    public boolean endedEmpty() {
        return endedEmpty;
    }

    /** Last reason the shot gate was shut in this FEED (NONE if it never was). */
    public Refusal lastRefusal() {
        return lastRefusal;
    }

    /** The range (in) frozen when FEED began. */
    public double shotRangeAtFeed() {
        return frozenRange;
    }

    /** The camera's range (in) when FEED began (or the first FEED loop with one); NaN if it had none. */
    public double cameraRangeAtFeed() {
        return cameraRangeAtFeed;
    }

    /** The odometry range (in) where the robot stood when cameraRangeAtFeed was taken; NaN if none. */
    public double odometryRangeAtFeed() {
        return odometryRangeAtFeed;
    }

    /** True once the shot gate has been checked in this FEED (false on the loop FEED starts). */
    public boolean gateChecked() {
        return gateRun;
    }

    /** The aim error (deg, counter-clockwise +) the camera servo turned on this loop; NaN if it did not steer. For tests. */
    double servoAimErrorDeg() {
        return servoAimDeg;
    }

    /** The planner's latest answer for this press (null before the first PLAN or after a release). */
    public ScoringPlanner.Solution solution() {
        return solution;
    }

    /**
     * The field pose moved under the route being driven (a camera correction): plan again from where the robot is, on the next
     * {@link #update}. Only a route (APPROACH) is planned again; holds and the camera steering need nothing. BioBuzzRobot calls it.
     */
    public void replan() {
        if (state == State.APPROACH) {
            enter(State.PLAN, lastNow);
        }
    }

    /**
     * Runs one loop of the state machine; call it every loop, even while the button is not held (it must see the release).
     * The TeleOp updates the {@link HiveTracker} BEFORE each call.
     */
    public Outputs update(Inputs in) {
        // Time since the last loop, clamped so one long hiccup cannot make the feeder timer jump (0 on the first call).
        dt = Double.isNaN(lastNow) ? 0.0 : clamp(in.nowSec - lastNow, 0.0, cfg.maxLoopDtSec);
        lastNow = in.nowSec;
        recordHeading(in);
        servoAimDeg = Double.NaN;
        Pose2 prevPose = lastPose;
        lastPose = in.pose;
        if (cfg.fused) {
            rememberCellSighting(in);
        }

        // Rising edge = the loop where the button goes from up to down (a fresh press).
        boolean rising = shootPress.pressed(in.shootHeld);

        Outputs out = new Outputs();
        out.flywheelTargetTps = cfg.idleTps;

        // Button released: stop everything this loop (safe default outputs) and go back to IDLE.
        if (!in.shootHeld) {
            releasedSeen = true;
            if (state != State.IDLE) {
                enter(State.IDLE, in.nowSec);
                fault = Fault.NONE;
                resetPress();
            }
            return finish(out, in);
        }

        // Start only on a fresh press after a release, so holding the button through INIT or after a volley starts nothing.
        if (state == State.IDLE) {
            if (rising && releasedSeen) {
                releasedSeen = false;
                begin(in);
            } else {
                return finish(out, in);
            }
        }

        // Safety checks for every active state.
        if (state != State.DONE && state != State.FAULT) {
            // Without a trusted pose the robot is blind, so do not drive or shoot (fused mode then works like camera-only).
            if ((!in.poseTrusted && !cfg.cameraOnly && !cfg.fused) || in.pose == null) {
                fail(Fault.NO_POSE, in, out);
                return finish(out, in);
            }
            // Driver override: a hard stick push held for overrideSec (s) means "I want to drive"; a brief bump is ignored.
            if (in.stickMagnitude > cfg.overrideStick) {
                if (Double.isNaN(overrideSince)) {
                    overrideSince = in.nowSec;
                }
                if (in.nowSec - overrideSince >= cfg.overrideSec) {
                    fail(Fault.DRIVER_OVERRIDE, in, out);
                    return finish(out, in);
                }
            } else {
                overrideSince = Double.NaN;
            }
            trackCluster(in);
            // Fused mode: the field pose was just found (or lost), so the pose is in another frame now.
            if (cfg.fused && state != State.PLAN && in.poseTrusted != plannedTrusted) {
                if (in.poseTrusted && cameraOwnsAlign()) {
                    // The camera steers, or FEED holds where it aligned us: carry on, only move the held spots to the new frame.
                    reanchorToFieldFrame(in, prevPose);
                } else {
                    // Otherwise plan again from here.
                    out.feederOn = false;
                    ready.reset();
                    enter(State.PLAN, in.nowSec);
                }
            }
        }

        switch (state) {
            case PLAN:
                plan(in, out);
                break;
            case APPROACH:
                approach(in, out);
                break;
            case ALIGN:
                align(in, out);
                break;
            case FEED:
                feed(in, out);
                break;
            case DONE:
                // Finished: hold still here (not at the old target) and wait for the release.
                out.driveMode = DriveMode.HOLD;
                out.holdPose = in.pose;
                out.holdInPlace = true;
                break;
            case FAULT:
            default:
                // Safe defaults: manual drive, feeder off, flywheel idle.
                break;
        }
        return finish(out, in);
    }

    /** True while the camera owns the alignment: it has steered in this ALIGN, or FEED holds the pose it aligned us at. */
    private boolean cameraOwnsAlign() {
        return (state == State.ALIGN && !Double.isNaN(lastServoSec)) || (state == State.FEED && feedHold != null);
    }

    /**
     * Fused mode, the field pose was just found while the camera owns the alignment: keep the servo, timers and feeder as they are.
     * The held spots become this loop's pose (the robot is where the camera put it). The carried aim point keeps its place next to
     * the robot: from last loop's pose (odometry frame) to this loop's (field frame); off by one loop's move until the next image.
     */
    private void reanchorToFieldFrame(Inputs in, Pose2 prevPose) {
        plannedTrusted = in.poseTrusted;
        if (feedHold != null) {
            feedHold = in.pose;
        }
        if (alignHold != null) {
            alignHold = in.pose;
        }
        if (prevPose == null) {
            latchValid = false;
            return;
        }
        // The aim point in the robot frame (forward, left) of last loop's pose ...
        double dx = latchX - prevPose.x;
        double dy = latchY - prevPose.y;
        double ph = prevPose.heading;
        double af = dx * Math.cos(ph) + dy * Math.sin(ph);
        double al = -dx * Math.sin(ph) + dy * Math.cos(ph);
        // ... put back around this loop's pose.
        double h = in.pose.heading;
        latchX = in.pose.x + af * Math.cos(h) - al * Math.sin(h);
        latchY = in.pose.y + af * Math.sin(h) + al * Math.cos(h);
    }

    /** A fresh press was accepted: forget the previous press and plan. */
    private void begin(Inputs in) {
        resetPress();
        enter(State.PLAN, in.nowSec);
    }

    /** Clears everything that belongs to one press (shots, trims, flips, chosen cell and plan). */
    private void resetPress() {
        pressShots = 0;
        shotsBase = 0;
        unseenFlips = 0;
        unseenSince = Double.NaN;
        everSawCluster = false;
        everSawAnyView = false;
        blindTrusted = false;
        lastRefusal = Refusal.NONE;
        lastUpClusterSeen = Double.NEGATIVE_INFINITY;
        overrideSince = Double.NaN;
        headingTrimRad = 0.0;
        rangeTrimIn = 0.0;
        solution = null;
        cell = null;
        targetSide = null;
        feedLatched = false;
        fullCueGiven = false;
        ready.reset();
    }

    /** Switches state: records the time, clears the stall and settle timers and queues the matching driver cue. */
    private void enter(State next, double now) {
        enter(next, now, false);
    }

    /**
     * Switches state. {@code reaim} = TeleOp FEED to ALIGN only to aim again: the gate stays open (mid-volley), no ARRIVED cue, and the
     * ALIGN time-out does not fault (see {@link #reaimWaits()}).
     */
    private void enter(State next, double now, boolean reaim) {
        if ((state == State.FEED || reaiming) && next != State.FEED && !reaim) {
            gate.close();                 // the volley stops (pushed, re-plan): the next one opens the gate again
        }
        reaiming = reaim;
        state = next;
        stateSince = now;
        stallSince = Double.NaN;
        settledSince = Double.NaN;
        if (!reaim) {
            pendingCue = cueFor(next);
        }
        if (next != State.FEED) {
            feedHold = null;
        }
        if (next == State.ALIGN || next == State.PLAN || next == State.APPROACH) {
            alignHold = null;
            servoLeashed = false;
            turnOnlyGateSet = false;
            turnOnlyPoseHold = false;
            turnOnlyAimed = false;
            cameraSteered = false;
            lastServoSec = Double.NaN;
            if (servo != null) {
                servo.reset();
            }
        }
    }

    /** The driver cue for entering a state; only PLAN, ALIGN, DONE and FAULT have one. */
    private static Cue cueFor(State s) {
        switch (s) {
            case PLAN:
                return Cue.STARTED;
            case ALIGN:
                return Cue.ARRIVED;
            case DONE:
                return Cue.DONE;
            case FAULT:
                return Cue.FAULT;
            default:
                return Cue.NONE;
        }
    }

    /** PLAN: pick the UP cell, get the closest feasible pose, then go to APPROACH (or ALIGN if there already). Re-plans after a tip. */
    private void plan(Inputs in, Outputs out) {
        targetSide = tracker.upSide();
        cell = field.cell(alliance, targetSide);
        // keep the flywheel at shot speed on the planning loop too (a pre-spun wheel never drops to idle for a loop)
        out.flywheelTargetTps = table.velocityAt(bestRange(in));
        plannedTrusted = in.poseTrusted;
        if (cfg.cameraOnly || (cfg.fused && !in.poseTrusted)) {
            // No field map, no start pose: go straight to the camera-first ALIGN. The wanted range is a constant.
            startCameraAlign(in, out);
            return;
        }
        onRoutePose = cfg.standPose != null;
        solution = onRoutePose ? planner.standAt(in.pose, cell, cfg.standPose) : planner.solve(in.pose, cell);
        if (onRoutePose && !planner.inBand(solution.rangeIn)) {
            // The route's spot is too close to an end of the shot table: a small camera range error would refuse every shot.
            onRoutePose = false;
            solution = planner.solve(in.pose, cell);
        }
        if (!solution.ok()) {
            if (cfg.fused && cameraSawCellLately(in) && insideCone(in)) {
                // No safe route from here, but the camera sees the cell from inside the cone: let it steer, as in camera-only mode.
                startCameraAlign(in, out);
                return;
            }
            fail(Fault.NO_FEASIBLE_POSE, in, out);
            return;
        }
        // A new plan starts with no camera trims (they belonged to the old pose).
        headingTrimRad = 0.0;
        rangeTrimIn = 0.0;
        // Time allowed = route length / speed limit + a fixed allowance for starting and stopping.
        double dist = PathPlanner.length(in.pose.x, in.pose.y, solution.waypoints);
        approachTimeout = dist / cfg.approachTimeoutSpeed + cfg.approachTimeoutExtra;
        // Fused mode: the camera sees the UP cell from inside the cone, so it steers at once (no route), exactly as without a field pose.
        // Outside the cone the camera would only fix aim and range, not the angle: drive the route to the planned spot first.
        if (arrivedNear(in) || (cfg.fused && cameraSawCellLately(in) && insideCone(in))) {
            enter(State.ALIGN, in.nowSec);
            align(in, out);
        } else {
            enter(State.APPROACH, in.nowSec);
            approach(in, out);
        }
    }

    /**
     * True if the ball exit, with the robot turned in place to aim, is within the planner's cone (deg each side) of the target cell's
     * center line. The camera keeps that angle while it steers, so outside the cone it must not take over.
     */
    private boolean insideCone(Inputs in) {
        Pose2 aimed = new Pose2(in.pose.x, in.pose.y,
                ShotGeometry.aimHeading(in.pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY));
        double offDeg = Math.toDegrees(Math.abs(ShotGeometry.azimuthOffAxis(aimed, cfg.launchForwardIn, cfg.launchLeftIn, cell)));
        return offDeg <= planner.config().coneHalfAngleDeg;
    }

    /** Camera-only start of ALIGN: no plan and no trims; the camera must find the cell (the Pinpoint carries it through gaps). */
    private void startCameraAlign(Inputs in, Outputs out) {
        solution = null;
        headingTrimRad = 0.0;
        rangeTrimIn = 0.0;
        latchValid = false;
        enter(State.ALIGN, in.nowSec);
        align(in, out);
    }

    /** True when the camera-only rules apply: camera-only mode, or fused mode without a plan (no trusted field pose). */
    private boolean camOnly() {
        return cfg.cameraOnly || (cfg.fused && solution == null);
    }

    /** Fused mode, every loop (even IDLE): remembers when the camera last had a fresh view of the UP cell with a position. */
    private void rememberCellSighting(Inputs in) {
        if (!in.frame.usable() || in.frame.ageSec > cfg.servoMaxFrameAgeSec) {
            return;
        }
        CellSpec up = field.cell(alliance, tracker.upSide());
        for (ClusterView v : in.views) {
            if (v.cell == up && v.orientation == ClusterView.Orientation.UP && v.hasGeometry) {
                seenCell = up;
                seenCellSec = in.nowSec;
                seenCellRangeIn = v.rangeIn;
                return;
            }
        }
    }

    /**
     * Fused mode (the TeleOp pre-spin): the range (in, ball exit to aim point) of the camera's last fresh view of our UP cell with a
     * position, if it is at most servoMaxFrameAgeSec (s) old at {@code nowSec} and that cell is still the UP one; NaN otherwise.
     * Kept every loop, even IDLE (call it after {@link #update}). Unlike the steering check it needs no camera servo setting.
     */
    public double upCellRangeSeenLately(double nowSec) {
        if (seenCell == null || seenCell != field.cell(alliance, tracker.upSide()) || nowSec - seenCellSec > cfg.servoMaxFrameAgeSec) {
            return Double.NaN;
        }
        return seenCellRangeIn;
    }

    /** Fused mode: true if the camera may steer (aim and move) and saw the cell we aim at within servoMaxFrameAgeSec (s). */
    private boolean cameraSawCellLately(Inputs in) {
        return cfg.cameraServo && cfg.servoMove && cfg.servo != null && seenCell == cell
                && in.nowSec - seenCellSec <= cfg.servoMaxFrameAgeSec;
    }

    /**
     * True if the robot is close enough to the planned pose to start ALIGN (position, heading and speed within the hand-over limits)
     * and ALIGN's HOLD can turn it there without touching a wall (not checked for a route pose: the route did). MEASURED odometry error.
     */
    private boolean arrivedNear(Inputs in) {
        double dist = in.pose.distanceTo(solution.pose);
        // Angles.distance handles the wrap (179 and -179 degrees are 2 degrees apart).
        double headingErr = Math.toDegrees(Angles.distance(in.pose.heading, solution.pose.heading));
        return dist <= cfg.handoffIn && headingErr <= cfg.handoffDeg && in.speedInS <= cfg.handoffSpeed
                && (onRoutePose || planner.holdIsSafe(in.pose, solution.pose));
    }

    /** APPROACH: follow the planned route to the scoring pose; watch for arrival, a timeout or a stall. */
    private void approach(Inputs in, Outputs out) {
        if (retargetIfHiveChanged(in, out)) {
            return;
        }
        // Follow the route; the last waypoint is the position and the pose heading is the final heading.
        out.driveMode = DriveMode.FOLLOW;
        out.waypoints = solution.waypoints;
        // Give the drive the same turn window the planner wall-checked.
        out.turnHoldIn = solution.turnHoldIn;
        out.turnSettleIn = solution.turnSettleIn;
        out.holdPose = solution.pose;
        // Spin the flywheel up on the way, for the range from here (outside the table, velocityAt() clamps to the nearest row).
        out.flywheelTargetTps = table.velocityAt(odometryRange(in));

        double elapsed = in.nowSec - stateSince;
        double dist = in.pose.distanceTo(solution.pose);
        if (arrivedNear(in)) {
            enter(State.ALIGN, in.nowSec);
            align(in, out);
            return;
        }
        if (elapsed > approachTimeout) {
            fail(Fault.APPROACH_TIMEOUT, in, out);
            return;
        }
        // Stall: after the grace period, barely moving while far from the pose means the robot is blocked.
        if (elapsed > cfg.stallGraceSec && in.speedInS < cfg.stallSpeed && dist > cfg.stallMinDist) {
            if (Double.isNaN(stallSince)) {
                stallSince = in.nowSec;
            }
            if (in.nowSec - stallSince >= cfg.stallSec) {
                fail(Fault.APPROACH_STALLED, in, out);
            }
        } else {
            stallSince = Double.NaN;
        }
    }

    /** True if {@link #holdPose} is "stay here" (the camera aligned us, or there is no plan), not a planned spot. */
    private boolean holdIsInPlace() {
        return feedHold != null || alignHold != null || solution == null;
    }

    /** The pose ALIGN and FEED hold: the planned pose plus the camera trims. */
    private Pose2 holdPose() {
        if (feedHold != null) {
            return feedHold;        // the pose the camera aligned us at
        }
        if (alignHold != null) {
            return alignHold;       // camera lost: hold where the camera left us (Pinpoint fills the gap)
        }
        if (solution == null) {
            return lastPose;        // camera-only mode: no plan, hold where we are
        }
        Pose2 base = solution.pose;
        double h = Angles.normalize(base.heading + headingTrimRad);
        // The shooter fires out the back, so a positive range trim (toward the HIVE) moves the robot backward.
        double x = base.x - rangeTrimIn * Math.cos(base.heading);
        double y = base.y - rangeTrimIn * Math.sin(base.heading);
        return new Pose2(x, y, h);
    }

    /** ALIGN: hold the pose, let the camera trim it, and start feeding once the robot has stayed settled long enough. */
    private void align(Inputs in, Outputs out) {
        if (retargetIfHiveChanged(in, out)) {
            return;
        }
        // Camera first: while the camera sees the UP cell it steers (aim, move, turn); otherwise the Pinpoint carries on.
        ClusterView cam = servoView(in);
        if (cam != null && solution != null && !cfg.fused) {
            // A planned pose exists (autonomous): the camera may only correct it a little. Past the leash, ignore the camera for this
            // alignment and go back to the planned pose (a wrong camera must not walk the robot across the field). No leash in fused mode.
            double movedIn = in.pose.distanceTo(solution.pose);
            double turnedDeg = Math.toDegrees(Angles.distance(in.pose.heading, solution.pose.heading));
            if (movedIn > cfg.servoLeashMoveIn || turnedDeg > cfg.servoLeashTurnDeg) {
                servoLeashed = true;
                alignHold = null;
                lastServoSec = Double.NaN;
                cam = null;
            }
        }
        if (cam != null && solution != null && !cfg.servoMove && turnOnlyNeedsPoseHold(in)) {
            // Turn-only: the route's pose decides the position. Get onto the planned spot first (pose hold below), then the camera turns.
            cam = null;
        }
        if (cam != null) {
            // The camera's aim error is from when the image was taken: take off what the robot has turned since (the error NOW).
            double[] now = aimNow(in, cam, turnSinceFrame(in));
            updateLatch(in, now[0], now[1]);
            cameraAlign(in, out, now[0], now[1]);
            return;
        }
        if (camOnly()) {
            // The camera lost the cell: the Pinpoint carries the aim point for a few seconds, then auto-aim gives up.
            if (latchFresh(in)) {
                double[] a = latchAim(in);
                cameraAlign(in, out, a[0], a[1]);
            } else if (!latchValid && in.nowSec - stateSince <= cfg.gapMaxSec) {
                // Nothing seen yet: stand still for a moment and give the camera time to find the cell.
                out.driveMode = DriveMode.ROBOT;
                out.flywheelTargetTps = table.velocityAt(wantedRange());
            } else if (cfg.fused && in.poseTrusted) {
                plan(in, out);                      // fused: the field pose is known now, so plan from it
            } else {
                // Fused mode without a field pose: the position is unknown, not just the cell.
                fail(cfg.fused ? Fault.NO_POSE : Fault.HIVE_NOT_VISIBLE, in, out);
            }
            return;
        }
        if (cfg.fused && fusedWithoutCamera(in, out)) {
            return;
        }
        if (cfg.servoMove && !Double.isNaN(lastServoSec) && alignHold == null) {
            alignHold = in.pose;        // the camera was steering and is now blind: stay where we are
        }
        Pose2 hold = holdPose();
        out.driveMode = DriveMode.HOLD;
        out.holdPose = hold;
        out.holdInPlace = holdIsInPlace();
        // Use the camera's range if available, else the odometry range.
        out.flywheelTargetTps = table.velocityAt(bestRange(in));

        // Error from the hold pose: inches, degrees, degrees per second.
        double posErr = in.pose.distanceTo(hold);
        double headErr = Math.toDegrees(Angles.distance(in.pose.heading, hold.heading));
        double omegaDegS = Math.toDegrees(Math.abs(in.omegaRadS));

        // Pushed far away (e.g. by another robot) or turned a long way: plan a NEW route. The old one was never wall-checked from here,
        // and holding would spin the robot in place (a corner could swing through a wall).
        if (posErr > cfg.reapproachIn || headErr > cfg.reapproachHeadingDeg) {
            plan(in, out);
            return;
        }

        // Camera trims start only near the hold pose (within trimEnterPosFactor alignment tolerances and trimEnterHeadingDeg degrees).
        boolean nearHold = posErr <= cfg.trimEnterPosFactor * cfg.alignPosTol && headErr <= cfg.trimEnterHeadingDeg;
        // Not after the camera turned the robot in turn-only mode: the hold heading is already where the camera put it.
        if (cfg.visionTrim && nearHold && solution != null && !servoLeashed && !(cameraSteered && !cfg.servoMove)) {
            applyVisionTrim(in);
            hold = holdPose();
            out.holdPose = hold;
            out.holdInPlace = holdIsInPlace();
            posErr = in.pose.distanceTo(hold);
            headErr = Math.toDegrees(Angles.distance(in.pose.heading, hold.heading));
        }

        // Settled = position, heading, speed and turn rate all within tolerance, for alignSettleSec (s) in a row.
        boolean settled = posErr <= cfg.alignPosTol && headErr <= cfg.alignHeadingTolDeg
                && in.speedInS <= cfg.alignSpeedTol && omegaDegS <= cfg.alignOmegaTolDegS;
        boolean settledLongEnough = settledFor(settled, in.nowSec);
        boolean timedOut = in.nowSec - stateSince >= cfg.alignTimeoutSec;
        if (settledLongEnough) {
            startFeed(in);
        } else if (timedOut) {
            // Turn-only: the camera was turning us and lost a frame (or sent us back to the spot). Keep holding until the 1 s grace
            // ends; the next camera frame decides.
            boolean inTurnOnlyGrace = !cfg.servoMove && cameraSteered && !servoLeashed
                    && in.nowSec - stateSince < cfg.alignTimeoutSec + TURN_ONLY_TIMEOUT_GRACE_SEC;
            if (inTurnOnlyGrace) {
                return;
            }
            // Never settled perfectly (a mecanum drive rarely does): shoot anyway if close enough and aimed within tolerance, else give up.
            double aimErrDeg = aimErrorDeg(in);
            if (posErr <= cfg.shotRelaxedPosTol && aimErrDeg <= aimToleranceDeg(in)) {
                startFeed(in);
            } else if (!reaimWaits()) {
                fail(Fault.ALIGN_TIMEOUT, in, out);
            }
        }
    }

    /** Call once per ALIGN loop with this loop's "settled" answer; true once it has been settled for alignSettleSec (s) in a row. */
    private boolean settledFor(boolean settled, double now) {
        if (!settled) {
            settledSince = Double.NaN;
        } else if (Double.isNaN(settledSince)) {
            settledSince = now;
        }
        return !Double.isNaN(settledSince) && now - settledSince >= cfg.alignSettleSec;
    }

    /**
     * Fused mode with a plan, and the camera does not steer this loop. Returns true if it set this loop's outputs; false = hold the
     * planned pose (or alignHold) by the field pose. The camera saw the cell a moment ago but has not steered yet: wait for its next
     * image. It was steering: the Pinpoint carries the aim point for gapMaxSec (s), as in camera-only mode; after that (where camera-only
     * gives up) stay if aimed and at the range by the field pose, else plan again from here.
     */
    private boolean fusedWithoutCamera(Inputs in, Outputs out) {
        if (Double.isNaN(lastServoSec)) {
            if (!cameraSawCellLately(in)) {
                return false;                       // no camera: drive by the field pose
            }
            out.driveMode = DriveMode.ROBOT;        // stand still until the next camera image
            out.flywheelTargetTps = table.velocityAt(wantedRange());
            return true;
        }
        if (alignHold != null) {
            return false;                           // the camera was lost and we chose to stay here
        }
        if (latchFresh(in)) {
            double[] a = latchAim(in);              // a camera gap: the Pinpoint carries the aim point
            cameraAlign(in, out, a[0], a[1]);
            return true;
        }
        // The camera is lost. Aimed and at the range by the field pose: stay here. Otherwise plan again from here.
        double aimDeg = Math.toDegrees(Math.abs(ShotGeometry.aimError(in.pose, cfg.launchForwardIn, cfg.launchLeftIn,
                cell.originX, cell.originY)));
        double rangeErrIn = Math.abs(odometryRange(in) - wantedRange());
        if (aimDeg <= cfg.shotHeadingTolDeg && rangeErrIn <= cfg.servoRangeToleranceOnTimeoutIn()) {
            alignHold = in.pose;
            return false;
        }
        plan(in, out);
        return true;
    }

    /** The range to stand at: the planner's choice, or in camera-only mode the constant (kept inside the shot table). */
    private double wantedRange() {
        if (solution != null) {
            return solution.rangeIn;
        }
        double margin = BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
        return clamp(cfg.wantedRangeIn, table.minRange() + margin, table.maxRange() - margin);
    }

    /** Camera-only: remembers the aim point in the Pinpoint's own frame, so the Pinpoint can carry it while no tag is in view. */
    private void updateLatch(Inputs in, double aimErrorRad, double rangeIn) {
        // The camera gives the vector from the ball exit to the aim point (the aim point is at bearing PI + aim error).
        double vf = -rangeIn * Math.cos(aimErrorRad);
        double vl = -rangeIn * Math.sin(aimErrorRad);
        double af = cfg.launchForwardIn + vf;     // aim point in the robot frame (forward, left)
        double al = cfg.launchLeftIn + vl;
        double h = in.pose.heading;
        latchX = in.pose.x + af * Math.cos(h) - al * Math.sin(h);
        latchY = in.pose.y + af * Math.sin(h) + al * Math.cos(h);
        latchSeenSec = in.nowSec;
        latchValid = true;
    }

    /**
     * The camera's aim error (rad, counter-clockwise +) and range (in) after the robot turned {@code turnRad} (counter-clockwise +) about
     * its center. The ball exit sits off the center, so the aim error changes a little more than the turn itself.
     */
    private double[] aimAfterTurn(double aimErrorRad, double rangeIn, double turnRad) {
        // The aim point in the robot frame (forward, left) at the image: ball exit + the vector to it (at bearing PI + aim error).
        double pf = cfg.launchForwardIn - rangeIn * Math.cos(aimErrorRad);
        double pl = cfg.launchLeftIn - rangeIn * Math.sin(aimErrorRad);
        // The same point in the robot frame after the turn (it turns the other way relative to the robot).
        double c = Math.cos(turnRad);
        double sn = Math.sin(turnRad);
        double vf = c * pf + sn * pl - cfg.launchForwardIn;
        double vl = -sn * pf + c * pl - cfg.launchLeftIn;
        return new double[]{Angles.error(Math.PI, Math.atan2(vl, vf)), Math.hypot(vf, vl)};
    }

    /**
     * The camera's aim error (rad, counter-clockwise +) and range (in) NOW, after the robot turned {@code turnRad} since the image. Only
     * the tag positions are from the image. The analyzer's offsets (sticker, tag row to aim point) were turned with this loop's heading,
     * so they are already up to date and are not turned again.
     */
    private double[] aimNow(Inputs in, ClusterView cam, double turnRad) {
        // Average of this cell's raw tag positions (in, robot frame at the image).
        double rf = 0.0;
        double rl = 0.0;
        int n = 0;
        for (TagObservation t : in.frame.tags) {
            if (cam.cell.ownsTag(t.id) && t.hasPosition) {
                rf += t.forwardIn;
                rl += t.leftIn;
                n++;
            }
        }
        if (n == 0) {
            return aimAfterTurn(cam.aimErrorRad, cam.rangeIn, turnRad);
        }
        rf /= n;
        rl /= n;
        // The aim point the analyzer found (robot frame, in), and its offset from the raw tags (already in this loop's heading).
        double pf = cfg.launchForwardIn - cam.rangeIn * Math.cos(cam.aimErrorRad);
        double pl = cfg.launchLeftIn - cam.rangeIn * Math.sin(cam.aimErrorRad);
        double of = pf - rf;
        double ol = pl - rl;
        // Turn only the tags' part (it turns the other way relative to the robot), then add the offset back.
        double c = Math.cos(turnRad);
        double sn = Math.sin(turnRad);
        double vf = c * rf + sn * rl + of - cfg.launchForwardIn;
        double vl = -sn * rf + c * rl + ol - cfg.launchLeftIn;
        return new double[]{Angles.error(Math.PI, Math.atan2(vl, vf)), Math.hypot(vf, vl)};
    }

    /** Camera-only: aim error (rad, counter-clockwise +) and range (in) of the carried aim point from the current Pinpoint pose. */
    private double[] latchAim(Inputs in) {
        double dx = latchX - in.pose.x;
        double dy = latchY - in.pose.y;
        double h = in.pose.heading;
        double af = dx * Math.cos(h) + dy * Math.sin(h);
        double al = -dx * Math.sin(h) + dy * Math.cos(h);
        double vf = af - cfg.launchForwardIn;
        double vl = al - cfg.launchLeftIn;
        return new double[]{Angles.error(Math.PI, Math.atan2(vl, vf)), Math.hypot(vf, vl)};
    }

    /** True while the carried aim point is usable: the camera saw the cell within gapMaxSec (s). */
    private boolean latchFresh(Inputs in) {
        return latchValid && in.nowSec - latchSeenSec <= cfg.gapMaxSec;
    }

    /** The camera view that may steer now: the UP cell we aim at, with a position, from a fresh frame. Null = use the Pinpoint. */
    private ClusterView servoView(Inputs in) {
        if (!cfg.cameraServo || cfg.servo == null || servoLeashed || !in.frame.usable() || in.frame.ageSec > cfg.servoMaxFrameAgeSec) {
            return null;
        }
        ClusterView v = upViewFor(in);
        return v != null && v.hasGeometry ? v : null;
    }

    /**
     * CAMERA-FIRST ALIGN: robot-centric aim, move and turn from what the Limelight measures (bearing and range to the aim point), no field
     * pose or odometry heading involved. Settled = aimed, at the wanted range, and still, for alignSettleSec; then FEED holds that pose.
     */
    private void cameraAlign(Inputs in, Outputs out, double aimErrorRad, double rangeIn) {
        if (servo == null) {
            servo = new CameraServo(cfg.servo);
        }
        alignHold = null;
        double stepSec = Double.isNaN(lastServoSec) ? FIRST_SERVO_STEP_SEC
                : clamp(in.nowSec - lastServoSec, 0.0, cfg.maxLoopDtSec);
        lastServoSec = in.nowSec;
        cameraSteered = true;
        boolean turnOnly = !cfg.servoMove;
        // Turn-only (autonomous): the wanted range is the measured one, so the servo never drives, it only turns.
        double wanted = cfg.servoMove ? wantedRange() : rangeIn;
        CameraServo.Command c = servo.update(stepSec, aimErrorRad, rangeIn, wanted, turnRate(in));
        servoAimDeg = Math.toDegrees(aimErrorRad);
        double aimDeg = Math.toDegrees(Math.abs(aimErrorRad));
        boolean aimed = c.aimed;
        double cmdTurn = c.turn;
        if (turnOnly) {
            // Turn-only (the robot may stand against a wall): aimed = within the ALIGN heading tolerance, and the turn stops there.
            // It turns again only past the tolerance x the exit ratio, so it does not twitch at the edge. Both are capped at the shot
            // tolerance (deg): a stop point outside it could never feed.
            double enterDeg = Math.min(cfg.alignHeadingTolDeg, cfg.shotHeadingTolDeg);
            double exitDeg = Math.min(Math.max(enterDeg * cfg.servo.exitRatio, enterDeg), cfg.shotHeadingTolDeg);
            turnOnlyAimed = aimDeg <= (turnOnlyAimed ? exitDeg : enterDeg);
            aimed = turnOnlyAimed;
            if (aimed) {
                servo.reset();          // stopped; the next turn starts from zero power again (slew)
                cmdTurn = 0.0;
            }
        }
        if (!cfg.servoMove && solution != null) {
            double max = Math.toRadians(cfg.servoLeashTurnDeg);
            headingTrimRad = clamp(Angles.error(solution.pose.heading, in.pose.heading), -max, max);
        }
        // AUTO turn-only with a plan: the route checked this spot, so the shot range comes from its geometry (camera range only logged).
        double shotRange = rangeFromPlan() ? odometryRange(in) : rangeIn;
        out.driveMode = DriveMode.ROBOT;
        out.cmdForward = c.forward;
        out.cmdStrafe = c.strafe;
        out.cmdTurn = cmdTurn;
        out.flywheelTargetTps = table.velocityAt(shotRange);
        out.rangeIn = shotRange;
        out.aimErrorDeg = Math.toDegrees(aimErrorRad);

        double omegaDegS = Math.toDegrees(Math.abs(in.omegaRadS));
        boolean settled = aimed && c.ranged && in.speedInS <= cfg.alignSpeedTol && omegaDegS <= cfg.alignOmegaTolDegS;
        boolean settledLongEnough = settledFor(settled, in.nowSec);
        double elapsed = in.nowSec - stateSince;
        boolean timedOut = elapsed >= cfg.alignTimeoutSec;
        boolean okOnTimeout = aimDeg <= cfg.shotHeadingTolDeg && Math.abs(rangeIn - wanted) <= cfg.servoRangeToleranceOnTimeoutIn();
        // Turn-only gets a short grace after the time-out: it feeds on the first loop the aim is inside the shot tolerance.
        boolean givesUp = timedOut && (!turnOnly || elapsed >= cfg.alignTimeoutSec + TURN_ONLY_TIMEOUT_GRACE_SEC);
        boolean ready = settledLongEnough || (timedOut && okOnTimeout);
        if (ready && rangeFromPlan() && in.pose.distanceTo(solution.pose) > cfg.alignPosTol) {
            // Aimed, but pushed more than ALIGN_POS_TOL_IN off the planned spot: go back first, then the camera aims again from there.
            turnOnlyPoseHold = true;
            settledSince = Double.NaN;
        } else if (ready) {
            // FEED holds the heading the camera aligned us at. Turn-only with a plan: on the planned spot (the route decides where to
            // stand), turned by how much the aim point's direction differs between here and the spot (rad). Otherwise: here.
            if (rangeFromPlan()) {
                Pose2 spot = new Pose2(solution.pose.x, solution.pose.y, in.pose.heading);
                double shift = ShotGeometry.aimError(spot, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY)
                        - ShotGeometry.aimError(in.pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
                feedHold = new Pose2(spot.x, spot.y, Angles.normalize(in.pose.heading + Angles.normalize(shift)));
            } else {
                feedHold = new Pose2(in.pose.x, in.pose.y, in.pose.heading);
            }
            startFeed(in);
        } else if (givesUp && !reaimWaits()) {
            fail(Fault.ALIGN_TIMEOUT, in, out);
        }
    }

    /** TeleOp re-aim with RT still held: an ALIGN time-out keeps aiming (flywheel spinning) instead of a FAULT. */
    private boolean reaimWaits() {
        return reaiming && cfg.feedUntilRelease;
    }

    /**
     * AUTO turn-only ALIGN: true while the pose hold must first put the robot back on the route pose (the camera then waits).
     * Hysteresis: the camera hands over only when pushed past TURN_ONLY_DROP_FACTOR x ALIGN_POS_TOL_IN, and takes back below 1 x.
     */
    private boolean turnOnlyNeedsPoseHold(Inputs in) {
        double off = in.pose.distanceTo(solution.pose);
        if (!turnOnlyGateSet) {
            turnOnlyGateSet = true;
            turnOnlyPoseHold = off > cfg.alignPosTol;          // first loop: get onto the planned spot first
        } else if (turnOnlyPoseHold && off <= cfg.alignPosTol) {
            turnOnlyPoseHold = false;                         // back on the spot: the camera turns again, from a fresh start
            lastServoSec = Double.NaN;
            settledSince = Double.NaN;
            turnOnlyAimed = false;                            // aimed again only inside the ALIGN tolerance, not the wider exit band
            if (servo != null) {
                servo.reset();
            }
        } else if (!turnOnlyPoseHold && off > TURN_ONLY_DROP_FACTOR * cfg.alignPosTol) {
            turnOnlyPoseHold = true;                          // pushed off the spot: the pose hold takes over
            settledSince = Double.NaN;
        }
        return turnOnlyPoseHold;
    }

    /** AUTO turn-only with a plan (not camera-only): the route or the planner checked the spot, so the range comes from its geometry. */
    private boolean rangeFromPlan() {
        return !cfg.servoMove && solution != null && !camOnly();
    }

    /** Remembers this loop's odometry heading (unwrapped) for the camera delay fix. */
    private void recordHeading(Inputs in) {
        double h = isFinite(in.odomHeadingRad) ? in.odomHeadingRad : in.pose != null ? in.pose.heading : Double.NaN;
        if (!isFinite(h)) {
            return;
        }
        double unwrapped;
        if (historyCount == 0 || Double.isNaN(lastWrappedHeading)) {
            unwrapped = h;
        } else {
            int newest = (historyNext + HEADING_HISTORY_SIZE - 1) % HEADING_HISTORY_SIZE;
            unwrapped = historyHeading[newest] + Angles.error(lastWrappedHeading, h);
        }
        lastWrappedHeading = h;
        historySec[historyNext] = in.nowSec;
        historyHeading[historyNext] = unwrapped;
        historyNext = (historyNext + 1) % HEADING_HISTORY_SIZE;
        historyCount = Math.min(historyCount + 1, HEADING_HISTORY_SIZE);
    }

    /** The recorded heading (rad, unwrapped) at time {@code t} (s), in between two samples by straight line; the oldest if older. */
    private double headingAt(double t) {
        int i = (historyNext + HEADING_HISTORY_SIZE - 1) % HEADING_HISTORY_SIZE;
        if (t >= historySec[i]) {
            return historyHeading[i];
        }
        for (int k = 1; k < historyCount; k++) {
            int older = (i + HEADING_HISTORY_SIZE - 1) % HEADING_HISTORY_SIZE;
            if (historySec[older] <= t) {
                double span = historySec[i] - historySec[older];
                double f = span > 1e-9 ? (t - historySec[older]) / span : 1.0;
                return historyHeading[older] + f * (historyHeading[i] - historyHeading[older]);
            }
            i = older;
        }
        return historyHeading[i];
    }

    /**
     * Turn the robot made since this frame's image was taken (rad, counter-clockwise +), from the odometry heading history. Turning
     * toward the target makes it the same sign as the camera's aim error, so aim error minus this = the error NOW. Before there is
     * any history: turn rate x image age.
     */
    private double turnSinceFrame(Inputs in) {
        if (!in.frame.usable()) {
            return 0.0;
        }
        double age = Math.max(0.0, in.frame.ageSec);
        if (historyCount < 2) {
            return isFinite(in.omegaRadS) ? in.omegaRadS * age : 0.0;
        }
        return headingAt(in.nowSec) - headingAt(in.nowSec - age);
    }

    /** Turn rate now (rad/s, counter-clockwise +) from the odometry heading history; the measured one before there is any. */
    private double turnRate(Inputs in) {
        if (historyCount < 2) {
            return isFinite(in.omegaRadS) ? in.omegaRadS : 0.0;
        }
        int newest = (historyNext + HEADING_HISTORY_SIZE - 1) % HEADING_HISTORY_SIZE;
        double tNow = historySec[newest];
        double tThen = Math.max(tNow - TURN_RATE_WINDOW_SEC, oldestHistorySec());
        double span = tNow - tThen;
        return span > 1e-9 ? (historyHeading[newest] - headingAt(tThen)) / span : 0.0;
    }

    /** Time (s) of the oldest recorded heading. */
    private double oldestHistorySec() {
        return historySec[(historyNext + HEADING_HISTORY_SIZE - historyCount) % HEADING_HISTORY_SIZE];
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    /** Lets the camera nudge the hold heading and range in small limited steps, so a noisy reading moves the robot only a little. */
    private void applyVisionTrim(Inputs in) {
        // Only on a new usable camera frame, at most once per trimPeriodSec.
        if (!in.frame.usable() || !in.frame.newFrame || in.nowSec - lastTrimSec < cfg.trimPeriodSec) {
            return;
        }
        ClusterView best = upViewFor(in);
        if (best == null) {
            return;
        }
        lastTrimSec = in.nowSec;
        // Heading: turn toward the camera's aim point (aimErrorRad > 0 = counter-clockwise).
        if (best.hasBearing) {
            double step = Math.toRadians(cfg.headingStepDeg);
            double delta = clamp(cfg.headingGain * best.aimErrorRad, -step, step);
            headingTrimRad += delta;
            double max = Math.toRadians(cfg.headingTrimMaxDeg);
            headingTrimRad = clamp(headingTrimRad, -max, max);
        }
        // Range: a camera range longer than planned trims positive (toward the HIVE), and the reverse.
        if (best.hasGeometry) {
            double error = best.rangeIn - solution.rangeIn;
            double delta = clamp(cfg.rangeGain * error, -cfg.rangeStepIn, cfg.rangeStepIn);
            double next = clamp(rangeTrimIn + delta, -cfg.rangeTrimMaxIn, cfg.rangeTrimMaxIn);
            double saved = rangeTrimIn;
            rangeTrimIn = next;
            if (!planner.standingPoseFree(holdPose())) {
                rangeTrimIn = saved;                  // never trim into a wall or the HIVE frame
            }
        }
    }

    /** This frame's camera view of the cell we aim at, only if it reads UP; otherwise null. */
    private ClusterView upViewFor(Inputs in) {
        for (ClusterView v : in.views) {
            // == is fine: FieldModel owns exactly one CellSpec per cell.
            if (v.cell == cell && v.orientation == ClusterView.Orientation.UP) {
                return v;
            }
        }
        return null;
    }

    /** ALIGN is done: switch to FEED, lock in the range and flywheel speed for the volley and start the shot counter. */
    private void startFeed(Inputs in) {
        enter(State.FEED, in.nowSec);
        aimLostSince = Double.NaN;
        feedStart = in.nowSec;
        feederOnSec = 0.0;
        feederOnAtLastShot = 0.0;
        dipsAtLastShot = 0;
        feedLatched = false;
        endedEmpty = false;
        lastRefusal = Refusal.NONE;
        gateRun = false;
        // Freeze the range: a wiggling flywheel target would leave the speed window and confuse the shot counter.
        // TeleOp: the camera's range if it has one, else odometry. AUTO turn-only with a plan: the route's geometry (checked), never
        // one camera frame; the camera's range is kept for the route log.
        ClusterView v = upViewFor(in);
        boolean camRange = v != null && v.hasGeometry && in.frame.usable();
        cameraRangeAtFeed = camRange ? v.rangeIn : Double.NaN;
        odometryRangeAtFeed = camRange ? odometryRange(in) : Double.NaN;   // where the robot is now, not the planned spot
        if (rangeFromPlan()) {
            // The range at the spot FEED holds (the planned spot), by odometry.
            frozenRange = ShotGeometry.rangeTo(holdPose(), cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
        } else {
            frozenRange = camRange ? v.rangeIn : odometryRange(in);
        }
        frozenTps = table.velocityAt(frozenRange);
        counter.start(in.nowSec);
        // Shots from earlier segments of this press (before a re-plan) stay counted.
        shotsBase = pressShots;
    }

    /** FEED: hold the pose, feed only while the gate is open, count balls, end in DONE when the volley is full, empty or timed out. */
    private void feed(Inputs in, Outputs out) {
        if (retargetIfHiveChanged(in, out)) {
            return;
        }
        Pose2 hold = holdPose();
        out.driveMode = DriveMode.HOLD;
        out.holdPose = hold;
        out.holdInPlace = holdIsInPlace();
        out.flywheelTargetTps = frozenTps;
        out.rangeIn = frozenRange;

        // Pushed out of place or turned a long way: stop feeding and align again (ALIGN plans a new route).
        if (in.pose.distanceTo(hold) > cfg.reapproachIn
                || Math.toDegrees(Angles.distance(in.pose.heading, hold.heading)) > cfg.reapproachHeadingDeg) {
            enter(State.ALIGN, in.nowSec);
            align(in, out);
            return;
        }

        // No camera range on the first FEED loop: take the first one that comes (for the route log only; the volley's range stays).
        if (Double.isNaN(cameraRangeAtFeed)) {
            ClusterView v = upViewFor(in);
            if (v != null && v.hasGeometry && in.frame.usable()) {
                cameraRangeAtFeed = v.rangeIn;
                odometryRangeAtFeed = odometryRange(in);   // same spot as the camera range
            }
        }

        boolean atSpeed = ready.update(in.nowSec, true, frozenTps, in.flywheelTps);
        // The gate opens once the robot stands still (it may already be open from ALIGN) and, after the first ball, stays open for this
        // FEED (the dip after each ball must not close it). A HOLD that still pushes the robot back to its spot counts as moving.
        gate.update(in.nowSec, true, atSpeed, gateSpeedInS(in), gateTurnDegS(in), feedHoldPushing(in, hold));
        // DIP and HYBRID: feed only a ball the counter can count, or a volley could fire more than its count (G407). The counter arms
        // anywhere in the at-speed window, so this only waits out its quiet time after a ball.
        boolean countable = cfg.countMode == BioBuzzConstants.Shooter.ShotCountMode.TIMED
                || counter.canCount(in.nowSec, atSpeed, frozenTps, in.flywheelTps);
        Refusal refusal = evaluateGate(in, atSpeed && countable);
        gateRun = true;
        lastAtSpeed = atSpeed;
        out.refusal = refusal;
        if (refusal != Refusal.NONE) {
            lastRefusal = refusal;                // kept for the SPINUP_TIMEOUT text
        }

        // GATED_PER_BALL: feeder on only while the gate is open. CONTINUOUS: once opened it keeps running (a dip per ball is normal),
        // but any other refusal (lost tags, moving robot) stops it at once.
        boolean open = refusal == Refusal.NONE;
        if (cfg.feedMode == BioBuzzConstants.Shooter.FeedMode.CONTINUOUS) {
            if (open) {
                feedLatched = true;
            }
            boolean hardStop = refusal != Refusal.NONE && refusal != Refusal.FLYWHEEL_NOT_AT_SPEED;
            out.feederOn = feedLatched && !hardStop && refusal != Refusal.VOLLEY_COMPLETE;
        } else {
            out.feederOn = open;
        }
        // The feeder never pushes into a gate that is not fully open (a POLLEN would jam against the arm).
        if (!gate.fullyOpen()) {
            out.feederOn = false;
            if (refusal == Refusal.NONE) {
                out.refusal = Refusal.GATE_OPENING;
                lastRefusal = Refusal.GATE_OPENING;   // kept for the SPINUP_TIMEOUT text
            }
        }

        if (out.feederOn) {
            feederOnSec += dt;
            gate.feederRan();                     // a POLLEN is on its way: the gate stays open until the volley ends
        }
        counter.update(in.nowSec, out.feederOn, atSpeed, frozenTps, in.flywheelTps);

        // Shots so far. TIMED: one per feedSecondsPerShot of feeder time (1e-9 forgives rounding). DIP and HYBRID: dips the counter saw.
        // Never more than the remaining allowance (the cap minus earlier segments).
        int remaining = cfg.maxShots - shotsBase;
        int dips = counter.count();
        if (dips != dipsAtLastShot) {
            dipsAtLastShot = dips;
            feederOnAtLastShot = feederOnSec;
        }
        int timed = (int) Math.floor(feederOnSec / cfg.feedSecondsPerShot + 1e-9);
        int segmentShots;
        switch (cfg.countMode) {
            case TIMED:
                segmentShots = timed;
                break;
            case DIP:
            case HYBRID:
            default:
                segmentShots = dips;
                break;
        }
        segmentShots = Math.min(segmentShots, remaining);
        pressShots = shotsBase + segmentShots;

        // TeleOp: keep feeding until the button is let go. One buzz when maxShots are counted (the hopper is probably empty).
        if (cfg.feedUntilRelease) {
            // aim lost in FEED (the camera does not steer here): after REAIM_SEC go back to ALIGN so the camera aims again, not wait forever
            if (refusal == Refusal.HEADING_ERROR) {
                if (Double.isNaN(aimLostSince)) {
                    aimLostSince = in.nowSec;
                } else if (in.nowSec - aimLostSince >= REAIM_SEC) {
                    aimLostSince = Double.NaN;
                    enter(State.ALIGN, in.nowSec, true);   // gate stays open, no ARRIVED buzz
                    align(in, out);
                    return;
                }
            } else {
                aimLostSince = Double.NaN;
            }
            if (pressShots >= cfg.maxShots && !fullCueGiven) {
                fullCueGiven = true;
                pendingCue = Cue.DONE;
            }
            return;
        }

        // Finish conditions, most important first.
        double sinceFeedStart = in.nowSec - feedStart;
        // Full volley (G407): stop feeding and hold still.
        if (pressShots >= cfg.maxShots) {
            enter(State.DONE, in.nowSec);
            out.feederOn = false;
            out.driveMode = DriveMode.HOLD;
            out.holdPose = in.pose;
            out.holdInPlace = true;
            return;
        }
        if (cfg.countMode == BioBuzzConstants.Shooter.ShotCountMode.TIMED && timed >= remaining) {
            enter(State.DONE, in.nowSec);
            out.feederOn = false;
            return;
        }
        if (cfg.countMode == BioBuzzConstants.Shooter.ShotCountMode.HYBRID) {
            // Hopper empty: a ball was counted, then the feeder RAN this long (s) with no new dip. Feeder time, not clock time: while
            // the gate waits for the flywheel to recover between balls, the feeder is off and that wait must not end the volley.
            // Dips missed: the feeder ran long enough for one MORE ball than expected, so stop rather than run forever.
            boolean hopperEmpty = dips >= 1 && feederOnSec - feederOnAtLastShot >= cfg.emptyAfterLastShotSec && out.feederOn;
            // no ball at all (an empty FLOWER collect): the same rule, with a little more time for the first ball to reach the flywheel
            hopperEmpty |= dips == 0 && feederOnSec >= cfg.emptyAfterLastShotSec + FIRST_BALL_EXTRA_SEC && out.feederOn;
            boolean dipsMissed = timed >= remaining + 1;
            if (hopperEmpty || dipsMissed) {
                endedEmpty = true;
                enter(State.DONE, in.nowSec);
                out.feederOn = false;
                return;
            }
        }
        // The flywheel never got up to speed.
        if (feederOnSec == 0.0 && sinceFeedStart > cfg.spinupTimeoutSec) {
            fail(Fault.SPINUP_TIMEOUT, in, out);
            return;
        }
        // Time limit for the whole volley (plus spin-up). DIP mode with no counted shot is a fault (we cannot tell if anything fired).
        if (sinceFeedStart > cfg.volleyMaxSec + cfg.spinupTimeoutSec) {
            if (cfg.countMode == BioBuzzConstants.Shooter.ShotCountMode.DIP && dips == 0) {
                fail(Fault.FEED_TIMEOUT, in, out);
            } else {
                // the feeder ran on this long with no new shot: nothing is left in the hopper
                endedEmpty = feederOnSec - feederOnAtLastShot >= cfg.emptyAfterLastShotSec;
                enter(State.DONE, in.nowSec);
                out.feederOn = false;
            }
        }
    }

    /** True when the camera has a fresh view of the UP cell we aim at, with a bearing: the aim is then camera-based. */
    private boolean cameraAims(Inputs in) {
        ClusterView v = upViewFor(in);
        return v != null && v.hasBearing && in.frame.usable();
    }

    /**
     * How far (deg) the shooter points away from the aim point. CAMERA-BASED when the camera sees the UP cell (its own bearing,
     * which does not depend on odometry or the driver's heading); odometry only when no tag is in view.
     */
    private double aimErrorDeg(Inputs in) {
        if (cameraAims(in)) {
            return Math.toDegrees(Math.abs(upViewFor(in).aimErrorRad));
        }
        if (camOnly()) {
            // No field map: only the Pinpoint-carried aim point can say, and only for a few seconds after the last camera frame.
            return latchFresh(in) ? Math.toDegrees(Math.abs(latchAim(in)[0])) : Double.POSITIVE_INFINITY;
        }
        return Math.toDegrees(Math.abs(ShotGeometry.aimError(in.pose, cfg.launchForwardIn,
                cfg.launchLeftIn, cell.originX, cell.originY)));
    }

    /** The aim error the gate accepts: the plain tolerance with the camera, the tolerance plus the camera trim by odometry. */
    private double aimToleranceDeg(Inputs in) {
        return cameraAims(in) ? cfg.shotHeadingTolDeg : shotAimToleranceDeg();
    }

    /**
     * Largest odometry aim error (deg) the gate accepts. The camera trim moves the hold heading on purpose (the camera sees where the
     * cell really is, which can differ from odometry far from the start), so the odometry aim error may be that much larger and
     * the shot is still aimed. The trim is capped (AutoShoot.VISION_HEADING_TRIM_MAX_DEG), so this stays bounded.
     */
    private double shotAimToleranceDeg() {
        return cfg.shotHeadingTolDeg + Math.toDegrees(Math.abs(headingTrimRad));
    }

    /** The fail-closed gate: the first reason a ball may NOT be fed now, or NONE (most basic problem first). */
    private Refusal evaluateGate(Inputs in, boolean atSpeed) {
        if (!in.poseTrusted && !camOnly()) {
            return Refusal.POSE_UNTRUSTED;
        }
        // G417: only launch into an UP cell. If a working camera has not confirmed which cell is up, refuse.
        // With no usable camera this check is skipped (the driver's button is then the only fix).
        boolean cameraWorking = in.frame.usable();
        // blindTrusted: AUTO's first volley, the camera saw no tags for the whole wait, so it counts like "no camera".
        if (cfg.requireHiveConfirmation && cameraWorking && !tracker.confirmed() && !blindTrusted) {
            return Refusal.HIVE_UNCONFIRMED;
        }
        // The UP cell's tags were seen but are gone for visionLossPauseSec (s): it may be tipping (G417), so pause. Also covers a camera
        // that stops sending frames. A robot that never saw the tags is not affected.
        if (everSawCluster && in.nowSec - lastUpClusterSeen >= cfg.visionLossPauseSec) {
            return Refusal.TAGS_LOST;
        }
        // Outside the shot table the flywheel speed would be a guess.
        if (!table.inRange(frozenRange)) {
            return Refusal.OUT_OF_RANGE;
        }
        // A moving robot throws the ball off line.
        if (in.speedInS > cfg.shotMaxSpeed || Math.toDegrees(Math.abs(in.omegaRadS)) > cfg.shotMaxOmegaDegS) {
            return Refusal.ROBOT_MOVING;
        }
        // The shooter (the robot's back) must point at the aim point.
        if (aimErrorDeg(in) > aimToleranceDeg(in)) {
            return Refusal.HEADING_ERROR;
        }
        if (!atSpeed) {
            return Refusal.FLYWHEEL_NOT_AT_SPEED;
        }
        // G407: never more than the volley limit (TeleOp feeds until release: the intake is off, so no new POLLEN comes in).
        if (pressShots >= cfg.maxShots && !cfg.feedUntilRelease) {
            return Refusal.VOLLEY_COMPLETE;
        }
        return Refusal.NONE;
    }

    /** Tracks whether the UP cell's tags are in view (used to pause the feeder on a tip). */
    private void trackCluster(Inputs in) {
        // Only a new usable camera frame tells us anything.
        if (cell == null || !in.frame.usable() || !in.frame.newFrame) {
            return;
        }
        if (!in.views.isEmpty()) {
            everSawAnyView = true;                // some tags of ours are visible, so the camera is not blind
            if (blindTrusted && !tracker.confirmed()) {
                blindTrusted = false;             // tags showed up: the camera must confirm the cell now
            }
        }
        if (upViewFor(in) != null) {
            lastUpClusterSeen = in.nowSec;
            everSawCluster = true;
            unseenSince = Double.NaN;
        }
    }

    /**
     * Re-plans if the tracker now believes the other cell is up (fired shots stay counted). If the tags are never seen, flips the belief
     * (once), then gives up. Returns true if the state changed: the caller must stop.
     */
    private boolean retargetIfHiveChanged(Inputs in, Outputs out) {
        // The belief changed (camera saw a tip, driver toggled, or we flipped below): stop feeding. At the shot limit we are done,
        // otherwise plan for the other cell; pressShots is kept, so the volley still totals at most the G407 limit.
        if (cell != null && tracker.upSide() != targetSide) {
            out.feederOn = false;
            blindTrusted = false;                 // a new cell needs its own proof
            if (pressShots >= cfg.maxShots && !cfg.feedUntilRelease) {
                enter(State.DONE, in.nowSec);
                return true;
            }
            enter(State.PLAN, in.nowSec);
            ready.reset();
            plan(in, out);
            return true;
        }
        // Standing at the pose, camera working, never saw this cell's tags, no confirmation: the HIVE may be tipped the other way.
        // After hiveUnseenFlipSec (s) flip the belief (at most maxUnseenFlips times per press) and re-plan; then give up.
        // Fused mode without a field pose is not "at the pose": not seeing the tags there says nothing about the HIVE.
        boolean standing = (state == State.ALIGN || state == State.FEED) && !(cfg.fused && solution == null);
        if (standing && cfg.requireHiveConfirmation && in.frame.usable() && !everSawCluster && !tracker.confirmed() && !blindTrusted) {
            if (Double.isNaN(unseenSince)) {
                unseenSince = in.nowSec;
            }
            if (in.nowSec - unseenSince >= cfg.hiveUnseenFlipSec) {
                // AUTO first volley, camera blind the whole wait: keep the start belief (no flip, no guess) and go on as with no camera.
                // Only while the belief is still the match-start one (the tracker never changed it).
                if (cfg.trustStartBeliefIfBlind && !everSawAnyView && tracker.changeCount() == 0) {
                    blindTrusted = true;
                    return false;
                }
                if (unseenFlips >= cfg.maxUnseenFlips) {
                    fail(Fault.HIVE_NOT_VISIBLE, in, out);
                    return true;
                }
                unseenFlips++;
                unseenSince = Double.NaN;
                tracker.flipBecauseUnseen();
                out.feederOn = false;
                enter(State.PLAN, in.nowSec);
                plan(in, out);
                return true;
            }
        }
        return false;
    }

    /** Range from the ball exit to the aim point, inches, from odometry only. */
    private double odometryRange(Inputs in) {
        if (camOnly()) {
            return latchValid ? latchAim(in)[1] : cfg.wantedRangeIn;
        }
        return ShotGeometry.rangeTo(in.pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
    }

    /** The best range available, inches: the camera's when usable, else odometry (AUTO turn-only with a plan: odometry). */
    private double bestRange(Inputs in) {
        if (rangeFromPlan()) {
            return odometryRange(in);             // AUTO turn-only: the route's checked range
        }
        ClusterView v = upViewFor(in);
        if (v != null && v.hasGeometry && in.frame.usable()) {
            return v.rangeIn;
        }
        return odometryRange(in);
    }

    /** Gives up: records why and enters FAULT (manual drive, feeder off, flywheel idle) until the button is released. */
    private void fail(Fault why, Inputs in, Outputs out) {
        fault = why;
        enter(State.FAULT, in.nowSec);
        out.feederOn = false;
        out.driveMode = DriveMode.MANUAL;
        out.waypoints = Collections.emptyList();
        out.flywheelTargetTps = cfg.idleTps;
    }

    /** The last step of every update(): copies the bookkeeping into the Outputs and applies the final feeder safety rule. */
    private Outputs finish(Outputs out, Inputs in) {
        out.state = state;
        out.fault = fault;
        out.shotsFired = pressShots;
        out.targetSide = targetSide;
        // Deliver the queued cue once, then clear it.
        out.cue = pendingCue;
        pendingCue = Cue.NONE;
        // Range and aim error for telemetry (aim error positive = the shooter must turn counter-clockwise).
        if (cell != null && in.pose != null) {
            if (Double.isNaN(out.rangeIn)) {
                out.rangeIn = odometryRange(in);
            }
            out.aimErrorDeg = Math.toDegrees(ShotGeometry.aimError(in.pose, cfg.launchForwardIn,
                    cfg.launchLeftIn, cell.originX, cell.originY));
        }
        boolean noSpeed = Double.isNaN(gateSpeedInS(in)) || Double.isNaN(gateTurnDegS(in));   // odometry fault or no reading
        if (state == State.ALIGN && noSpeed) {
            gate.close();                         // aiming with no speed reading: the old rule, closed until FEED is at speed
        } else if (state == State.ALIGN) {
            // Aiming: the gate may open early, only while the robot stands still and is not told to move.
            gate.update(in.nowSec, true, false, gateSpeedInS(in), gateTurnDegS(in), driveCommanded(out, in));
        } else if (state != State.FEED) {
            gate.close();                         // shooting is over (or not started): close the gate
        }
        if (state != State.FEED) {
            out.feederOn = false;                 // extra safety: the feeder can only run in FEED
        }
        out.gateOpen = gate.commandedOpen();
        out.flywheelAtSpeed = state == State.FEED && gateRun ? lastAtSpeed
                : ready.rawInWindow(out.flywheelTargetTps, in.flywheelTps);
        out.message = describe(out);
        return out;
    }

    /** Speed (in/s) for the gate; NaN (gate uses the old at-speed rule) when the odometry is not working. */
    private static double gateSpeedInS(Inputs in) {
        return in.motionKnown ? in.speedInS : Double.NaN;
    }

    /** Turn rate (deg/s, size only) for the gate; NaN when the odometry is not working. */
    private static double gateTurnDegS(Inputs in) {
        return in.motionKnown ? Math.toDegrees(Math.abs(in.omegaRadS)) : Double.NaN;
    }

    /**
     * ALIGN: true if this loop's drive command moves the robot: a route, camera power, the sticks, or a HOLD that is not yet at its
     * pose (outside the ALIGN position and heading tolerances, the same as "settled").
     */
    private boolean driveCommanded(Outputs out, Inputs in) {
        switch (out.driveMode) {
            case FOLLOW:
                return true;
            case ROBOT:
                return out.cmdForward != 0.0 || out.cmdStrafe != 0.0 || out.cmdTurn != 0.0;
            case MANUAL:
                return in.stickMagnitude > 0.0;
            case HOLD:
            default:
                return out.holdPose == null || in.pose.distanceTo(out.holdPose) > cfg.alignPosTol
                        || Math.toDegrees(Angles.distance(in.pose.heading, out.holdPose.heading)) > cfg.alignHeadingTolDeg;
        }
    }

    /**
     * FEED: true while the HOLD still pushes the robot toward {@code hold}: farther than FEED accepts (in) or aimed outside the shot
     * tolerance (deg). Inside them the feeder may run, so the gate may open too.
     */
    private boolean feedHoldPushing(Inputs in, Pose2 hold) {
        return in.pose.distanceTo(hold) > Math.max(cfg.alignPosTol, cfg.shotRelaxedPosTol) || aimErrorDeg(in) > aimToleranceDeg(in);
    }

    /** A short status line for the Driver Station telemetry. */
    private String describe(Outputs out) {
        switch (state) {
            case IDLE:
                return "Ready";
            case PLAN:
                return "Planning";
            case APPROACH:
                return "Driving to the scoring pose";
            case ALIGN:
                return "Aligning" + blindNote();
            case FEED:
                if (!gateRun) {
                    return "Starting feed" + blindNote();     // FEED began this loop: the gate has not run yet
                }
                return (out.refusal == Refusal.NONE ? "Feeding" : "Waiting: " + out.refusal.words) + fullNote() + blindNote();
            case DONE:
                return "Done: " + pressShots + " shot(s)";
            case FAULT:
                return "Stopped: " + faultWords();
            default:
                return "";
        }
    }

    /** TeleOp (feedUntilRelease): " (4 counted: let go when empty)" once the shot limit is counted; empty otherwise. */
    private String fullNote() {
        return cfg.feedUntilRelease && pressShots >= cfg.maxShots ? " (" + pressShots + " counted: let go when empty)" : "";
    }

    /** Extra status text while the camera works but has seen none of our tags this press; empty otherwise. */
    private String blindNote() {
        if (blindTrusted) {
            return " (camera sees no tags: start cell assumed up)";
        }
        return Double.isNaN(unseenSince) ? "" : " (camera sees no tags)";
    }

    /**
     * The last fault with its detail, for the hub log and the route log: SPINUP_TIMEOUT names the gate refusal that kept the
     * feeder off, HIVE_NOT_VISIBLE says the camera sees no tags, NO_POSE in fused mode says what to do. Just the fault name for the others.
     */
    public String faultText() {
        if (fault == Fault.SPINUP_TIMEOUT && lastRefusal != Refusal.NONE) {
            return fault + " (gate: " + lastRefusal + ")";
        }
        if (fault == Fault.NO_POSE && cfg.fused) {
            return fault + " (position unknown: let the camera see HIVE tags)";
        }
        if (fault == Fault.HIVE_NOT_VISIBLE) {
            return fault + " (camera sees no tags)";
        }
        return String.valueOf(fault);
    }

    /** The last fault in plain words, for the Driver Hub: SPINUP_TIMEOUT adds the words of the last gate refusal. */
    private String faultWords() {
        if (fault == Fault.SPINUP_TIMEOUT && lastRefusal != Refusal.NONE) {
            return fault.words + " (" + lastRefusal.words + ")";
        }
        return fault.words;
    }

    /** {@code v} limited to {@code lo..hi}. */
    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
