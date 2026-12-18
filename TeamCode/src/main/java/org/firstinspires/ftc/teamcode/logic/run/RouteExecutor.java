package org.firstinspires.ftc.teamcode.logic.run;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerAssist;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.position.KineticShadow;
import org.firstinspires.ftc.teamcode.logic.position.OdometryFix;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerCollectPlan;
import org.firstinspires.ftc.teamcode.logic.routes.HiveFill;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;
import org.firstinspires.ftc.teamcode.logic.routes.PathPlan;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.StraightPickup;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.BallGate;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterAnalyzer;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.HiveTracker;
import org.firstinspires.ftc.teamcode.logic.vision.TipConfirmation;
import org.firstinspires.ftc.teamcode.logic.vision.TipWait;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * The ROUTE RUNNER: each loop it tells the robot how to DRIVE a checked {@link AutoRoute}. Runs on a PC too ({@code RouteExecutorSimTest}).
 * Safety: camera decides, not the clock (no camera, no shot); max 4 POLLEN (G407); failed step skipped;
 * stop at {@code GameRules.AUTO_DURATION_SEC}.
 */
public final class RouteExecutor {

    /** What the runner is doing right now: for the screen and for the tests. */
    public enum Phase {
        START, TURNING, DRIVING, MOVING, WAITING, WAITING_FOR_TIP, CONFIRMING_TIP, SHOOTING,
        INTAKE_LINE_UP, INTAKE_APPROACH, INTAKE_WIGGLE, INTAKING, INTAKE_RETREAT,
        FLOWER_LINE_UP, FLOWER_EXTEND, FLOWER_DRIVE_IN, FLOWER_COLLECT, FLOWER_BACK_OUT, PARKING, FINISHED, STOPPED
    }

    /** Every number the runner uses; the defaults come from the config/ settings files. Public so a test can change one. */
    public static final class Config {
        /** Route time (s) at which everything stops. */
        public double clockStopSec;
        /** A volley cut for time ends this much earlier (s), and a FLOWER collect needs this much more (s), so the PARK drive still fits. */
        public double lateVolleyParkMarginSec;
        /** Park guard ({@link ParkGuard}): on/off, leave this much earlier (s), and the planned driving and step times to PARK times this factor. */
        public boolean parkGuardOn;
        public double parkGuardMarginSec;
        public double parkGuardTimeFactor;
        /** Route time (s) by which the route should be over (the AUTO limit minus the safety margin). */
        public double timeBudgetSec;
        /** Arrived: within this many inches, slower than {@link #arriveSpeedInS}. */
        public double arrivePosTolIn;
        public double arriveSpeedInS;
        /** A gentle-stop leg (backing with POLLEN held, or M^2's creep to its hold) has arrived only below this speed (in/s). */
        public double arriveSpeedGentleInS;
        /** A turn on the spot is done within this many degrees. */
        public double turnDoneDeg;
        /** Stopped within {@link #arriveLooseIn} of the end of a move for {@link #arriveLooseStillSec} counts as arrived. */
        public double arriveLooseIn;
        public double arriveLooseStillSec;
        /** A leg followed by another drive is done this close (in) and this square (deg), still moving (Run.PASS_THROUGH_*). */
        public double passThroughIn;
        public double passThroughDeg;
        /** A turn before a leg smaller than this many degrees is skipped. */
        public double preTurnMinDeg;
        /** A turn on the spot gives up after this many seconds. */
        public double turnTimeoutSec;
        /** A move gives up after distance / this speed (in/s) plus {@link #moveTimeoutExtraSec}. */
        public double moveTimeoutSpeedInS;
        public double moveTimeoutExtraSec;
        /** A move to a SHOOT pose is close enough to hand over within these (in, deg, in/s); the shooting sequence aligns the rest. */
        public double handoffIn;
        public double handoffDeg;
        public double handoffSpeedInS;
        /** FLOWER collect: the collect spot counts as reached within this (in), then the seating on it gets at most this long (s). */
        public double flowerLineUpTolIn;
        public double flowerSeatMaxSec;
        /** FLOWER collect: the shovel numbers, the same as the TeleOp collect (Shovel.*, Robot.FRONT_EXTENT_IN). */
        public FlowerAssist.Config collect;
        /** After backing clear of a FLOWER the shovel stays down this long (s), intake on, while the next step starts (Shovel.AUTO_STOW_DELAY_SEC). */
        public double shovelStowDelaySec;
        /** The odometry reset from the AprilTags at each shooting stop (Auto.ODOMETRY_FIX_*); maxIn 0 = never. */
        public double odometryFixMaxIn;
        public int odometryFixFrames;
        public double odometryFixAgreeIn;
        public double odometryFixHeadingDeg;
        public double odometryFixStillInS;
        public double odometryFixStillDegS;
        /** No reset until the robot has once been this far (in) from its start pose (Run.ODOMETRY_FIX_LEAVE_START_IN). */
        public double odometryFixLeaveStartIn;
        /** GARDEN or floor pick-up: lined up within this (in) of the straight line in, and the fraction of cruise speed in and out. */
        public double intakeLineUpTolIn;
        public double intakeSpeedFraction;
        /** GARDEN pick-up: slower than this (in/s) near the wall for this long (s) = at the wall. */
        public double gardenWallStallSpeedInS;
        public double gardenWallStallSec;
        /** GARDEN pick-up: the wait (s) at the wall each time before it backs up. */
        public double gardenWallPauseSec;
        /** One SHOOT step gives up after this many seconds. */
        public double shootStepTimeoutSec;
        /** The most POLLEN the robot may hold (G407: 4 SCORING ELEMENTS; we only take POLLEN). */
        public int capacity;
        /** The flywheel speed while nothing is being shot, in ticks per second. */
        public double idleFlywheelTps;
        /** After START the odometry must show the start pose within these (in, deg) before {@link #startPoseConfirmSec} (s), or all stops. */
        public double startPoseTolIn;
        public double startPoseTolDeg;
        public double startPoseConfirmSec;
        /** Loops in a row without a READY Pinpoint that stop the route for good with zero drive power (fewer are ignored). */
        public int odometryFaultLoops;
        /** True = the flywheel spins up during the drive and wait right before a volley (false only for tests that measure the saving). */
        public boolean preSpin = true;
        /**
         * Waiting before a volley, the gate may open only while the robot is within these (in, deg) of the pose it holds, the same
         * limits as a settled ALIGN. Farther off, the hold is still pushing it back: that counts as moving.
         */
        public double gateHoldPosTolIn;
        public double gateHoldHeadingTolDeg;
        /**
         * True (Positioning.POSE_FILTER = KINETIC): the shooting-stop reset (same moment, same checks) sets the odometry to the
         * Kinetic filter's x, y instead of the camera average. The heading stays the Pinpoint's either way.
         */
        public boolean kineticResets;

        /** The values in the config/ settings files. */
        public static Config fromConstants() {
            Config c = new Config();
            c.clockStopSec = GameRules.AUTO_DURATION_SEC;
            c.lateVolleyParkMarginSec = AutoPlanning.Run.LATE_VOLLEY_RUN_MARGIN_SEC;
            c.parkGuardOn = AutoPlanning.Run.PARK_GUARD_ON;
            c.parkGuardMarginSec = AutoPlanning.Run.PARK_GUARD_MARGIN_SEC;
            c.parkGuardTimeFactor = AutoPlanning.Run.PARK_GUARD_TIME_FACTOR;
            c.timeBudgetSec = RouteAnalysis.timeBudgetSec();
            c.arrivePosTolIn = AutoPlanning.Run.ARRIVE_POS_TOL_IN;
            c.arriveSpeedInS = AutoPlanning.Run.ARRIVE_SPEED_IN_S;
            c.arriveSpeedGentleInS = AutoPlanning.Run.ARRIVE_SPEED_GENTLE_IN_S;
            c.turnDoneDeg = AutoPlanning.Run.TURN_DONE_DEG;
            c.arriveLooseIn = AutoPlanning.Run.ARRIVE_LOOSE_IN;
            c.arriveLooseStillSec = AutoPlanning.Run.ARRIVE_LOOSE_STILL_SEC;
            c.passThroughIn = AutoPlanning.Run.PASS_THROUGH_IN;
            c.passThroughDeg = AutoPlanning.Run.PASS_THROUGH_DEG;
            c.preTurnMinDeg = AutoPlanning.Run.PRE_TURN_MIN_DEG;
            c.turnTimeoutSec = AutoPlanning.Run.TURN_TIMEOUT_SEC;
            c.moveTimeoutSpeedInS = AutoPlanning.Run.MOVE_TIMEOUT_SPEED_IN_S;
            c.moveTimeoutExtraSec = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC;
            c.handoffIn = AutoAimSettings.AutoShoot.APPROACH_HANDOFF_IN;
            c.handoffDeg = AutoAimSettings.AutoShoot.APPROACH_HANDOFF_DEG;
            c.handoffSpeedInS = AutoAimSettings.AutoShoot.APPROACH_HANDOFF_SPEED_IN_S;
            c.flowerLineUpTolIn = AutoPlanning.Run.FLOWER_LINEUP_TOL_IN;
            c.flowerSeatMaxSec = AutoPlanning.Run.FLOWER_SEAT_MAX_SEC;
            c.collect = FlowerAssist.Config.fromConstants();
            c.shovelStowDelaySec = BioBuzzConstants.Shovel.AUTO_STOW_DELAY_SEC;
            c.odometryFixMaxIn = BioBuzzConstants.Auto.ODOMETRY_FIX_MAX_IN;
            c.odometryFixFrames = BioBuzzConstants.Auto.ODOMETRY_FIX_FRAMES;
            c.odometryFixAgreeIn = BioBuzzConstants.Auto.ODOMETRY_FIX_AGREE_IN;
            c.odometryFixHeadingDeg = BioBuzzConstants.Auto.ODOMETRY_FIX_HEADING_DEG;
            c.odometryFixStillInS = BioBuzzConstants.Auto.ODOMETRY_FIX_STILL_IN_S;
            c.odometryFixStillDegS = BioBuzzConstants.Auto.ODOMETRY_FIX_STILL_DEG_S;
            c.odometryFixLeaveStartIn = AutoPlanning.Run.ODOMETRY_FIX_LEAVE_START_IN;
            c.intakeLineUpTolIn = AutoPlanning.Run.INTAKE_LINEUP_TOL_IN;
            c.intakeSpeedFraction = BioBuzzConstants.Auto.INTAKE_APPROACH_SPEED_FRACTION;
            c.gardenWallStallSpeedInS = BioBuzzConstants.Auto.GARDEN_WALL_STALL_SPEED_IN_S;
            c.gardenWallStallSec = BioBuzzConstants.Auto.GARDEN_WALL_STALL_SEC;
            c.gardenWallPauseSec = BioBuzzConstants.Auto.GARDEN_WALL_PAUSE_SEC;
            c.shootStepTimeoutSec = AutoPlanning.Run.SHOOT_STEP_TIMEOUT_SEC;
            c.capacity = GameRules.POLLEN_CAPACITY;
            c.idleFlywheelTps = BioBuzzConstants.Shooter.FLYWHEEL_IDLE_TPS;
            c.startPoseTolIn = AutoPlanning.Run.START_POSE_TOL_IN;
            c.startPoseTolDeg = AutoPlanning.Run.START_POSE_TOL_DEG;
            c.startPoseConfirmSec = AutoPlanning.Run.START_POSE_CONFIRM_SEC;
            c.odometryFaultLoops = AutoPlanning.Run.ODOMETRY_FAULT_LOOPS;
            c.gateHoldPosTolIn = AutoAimSettings.AutoShoot.ALIGN_POS_TOL_IN;
            c.gateHoldHeadingTolDeg = AutoAimSettings.AutoShoot.ALIGN_HEADING_TOL_DEG;
            c.kineticResets = AutoAimSettings.Positioning.POSE_FILTER == AutoAimSettings.Positioning.PoseFilter.KINETIC;
            return c;
        }
    }

    /** Everything measured this loop. */
    public static final class Inputs {
        /** The route clock: seconds since AUTO started (any steady clock that is 0 at PLAY). */
        public double nowSec;
        /** Where odometry says the robot is (field frame, inches and radians). */
        public Pose2 pose;
        /** "" while the odometry is healthy (Pinpoint READY); otherwise what is wrong, e.g. "Pinpoint FAULT_BAD_READ". */
        public String odometryFault = "";
        /** Translation speed, inches per second. */
        public double speedInS;
        /** Turn rate, radians per second. */
        public double omegaRadS;
        /** Measured flywheel speed, ticks per second. */
        public double flywheelTps;
        /** This loop's camera snapshot; the default means "no camera". */
        public VisionFrame frame = VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, 0.0);
    }

    /** Everything to command. The defaults are the safe ones: hold still, flywheel idle, feeder and intake off. */
    public static final class Outputs {
        /** Non-null on the first loop only: tells the odometry the robot stands here (the START step). */
        public Pose2 setPose;
        /** What the drive is to do. */
        public DriveCommand drive;
        /** Flywheel speed, ticks per second. */
        public double flywheelTps;
        /** True to run the feeder (push a POLLEN into the flywheel). */
        public boolean feederOn;
        /** True to run the feeder very slowly forward (gate closed) while the shovel collects, so POLLEN do not stick on it. */
        public boolean feederCreep;
        /**
         * True to open the gate arm: only while the robot stands still in the wait right before a volley (tip wait, camera wait, with
         * the flywheel pre-spinning, not if the plan says the camera turns the robot first) or in the volley itself (BallGate;
         * odometry fault: only in the volley, once the flywheel is at speed); false = closed.
         */
        public boolean gateOpen;
        /** True to run the intake roller (the corner servos are gone: passive wedges). */
        public boolean intakeOn;
        /** True to put the shovel out (only at a FLOWER collect); false = stowed. */
        public boolean shovelOut;
        /** True while the out shovel is lifted a little (the jogs at the FLOWER's back wall). */
        public boolean shovelLift;
        /** True once the route is over (every step done, or the clock stopped it); the drive then only holds. */
        public boolean finished;
        /** The compact picture of where the run is, for the screen. */
        public Status status;
    }

    /** A compact picture of the run for the Driver Station screen. */
    public static final class Status {
        /** The step being run, counted from 1 (0 before the first loop). */
        public final int stepNumber;
        public final int stepCount;
        /** The step in words. */
        public final String stepText;
        /** What the robot is doing right now, in plain words. */
        public final String doing;
        public final Phase phase;
        /** POLLEN the robot holds (the plan's count, kept by the runner). */
        public final int pollenHeld;
        /** Seconds of AUTO left (0 or more). */
        public final double timeLeftSec;
        public final boolean finished;
        /** Why the runner stopped everything, "" while it has not. */
        public final String stoppedBy;
        /** Everything that went wrong so far, oldest first. */
        public final List<String> problems;
        /** What the UP cell holds by our count ({@link HiveFill}), e.g. "AUDIENCE cell: 3 NECTAR + 2 POLLEN of ours = 7 of 8". */
        public final String hiveFill;

        Status(int stepNumber, int stepCount, String stepText, String doing, Phase phase, int pollenHeld, double timeLeftSec, boolean finished,
               String stoppedBy, List<String> problems, String hiveFill) {
            this.stepNumber = stepNumber;
            this.stepCount = stepCount;
            this.stepText = stepText;
            this.doing = doing;
            this.phase = phase;
            this.pollenHeld = pollenHeld;
            this.timeLeftSec = timeLeftSec;
            this.finished = finished;
            this.stoppedBy = stoppedBy;
            this.problems = problems;
            this.hiveFill = hiveFill;
        }

        /** One line for the screen. */
        public String line() {
            return String.format(Locale.ROOT, "step %d/%d  %s: %s  |  POLLEN %d  |  %.1f s left", stepNumber, stepCount, stepText, doing, pollenHeld, timeLeftSec);
        }
    }

    /** One thing that happened: the route time and its step (from 1; 0 = the whole run). */
    public static final class Event {
        public final double timeSec;
        public final int stepNumber;
        public final String text;
        /** True for a problem (a move that never arrived, a volley that faulted), false for a plain happening. */
        public final boolean failure;

        Event(double timeSec, int stepNumber, String text, boolean failure) {
            this.timeSec = timeSec;
            this.stepNumber = stepNumber;
            this.text = text;
            this.failure = failure;
        }

        @Override
        public String toString() {
            return String.format(Locale.ROOT, "%.2f s, step %d: %s%s", timeSec, stepNumber, failure ? "PROBLEM: " : "", text);
        }
    }

    // ---------------------------------------------------------------------------------------------------------------------

    /** The plan the run follows: the route's plan, its late plan once a late tip took the late branch, or its give-up plan (see {@link #markTipFailed}). */
    private RouteAnalysis plan;
    /** The route's full plan (the plan the run started with). */
    private final RouteAnalysis fullPlan;
    private final AutoRoute route;
    private final Alliance alliance;
    private final Config cfg;
    private final FieldModel field;
    private final ShotTable table;
    private final ClusterAnalyzer analyzer;
    private final ScoringPlanner planner;
    private final HiveTracker tracker;
    // the odometry reset from the AprilTags at each shooting stop (once per stop)
    private final OdometryFix odometryFix;
    private boolean odometryFixDone;
    // Kinetic's pose filter, run next to the odometry for the hub log (PoseCmp); it resets the odometry only with kineticResets.
    // Null (tests, or before useShadow) = no shadow: the run is exactly as without it.
    private KineticShadow shadow;
    // The odometry and the Kinetic pose as the robot first stood still at this stop (the PoseCmp RESET line); null = not yet.
    private Pose2 curAtStill;
    private Pose2 shadowAtStill;
    // The Kinetic pose before this loop's camera image (null = none).
    private Pose2 shadowBeforeLoop;
    // true once the robot has been odometryFixLeaveStartIn from its start pose (stays true)
    private boolean leftStart;

    private final List<Event> events = new ArrayList<Event>();
    private final List<String> failures = new ArrayList<String>();

    // what this loop measured
    private Inputs cur;
    private Pose2 pose;
    private double now;
    private VisionFrame frame = VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, 0.0);
    /** Last time (s) the camera gave a usable frame; one bad frame is not a dead camera. */
    private double lastCameraOkSec = Double.NEGATIVE_INFINITY;
    /** The camera counts as not working only after this long (s) with no usable frame. */
    private static final double CAMERA_DEAD_SEC = 0.5;
    private List<ClusterView> views = Collections.emptyList();

    // where the run stands
    private boolean started;
    private int index;
    private Runner runner;
    private Pose2 holdPose;
    private int held;
    private boolean finished;
    private String stoppedBy = "";
    private Pose2 stopPose;
    private Phase phase = Phase.START;
    private String doing = "starting";
    /** The Shooter line of the running volley ("" when none), and the last camera range note ("" if none). */
    private String shooterLine = "";
    private String cameraRangeNote = "";
    /** True once a tip wait or a volley's confirmation gave up: every volley that depends on a tip is then skipped. */
    private boolean tipFailed;
    /** True once the run took the LATE branch (tip seen after the switch time, or no tip): the full-plan-only steps are skipped. */
    private boolean lateBranch;
    /** True once the park guard said "leave for PARK now": the steps that may be cut are cut from then on ({@link ParkGuard}). */
    private boolean parkNow;
    /** The plan a run follows once a tip wait gives up (null if the route has no no-tip steps), and whether that takes the late branch. */
    private final RouteAnalysis giveUpPlan;
    private final boolean giveUpLate;
    /** The park guard's saved move times, and its kept steps from the running step (keptTail) and after it (needTail). */
    private final ParkGuard.Memo guardMemo = new ParkGuard.Memo();
    private ParkGuard.Tail keptTail;
    private ParkGuard.Tail needTail;
    /** The guard's straight-move checks: between plan poses (saved in guardMemo), and from where the robot stands (saved below). */
    private final ParkGuard.Clearance clearPlanned;
    private final ParkGuard.Clearance clearLive = new ParkGuard.Clearance() {
        @Override
        public boolean clear(Pose2 from, Pose2 to) {
            return clearFromHere(from, to, 0);
        }

        @Override
        public boolean legClear(Pose2 from, Pose2 to, boolean constant) {
            return clearFromHere(from, to, constant ? 2 : 1);
        }
    };
    /** The guard's last clear checks from the robot's pose, [0] a straight move, [1] a LINEAR leg, [2] a CONSTANT one: from, to, the answer, when (s). */
    private final Pose2[] clearFrom = new Pose2[3];
    private final Pose2[] clearTo = new Pose2[3];
    private final boolean[] clearAnswer = new boolean[3];
    private final double[] clearSec = new double[3];
    /** The guard checks a straight move from the robot again once it moved this far (in, deg) or this long (s) after the last check. */
    private static final double CLEAR_RECHECK_IN = 1.0;
    private static final double CLEAR_RECHECK_DEG = 3.0;
    private static final double CLEAR_RECHECK_SEC = 0.1;
    /** Route time (s) the running step began. */
    private double stepStartSec;
    /** What the UP cell holds by our count: the staged NECTAR and our POLLEN; a tip the tracker sees empties the new cell. */
    private HiveFill fill;
    /** The count from before a tip the camera has not confirmed (null if none): if the tracker flips back, the guess was wrong. */
    private HiveFill fillBeforeGuess;
    /** The tracker's change count last loop (a change = the HIVE tipped). */
    private int trackerChanges;
    /** The cell a WAIT_FOR_TIP just saw come up (null if none): the next volley needs no second confirmation while the camera agrees. */
    private Side waitConfirmedSide;
    /** True once any volley of this run fired a POLLEN: only the route's first volley may go on a blind camera. */
    private boolean anyShotFired;
    /** True once the odometry showed the start pose after START (the start pose was taken). */
    private boolean startPoseSeen;
    /** Route time (s) of the START loop. */
    private double startLoopSec;
    /** Loops in a row without a READY Pinpoint (0 = the last loop was READY). */
    private int faultLoopCount;
    /**
     * True once the odometry failed (a check stopped the run, or it went bad after a stop). The drive then gets zero power,
     * never a hold on the bad pose, and no pose is handed to the TeleOp.
     */
    private boolean odometryFailed;
    /**
     * The gate arm, one for the whole run: it may open while the robot waits still for a tip with the flywheel pre-spinning, and the
     * volley after the wait goes on with it (an open gate is not closed and opened again). Closed whenever no step keeps it.
     */
    private final BallGate gate = new BallGate();
    /** True if the step that ran last this loop looked after the gate; false = close it. */
    private boolean gateKept;
    /**
     * The FLOWER the shovel is out at (-1 = stowed). It stays out until the front is {@code CLEAR_BEFORE_STOW_IN} from that plate
     * again, even if the clock stopped the collect, so it never swings back inside the FLOWER.
     */
    private int shovelFlower = -1;
    /** Route time (s) until which the shovel stays down after the back-out, intake on, to pull the last POLLEN in. */
    private double shovelDownUntilSec = Double.NEGATIVE_INFINITY;
    /** True this loop while the collect jogs the shovel up (set by the collect runner, cleared every loop). */
    private boolean shovelLift;

    /** @param plan the route played through, IN THE FRAME OF THE ALLIANCE IT RUNS FOR ({@code route.forAlliance(alliance).analyze()}) */
    public RouteExecutor(RouteAnalysis plan) {
        this(plan, Config.fromConstants());
    }

    public RouteExecutor(RouteAnalysis plan, Config cfg) {
        this.plan = plan;
        this.fullPlan = plan;
        this.route = plan.route();
        this.alliance = route.alliance();
        this.cfg = cfg;
        this.field = plan.field().model();
        this.table = ShotTable.fromConstants();
        this.analyzer = new ClusterAnalyzer(field, ClusterAnalyzer.Config.fromConstants());
        ScoringPlanner.Config shootCfg = ScoringPlanner.Config.fromConstants(table);
        // AUTO: a spot the planner picks keeps the whole robot on our half (the other half is the other alliance's, G402).
        shootCfg.area = plan.field().ownHalf(AutoPlanning.Checker.SIDE_LINE_MARGIN_IN);
        this.planner = new ScoringPlanner(field, shootCfg);
        this.clearPlanned = new ParkGuard.Clearance() {
            @Override
            public boolean clear(Pose2 from, Pose2 to) {
                return planner.holdIsSafe(from, to);
            }

            @Override
            public boolean legClear(Pose2 from, Pose2 to, boolean constant) {
                return planner.legIsSafe(from, to, constant);
            }
        };
        this.tracker = new HiveTracker(field, alliance, HiveTracker.Config.fromConstants());
        this.fill = HiveFill.start(tracker.upSide());
        this.trackerChanges = tracker.changeCount();
        this.giveUpPlan = route.hasGiveUpOnlySteps() ? plan.giveUpPlan() : null;
        this.giveUpLate = giveUpPlan != null && plan.lateBranchWait() != null;
        this.odometryFix = new OdometryFix(field, cfg.odometryFixFrames, cfg.odometryFixAgreeIn, cfg.odometryFixHeadingDeg);
        this.held = GameRules.PRELOAD_POLLEN;
        this.holdPose = route.startPose();
        this.stopPose = route.startPose();
    }

    // ---- what the caller can ask --------------------------------------------------------------------------------------

    /** The alliance this run is for. */
    public Alliance alliance() {
        return alliance;
    }

    /** The route being run (in the alliance's frame). */
    public AutoRoute route() {
        return route;
    }

    /** The robot's belief about which HIVE cell is up (updated every loop from the camera). */
    public HiveTracker tracker() {
        return tracker;
    }

    /** POLLEN the runner believes the robot holds. */
    public int pollenHeld() {
        return held;
    }

    /** The step being run, 0-based (the route's size once the route is over). */
    public int stepIndex() {
        return index;
    }

    public Phase phase() {
        return phase;
    }

    /** True once the route is over: every step done, or stopped by the clock. */
    public boolean finished() {
        return finished;
    }

    /** Why the runner stopped everything ("" if it did not). */
    public String stoppedBy() {
        return stoppedBy;
    }

    /** Everything that went wrong, oldest first. */
    public List<String> failures() {
        return Collections.unmodifiableList(failures);
    }

    /** Everything that happened, oldest first (problems included). */
    public List<Event> events() {
        return Collections.unmodifiableList(events);
    }

    /** True once a WAIT_FOR_TIP gave up (the tip was never confirmed): every volley that depends on it is skipped from then on. */
    public boolean tipNeverConfirmed() {
        return tipFailed;
    }

    /** True once the run took the LATE branch of its tip wait: the steps of the full plan only are skipped. */
    public boolean tookLateBranch() {
        return lateBranch;
    }

    /** True once the park guard said "leave for PARK now" ({@link ParkGuard}). */
    public boolean parkGuardFired() {
        return parkNow;
    }

    /** What the UP cell holds by our count. */
    public HiveFill hiveFill() {
        return fill;
    }

    /** During a volley: "measured / target tps, at speed yes/no, gate ..." for the Driver Station; "" when no volley runs. */
    public String shooterLine() {
        return shooterLine;
    }

    /** The last "camera range differs from the route's" note (kept after the volley, for the Driver Station); "" if none. */
    public String cameraRangeNote() {
        return cameraRangeNote;
    }

    /**
     * Saves pose, alliance and HIVE belief for the TeleOp ({@link PoseStore}). Call when the route ends and when the OpMode stops.
     * The pose is the last one this runner took from the odometry (see {@link #poseForTeleOp}), never a new read.
     */
    public void saveForTeleOp(long nowNanos) {
        PoseStore.save(poseForTeleOp(), alliance, tracker.upSide(), tracker.confirmed(), fill.nectar(), fill.pollenOurs(), nowNanos);
    }

    /**
     * The last odometry pose this runner took, or null if it cannot be trusted: the odometry failed, the last loop was not
     * READY, or the start pose was never seen. A pose from a bad Pinpoint must never become a TeleOp start pose.
     */
    public Pose2 poseForTeleOp() {
        return odometryFailed || faultLoopCount > 0 || !startPoseSeen ? null : pose;
    }

    // ---- the loop ------------------------------------------------------------------------------------------------------

    /** Runs one loop: call it exactly once per OpMode loop, from the first loop after PLAY. */
    public Outputs update(Inputs in) {
        Outputs out = new Outputs();
        out.drive = DriveCommand.hold(holdPose);
        out.flywheelTps = cfg.idleFlywheelTps;
        cur = in;
        now = in.nowSec;

        if (!started) {
            // START: the first loop only tells the odometry where the robot stands; its own measurement is not trusted yet.
            started = true;
            startLoopSec = now;
            out.setPose = route.startPose();
            if (shadow != null) {
                shadow.start(route.startPose(), route.startPose(), route.startPose(), true, "auto start");
            }
            holdPose = route.startPose();
            // Zero power, not a hold: Pedro would run a hold against the Pinpoint's OLD reading before it takes the start pose.
            out.drive = DriveCommand.stop(holdPose);
            pose = route.startPose();
            index = 0;
            phase = Phase.START;
            doing = "setting the odometry to the start pose";
            event(1, "START: the odometry is set to the start pose " + route.startPose());
            Outputs first = finish(out);
            index = 1;                // the next loop starts the step after START
            return first;
        }
        if (in.pose == null) {
            odometryFailed = true;
            if (stoppedBy.isEmpty()) {
                stopEverything("there is no odometry pose");
            }
            return finish(out);
        }
        pose = in.pose;
        if (!stoppedBy.isEmpty()) {
            watchOdometryAfterStop(in);
        } else if (!odometryOk(in)) {
            return finish(out);         // stopped: finish() gives zero drive power, feeder and intake off
        }
        if (!startPoseSeen && stoppedBy.isEmpty()) {
            // Stand still with zero power (no hold on an unconfirmed pose) until the odometry shows the start pose.
            out.drive = DriveCommand.stop(pose);
            doing = "waiting for the odometry to show the start pose";
            return finish(out);
        }
        frame = in.frame == null ? VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, in.nowSec) : in.frame;
        if (frame.usable()) {
            lastCameraOkSec = now;
        }
        if (shadow != null) {
            try {
                shadowBeforeLoop = shadow.pose();
                shadow.update(now, pose, in.speedInS, in.omegaRadS, frame, pose);
            } catch (RuntimeException e) {
                shadow.note("FAILED " + e);    // only the comparison: the route goes on
            }
        }
        views = analyzer.analyze(alliance, pose.heading, frame.tags);
        tracker.update(now, frame, views, HiveTracker.sideOf(pose, field));
        if (tracker.changeCount() != trackerChanges) {
            trackerChanges = tracker.changeCount();
            if (fillBeforeGuess != null && fillBeforeGuess.upSide() == tracker.upSide()) {
                fill = fillBeforeGuess;                // back to the cell before a tip never confirmed: that guess was wrong
                fillBeforeGuess = null;
            } else {
                HiveFill before = HiveFill.of(fill.upSide(), fill.nectar(), fill.pollenOurs());
                fill.flipped(tracker.upSide());        // the HIVE tipped: the new UP cell is empty
                fillBeforeGuess = tracker.confirmed() ? null : before;
            }
        } else if (tracker.confirmed()) {
            fillBeforeGuess = null;                    // the camera saw the new cell up: the tip was real
        }

        if (!finished && stoppedBy.isEmpty() && now >= cfg.clockStopSec) {
            stopEverything(String.format(Locale.ROOT, "the AUTO clock reached %.1f s", cfg.clockStopSec));
        }
        if (!stoppedBy.isEmpty()) {
            return finish(out);         // finish() sets the stopped outputs
        }
        checkParkGuard();

        int guard = plan.steps().size() + 1;
        gateKept = false;
        while (index < route.size() && guard-- > 0) {
            if (runner == null) {
                stepStartSec = now;
                runner = begin(index);
            }
            out.flywheelTps = cfg.idleFlywheelTps;   // each step sets its own flywheel speed (a step that ended leaves none behind)
            gateKept = false;                        // and looks after the gate itself; a step that does not closes it
            if (!runner.tick(out)) {
                break;
            }
            runner = null;
            index++;
        }
        fixOdometry(out);
        if (!gateKept) {
            gate.close();
        }
        out.gateOpen = gate.commandedOpen();
        if (index >= route.size() && runner == null) {
            gate.close();
            if (!finished) {
                finished = true;
                phase = Phase.FINISHED;
                doing = "the route is over: holding the last pose";
                event(index, "the route is over after " + String.format(Locale.ROOT, "%.1f", now) + " s");
            }
            out.drive = DriveCommand.hold(holdPose);
            out.flywheelTps = cfg.idleFlywheelTps;
            out.feederOn = false;
            out.gateOpen = false;
            out.intakeOn = false;
        }
        return finish(out);
    }

    /**
     * While the robot stands still to shoot (the tags are in view), once per stop: the odometry x, y is reset to where the HIVE
     * AprilTags put the robot (Auto.ODOMETRY_FIX_*). The heading stays the Pinpoint's. Holds aim at field poses, so they stay right.
     * Not before the robot has once left its start (Run.ODOMETRY_FIX_LEAVE_START_IN): there the odometry is the exact start pose.
     */
    private void fixOdometry(Outputs out) {
        leftStart |= pose.distanceTo(route.startPose()) > cfg.odometryFixLeaveStartIn;
        boolean shooting = (phase == Phase.SHOOTING || phase == Phase.CONFIRMING_TIP || phase == Phase.WAITING_FOR_TIP)
                && stoppedBy.isEmpty() && !finished && leftStart;
        if (!shooting) {
            odometryFixDone = false;      // the next stop gets its own reset
            odometryFix.reset();
            curAtStill = null;
            return;
        }
        if (odometryFixDone || cfg.odometryFixMaxIn <= 0.0 || out.setPose != null || faultLoopCount > 0) {    // a faulted Pinpoint reads 0 speed
            return;
        }
        if (runner instanceof ShootRunner && ((ShootRunner) runner).resetUnsafe()) {
            return;                       // feeding (the hold would move the robot while POLLEN go in) or holding a "stay here" pose
        }
        if (!(Math.abs(cur.speedInS) <= cfg.odometryFixStillInS) || !(Math.abs(cur.omegaRadS) <= Math.toRadians(cfg.odometryFixStillDegS))) {
            odometryFix.reset();          // images only while standing still
            curAtStill = null;
            return;
        }
        if (curAtStill == null) {
            curAtStill = pose;            // both poses as the robot stops (before this stop's images)
            shadowAtStill = shadowBeforeLoop;
        }
        Pose2 camera = odometryFix.add(frame, pose);
        if (camera == null) {
            return;
        }
        odometryFixDone = true;
        Pose2 kinetic = shadow == null ? null : shadow.pose();
        boolean useKinetic = cfg.kineticResets && kinetic != null;
        Pose2 target = useKinetic ? kinetic : camera;
        double moved = target.distanceTo(pose);
        String applied = moved > cfg.odometryFixMaxIn ? "skipped-too-far" : useKinetic ? "kinetic" : "camera";
        note(String.format(Locale.ROOT, "RESET where=auto filter=%s applied=%s moved=%.2f cam=%s cur=%s shadow=%s curAtStill=%s shadowAtStill=%s",
                cfg.kineticResets ? "KINETIC" : "CURRENT", applied, moved, KineticShadow.fmt(camera), KineticShadow.fmt(pose),
                KineticShadow.fmt(kinetic), KineticShadow.fmt(curAtStill), KineticShadow.fmt(shadowAtStill)));
        if (moved > cfg.odometryFixMaxIn) {
            event(index + 1, String.format(Locale.ROOT, "the %s puts the robot %.1f in from the odometry: too far, the odometry is kept",
                    useKinetic ? "Kinetic filter" : "camera", moved));
            return;
        }
        out.setPose = new Pose2(target.x, target.y, pose.heading);
        event(index + 1, String.format(Locale.ROOT, "odometry reset by the %s while shooting: moved %.1f in (x %+.1f, y %+.1f)",
                useKinetic ? "Kinetic filter" : "AprilTags", moved, target.x - pose.x, target.y - pose.y));
        if (shadow != null) {
            shadow.odometrySet(pose, out.setPose);
        }
        pose = out.setPose;
    }

    /**
     * Runs Kinetic's pose filter next to the odometry (call once, before the first update): it writes the PoseCmp lines and, with
     * Config.kineticResets, gives the shooting-stop reset. Without it the run is exactly as before.
     */
    public void useShadow(KineticShadow s) {
        shadow = s;
        // id: tells runs apart in the log (every run's MODE line is written at about the same time)
        note("MODE where=auto filter=" + (cfg.kineticResets ? "KINETIC" : "CURRENT") + " id=" + System.currentTimeMillis());
    }

    private void note(String text) {
        if (shadow != null) {
            shadow.note(text);
        }
    }

    /** The PoseCmp lines (Kinetic filter vs odometry vs camera) since the last call, oldest first, for the hub log. */
    public List<String> poseCompareLines() {
        return shadow == null ? Collections.<String>emptyList() : shadow.drainLines();
    }

    /** Sends the Kinetic filter's pose to the laptop dashboard (Field/KineticShadow). Never throws. */
    public void sendShadow() {
        if (shadow != null) {
            shadow.send();
        }
    }

    /**
     * Odometry checks; false if the run just stopped. A dead Pinpoint keeps its last pose, so a move would never arrive and the
     * robot would push at full speed. So: the start pose must show up after START, and once the Pinpoint is not READY for
     * odometryFaultLoops loops in a row everything stops for good (zero drive power, no pose for the TeleOp).
     */
    private boolean odometryOk(Inputs in) {
        String fault = in.odometryFault == null ? "" : in.odometryFault;
        if (!fault.isEmpty()) {
            faultLoopCount++;
            if (faultLoopCount >= cfg.odometryFaultLoops) {
                odometryFailed = true;
                stopEverything(String.format(Locale.ROOT, "the odometry reports a fault (%s) for %d loops in a row: check the Pinpoint I2C and pod cables",
                        fault, faultLoopCount));
                return false;
            }
            // One bad read now and then is normal: go on (the Pinpoint keeps the pose of its last good read).
        } else {
            faultLoopCount = 0;
        }
        if (!startPoseSeen) {
            Pose2 start = route.startPose();
            startPoseSeen = pose.distanceTo(start) <= cfg.startPoseTolIn
                    && Angles.distance(pose.heading, start.heading) <= Math.toRadians(cfg.startPoseTolDeg);
            if (!startPoseSeen && now - startLoopSec > cfg.startPoseConfirmSec) {
                odometryFailed = true;
                stopEverything("the odometry never showed the start pose " + start + " (it says " + pose
                        + "): the Pinpoint did not take it, check its I2C cable");
                return false;
            }
        }
        return true;
    }

    /** Already stopped: a fault that lasts now means the stop pose cannot be held either (zero power, no pose for the TeleOp). */
    private void watchOdometryAfterStop(Inputs in) {
        boolean bad = in.odometryFault != null && !in.odometryFault.isEmpty();
        faultLoopCount = bad ? faultLoopCount + 1 : 0;
        if (faultLoopCount >= cfg.odometryFaultLoops) {
            odometryFailed = true;
        }
    }

    private void stopEverything(String why) {
        gate.close();
        stoppedBy = why;
        finished = true;
        phase = Phase.STOPPED;
        doing = "stopped: " + why;
        stopPose = pose != null ? pose : holdPose;
        runner = null;
        shooterLine = "";
        failures.add("stopped: " + why);
        events.add(new Event(now, Math.min(index, route.size()), "stopped everything: " + why, false));
    }

    private Outputs finish(Outputs out) {
        out.finished = finished;
        if (shovelFlower >= 0 && !(runner instanceof FlowerCollectRunner) && pose != null && !odometryFailed
                && FlowerCollect.gapIn(plan.field(), shovelFlower, pose, cfg.collect.frontExtentIn, cfg.collect.plateEdgeFromWallIn)
                >= cfg.collect.clearIn) {
            shovelFlower = -1;      // clear of the FLOWER: the shovel may swing in
        }
        boolean pullingIn = now < shovelDownUntilSec && shovelFlower < 0 && stoppedBy.isEmpty() && !finished;
        out.shovelOut = shovelFlower >= 0 || pullingIn;
        out.intakeOn |= pullingIn;      // the last POLLEN on the shovel: already counted, so G407 still holds
        out.feederCreep = out.shovelOut && out.intakeOn && !out.feederOn && !out.gateOpen && stoppedBy.isEmpty();
        out.shovelLift = out.shovelOut && shovelLift && stoppedBy.isEmpty();
        shovelLift = false;
        if (!stoppedBy.isEmpty()) {
            // Bad odometry: zero power (a hold on a bad pose could drive away). Good odometry: hold the stop pose.
            out.drive = odometryFailed ? DriveCommand.stop(stopPose) : DriveCommand.hold(stopPose);
            out.flywheelTps = cfg.idleFlywheelTps;
            out.feederOn = false;
            gate.close();
            out.gateOpen = false;
            out.intakeOn = false;
        }
        int shown = Math.min(index, route.size() - 1);
        String text = route.step(shown).describe();
        out.status = new Status(Math.min(index, route.size()) + (index < route.size() ? 1 : 0), route.size(), text, doing, phase, held,
                Math.max(0.0, cfg.clockStopSec - now), finished, stoppedBy, Collections.unmodifiableList(new ArrayList<String>(failures)),
                fill.toString());
        return out;
    }

    private void event(int stepNumber, String text) {
        events.add(new Event(now, stepNumber, text, false));
    }

    /** True if the camera gave no usable frame for CAMERA_DEAD_SEC (one bad frame does not count). */
    private boolean cameraDead() {
        return !frame.usable() && now - lastCameraOkSec > CAMERA_DEAD_SEC;
    }

    private void fail(String text) {
        String what = "step " + (index + 1) + ": " + text;
        failures.add(what);
        events.add(new Event(now, index + 1, text, true));
    }

    private Pose2 here() {
        return new Pose2(pose.x, pose.y, pose.heading);
    }

    /** Speed limits of a move with the POLLEN held now (the same numbers the plan used: {@link LegMotion}). */
    private LegMotion motion(DrivePath path, double speedFraction) {
        return plan.timing().motion(path, speedFraction, held > 0);
    }

    /** Arrival speed (in/s) at the end of a move: slower after a gentle stop, so the robot has really stopped before the next move. */
    private double arriveSpeed(LegMotion motion, double speedTolInS) {
        return motion != null && motion.gentleStop ? Math.min(speedTolInS, cfg.arriveSpeedGentleInS) : speedTolInS;
    }

    /** The straight move to {@code target} through one waypoint, turning evenly, with the speed limits for the POLLEN held now. */
    private DriveCommand straightTo(Pose2 target) {
        LegMotion m = pose.distanceTo(target) > 1e-6 ? motion(DrivePath.straight(here(), target), 1.0) : null;
        return DriveCommand.waypoints(Collections.singletonList(new double[] {target.x, target.y}), target, 0.0, 0.0, m);
    }

    // ---- PRE-SPIN: the flywheel gets to speed while the robot drives to its shooting pose or waits for the tip ----

    /**
     * Flywheel speed (ticks/s) while step {@code i} runs, or NaN for idle. A WAIT_FOR_TIP, or the DRIVE leg ending at the shooting
     * pose, right before a volley spins the flywheel to that volley's speed ({@link RouteAnalysis#preSpinVolleyIndex}). The feeder
     * stays off, so nothing is launched. Only steps after START run, so never before PLAY.
     */
    private double preSpinTps(int i) {
        int volley = plan.preSpinVolleyIndex(i);
        return volley < 0 || !cfg.preSpin ? Double.NaN : volleyTps(volley);
    }

    /**
     * The shot-table speed (ticks/s) for the planned range of the volley at step {@code v}, or NaN if that volley will be skipped:
     * nothing left to shoot, its tip was never confirmed, or the robot believes the other cell is up.
     */
    private double volleyTps(int v) {
        RouteAnalysis.StepInfo info = plan.step(v);
        if (held <= 0 || info.shootPose == null || info.targetSide == null) {
            return Double.NaN;
        }
        if (info.tipDependent ? tipFailed : tracker.upSide() != info.targetSide) {
            return Double.NaN;
        }
        return table.velocityAt(RouteShotGeometry.standoff(info.shootPose, field.cell(alliance, info.targetSide)));
    }

    /** Flywheel speed (ticks/s) of the next volley after step {@code i}, or NaN if there is none or it will be skipped. */
    private double nextVolleyTps(int i) {
        for (int j = i + 1; j < route.size(); j++) {
            // a no-tip volley counts only once no tip was seen (and the GARDEN's volley only while one was)
            if (route.step(j) instanceof Step.Shoot && !(tipFailed ? route.skippedOnGiveUp(j) : route.giveUpOnly(j))) {
                return volleyTps(j);
            }
        }
        return Double.NaN;
    }

    /** Sets the pre-spin speed if there is one; otherwise the flywheel stays idle. */
    private static void spin(Outputs out, double tps) {
        if (!Double.isNaN(tps)) {
            out.flywheelTps = tps;
        }
    }

    /**
     * The gate while the robot waits right before a volley (tip wait, camera wait, the volley's first loop). It may open early, with
     * the same rule as in the volley (BallGate): the flywheel pre-spins for that volley ({@code tps} not NaN), and the robot has
     * stood still near the pose it holds ({@code at}) for Gate.STILL_SEC. Moving closes it again. Closed: no pre-spin (no volley
     * comes), the plan says the camera turns the robot before that volley ({@code turnComes}: it would only close again), or no
     * trusted speed this loop (odometry fault or no reading). The feeder stays off; only the volley runs it.
     */
    private void gateWhileWaiting(Outputs out, double tps, Pose2 at, boolean turnComes) {
        if (Double.isNaN(tps) || turnComes || !motionKnown() || at == null) {
            gate.close();
        } else {
            // farther than a settled ALIGN from the held pose: the hold still pushes the robot, so it counts as moving
            boolean pushed = pose.distanceTo(at) > cfg.gateHoldPosTolIn
                    || Math.toDegrees(Angles.distance(pose.heading, at.heading)) > cfg.gateHoldHeadingTolDeg;
            gate.update(now, true, false, cur.speedInS, Math.toDegrees(Math.abs(cur.omegaRadS)), pushed);
        }
        gateKept = true;
        out.gateOpen = gate.commandedOpen();
    }

    /** True if this loop's speed and turn rate can be trusted: no odometry fault and both read. */
    private boolean motionKnown() {
        return (cur.odometryFault == null || cur.odometryFault.isEmpty())
                && !Double.isNaN(cur.speedInS) && !Double.isNaN(cur.omegaRadS);
    }

    /** True if the plan says the camera turns the robot before volley {@code v} (step index; -1 = none). */
    private boolean turnComesBefore(int v) {
        return v >= 0 && plan.step(v).cameraTurnsAfterWait;
    }

    // ---- the steps ------------------------------------------------------------------------------------------------------

    /** One step of the route while it runs. */
    private interface Runner {
        /** Runs one loop of the step; true when it is over (finished, skipped or given up). */
        boolean tick(Outputs out);
    }

    /**
     * The tip is never seen (a tip wait gave up, or the camera is dead): every volley that needs a tip is skipped from now on. A route
     * with steps for "no tip seen" ({@link AutoRoute#giveUpOnly}) follows its give-up plan from here: those steps run, the steps it
     * leaves out are skipped, and so are the full-plan-only steps (the give-up plan skips them too).
     */
    private void markTipFailed() {
        if (tipFailed) {
            return;
        }
        tipFailed = true;
        RouteAnalysis g = route.hasGiveUpOnlySteps() ? fullPlan.giveUpPlan() : null;
        if (g != null) {
            plan = g;
            lateBranch |= fullPlan.lateBranchWait() != null;
            event(index + 1, "no tip seen: the robot follows the no-tip plan from here");
        }
    }

    /**
     * True if step {@code i} is left out on the branch the run is on: full-plan-only steps on the late branch, the no-tip marks, and
     * (once the park guard fired) the steps it cuts. A cut DRIVE leg and a tip wait are handled by {@link #begin} and the tip wait itself.
     */
    private boolean skippedNow(int i) {
        return (lateBranch && route.fullPlanOnly(i)) || (tipFailed ? route.skippedOnGiveUp(i) : route.giveUpOnly(i))
                || (parkNow && route.step(i).kind() != StepKind.DRIVE && route.step(i).kind() != StepKind.WAIT_FOR_TIP && !keptNow(i));
    }

    /**
     * True if a late robot still runs step {@code i} (step {@code index} or later, {@link ParkGuard.Tail#kept}): not a step left out
     * on this branch (a volley that needs a tip never seen), and not a tipping volley it holds too few POLLEN for.
     */
    private boolean keptNow(int i) {
        if (keptTail == null || !keptTail.isFor(plan, index, held, fill.upSide(), fill.stillNeeded(), lateBranch, tipFailed)) {
            keptTail = ParkGuard.Tail.of(plan, index, held, fill.upSide(), fill.stillNeeded(), lateBranch, tipFailed, giveUpPlan, giveUpLate,
                    clearPlanned, guardMemo, cfg.parkGuardTimeFactor);
        }
        return keptTail.kept(i);
    }

    /**
     * The park guard's check from where the robot stands ({@code k}: 0 a straight move, 1 a LINEAR leg, 2 a CONSTANT leg; for its time
     * estimate only, a cut leg checks again). Saved:
     * checked again once the robot moved CLEAR_RECHECK_IN or CLEAR_RECHECK_DEG, and at most every CLEAR_RECHECK_SEC while it moves.
     */
    private boolean clearFromHere(Pose2 from, Pose2 to, int k) {
        boolean still = clearFrom[k] != null && from.distanceTo(clearFrom[k]) <= CLEAR_RECHECK_IN
                && Angles.distance(from.heading, clearFrom[k].heading) <= Math.toRadians(CLEAR_RECHECK_DEG);
        if (to != clearTo[k] || !(still || now - clearSec[k] < CLEAR_RECHECK_SEC)) {
            clearFrom[k] = from;
            clearTo[k] = to;
            clearSec[k] = now;
            clearAnswer[k] = k == 0 ? planner.holdIsSafe(from, to) : planner.legIsSafe(from, to, k == 2);
        }
        return clearAnswer[k];
    }

    /**
     * The park guard, once per loop: if the robot can no longer reach PARK by the plan's times (from where it is, keeping only the
     * steps that are never cut), it says "leave for PARK now" ({@link #startParkGuard}). On plan it never fires. The time counts
     * what the running step still does once cut: a tipping volley fires its tip POLLEN, a pick-up or a collect in at the POLLEN backs
     * out (and counts them), a clock hold waits for its time.
     */
    private void checkParkGuard() {
        if (!cfg.parkGuardOn || parkNow || finished || index <= 0 || index >= route.size()) {
            return;
        }
        double elapsed = runner == null ? 0.0 : now - stepStartSec;
        RouteAnalysis.StepInfo s = plan.step(index);
        if (runner == null) {
            // the step has not begun: the kept steps from it
            keptNow(index);
            double need = ParkGuard.needSecNow(keptTail, s, keptTail.kept(index), pose, 0.0, now, 0.0, clearLive);
            guardDue(need);
            return;
        }
        int heldAfter = held;
        Side up = fill.upSide();
        int upNeeded = fill.stillNeeded();
        boolean kept;
        double backOut = 0.0;
        RouteAnalysis next = plan;
        boolean lb = lateBranch;
        boolean tf = tipFailed;
        if (runner instanceof ShootRunner) {
            ShootRunner shoot = (ShootRunner) runner;
            heldAfter = Math.max(0, held - shoot.shotsFired());     // held counts down only when the volley ends
            kept = shoot.goesOnWhenCut();          // a tipping volley fires its tip POLLEN first
            if (kept) {
                heldAfter -= Math.min(heldAfter, shoot.tipShotsLeft());
                up = s.targetSide == null ? up : s.targetSide.opposite();     // then the other cell is up (the plan's numbers)
                upNeeded = -1;
            }
        } else if (runner instanceof IntakeRunner) {
            IntakeRunner pickUp = (IntakeRunner) runner;
            kept = false;
            if (pickUp.drivingIn()) {
                backOut = pickUp.backOutLeftSec();  // in at the POLLEN: it backs out first (to the step's planned end pose)
                heldAfter += pickUp.addsWhenCut();
            }
        } else if (runner instanceof FlowerCollectRunner) {
            FlowerCollectRunner collect = (FlowerCollectRunner) runner;
            kept = false;
            if (shovelFlower >= 0 && s.collect != null) {
                backOut = collect.backOutLeftSec(); // the shovel is out: it backs out until clear first
                heldAfter += collect.addsWhenCut();
            }
        } else if (runner instanceof TipWaitRunner) {
            kept = false;
            // it gives up: the run goes on as with no tip seen (the same as TipWaitRunner and markTipFailed)
            lb |= !Double.isNaN(plan.lateAfterSec(s));
            if (!tf && giveUpPlan != null) {
                next = giveUpPlan;
                lb |= giveUpLate;
            }
            tf = true;
        } else {
            kept = s.step.kind() != StepKind.DRIVE;  // a clock hold or PARK; a DRIVE leg is kept below if nothing after it is cut
        }
        if (needTail == null || !needTail.isFor(next, index + 1, heldAfter, up, upNeeded, lb, tf)) {
            needTail = ParkGuard.Tail.of(next, index + 1, heldAfter, up, upNeeded, lb, tf, giveUpPlan, giveUpLate, clearPlanned, guardMemo,
                    cfg.parkGuardTimeFactor);
        }
        kept |= s.step.kind() == StepKind.DRIVE && needTail.lastCuttable() < 0;
        guardDue(ParkGuard.needSecNow(needTail, s, kept, pose, elapsed, now, backOut, clearLive));
    }

    /** The park guard fires if {@code need} (s to PARK) no longer fits before the clock stops. */
    private void guardDue(double need) {
        if (ParkGuard.due(now, need, cfg.clockStopSec, cfg.parkGuardMarginSec)) {
            startParkGuard(String.format(Locale.ROOT, "%.1f s left, %.1f s needed to PARK", cfg.clockStopSec - now, need));
        }
    }

    /** For tests: true while the park guard's straight move runs (it never goes under the HIVE). */
    boolean onShortcut() {
        return runner instanceof ShortcutRunner;
    }

    /** For tests: the park guard fires now, whatever the clock says. */
    void forceParkGuard() {
        if (!parkNow && started && index > 0 && index < route.size()) {
            startParkGuard("forced by a test");
        }
    }

    /**
     * "Leave for PARK now": from here on the steps that may be cut are cut. The running step: a DRIVE leg that only leads to cut steps
     * is replaced by a straight move if that move is clear; volleys, pick-ups, collects and tip waits cut themselves (a tipping volley
     * only after its tip POLLEN). A wait until a clock time is never cut (it keeps a partner safe).
     */
    private void startParkGuard(String why) {
        parkNow = true;
        event(index + 1, "park guard: " + why + ": the steps that may be cut are cut, on to PARK");
        if (runner instanceof DriveRunner && !keptNow(index)) {
            Runner straight = shortcut(index);
            if (straight != null) {
                stepStartSec = now;
                runner = straight;
            }
        }
    }

    /**
     * A cut DRIVE leg {@code i}, if the way on keeps the wall, HIVE and FLOWER clearance (the planner's route sweep). The next kept
     * step a straight leg ({@link ParkGuard#legFromHere}) whose leg from here is clear ({@link ScoringPlanner#legIsSafe}): the cut leg
     * ends now and that leg runs from where the robot is (no drive to its start first). Else a straight move to where the next kept
     * step starts in the plan ({@link ScoringPlanner#holdIsSafe}). Null = not clear: the leg runs as planned.
     */
    private Runner shortcut(int i) {
        int k = i + 1;
        while (k < route.size() && (skippedNow(k) || !keptNow(k))) {
            k++;            // the next step that still runs
        }
        if (k >= route.size()) {
            return null;
        }
        RouteAnalysis.StepInfo next = plan.step(k);
        if (ParkGuard.legFromHere(here(), next) && planner.legIsSafe(here(), next.to, ParkGuard.constantHeading(next))) {
            event(i + 1, "park guard: DRIVE leg cut: step " + (k + 1) + " drives from where the robot is");
            holdPose = here();
            return new Runner() {
                @Override
                public boolean tick(Outputs out) {
                    return true;
                }
            };
        }
        Pose2 target = plan.step(k).from;
        if (!planner.holdIsSafe(here(), target)) {
            event(i + 1, "park guard: the straight move to step " + (k + 1) + " is not clear: the DRIVE leg runs");
            return null;
        }
        event(i + 1, "park guard: DRIVE leg cut: straight to where step " + (k + 1) + " starts, " + target);
        return new ShortcutRunner(target);
    }

    /** The park guard's straight move (checked clear by {@link #shortcut}) to the planned start of the next kept step. */
    private final class ShortcutRunner implements Runner {
        private final Pose2 target;
        private final Mover mover;

        ShortcutRunner(Pose2 target) {
            this.target = target;
            this.mover = new Mover(target, cfg.arrivePosTolIn, cfg.turnDoneDeg, cfg.arriveSpeedInS);
            phase = Phase.DRIVING;
            doing = "park guard: straight to " + target;
        }

        @Override
        public boolean tick(Outputs out) {
            if (!mover.tick(out)) {
                return false;
            }
            if (mover.timedOut()) {
                fail("park guard: the straight move did not arrive in time: the route goes on from where the robot is");
                holdPose = here();
            } else {
                holdPose = target;
            }
            return true;
        }
    }

    private Runner begin(int i) {
        RouteAnalysis.StepInfo info = plan.step(i);
        Step step = route.step(i);
        if (skippedNow(i)) {
            // the late branch: this step is for the full plan only, so the robot goes straight on (it must still park).
            // No tip seen: a step the give-up plan leaves out. A tip seen: a step only for "no tip seen".
            String why = lateBranch && route.fullPlanOnly(i) ? "late branch: step skipped"
                    : tipFailed && route.skippedOnGiveUp(i) ? "no tip seen: step skipped"
                    : !tipFailed && route.giveUpOnly(i) ? "a tip was seen: no-tip step skipped"
                    : "park guard: step cut so the robot still parks";
            event(i + 1, why + " (" + step.kind() + ")");
            return new Runner() {
                @Override
                public boolean tick(Outputs out) {
                    return true;
                }
            };
        }
        if (parkNow && step.kind() == StepKind.DRIVE && !keptNow(i)) {
            Runner straight = shortcut(i);       // a leg that only leads to cut steps: straight on, if that is clear
            if (straight != null) {
                return straight;
            }
        }
        switch (step.kind()) {
            case DRIVE:
                return new DriveRunner((Step.Drive) step);
            case INTAKE: {
                Step.Intake in = (Step.Intake) step;
                return in.source() == IntakeSource.FLOWER ? new FlowerCollectRunner(info) : new IntakeRunner(in, info);
            }
            case SHOOT:
                return new ShootRunner((Step.Shoot) step, info);
            case WAIT:
                return new WaitRunner((Step.Wait) step);
            case WAIT_FOR_TIP:
                return new TipWaitRunner(info);
            case PARK:
                return new ParkRunner((Step.Park) step);
            default:
                throw new IllegalStateException("unexpected step " + step.kind() + " at step " + (i + 1));
        }
    }

    // ---- arrival and the straight move ------------------------------------------------------------------------------

    /** Decides when a move is finished: within the tolerance and slow, or stopped close by for a moment. */
    private final class Arrival {
        private final double posTolIn;
        private final double headingTolRad;
        private final double speedTolInS;
        private final double looseIn;
        private double stillSince = Double.NaN;

        /** @param headingTolDeg how well the heading must match; use {@link Double#POSITIVE_INFINITY} to ignore it */
        Arrival(double posTolIn, double headingTolDeg, double speedTolInS) {
            this(posTolIn, headingTolDeg, speedTolInS, cfg.arriveLooseIn);
        }

        /** @param looseIn stopped within this (in) for a moment also counts as arrived */
        Arrival(double posTolIn, double headingTolDeg, double speedTolInS, double looseIn) {
            this.posTolIn = posTolIn;
            this.headingTolRad = Math.toRadians(headingTolDeg);
            this.speedTolInS = speedTolInS;
            this.looseIn = looseIn;
        }

        boolean arrived(Pose2 target) {
            double d = pose.distanceTo(target);
            double h = Angles.distance(pose.heading, target.heading);
            boolean slow = cur.speedInS <= speedTolInS;
            if (slow && d <= posTolIn && h <= headingTolRad) {
                return true;
            }
            if (slow && d <= looseIn && h <= headingTolRad) {
                if (Double.isNaN(stillSince)) {
                    stillSince = now;
                }
                return now - stillSince >= cfg.arriveLooseStillSec;
            }
            stillSince = Double.NaN;
            return false;
        }
    }

    /** A straight move to a pose (or a prepared command): holds the command until it has arrived or timed out. */
    private final class Mover {
        private final Pose2 target;
        private final DriveCommand command;
        private final Arrival arrival;
        private final double timeoutSec;
        private final double startSec;
        private boolean timedOut;

        Mover(Pose2 target, DriveCommand command, Arrival arrival, double headingTolDeg) {
            this.target = target;
            this.command = command;
            this.arrival = command.motion != null && command.motion.gentleStop
                    ? new Arrival(arrival.posTolIn, Math.toDegrees(arrival.headingTolRad), arriveSpeed(command.motion, arrival.speedTolInS), arrival.looseIn)
                    : arrival;
            this.startSec = now;
            double turnRad = Angles.distance(pose.heading, target.heading);
            this.timeoutSec = pose.distanceTo(target) / cfg.moveTimeoutSpeedInS + cfg.moveTimeoutExtraSec
                    + (turnRad > Math.toRadians(headingTolDeg) ? cfg.turnTimeoutSec : 0.0);
        }

        /** The straight move to {@code target}: through one waypoint, turning evenly. */
        Mover(Pose2 target, double posTolIn, double headingTolDeg, double speedTolInS) {
            this(target, new Arrival(posTolIn, headingTolDeg, speedTolInS), headingTolDeg);
        }

        /** As above with a ready-made arrival rule. */
        Mover(Pose2 target, Arrival arrival, double headingTolDeg) {
            this(target, straightTo(target), arrival, headingTolDeg);
        }

        /** True when the move is over (arrived, or given up: see {@link #timedOut()}). */
        boolean tick(Outputs out) {
            out.drive = command;
            if (arrival.arrived(target)) {
                return true;
            }
            if (now - startSec > timeoutSec) {
                timedOut = true;
                return true;
            }
            return false;
        }

        boolean timedOut() {
            return timedOut;
        }
    }

    // ---- DRIVE -----------------------------------------------------------------------------------------------------------

    /** Follows one {@link DrivePath}: an optional turn on the spot, then the leg. Used by DRIVE and the GARDEN or floor pick-up. */
    private final class LegDrive {
        private final Step.Drive step;
        private final double speedFraction;
        private final double posTolIn;
        /** Stopped within this (in) for a moment also counts as arrived (normally ARRIVE_LOOSE_IN). */
        private final double looseIn;
        /** Fixed give-up time of the leg (s); NaN = from its length (MOVE_TIMEOUT_SPEED_IN_S). */
        private final double fixedTimeoutSec;
        /** Stopped near the end this long (s) also ends the leg: pushing on a wall ({@link #stalled()}); NaN = off. */
        private final double stallSec;
        private double stallSince = Double.NaN;
        /** The planned turn of a LINEAR leg (rad), so the robot turns the same way as the plan; NaN = the short way. */
        private final double plannedTurnRad;
        private Arrival arrival;
        private DriveCommand command;
        private DrivePath leg;
        private boolean turning;
        private Pose2 turnHold;
        private double turnStartSec;
        private double legStartSec;
        private double legTimeoutSec;
        private boolean timedOut;
        private boolean turnTimedOut;
        /** True if the leg ends with a gentle stop (backing with POLLEN held): it must really stop, never flow into the next leg. */
        private boolean gentleStop;

        /** A DRIVE step: the leg is built from the measured pose, after a turn on the spot if the leg starts with a big one. */
        LegDrive(Step.Drive step) {
            this.step = step;
            this.speedFraction = step.speedFraction();
            this.posTolIn = cfg.arrivePosTolIn;
            this.looseIn = cfg.arriveLooseIn;
            this.fixedTimeoutSec = Double.NaN;
            this.stallSec = Double.NaN;
            DrivePath planned = plan.step(index).path;
            this.plannedTurnRad = planned != null ? planned.linearTurnRadians() : Double.NaN;
            DrivePath first = DrivePath.of(here(), step, plannedTurnRad);
            if (Math.abs(first.preTurnSignedRadians()) > Math.toRadians(cfg.preTurnMinDeg)) {
                turning = true;
                turnHold = new Pose2(pose.x, pose.y, first.headingAt(0.0));
                turnStartSec = now;
            } else {
                startLeg(first);
            }
        }

        /** A ready-made path (a pick-up's drive in or back-out) at a fraction of the cruise speed. */
        LegDrive(DrivePath path, double speedFraction, double posTolIn) {
            this(path, speedFraction, posTolIn, cfg.arriveLooseIn, Double.NaN);
        }

        /** As above, with its own loose distance (in) and give-up time (s; NaN = from the length). */
        LegDrive(DrivePath path, double speedFraction, double posTolIn, double looseIn, double timeoutSec) {
            this(path, speedFraction, posTolIn, looseIn, timeoutSec, Double.NaN);
        }

        /** As above; {@code stallSec}: stopped this long (s) near the end also ends the leg (NaN = off), see {@link #stalled()}. */
        LegDrive(DrivePath path, double speedFraction, double posTolIn, double looseIn, double timeoutSec, double stallSec) {
            this.step = null;
            this.speedFraction = speedFraction;
            this.posTolIn = posTolIn;
            this.looseIn = looseIn;
            this.fixedTimeoutSec = timeoutSec;
            this.stallSec = stallSec;
            this.plannedTurnRad = Double.NaN;
            startLeg(path);
        }

        private void startLeg(DrivePath path) {
            leg = path;
            LegMotion m = motion(path, speedFraction);
            gentleStop = m != null && m.gentleStop;
            command = DriveCommand.leg(path, speedFraction, m);
            // A tiny first leg off the start (M^2's 1.7 in settle) would count as arrived before the robot moves: it must get
            // within a quarter of its length, with no "stopped close enough" shortcut. Every other leg is unchanged.
            boolean settle = step != null && index > 0 && plan.step(index - 1).step instanceof Step.Start
                    && path.length() > 1e-6 && path.length() < SETTLE_LEG_MAX_IN;
            if (settle) {
                double tol = Math.min(posTolIn, SHORT_LEG_TOL_SHARE * path.length());
                arrival = new Arrival(tol, Double.POSITIVE_INFINITY, arriveSpeed(m, cfg.arriveSpeedInS), tol);
            } else {
                arrival = new Arrival(posTolIn, Double.POSITIVE_INFINITY, arriveSpeed(m, cfg.arriveSpeedInS), looseIn);
            }
            legStartSec = now;
            double turnAllowance = Math.toDegrees(path.totalTurnRadians()) > cfg.turnDoneDeg ? cfg.turnTimeoutSec : 0.0;
            legTimeoutSec = !Double.isNaN(fixedTimeoutSec) ? fixedTimeoutSec
                    : path.length() / (cfg.moveTimeoutSpeedInS * speedFraction) + cfg.moveTimeoutExtraSec + turnAllowance;
        }

        boolean turning() {
            return turning;
        }

        boolean gentleStop() {
            return gentleStop;
        }

        boolean timedOut() {
            return timedOut;
        }

        boolean turnTimedOut() {
            return turnTimedOut;
        }

        /**
         * True once the robot has been slower than {@code cfg.gardenWallStallSpeedInS} for {@link #stallSec}, after it has driven
         * at least 1 in (or a quarter of a short leg) and within ARRIVE_LOOSE_IN of the end: it is pushing on the wall or the POLLEN.
         */
        private boolean stalled() {
            if (Double.isNaN(stallSec)) {
                return false;
            }
            double left = pose.distanceTo(leg.end());
            boolean moved = leg.length() - left >= Math.min(1.0, leg.length() / 4);
            if (moved && left <= cfg.arriveLooseIn && cur.speedInS <= cfg.gardenWallStallSpeedInS) {
                if (Double.isNaN(stallSince)) {
                    stallSince = now;
                }
                return now - stallSince >= stallSec;
            }
            stallSince = Double.NaN;
            return false;
        }

        DrivePath leg() {
            return leg;
        }

        /** True when the leg is over (arrived, or given up). */
        boolean tick(Outputs out) {
            if (turning) {
                out.drive = DriveCommand.hold(turnHold);
                boolean there = Angles.distance(pose.heading, turnHold.heading) <= Math.toRadians(cfg.turnDoneDeg);
                if (there || now - turnStartSec > cfg.turnTimeoutSec) {
                    turnTimedOut = !there;
                    turning = false;
                    startLeg(DrivePath.of(here(), step, plannedTurnRad));      // from where the turn ended
                } else {
                    return false;
                }
            }
            out.drive = command;
            if (arrival.arrived(leg.end())) {
                return true;
            }
            if (stalled()) {
                return true;
            }
            if (now - legStartSec > legTimeoutSec) {
                timedOut = true;
                return true;
            }
            return false;
        }
    }

    private final class DriveRunner implements Runner {
        private final Step.Drive step;
        private final int stepIndex;
        private final LegDrive drive;
        /** Event markers: the furthest share (0-1) of the leg reached so far, and what the markers passed have turned on. */
        private double reached;
        private boolean spinUp;
        private boolean intake;
        /** The next step is a drive too: flow into it without stopping. */
        private final boolean passThrough;

        DriveRunner(Step.Drive step) {
            this.step = step;
            this.stepIndex = index;
            this.drive = new LegDrive(step);
            // flow into the next drive without a stop only if that leg does not start with a turn on the spot (it would brake hard)
            this.passThrough = index + 1 < route.size() && route.step(index + 1) instanceof Step.Drive
                    && !skippedNow(index + 1) && drive.leg() != null
                    && Math.abs(DrivePath.of(drive.leg().end(), (Step.Drive) route.step(index + 1)).preTurnSignedRadians())
                    <= Math.toRadians(cfg.preTurnMinDeg);
            phase = drive.turning() ? Phase.TURNING : Phase.DRIVING;
            doing = describe();
        }

        private String describe() {
            return drive.turning() ? "turning to the heading the leg starts with" : "following " + step.describe();
        }

        /** Fires the event markers the robot has passed (the closest point of the leg to the robot, never going back). */
        private void markers(Outputs out) {
            DrivePath leg = drive.leg();
            if (leg == null || drive.turning() || leg.plan().eventMarkers().isEmpty()) {
                return;
            }
            reached = Math.max(reached, leg.shareAt(leg.nearestArc(new Point2(pose.x, pose.y))));
            spinUp = false;
            intake = false;
            for (PathPlan.EventMarker m : leg.plan().eventMarkers()) {
                if (m.at > reached + 1e-9) {
                    break;
                }
                if (m.event == PathPlan.Event.SPIN_UP) {
                    spinUp = true;
                } else {
                    intake = m.event == PathPlan.Event.INTAKE_ON;
                }
            }
            if (spinUp) {
                spin(out, nextVolleyTps(stepIndex));
            }
            out.intakeOn |= intake && held < GameRules.POLLEN_CAPACITY;      // never pull in more than the robot may hold (G407)
        }

        @Override
        public boolean tick(Outputs out) {
            boolean done = drive.tick(out);
            if (!done && passThrough && !drive.turning() && !drive.gentleStop() && cfg.passThroughIn > 0.0 && pose.distanceTo(drive.leg().end()) <= cfg.passThroughIn
                    && Angles.distance(pose.heading, drive.leg().end().heading) <= Math.toRadians(cfg.passThroughDeg)) {
                done = true;        // close to the end and the next leg is a drive: go on still moving, no stop
            }
            markers(out);
            spin(out, preSpinTps(stepIndex));     // the leg to the shooting pose spins the flywheel up (feeder off)
            phase = drive.turning() ? Phase.TURNING : Phase.DRIVING;
            doing = describe();
            if (!done) {
                return false;
            }
            if (drive.turnTimedOut()) {
                fail("the turn on the spot before the leg did not reach its heading in " + cfg.turnTimeoutSec + " s; went on anyway");
            }
            if (drive.timedOut()) {
                fail("the leg " + step.describe() + " did not arrive in time: given up, the route goes on from where the robot is");
                holdPose = here();
            } else {
                holdPose = drive.leg().end();
            }
            return true;
        }
    }

    // ---- WAIT, WAIT_FOR_TIP, PARK ----------------------------------------------------------------------------------------

    private final class WaitRunner implements Runner {
        private final double untilSec;

        WaitRunner(Step.Wait step) {
            // a wait-until ends at its route clock time, so a robot that is early still waits for it
            this.untilSec = step.isUntil() ? step.untilSec() : now + step.seconds();
            phase = Phase.WAITING;
            doing = step.isUntil() ? String.format(Locale.ROOT, "waiting until %.1f s", step.untilSec())
                    : String.format(Locale.ROOT, "waiting %.1f s", step.seconds());
        }

        @Override
        public boolean tick(Outputs out) {
            out.drive = DriveCommand.hold(holdPose);
            return now >= untilSec;
        }
    }

    private final class TipWaitRunner implements Runner {
        private final Side target;
        private final TipWait wait;
        private final int stepIndex;

        TipWaitRunner(RouteAnalysis.StepInfo info) {
            this.stepIndex = info.index;
            Side side = null;
            for (int j = info.index + 1; j < plan.steps().size(); j++) {
                RouteAnalysis.StepInfo next = plan.step(j);
                if (next.step instanceof Step.Shoot) {
                    side = next.targetSide;
                    break;
                }
            }
            this.target = side;
            if (side == null) {
                this.wait = null;
                return;
            }
            double deadline = plan.effectiveGiveUpSec(info);
            this.wait = new TipWait(new TipConfirmation(tracker, side, TipConfirmation.Config.fromConstants()), deadline);
            phase = Phase.WAITING_FOR_TIP;
            doing = String.format(Locale.ROOT, "waiting for the camera to see the %s cell tipped up (gives up at %.1f s)", side, deadline);
        }

        @Override
        public boolean tick(Outputs out) {
            if (wait == null) {
                return true;             // no volley after it: nothing to wait for
            }
            out.drive = DriveCommand.hold(holdPose);
            TipWait.Outcome outcome = wait.update(now, frame, views);
            // once the park guard fired it gives up, even on a tip seen this loop: the guard's time counts the no-tip plan
            if (outcome == TipWait.Outcome.CONFIRMED && !parkNow) {
                waitConfirmedSide = target;
                event(index + 1, "the camera has seen the " + target + " cell up and steady: the HIVE has tipped");
                double switchSec = plan.lateAfterSec(plan.step(stepIndex));
                if (!lateBranch && now > switchSec) {
                    // too late for the full plan: follow the late plan (it skips the full-plan steps and still parks)
                    lateBranch = true;
                    plan = plan.latePlan();
                    event(index + 1, String.format(Locale.ROOT, "the tip was seen after %.1f s: the late branch (the full plan no longer fits)", switchSec));
                }
                return true;
            }
            if (outcome == TipWait.Outcome.GAVE_UP || parkNow) {
                // no tip at all (or the park guard: no time left to wait): the full-plan steps are skipped too (they need the tip)
                String why = outcome == TipWait.Outcome.GAVE_UP ? wait.why(now) : "the park guard: no time left to wait";
                lateBranch |= !Double.isNaN(plan.lateAfterSec(plan.step(stepIndex)));
                markTipFailed();
                out.flywheelTps = cfg.idleFlywheelTps;   // no volley now: the pre-spin stops at once
                gate.close();                            // and the gate closes
                fail("gave up waiting for the HIVE to tip (" + why + "): every volley that needs the tip is skipped, the route goes on to LEAVE and PARK"
                        + (plan != fullPlan ? " by its no-tip plan" : ""));
                return true;
            }
            double tps = preSpinTps(stepIndex);
            spin(out, tps);                       // the flywheel gets to speed while the robot waits (feeder off)
            // and the gate may open while the robot stands still (not if the camera turns it before the volley)
            gateWhileWaiting(out, tps, holdPose, turnComesBefore(plan.preSpinVolleyIndex(stepIndex)));
            doing = String.format(Locale.ROOT, "waiting for the %s cell to come up: %s", target, wait.why(now));
            return false;
        }
    }

    private final class ParkRunner implements Runner {
        private final Step.Park step;
        private final Mover mover;

        ParkRunner(Step.Park step) {
            this.step = step;
            this.mover = new Mover(step.pose(), cfg.arrivePosTolIn, cfg.turnDoneDeg, cfg.arriveSpeedInS);
            phase = Phase.PARKING;
            doing = "driving to the park pose " + step.pose();
        }

        @Override
        public boolean tick(Outputs out) {
            if (!mover.tick(out)) {
                return false;
            }
            if (mover.timedOut()) {
                fail("did not reach the park pose in time: it parks where it is");
                holdPose = here();
            } else {
                holdPose = step.pose();
            }
            return true;
        }
    }

    // ---- INTAKE: GARDEN and FLOOR ---------------------------------------------------------------------------------------

    /**
     * A straight pick-up ({@link StraightPickup}): line up in front of the POLLEN (skipped if the robot is already on the straight
     * line in), drive straight in slowly with the intake ON, then back straight out to the line-up pose with the intake off.
     * A floor pick-up stands for the dwell before the back-out.
     * A GARDEN pick-up ALWAYS wiggles: the drive in ends as soon as the robot reaches the wall (the pick-up pose, or it stops short
     * pushing on the wall or POLLEN for Auto.GARDEN_WALL_STALL_SEC), it waits Auto.GARDEN_WALL_PAUSE_SEC at the wall, backs up and drives
     * in again until the wall, Auto.GARDEN_WIGGLE_COUNT times (waiting at the wall each time), then backs out. Same time as
     * {@link TimingModel}. It takes at most Auto.GARDEN_REACHABLE_POLLEN (all 4: the wedges funnel the corner one in); with room for fewer, the
     * G407 clock turns the intake off in time and the wiggle goes on.
     * The robot never moves sideways into the POLLEN, whatever the route says before this step.
     */
    private final class IntakeRunner implements Runner {
        /** A GARDEN wiggle leg gives up after this many times its planned time (with the settle): 2 x 0.95 s for a 6 in leg. */
        private static final double WIGGLE_LEG_TIMEOUT_FACTOR = 2.0;
        /** A GARDEN drive in has reached the wall within this (in) of the pick-up pose (closer stops are found by the stall rule). */
        private static final double WALL_TOL_IN = 0.5;
        /** The stage number of the GARDEN wait at the wall. */
        private static final int WALL_WAIT_STAGE = 5;
        private final Step.Intake step;
        private final StraightPickup pickup;
        /** The line actually driven in on: the pick-up's own, or a parallel one through where the robot stopped. */
        private StraightPickup line;
        private final int take;
        /**
         * Most seconds the intake may run (G407), counted from when it turns on (floor) or when the wedge tips reach the GARDEN POLLEN;
         * infinity = only the pick-up itself ends it.
         */
        private final double intakeLimitSec;
        private Mover lineUp;
        private LegDrive approach;
        private LegDrive retreat;
        private int stage;                // 0 line up, 1 drive in, 4 GARDEN wiggle, 5 GARDEN wait at the wall, 2 dwell (floor), 3 back out
        /** GARDEN wait at the wall: when it ends (s), and what comes next (true = back up for a wiggle, false = back out). */
        private double wallPauseUntilSec;
        private boolean backUpAfterPause;
        /** When the G407 clock started (s); NaN = not yet (a GARDEN drive in before the wedge tips reach the POLLEN). */
        private double intakeOnSec;
        /** When the drive in ended (s): the dwell clock of a standing pick-up. */
        private double dwellStartSec;
        /** When the GARDEN wiggle started (s), and its planned time (s): it stops when that is up, so it is never late. */
        private double wiggleStartSec;
        private double wiggleBudgetSec;
        /** The GARDEN wiggle: the leg now driven, wiggles done, half done (backed up, not yet in again). */
        private LegDrive wiggleLeg;
        private int wigglesDone;
        private boolean wiggleBacked;
        /** A back-up leg has arrived this close (in): a quarter of the back-up, at most INTAKE_LINEUP_TOL_IN (1 in for 6 in). */
        private double backTolIn;
        /** A wiggle leg gives up after this (s): WIGGLE_LEG_TIMEOUT_FACTOR x its planned time. */
        private double wiggleLegTimeoutSec;
        /** The planned slow back-out from the pick-up pose (s), for the park guard; NaN = not worked out yet. */
        private double backOutLegSec = Double.NaN;
        /** True if the pick-up was skipped because it no longer fits before the clock stops (its PROBLEM line is already given). */
        private boolean skippedLate;

        IntakeRunner(Step.Intake step, RouteAnalysis.StepInfo info) {
            this.step = step;
            int room = Math.max(0, cfg.capacity - held);
            boolean garden = step.source() == IntakeSource.GARDEN;
            // a GARDEN pick-up that no longer fits before the clock stops (with the rest and the park margin) is skipped, like a FLOWER collect
            double after = secondsToParkAfter(info) - optionalSecondsAfter(info.index) + cfg.lateVolleyParkMarginSec;
            if (garden && room > 0 && now + info.durationSec + after > cfg.clockStopSec) {
                fail(String.format(Locale.ROOT, "only %.1f s left, the GARDEN pick-up (%.1f s) and the rest (%.1f s) do not fit:"
                        + " the pick-up is skipped so the robot still parks", cfg.clockStopSec - now, info.durationSec, after));
                room = 0;
                skippedLate = true;
            }
            // the GARDEN gives at most GARDEN_REACHABLE_POLLEN (4: the wedges reach the corner one too)
            this.take = Math.min(garden ? Math.min(step.expectedCount(), BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN) : step.expectedCount(), room);
            // G407: taking every GARDEN POLLEN (room for all, all asked for), nothing can go over the limit, so only the pick-up itself
            // ends the intake. Otherwise POLLEN come in at an even rate and the clock starts when the first one can come in (floor: the
            // intake turns on; GARDEN: the wedge tips reach the POLLEN), so it stops once the last one that fits can be in. A floor
            // pick-up always counts: its POLLEN are not known.
            int reachable = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
            boolean takesAll = garden && take >= reachable;
            this.pickup = StraightPickup.of(step);
            // a GARDEN pick-up always wiggles (the plan does the same): its POLLEN come in once the wedge tips reach them, all 4 within
            // half the planned drive in time (s), so with room for fewer it stops early and may take fewer than fit (never more); a
            // standing pick-up takes them over the dwell
            double fillSec = garden && !pickup.dwells
                    ? 0.5 * plan.timing().legTravelSeconds(pickup.approach, cfg.intakeSpeedFraction, held > 0) : step.dwellSec();
            this.intakeLimitSec = takesAll ? Double.POSITIVE_INFINITY
                    : fillSec * take / (garden ? reachable : step.expectedCount());
            if (take <= 0) {
                phase = Phase.INTAKING;
                doing = skippedLate ? "no time for the pick-up: nothing is taken" : "no room for more POLLEN: nothing is taken";
                return;
            }
            if (onLine()) {
                startApproach(pickup.startingAt(pose));
            } else {
                // stopped for a moment counts only within the drive-in limit, so it never gives up early 1-4 in away
                lineUp = new Mover(pickup.lineUp, new Arrival(cfg.intakeLineUpTolIn, cfg.turnDoneDeg, cfg.arriveSpeedInS, driveInTolIn()),
                        cfg.turnDoneDeg);
                phase = Phase.INTAKE_LINE_UP;
                doing = "lining up in front of the " + step.source() + " POLLEN";
            }
        }

        /** True if the robot stands on the straight line in, turned to the pick-up heading. */
        private boolean onLine() {
            return pickup.onLine(pose, cfg.intakeLineUpTolIn, Math.toRadians(cfg.turnDoneDeg));
        }

        /** Most (in) the robot may stand beside the line and still drive in, on a parallel line: the normal arrive limit. */
        private double driveInTolIn() {
            return Math.max(cfg.intakeLineUpTolIn, cfg.arrivePosTolIn);
        }

        /**
         * True if the robot is close enough to drive in from where it stands: at most {@link #driveInTolIn()} beside the line, not far
         * behind the line-up pose or past the pick-up pose, turned to the pick-up heading.
         */
        private boolean nearLine() {
            double along = pickup.alongIn(pose);
            return pickup.offLineIn(pose) <= driveInTolIn() && along >= -cfg.arriveLooseIn
                    && along <= pickup.standoffIn + cfg.intakeLineUpTolIn
                    && Angles.distance(pose.heading, pickup.pickUp.heading) <= Math.toRadians(cfg.turnDoneDeg);
        }

        private void startApproach(StraightPickup from) {
            // from the point of the line the robot stands on, so the drive in is along the heading only
            line = from;
            // a GARDEN pick-up of all 4 ends the drive in at the wall (the pose, or stopped short on the wall); the loose 4 in rule is off
            approach = line.dwells ? new LegDrive(line.approach, cfg.intakeSpeedFraction, cfg.arrivePosTolIn)
                    : new LegDrive(line.approach, cfg.intakeSpeedFraction, WALL_TOL_IN, WALL_TOL_IN, Double.NaN, cfg.gardenWallStallSec);
            // GARDEN: no POLLEN can come in before the wedge tips reach them (4.4 in into a 7 in drive in), so the clock waits
            intakeOnSec = line.dwells ? now : Double.NaN;
            stage = 1;
            phase = Phase.INTAKE_APPROACH;
            doing = "driving straight in slowly with the intake on";
        }

        /** True once the intake has run as long as G407 allows. */
        private boolean intakeTimeUp() {
            return !Double.isNaN(intakeOnSec) && now - intakeOnSec >= intakeLimitSec;
        }

        /**
         * GARDEN: true once the wedge tips reach the near side of the POLLEN row (the robot's center is at most the front extent plus
         * half a POLLEN, 8.6 + 1.4 in, in front of the row's middle).
         */
        private boolean tipsReachPollen() {
            Point2 row = step.target();
            return pose.forwardOf(row.x, row.y) <= BioBuzzConstants.Robot.FRONT_EXTENT_IN + FieldGeometry.POLLEN_DIAMETER_IN / 2.0;
        }

        /** True once the robot drives in (or is in): a cut pick-up then backs out first. */
        boolean drivingIn() {
            return take > 0 && stage != 0;
        }

        /** POLLEN a cut now still counts: in at the POLLEN, it counts them as it backs out (none before the drive in or once out). */
        int addsWhenCut() {
            return drivingIn() && stage != 3 ? take : 0;
        }

        /**
         * Seconds (s) until a cut now is back out at the line-up pose: driving in, the rest of the drive in and then the whole slow
         * back-out (both at the intake speed); in at the POLLEN or backing out, the slow back-out from here.
         */
        double backOutLeftSec() {
            TimingModel t = plan.timing();
            if (stage == 1) {
                double in = pose.distanceTo(line.pickUp) > 1e-6
                        ? t.legTravelSeconds(DrivePath.straight(here(), line.pickUp), cfg.intakeSpeedFraction, held > 0) : 0.0;
                if (Double.isNaN(backOutLegSec)) {
                    backOutLegSec = t.legSeconds(DrivePath.straight(line.pickUp, line.lineUp), cfg.intakeSpeedFraction, true);
                }
                return in + backOutLegSec;
            }
            return pose.distanceTo(line.lineUp) > 1e-6
                    ? t.legSeconds(DrivePath.straight(here(), line.lineUp), cfg.intakeSpeedFraction, held + addsWhenCut() > 0) : 0.0;
        }

        @Override
        public boolean tick(Outputs out) {
            if (take <= 0) {
                if (!skippedLate) {      // skipped for time: that PROBLEM line is already there, the robot is not full
                    fail("the robot already holds " + held + " POLLEN: nothing is taken (G407, at most " + cfg.capacity + ")");
                }
                return true;
            }
            if (parkNow && stage == 0) {
                event(index + 1, "park guard: the pick-up is cut before the drive in");
                holdPose = here();
                return true;
            }
            if (parkNow && (stage == 2 || stage == 4 || stage == WALL_WAIT_STAGE)) {
                event(index + 1, "park guard: the pick-up backs out now");
                return endPickup(out);        // in at the POLLEN: back straight out at once (the drive in itself is finished first)
            }
            switch (stage) {
                case 0:
                    if (!lineUp.tick(out)) {
                        return false;
                    }
                    if (onLine()) {
                        startApproach(pickup.startingAt(pose));
                        return tick(out);
                    }
                    if (nearLine()) {
                        // a little beside or short of the line (a wall, or a small error the drive will not fix): drive in straight from here.
                        // GARDEN: back onto the planned line instead (the drive pulls it over before the wedge tips reach the POLLEN):
                        // the wall-side tip is only 0.7 in outboard of the corner POLLEN, and 1-1.5 in beside would pin it on the wall
                        boolean garden = step.source() == IntakeSource.GARDEN;
                        startApproach(garden ? pickup.startingAt(pose) : pickup.alongside(pose));
                        return tick(out);
                    }
                    // never drive in from farther beside the line: a sideways move would knock the POLLEN away
                    fail("could not line up in front of the " + step.source() + " POLLEN in time: the pick-up is skipped, so the POLLEN are not knocked away");
                    holdPose = here();
                    return true;
                case 1: {
                    boolean done = approach.tick(out);
                    if (Double.isNaN(intakeOnSec) && (done || tipsReachPollen())) {
                        intakeOnSec = now;      // GARDEN: the first POLLEN can come in now: the G407 clock starts
                    }
                    if (intakeTimeUp() && line.dwells) {
                        // the last POLLEN that fits can be in already: stop here, nothing more is taken (G407)
                        holdPose = here();
                        return endPickup(out);
                    }
                    // a GARDEN pick-up keeps going with the intake off once the last POLLEN that fits can be in (G407)
                    out.intakeOn = !intakeTimeUp();
                    if (!done) {
                        return false;
                    }
                    if (approach.timedOut()) {
                        fail("did not reach the " + step.source() + " pick-up pose in time: it takes POLLEN where it is");
                        holdPose = here();
                    } else {
                        holdPose = line.pickUp;
                    }
                    if (!line.dwells) {
                        // at the wall: wait, then back up and drive in again (the wiggle), or back out if there is none
                        startWallPause(line.wiggles > 0);
                        return tick(out);
                    }
                    dwellStartSec = now;
                    stage = 2;
                    return tick(out);
                }
                case 4: {
                    boolean done = wiggleLeg.tick(out);
                    // the wiggle always runs; the intake goes off once the last POLLEN that fits can be in (G407)
                    out.intakeOn = !intakeTimeUp();
                    if (now - wiggleStartSec >= wiggleBudgetSec) {
                        // the planned wiggle time is used up (a slow or stuck wiggle): back out from here, so it is never late
                        return endPickup(out);
                    }
                    if (!done) {
                        return false;
                    }
                    if (!wiggleBacked) {
                        // backed up: drive in again at once until the wall (the pick-up pose, never deeper, or stopped on the wall)
                        wiggleBacked = true;
                        wiggleLeg = new LegDrive(DrivePath.straight(here(), line.pickUp), cfg.intakeSpeedFraction, WALL_TOL_IN, WALL_TOL_IN,
                                wiggleLegTimeoutSec, cfg.gardenWallStallSec);
                        doing = String.format(Locale.ROOT, "GARDEN wiggle %d of %d: driving in again to the wall, intake on", wigglesDone + 1, line.wiggles);
                        return tick(out);
                    }
                    wigglesDone++;
                    // at the wall again: wait, then the next back-up or the back-out
                    startWallPause(wigglesDone < line.wiggles);
                    return tick(out);
                }
                case WALL_WAIT_STAGE:
                    // GARDEN: waiting at the wall, intake on (off once the G407 clock says so)
                    out.drive = DriveCommand.hold(holdPose);
                    out.intakeOn = !intakeTimeUp();
                    if (now < wallPauseUntilSec) {
                        return false;
                    }
                    if (!backUpAfterPause) {
                        return endPickup(out);
                    }
                    if (wiggleLeg == null) {
                        startWiggle();          // the first back-up, after the first wait
                    } else {
                        startWiggleBack();
                        stage = 4;
                    }
                    return tick(out);
                case 2:
                    phase = Phase.INTAKING;
                    doing = String.format(Locale.ROOT, "taking POLLEN from the %s (%d to take)", step.source(), take);
                    out.drive = DriveCommand.hold(holdPose);
                    if (now - dwellStartSec >= step.dwellSec() || intakeTimeUp()) {
                        return endPickup(out);
                    }
                    out.intakeOn = true;
                    return false;
                default:
                    if (!retreat.tick(out)) {
                        return false;
                    }
                    if (retreat.timedOut()) {
                        fail("the straight back-out from the " + step.source() + " did not arrive in time");
                        holdPose = here();
                    } else {
                        holdPose = line.lineUp;
                    }
                    return true;
            }
        }

        /** GARDEN: wait at the wall (Auto.GARDEN_WALL_PAUSE_SEC), then back up for a wiggle ({@code backUp}) or back out. */
        private void startWallPause(boolean backUp) {
            holdPose = here();
            wallPauseUntilSec = now + Math.max(0.0, cfg.gardenWallPauseSec);
            backUpAfterPause = backUp;
            stage = WALL_WAIT_STAGE;
            phase = Phase.INTAKE_WIGGLE;
            doing = String.format(Locale.ROOT, "GARDEN: at the wall, waiting %.1f s with the intake on", Math.max(0.0, cfg.gardenWallPauseSec));
        }

        /** Starts the GARDEN wiggle after the first wait at the wall: its clock, its leg limits, then the first back-up. */
        private void startWiggle() {
            TimingModel t = plan.timing();
            wiggleStartSec = now;
            // the wiggle legs plus the wait at the wall after each drive in again (the plan's time)
            wiggleBudgetSec = t.gardenWiggleSeconds(line, held > 0) + line.wiggles * Math.max(0.0, cfg.gardenWallPauseSec);
            wiggleLegTimeoutSec = WIGGLE_LEG_TIMEOUT_FACTOR * t.legSeconds(line.wiggleOut, cfg.intakeSpeedFraction);
            backTolIn = Math.min(cfg.intakeLineUpTolIn, line.wiggleBackIn / 4);
            wigglesDone = 0;
            stage = 4;
            phase = Phase.INTAKE_WIGGLE;
            startWiggleBack();
        }

        /**
         * Backs up straight from where the robot stands (it may have stopped a little short of the wall), never behind the line-up
         * pose. It ends ONLY within {@link #backTolIn} (or stopped short near its end, or after its give-up time): the loose 4 in rule
         * is off, or a 6 in back-up would end after 2 in.
         */
        private void startWiggleBack() {
            wiggleBacked = false;
            Pose2 at = new Pose2(pose.x, pose.y, line.pickUp.heading);
            double back = Math.min(line.wiggleBackIn, Math.max(0.0, line.alongIn(at)));
            wiggleLeg = new LegDrive(DrivePath.straight(here(), StraightPickup.pointBehind(at, back)), cfg.intakeSpeedFraction, backTolIn, backTolIn,
                    wiggleLegTimeoutSec, cfg.gardenWallStallSec);
            doing = String.format(Locale.ROOT, "GARDEN wiggle %d of %d: at the wall, backing up %.1f in with the intake on", wigglesDone + 1, line.wiggles, back);
        }

        /** The intake goes off, the POLLEN are counted, and the robot backs straight out to the line-up pose. */
        private boolean endPickup(Outputs out) {
            held += take;
            event(index + 1, "took " + take + " POLLEN from the " + step.source() + ": holds " + held);
            retreat = new LegDrive(DrivePath.straight(here(), line.lineUp), cfg.intakeSpeedFraction, cfg.arrivePosTolIn);
            stage = 3;
            phase = Phase.INTAKE_RETREAT;
            doing = "backing straight out with the intake off";
            out.intakeOn = false;
            return tick(out);
        }
    }

    // ---- INTAKE: a FLOWER (the shovel COLLECTS its POLLEN; the robot must come empty) --------------------------------------

    /** Planned time (s) of the FLOWER collects after step {@code from} that no volley follows: they only fill the robot for TELEOP. */
    private double optionalSecondsAfter(int from) {
        double sec = 0.0;
        for (int j = plan.steps().size() - 1; j > from; j--) {
            RouteAnalysis.StepInfo s = plan.step(j);
            if (s.step instanceof Step.Shoot) {
                break;
            }
            if (s.collect != null) {
                sec += s.durationSec;
            }
        }
        return sec;
    }

    /**
     * Least planned time (s) after this pick-up that still ends in PARK: the later volleys (but not a tipping one) and, on the LATE branch, FULL-PLAN-ONLY steps
     * are left out (each such volley is cut when late, and the robot parks holding the POLLEN for TELEOP: better than skipping the pick-up and holding none).
     * A WAIT that holds until a clock time is left out too.
     */
    private double secondsToParkAfter(RouteAnalysis.StepInfo info) {
        double sec = 0.0;
        for (int j = info.index + 1; j < plan.steps().size(); j++) {
            RouteAnalysis.StepInfo later = plan.step(j);
            // a volley that tips the HIVE is never cut before its tip POLLEN, so it stays in; a no-tip volley is a bonus shot (cut when late)
            boolean cutWhenLate = later.step instanceof Step.Shoot && (!(later.tipped && later.tipNeeded > 0) || route.giveUpOnly(j));
            if (cutWhenLate || (lateBranch && route.fullPlanOnly(j))
                    || (later.step instanceof Step.Wait && ((Step.Wait) later.step).isUntil())) {
                continue;
            }
            sec += later.durationSec;
        }
        return sec;
    }

    /**
     * Planned seconds (s) of the steps after this one that a late robot still needs. A WAIT that holds until a clock time is left out:
     * it gets shorter when the robot is late, so it does not need its planned time.
     */
    private double plannedSecondsNeededAfter(RouteAnalysis.StepInfo info) {
        double after = plan.totalSeconds() - info.endSec();
        for (int j = info.index + 1; j < plan.steps().size(); j++) {
            RouteAnalysis.StepInfo later = plan.step(j);
            if (later.step instanceof Step.Wait && ((Step.Wait) later.step).isUntil()) {
                after -= later.durationSec;
            }
        }
        return Math.max(0.0, after);
    }

    /**
     * The FLOWER collect ({@link FlowerCollectPlan}, the same moves as the TeleOp assist): move to the spot centered in front of the
     * FLOWER and seat on it, put the shovel out standing still (Shovel.EXTEND_SEC), drive straight in slowly with the intake on until
     * the shovel stops against the back wall or COLLECT_DRIVE_IN_MAX_IN, wait COLLECT_SEC with the intake on (the shovel jogs up and
     * down COLLECT_JOG_COUNT times at its start), wiggle COLLECT_WIGGLE_COUNT times (back
     * COLLECT_WIGGLE_IN and in again), back straight out until
     * the front is CLEAR_BEFORE_STOW_IN from the plate; the shovel stows after it (the next step may start right away). Skipped (no
     * motion) if the robot still holds POLLEN (G407: a FLOWER holds 4) or if it no longer fits before the clock stops (so it still parks).
     * Also skipped if the robot is not on the spot after the seating (a shovel that already started out backs out with the robot until
     * clear, then stows; nothing counted). Stuck backing out: it keeps backing out and the
     * next step waits, so the shovel is never dragged sideways through the FLOWER.
     */
    private final class FlowerCollectRunner implements Runner {
        private static final int MOVE = 0;
        private static final int SEAT = 1;
        private static final int EXTEND = 2;
        private static final int DRIVE_IN = 3;
        private static final int COLLECT = 4;
        private static final int BACK_OUT = 5;
        private static final int WIGGLE_OUT = 6;
        private static final int WIGGLE_IN = 7;
        private final FlowerCollectPlan collect;
        /** POLLEN this collect takes: what the plan says the FLOWER still holds, as many as fit. */
        private final int take;
        private Mover move;
        private final FlowerSeat seat = FlowerSeat.seat();
        private int stage = MOVE;
        /** Wiggles still to do after this one. */
        private int wigglesLeft;
        private double stageSec;
        private Pose2 extendPose;
        private double startDepthIn;
        // depth (in) at the back wall after the first drive in: each wiggle pushes back in to here
        private double wallDepthIn;
        /** A wiggle's push in counts as back at the wall within this (in). */
        private static final double WIGGLE_WALL_TOL_IN = 0.25;
        /** Deepest point more than this (in) short of the planned end: the "collected" line says probably fewer POLLEN. */
        private static final double SHORT_OF_PLAN_IN = 0.5;
        // the deepest point (in) reached in this collect
        private double deepestIn = Double.POSITIVE_INFINITY;
        // wiggles and shovel jogs of this collect: all of them, or one each for a SHORT collect (late, to still fit)
        private int wiggles = cfg.collect.wiggleCount;
        // planned time (s) of everything after this collect, with the park margin
        private double afterSec;
        // true once time ran short and the robot backed out early
        private boolean cutShort;
        private int jogs = cfg.collect.jogCount;
        private FlowerCollect.Stall stall;
        /** When (s) the shovel started out during the SEAT; NaN = not yet. */
        private double earlyOutSec = Double.NaN;
        /** True once a stuck back-out was recorded (it is recorded once, then the robot keeps trying). */
        private boolean stuckOut;
        /** True if the park guard cut the collect before the drive in: nothing taken, the shovel stows as soon as it is clear. */
        private boolean stowAtOnce;

        FlowerCollectRunner(RouteAnalysis.StepInfo info) {
            FlowerCollectPlan c = info.collect;
            // planned time (s) of the steps after this one, plus the park margin: the real drive to PARK after it is a little slower
            // than planned, so a collect that only just fits would leave the PARK drive short when the clock stops
            // an optional collect later (no volley after it, POLLEN for TELEOP) is skipped if late, so it never shortens this one
            double after = secondsToParkAfter(info) - optionalSecondsAfter(info.index) + cfg.lateVolleyParkMarginSec;
            this.afterSec = after;
            if (c == null) {
                fail("no FLOWER is near the target point of this step: nothing is collected");
            } else if (held > 0) {
                fail("the robot still holds " + held + " POLLEN: a FLOWER collect needs an empty robot (G407, a FLOWER holds 4), so it is skipped");
                c = null;
            } else if (now + info.durationSec + after > cfg.clockStopSec) {
                double shortSec = info.durationSec - plan.timing().collectShortSavingSec(c);
                if (now + shortSec + after <= cfg.clockStopSec) {
                    // a SHORT collect (one wiggle, one jog) still fits: better than none
                    wiggles = 1;
                    jogs = Math.min(1, cfg.collect.jogCount);
                    event(index + 1, String.format(Locale.ROOT, "only %.1f s left: a SHORT FLOWER collect (%.1f s, one wiggle and one jog)"
                            + " instead of the full one (%.1f s)", cfg.clockStopSec - now, shortSec, info.durationSec));
                } else {
                    fail(String.format(Locale.ROOT, "only %.1f s left, the FLOWER collect (%.1f s, short %.1f s) and the rest (%.1f s) do not fit:"
                            + " the collect is skipped so the robot still parks", cfg.clockStopSec - now, info.durationSec, shortSec, after));
                    c = null;
                }
            }
            this.collect = c;
            this.take = Math.max(0, Math.min(cfg.capacity - held, info.pollenAfter - info.pollenBefore));
            if (collect != null) {
                // stopped close by (ARRIVE_LOOSE_IN, 4 in) also counts: the SEAT slides it onto the spot, and the check after the
                // SEAT allows no drive in unless the robot is within FLOWER_LINEUP_TOL_IN (1 in) of the spot
                move = new Mover(spot(), new Arrival(cfg.flowerLineUpTolIn, cfg.turnDoneDeg, cfg.arriveSpeedInS, cfg.arriveLooseIn),
                        cfg.turnDoneDeg);
                phase = Phase.FLOWER_LINE_UP;
                doing = "moving to the spot centered in front of FLOWER " + (collect.flower + 1);
            }
        }

        @Override
        public boolean tick(Outputs out) {
            if (collect == null) {
                return true;
            }
            if (parkNow && (stage == MOVE || stage == SEAT) && shovelFlower < 0) {
                event(index + 1, "park guard: the FLOWER collect is cut before the shovel went out");
                holdPose = here();
                return true;
            }
            if (parkNow && !cutShort && (stage == SEAT || stage == EXTEND)) {
                // the shovel is (going) out but the robot is still outside the FLOWER: no drive in, nothing taken. It backs straight
                // out until the front is CLEAR_BEFORE_STOW_IN from the plate (at once if it is) and the shovel stows there.
                cutShort = true;
                stowAtOnce = true;
                event(index + 1, "park guard: the FLOWER collect is cut before the drive in: the shovel stows once clear");
                startStraight(BACK_OUT, "park guard: backing out until clear, then the shovel stows");
                phase = Phase.FLOWER_BACK_OUT;
                return tick(out);
            }
            if (parkNow && !cutShort && stage == DRIVE_IN) {
                // not at the back wall yet: back straight out at once and count none (any it took stay uncounted: no more pick-ups run)
                cutShort = true;
                event(index + 1, String.format(Locale.ROOT, "park guard: FLOWER %d backs out before the back wall: no POLLEN counted",
                        collect.flower + 1));
                startStraight(BACK_OUT, "backing straight out slowly with the intake on");
                phase = Phase.FLOWER_BACK_OUT;
                return tick(out);
            }
            if (parkNow && !cutShort && (stage == WIGGLE_OUT || stage == WIGGLE_IN)) {
                return backOutEarly(out);     // in the FLOWER: back straight out at once
            }
            switch (stage) {
                case MOVE:
                    if (!move.tick(out)) {
                        return false;
                    }
                    if (move.timedOut()) {
                        fail("could not reach the FLOWER collect spot in time: the collect is skipped");
                        holdPose = here();
                        return true;
                    }
                    next(SEAT, "seating on the collect spot, slowly");
                    return tick(out);
                case SEAT: {
                    // slows down near the spot and brakes, so the shovel goes out centered and from rest
                    double[] a = seat.power(now, pose, spot(), BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN);
                    // within EARLY_OUT_IN the swing (4.42 in past the front) stays clear of the plate: the shovel starts out while it seats
                    if (Double.isNaN(earlyOutSec) && pose.distanceTo(spot()) <= FlowerCollect.earlyOutIn(cfg.collect.standoffIn, cfg.collect.frontExtentIn)
                            && Angles.distance(pose.heading, spot().heading) <= Math.toRadians(cfg.turnDoneDeg)) {
                        earlyOutSec = now;
                        shovelFlower = collect.flower;
                    }
                    if (!seat.seated() && now - stageSec < cfg.flowerSeatMaxSec) {
                        out.drive = DriveCommand.robot(pose, a[0], a[1], a[2]);
                        return false;
                    }
                    if (pose.distanceTo(spot()) > cfg.flowerLineUpTolIn
                            || Angles.distance(pose.heading, spot().heading) > Math.toRadians(cfg.turnDoneDeg)) {
                        // too far from the spot: no drive in. A shovel not yet out stays in; one that started out in the SEAT
                        // backs straight out with the robot until clear, then stows (nothing taken)
                        boolean shovelStarted = !Double.isNaN(earlyOutSec);
                        fail(String.format(Locale.ROOT, "not on the FLOWER collect spot after seating (%.1f in off): the collect is skipped%s",
                                pose.distanceTo(spot()), shovelStarted ? ", the robot backs straight out until clear, then the shovel stows" : ""));
                        if (shovelStarted) {
                            cutShort = true;
                            stowAtOnce = true;
                            startStraight(BACK_OUT, "not on the spot: backing out until clear, then the shovel stows");
                            phase = Phase.FLOWER_BACK_OUT;
                            return tick(out);
                        }
                        holdPose = here();
                        return true;
                    }
                    extendPose = here();
                    shovelFlower = collect.flower;
                    next(EXTEND, "putting the shovel out, standing still");
                    phase = Phase.FLOWER_EXTEND;
                    return tick(out);
                }
                case EXTEND:
                    // a swing begun in the SEAT counts
                    if (now - (Double.isNaN(earlyOutSec) ? stageSec : Math.min(stageSec, earlyOutSec)) < cfg.collect.extendSec) {
                        out.drive = DriveCommand.hold(extendPose);
                        return false;
                    }
                    startStraight(DRIVE_IN, "driving straight in slowly with the intake on");
                    phase = Phase.FLOWER_DRIVE_IN;
                    return tick(out);
                case DRIVE_IN: {
                    double depth = depth();
                    // the longest drive in, and never past the planned end (front at the plate edge), whichever comes first
                    double gap = FlowerCollect.gapIn(plan.field(), collect.flower, pose, cfg.collect.frontExtentIn, cfg.collect.plateEdgeFromWallIn);
                    boolean limit = startDepthIn - depth >= cfg.collect.driveInMaxIn
                            || gap <= cfg.collect.standoffIn - cfg.collect.driveInMaxIn;
                    if (limit || stall.stalled(now, depth, -1.0)) {
                        next(COLLECT, "waiting at the back wall with the intake on");
                        phase = Phase.FLOWER_COLLECT;
                        return tick(out);
                    }
                    straight(out, cfg.collect.driveInPower);
                    return false;
                }
                case COLLECT:
                    if (timeShort()) {
                        return backOutEarly(out);
                    }
                    if (now - stageSec < Math.max(cfg.collect.collectSec, FlowerCollect.jogSec(jogs, cfg.collect.jogHalfSec))) {
                        out.drive = DriveCommand.robot(pose, 0.0, 0.0, 0.0);
                        out.intakeOn = true;
                        // jog the shovel up and down at the start of the wait to shake the POLLEN loose
                        shovelLift = FlowerCollect.jogLifted(now - stageSec, jogs, cfg.collect.jogHalfSec);
                        return false;
                    }
                    if (cfg.collect.wiggleIn > 0.0) {
                        if (timeShort(plan.timing().collectWiggleSeconds(collect, false))) {
                            return backOutEarly(out);     // no time for even one wiggle: back out now
                        }
                        wallDepthIn = depth();
                        wigglesLeft = Math.max(1, wiggles) - 1;
                        startStraight(WIGGLE_OUT, "wiggling: backing up a little with the intake on");
                        return tick(out);
                    }
                    return collected(out);
                case WIGGLE_OUT:
                    // back wiggleIn (or stuck), then push in again
                    if (depth() - startDepthIn >= cfg.collect.wiggleIn || stall.stalled(now, depth(), 1.0)) {
                        startStraight(WIGGLE_IN, "wiggling: pushing in again with the intake on");
                        return tick(out);
                    }
                    straight(out, -cfg.collect.drivePower);
                    return false;
                case WIGGLE_IN:
                    if (depth() > startDepthIn) {
                        // still coasting out after the turn-around: measure the push in from the farthest point
                        startDepthIn = depth();
                        stall.start(startDepthIn, now);
                    }
                    // all the way back in under the FLOWER (the depth of the first drive in), or until the back wall stops it
                    // (the deeper of the first drive in and the planned end: a first drive in that stopped short on the base is not the limit)
                    if (depth() <= Math.min(wallDepthIn, plannedEndDepth()) + WIGGLE_WALL_TOL_IN || stall.stalled(now, depth(), -1.0)) {
                        if (wigglesLeft > 0 && timeShort(plan.timing().collectWiggleSeconds(collect, false))) {
                            return backOutEarly(out);
                        }
                        if (wigglesLeft > 0) {
                            wigglesLeft--;
                            startStraight(WIGGLE_OUT, "wiggling again: backing up a little with the intake on");
                            return tick(out);
                        }
                        return collected(out);
                    }
                    straight(out, cfg.collect.drivePower);
                    return false;
                default: {
                    double gap = FlowerCollect.gapIn(plan.field(), collect.flower, pose, cfg.collect.frontExtentIn, cfg.collect.plateEdgeFromWallIn);
                    if (gap >= cfg.collect.clearIn) {
                        shovelFlower = -1;      // clear of the FLOWER: the next step starts now
                        // the shovel stays down a moment to pull the last POLLEN in (not after a cut that took none)
                        shovelDownUntilSec = now + (stowAtOnce ? 0.0 : cfg.shovelStowDelaySec);
                        holdPose = here();
                        return true;
                    }
                    if (depth() < startDepthIn) {
                        // still rolling in after the wiggle's push: measure the back out from the deepest point
                        startDepthIn = depth();
                        stall.start(startDepthIn, now);
                    }
                    if (stall.stalled(now, depth(), 1.0) && !stuckOut) {
                        // recorded once; it keeps backing out: the next step would drag the shovel sideways through the FLOWER
                        stuckOut = true;
                        fail("stuck backing out of FLOWER " + (collect.flower + 1) + ": it keeps backing out, the next step waits until it is clear");
                    }
                    straight(out, -cfg.collect.drivePower);
                    return false;
                }
            }
        }

        /** The POLLEN are in (assumed: the next volley's hopper check corrects the count): count them and back out. */
        private boolean collected(Outputs out) {
            held += take;
            double shortIn = deepestIn - plannedEndDepth();
            event(index + 1, String.format(Locale.ROOT, "collected %d POLLEN from FLOWER %d (assumed): holds %d; deepest %.1f in, %s", take,
                    collect.flower + 1, held, deepestIn, shortIn > SHORT_OF_PLAN_IN
                            ? String.format(Locale.ROOT, "%.1f in SHORT of the planned end: probably fewer POLLEN", shortIn) : "reached the planned end"));
            startStraight(BACK_OUT, "backing straight out slowly with the intake on");
            phase = Phase.FLOWER_BACK_OUT;
            return tick(out);
        }

        /**
         * Seconds (s) of the back-out still to go if cut now: the planned back-out time for the part of its length still to go, until
         * the front is CLEAR_BEFORE_STOW_IN from the plate (0 if it already is, e.g. still outside before the drive in).
         */
        double backOutLeftSec() {
            double all = plan.timing().collectBackOutSeconds(collect);
            double length = collect.backOut.length();
            double gap = FlowerCollect.gapIn(plan.field(), collect.flower, pose, cfg.collect.frontExtentIn, cfg.collect.plateEdgeFromWallIn);
            return length > 1e-6 ? all * Math.min(1.0, Math.max(0.0, cfg.collect.clearIn - gap) / length) : 0.0;
        }

        /** POLLEN a cut now still counts: at the back wall, not backed out yet (backOutEarly counts them; a cut drive in counts none). */
        int addsWhenCut() {
            return !cutShort && (stage == COLLECT || stage == WIGGLE_OUT || stage == WIGGLE_IN) ? take : 0;
        }

        private void next(int nextStage, String what) {
            stage = nextStage;
            stageSec = now;
            doing = what;
            // in the match log: each stage with how deep the robot is (center from the FLOWER's wall, in)
            boolean known = pose != null && collect != null;
            event(index + 1, String.format(Locale.ROOT, "FLOWER %d: %s (depth %.1f in, %.1f in to the robot's left of center)",
                    collect != null ? collect.flower + 1 : 0, what, known ? depth() : Double.NaN,
                    known ? -plan.field().flowerLateral(collect.flower, new Point2(pose.x, pose.y)) : Double.NaN));
        }

        /** Starts a straight move in or out: progress is measured from here. */
        private void startStraight(int nextStage, String what) {
            next(nextStage, what);
            startDepthIn = depth();
            // a wiggle's back-up starts from a stop against the FLOWER: give it longer before it counts as stuck
            // a wiggle or the back out starts from a stop against the FLOWER: the longer stuck time (else it ends at once)
            stall = new FlowerCollect.Stall(cfg.collect.progressIn, nextStage == DRIVE_IN ? cfg.collect.stallSec : cfg.collect.wiggleStallSec);
            stall.start(startDepthIn, now);
        }

        /** Sideways trim (in, + = the robot's right) for this FLOWER: odometry drift (Shovel.COLLECT_FLOWER*_RIGHT_TRIM_IN, live). */
        private double rightTrimIn() {
            int f = collect.flower % 2;      // RED uses FLOWERs 0/1, BLUE 2/3: same trim for FLOWER 1 and 2 on both
            return f == 0 ? BioBuzzConstants.Shovel.COLLECT_FLOWER1_RIGHT_TRIM_IN : BioBuzzConstants.Shovel.COLLECT_FLOWER2_RIGHT_TRIM_IN;
        }

        /** The collect spot moved sideways by the trim. */
        private Pose2 spot() {
            return FlowerCollect.onLine(plan.field(), collect.flower, collect.spot, rightTrimIn());
        }

        /**
         * True if backing out now and the rest of the route (planned, with the park margin) would just fit the AUTO clock: the plan's
         * collect time can be short of the field's, so the robot backs out early rather than miss PARK.
         */
        private boolean timeShort() {
            return timeShort(0.0);
        }

        /** The same, with {@code moreSec} (s) more first (e.g. one more wiggle). */
        private boolean timeShort(double moreSec) {
            return !cutShort && (parkNow || now + moreSec + plan.timing().collectBackOutSeconds(collect) + afterSec > cfg.clockStopSec);
        }

        /** Time is short: no more waiting or wiggles, back out now (the POLLEN collected so far count). */
        private boolean backOutEarly(Outputs out) {
            cutShort = true;
            event(index + 1, String.format(Locale.ROOT, "%.1f s left: FLOWER %d backs out now (no more wait or wiggles) so the robot still parks",
                    cfg.clockStopSec - now, collect.flower + 1));
            return collected(out);
        }

        /** Robot center out from the FLOWER's wall (in); also keeps the deepest point of this collect. */
        private double depth() {
            double d = FlowerCollect.depthIn(plan.field(), collect.flower, pose);
            deepestIn = Math.min(deepestIn, d);
            return d;
        }

        /** Depth (in) where the first drive in ends at the latest. */
        private double plannedEndDepth() {
            return FlowerCollect.plannedEndDepthIn(cfg.collect.frontExtentIn, cfg.collect.plateEdgeFromWallIn, cfg.collect.standoffIn,
                    cfg.collect.driveInMaxIn);
        }

        /** Straight in (+) or out (-) at {@code forward} power, kept centered and square, shovel out and intake on. */
        private void straight(Outputs out, double forward) {
            double[] p = FlowerCollect.straightPower(plan.field(), collect.flower, pose, forward, cfg.collect.centerKpPerIn,
                    cfg.collect.headingKpPerDeg, rightTrimIn(), cfg.collect.centerMinPower);
            out.drive = DriveCommand.robot(pose, p[0], p[1], p[2]);
            out.intakeOn = true;
        }
    }

    // ---- SHOOT -----------------------------------------------------------------------------------------------------------

    private enum Stage { MOVE, CONFIRM, FIRE }

    /** The camera's range may differ from the route's by this much (in) before the volley logs a check-the-camera line. */
    private static final double CAMERA_RANGE_CHECK_IN = 3.0;
    /** A tiny first DRIVE leg (settle off the start) must get within this share (0-1) of its length to count as arrived. */
    private static final double SHORT_LEG_TOL_SHARE = 0.25;
    /** A first DRIVE leg shorter than this (in) is a settle move (only M^2's today). */
    private static final double SETTLE_LEG_MAX_IN = 6.0;

    /**
     * Planned seconds (s) of the FLOWER collects and GARDEN pick-ups after this volley that the robot may drop to keep it: only when
     * the WAIT_FOR_TIP before it gives up by the end of AUTO ({@code giveUpByAutoEnd}). A late volley there runs on, and the pick-up
     * runner then skips the pick-up so the robot still parks. 0 otherwise.
     */
    private double releaseSecondsAfterLateVolley(RouteAnalysis.StepInfo shoot) {
        boolean byAutoEnd = false;
        for (int j = shoot.index - 1; j >= 0; j--) {
            Step s = plan.step(j).step;
            if (s instanceof Step.WaitForTip) {
                byAutoEnd = ((Step.WaitForTip) s).giveUpByAutoEnd();
                break;
            }
        }
        double sec = 0.0;
        for (int j = shoot.index + 1; byAutoEnd && j < plan.steps().size(); j++) {
            RouteAnalysis.StepInfo next = plan.step(j);
            boolean garden = next.step instanceof Step.Intake && ((Step.Intake) next.step).source() == IntakeSource.GARDEN;
            if (next.collect != null || garden) {
                sec += next.durationSec;
            }
        }
        return sec;
    }

    private final class ShootRunner implements Runner {
        private final Step.Shoot step;
        private final RouteAnalysis.StepInfo info;
        private final Side target;
        private final double startSec;
        /**
         * Route time (s) the step gives up: the step time-out, or earlier so LEAVE and PARK still fit before the clock stops.
         * A tipping volley is not cut early before its tipNeeded POLLEN are fired (except the no-tip volley, a bonus shot).
         */
        private final double endBySec;
        private final int volley;
        private String skipReason = "";
        private Stage stage = Stage.FIRE;
        private Mover mover;
        /** The controller's last approach (by identity) and its speed limits. */
        private List<double[]> followWaypoints;
        private LegMotion followMotion;
        /** Where the robot stands for the volley when the step moves it there (the step's pose, or the planner's). */
        private Pose2 standPose;
        private boolean confirmNeeded;
        private TipWait wait;
        private AutoShootController controller;

        /** True if a park guard cut now lets it go on: a tipping volley still short of its tip POLLEN, loaded with all of them. */
        boolean goesOnWhenCut() {
            return skipReason.isEmpty() && canTip() && info.tipped && !noTipVolley && tipShotsLeft() > 0;
        }

        /** True if the robot holds the POLLEN the tip needs ({@code held} counts down only when the volley ends). */
        private boolean canTip() {
            return held >= guardTipShots;
        }

        /** Shots fired so far in this volley. */
        int shotsFired() {
            return controller == null ? 0 : controller.shotsFired();
        }

        /** Shots still to fire before the tip once the park guard cuts (0 if none). */
        int tipShotsLeft() {
            return Math.max(0, guardTipShots - (controller == null ? 0 : controller.shotsFired()));
        }

        /** True once the volley feeds (or is done), or holds a "stay here" pose: an odometry reset now would move the robot. */
        boolean resetUnsafe() {
            if (controller == null) {
                return false;
            }
            AutoShootController.State s = controller.state();
            return s == AutoShootController.State.FEED || s == AutoShootController.State.DONE || controller.holdingInPlace();
        }
        private boolean primed;
        /** True once the camera range was compared with the route's range (logged at most once per volley). */
        private boolean rangeChecked;
        /** The pre-spin speed (ticks/s) kept until the shooting sequence sets its own; NaN if the steps before did not pre-spin. */
        private double keepTps = Double.NaN;
        /**
         * True for a volley only for "no tip seen" ({@link AutoRoute#giveUpOnly}): it fires only after the camera itself sees its cell UP
         * and steady, never on the start belief (the partner may have tipped it while our camera missed it, G417).
         */
        private final boolean noTipVolley;
        /** The tracker's change count when the volley began: a tip seen during it is not a disagreement of the HIVE count. */
        private final int changesAtStart = tracker.changeCount();
        /**
         * POLLEN a tipping volley fires before the park guard may cut it: what our count of its cell still needs if that is the UP
         * cell (a volley the guard cut before it fired fewer), else the plan's. On plan the same as the plan's.
         */
        private final int guardTipShots;

        ShootRunner(Step.Shoot step, RouteAnalysis.StepInfo info) {
            this.step = step;
            this.info = info;
            this.target = info.targetSide;
            this.startSec = now;
            // The latest end that still fits the planned rest of the route before the clock stops (s). The safety margin counts as
            // usable here: the planned times are not measured yet, so a cut by the margin could throw away a tip-capable volley.
            // Minus a small park margin: after a cut the robot drives to PARK from where it really stands, a little slower than planned
            // (a FLOWER collect after it asks for the same margin, so a volley that ends by this time still leaves it room).
            double release = releaseSecondsAfterLateVolley(info);
            double margin = cfg.lateVolleyParkMarginSec;
            // + the FLOWER collects after the last volley: optional, skipped at run time when they no longer fit, so the park still fits
            double latestEndSec = info.endSec() + Math.max(0.0, cfg.clockStopSec - plan.totalSeconds() - margin) + release
                    + optionalSecondsAfter(info.index);
            if (step.hasEndBy()) {
                // the route's own end-by time (s), e.g. so the robot leaves before a partner's shot can tip the cell over it
                latestEndSec = Math.min(latestEndSec, step.endBySec());
            }
            this.endBySec = Math.min(startSec + cfg.shootStepTimeoutSec, latestEndSec);
            this.volley = Math.min(step.count(), held);
            this.noTipVolley = route.giveUpOnly(info.index);
            this.guardTipShots = target == fill.upSide() && fill.stillNeeded() >= 0 ? Math.max(1, fill.stillNeeded()) : info.tipNeeded;
            phase = Phase.SHOOTING;
            if (volley <= 0) {
                skipReason = "the robot holds no POLLEN, so there is nothing to shoot";
            } else if (noTipVolley && cameraDead()) {
                skipReason = "the camera is not working (" + frame.status + "), so the robot cannot see whether the " + target + " cell is still up "
                        + "(the partner may have tipped it): not firing on the start belief (no camera, no shot)";
            } else if (info.tipDependent) {
                if (tipFailed) {
                    skipReason = "the HIVE tip this volley needs was never confirmed by the camera (no camera, no shot)";
                } else if (cameraDead()) {
                    skipReason = "the camera is not working (" + frame.status + "), so the tip this volley needs cannot be confirmed (no camera, no shot)";
                    markTipFailed();
                }
            } else if (tracker.upSide() != target) {
                skipReason = "the robot believes the " + tracker.upSide() + " cell is up now, not the " + target + " cell the route shoots at: not firing at a cell that may face down (G417)";
            }
            if (skipReason.isEmpty() && !info.tipDependent && !info.targetWasUp) {
                // TOP-UP: our own earlier volley tipped this cell down, so only a camera that has seen it UP again can clear a shot (G417).
                // The first volley needs none: the cell starts up.
                if (cameraDead()) {
                    skipReason = "the camera is not working (" + frame.status + "), so the robot cannot know whether the " + target + " cell is still up: not firing at a cell the plan says has tipped (no camera, no shot)";
                } else if (!tracker.cameraConfirmed()) {
                    skipReason = "the camera has not seen the " + target + " cell up, and the plan says it has tipped: not firing at it (G417)";
                }
            }
            if (!skipReason.isEmpty()) {
                return;
            }
            if (step.poseOrNull() != null) {
                Pose2 p = step.poseOrNull();
                mover = new Mover(p, cfg.handoffIn, cfg.handoffDeg, cfg.handoffSpeedInS);
                standPose = p;
                stage = Stage.MOVE;
                phase = Phase.MOVING;     // SHOOTING once it stands there (fire())
                doing = "driving to the shooting pose " + p;
            } else if (info.tipDependent) {
                // The cell that comes up is on the far side of the HIVE: drive there by the planner's route, wait for the camera.
                ScoringPlanner.Solution sol = planner.solve(pose, field.cell(alliance, target));
                if (!sol.ok()) {
                    skipReason = "the planner found no place to shoot the " + target + " cell from";
                    return;
                }
                DriveCommand cmd = DriveCommand.waypoints(sol.waypoints, sol.pose, sol.turnHoldIn, sol.turnSettleIn,
                        motion(DrivePath.straight(here(), sol.pose), 1.0));
                mover = new Mover(sol.pose, cmd, new Arrival(cfg.handoffIn, cfg.handoffDeg, cfg.handoffSpeedInS), cfg.handoffDeg);
                standPose = sol.pose;
                stage = Stage.MOVE;
                phase = Phase.MOVING;
                doing = "driving to the " + target + " cell";
            } else {
                doing = "aiming";
            }
            // a no-tip volley always waits for the camera to see its cell UP and steady first
            confirmNeeded = (info.tipDependent && !(waitConfirmedSide == target && tracker.upSide() == target)) || noTipVolley;
            if (plan.preSpinVolleyIndex(info.index - 1) == info.index) {
                keepTps = preSpinTps(info.index - 1);   // the flywheel already spins: do not let it slow down before the volley
            }
        }

        @Override
        public boolean tick(Outputs out) {
            if (!skipReason.isEmpty()) {
                gate.close();             // no volley: the gate stays closed
                event(index + 1, "volley skipped: " + skipReason);
                if (info.tipDependent || noTipVolley) {
                    // a skipped volley that needed the tip (or the camera) is a problem worth showing (a volley with nothing left to shoot is not)
                    failures.add("step " + (index + 1) + ": volley skipped: " + skipReason);
                }
                holdPose = here();
                return true;
            }
            int shots = controller == null ? 0 : controller.shotsFired();
            // A volley the plan says tips the HIVE is not cut late before the tip's POLLEN are out (the AUTO clock still stops it).
            // Not the no-tip volley: it is a bonus shot, so its end-by time still cuts it and the robot goes on to PARK.
            boolean tipStillToFire = info.tipped && !noTipVolley && shots < info.tipNeeded;
            boolean stepTimedOut = now - startSec > cfg.shootStepTimeoutSec;
            boolean lateCut = now > endBySec && !tipStillToFire;
            // the park guard: a loaded tipping volley goes on until our count of its cell says it tips
            boolean guardCut = parkNow && !(info.tipped && !noTipVolley && shots < guardTipShots && canTip());
            if (stepTimedOut || lateCut || guardCut) {
                if (stepTimedOut) {
                    fail("the shoot step took longer than " + cfg.shootStepTimeoutSec + " s: given up after " + shots + " shot(s)");
                } else if (!lateCut) {
                    fail("the park guard cut the volley after " + shots + " shot(s) so the robot still parks");
                } else {
                    fail(String.format(Locale.ROOT, step.hasEndBy() && endBySec >= step.endBySec() - 1e-9
                                    ? "the volley ran past %.1f s, the latest this route allows for it: given up after %d shot(s)"
                                    : "the volley ran past %.1f s, the latest that still leaves time for LEAVE and PARK: given up after %d shot(s)",
                            endBySec, shots));
                }
                return endVolley(shots);
            }
            spin(out, keepTps);
            if (stage == Stage.MOVE) {
                if (!mover.tick(out)) {
                    gate.close();         // driving to the spot: the gate stays closed
                    return false;
                }
                if (mover.timedOut()) {
                    fail("did not reach the shooting pose in time: the shooting sequence plans from where the robot is");
                    holdPose = here();
                    standPose = null;     // the planner picks the spot from here
                } else {
                    holdPose = standPose;  // wait here for the camera (the move's target pose, not where the robot came from)
                }
                if (confirmNeeded) {
                    startConfirm();
                } else {
                    stage = Stage.FIRE;
                    doing = "aiming";
                }
            }
            if (stage == Stage.CONFIRM) {
                out.drive = DriveCommand.hold(holdPose);
                TipWait.Outcome outcome = wait.update(now, frame, views);
                if (outcome == TipWait.Outcome.WAITING) {
                    // waiting still with the flywheel pre-spinning: it may open (not if the camera turns the robot next)
                    gateWhileWaiting(out, keepTps, holdPose, info.cameraTurnsAfterWait);
                    phase = Phase.CONFIRMING_TIP;
                    doing = String.format(Locale.ROOT, "waiting for the camera to see the %s cell up and steady: %s", target, wait.why(now));
                    return false;
                }
                if (outcome == TipWait.Outcome.GAVE_UP) {
                    markTipFailed();
                    gate.close();
                    fail("the camera never confirmed the " + target + " cell up in time (" + wait.why(now) + "): the volley is skipped");
                    holdPose = here();
                    return true;
                }
                event(index + 1, "the camera has seen the " + target + " cell up and steady");
                stage = Stage.FIRE;
            }
            return fire(out);
        }

        private void startConfirm() {
            // Latest route time, s, the camera may confirm and still fit the volley and the rest of the route.
            // a FLOWER collect with no volley after it is optional (POLLEN for TELEOP): it is skipped if late, so it never shortens this wait
            double deadline = cfg.timeBudgetSec - plan.totalSeconds() + info.launchSec + optionalSecondsAfter(info.index);
            wait = new TipWait(new TipConfirmation(tracker, target, TipConfirmation.Config.fromConstants()), deadline);
            phase = Phase.CONFIRMING_TIP;
            doing = "waiting for the camera to see the " + target + " cell up and steady";
            stage = Stage.CONFIRM;
        }

        private boolean fire(Outputs out) {
            phase = Phase.SHOOTING;
            if (controller == null) {
                AutoShootController.Config c = AutoShootController.Config.fromConstants();
                c.maxShots = volley;
                // Camera-first AIM: while the camera sees the UP cell it turns the robot onto it. The route decides WHERE to stand
                // (checked poses, some against a wall), so the camera only turns, never drives; a leash sends the robot back to the
                // planned pose if the camera pulls it too far (CameraServo.LEASH_*).
                c.cameraServo = BioBuzzConstants.CameraServo.ENABLED;
                c.cameraOnly = false;
                c.servoMove = false;
                c.standPose = standPose;   // shoot from the route's pose; null (no pose in the step) = the planner picks
                c.headingTrimMaxDeg = Math.min(c.headingTrimMaxDeg, c.servoLeashTurnDeg);
                // AUTO has no driver, so it never guesses the other cell: a camera that sees no tags ends the volley with a problem line.
                c.maxUnseenFlips = 0;
                // The first volley at the cell that is UP from the match start needs no camera (the plan and the rules say so). If the
                // camera works but sees no tags for hiveUnseenFlipSec (s), go on as with no camera. Any tip it did see ends this.
                // Never for a no-tip volley: the partner may have tipped that cell while our camera missed it.
                c.trustStartBeliefIfBlind = !info.tipDependent && !noTipVolley && info.targetWasUp && !anyShotFired && tracker.changeCount() == 0;
                controller = new AutoShootController(alliance, field, planner, table, tracker, c);
            }
            AutoShootController.Inputs ci = new AutoShootController.Inputs();
            ci.nowSec = now;
            ci.shootHeld = primed;       // the controller must see the button up once before a press
            ci.pose = pose;
            ci.speedInS = cur.speedInS;
            ci.omegaRadS = cur.omegaRadS;
            // A Pinpoint fault or no speed this loop: the gate does not trust the speeds (it opens only at speed).
            ci.motionKnown = motionKnown();
            ci.poseTrusted = true;
            ci.flywheelTps = cur.flywheelTps;
            ci.frame = frame;
            ci.views = views;
            ci.stickMagnitude = 0.0;
            AutoShootController.Outputs co = controller.update(ci);
            shooterLine = String.format(Locale.ROOT, "%.0f / %.0f tps, at speed %s, gate %s", cur.flywheelTps, co.flywheelTargetTps,
                    co.flywheelAtSpeed ? "yes" : "no", gateText(co));
            checkCameraRange(co);
            if (!primed) {
                // The button-up loop closed the controller's own gate; from now on it uses the run's gate, which may already be
                // open from the wait (it is not closed and opened again).
                primed = true;
                controller.shareGate(gate);
                out.drive = DriveCommand.hold(holdPose);
                spin(out, keepTps);
                gateWhileWaiting(out, keepTps, holdPose, info.cameraTurnsAfterWait);
                return false;
            }
            if ((info.tipDependent || noTipVolley) && cameraDead()) {
                fail("the camera stopped working during a volley that " + (noTipVolley ? "needs it to see the cell up" : "depends on a tip")
                        + ": the volley is stopped (no camera, no shot)");
                return endVolley(co.shotsFired);
            }
            if (co.targetSide != null && co.targetSide != target) {
                if (tracker.cameraConfirmed()) {
                    event(index + 1, "the camera saw the HIVE tip: the volley ends after " + co.shotsFired + " shot(s) (the other cell is up now)");
                } else {
                    event(index + 1, "the robot changed its mind about which cell is up (the camera did not confirm it): the volley ends after "
                            + co.shotsFired + " shot(s)");
                }
                return endVolley(co.shotsFired);
            }
            if (co.state == AutoShootController.State.FAULT) {
                fail("the shooting sequence stopped: " + controller.faultText());
                return endVolley(co.shotsFired);
            }
            if (co.state == AutoShootController.State.DONE) {
                if (co.shotsFired == 0) {
                    // Nothing counted: a problem line that says which gate kept the feeder off (or that the gate was open).
                    AutoShootController.Refusal why = controller.lastRefusal();
                    fail(why == AutoShootController.Refusal.NONE
                            ? "the volley ended with 0 shots although the gate was open: hopper empty, or the shot counter missed the balls"
                            : "the volley ended with 0 shots (last gate refusal: " + why + ")");
                } else {
                    event(index + 1, "volley done: " + co.shotsFired + " shot(s)");
                }
                boolean empty = controller.endedEmpty() && co.shotsFired < held;
                endVolley(co.shotsFired);
                if (empty) {
                    // the hopper ran empty: a ball the dip counter missed is gone too (no ball sensor), so it holds none
                    event(index + 1, "the hopper ran empty after " + co.shotsFired + " counted shot(s): the robot holds 0, not " + held);
                    held = 0;
                }
                return true;
            }
            doing = co.message + (!Double.isNaN(co.rangeIn) ? String.format(Locale.ROOT, " (%d/%d shots, range %.1f in)", co.shotsFired, volley, co.rangeIn) : "");
            switch (co.driveMode) {
                case FOLLOW:
                    if (co.waypoints != followWaypoints) {
                        // a new approach from the volley's controller: its speed limits, worked out once
                        followWaypoints = co.waypoints;
                        followMotion = pose.distanceTo(co.holdPose) > 1e-6 ? motion(DrivePath.straight(here(), co.holdPose), 1.0) : null;
                    }
                    out.drive = DriveCommand.waypoints(co.waypoints, co.holdPose, co.turnHoldIn, co.turnSettleIn, followMotion);
                    break;
                case HOLD:
                    out.drive = DriveCommand.hold(co.holdPose);
                    break;
                case ROBOT:
                    out.drive = DriveCommand.robot(pose, co.cmdForward, co.cmdStrafe, co.cmdTurn);
                    break;
                default:
                    out.drive = DriveCommand.hold(holdPose);
                    break;
            }
            out.flywheelTps = co.flywheelTargetTps;
            boolean aiming = co.state == AutoShootController.State.PLAN || co.state == AutoShootController.State.APPROACH
                    || co.state == AutoShootController.State.ALIGN;
            if (aiming && co.flywheelTargetTps <= cfg.idleFlywheelTps) {
                spin(out, keepTps);       // a pre-spun flywheel keeps its speed while the robot aims; feeding still waits for the measured speed
            }
            // a tip volley never feeds on a bad camera frame (no camera, no shot); it ends only once the camera stays bad (cameraDead)
            out.feederOn = co.feederOn && !((info.tipDependent || noTipVolley) && !frame.usable());
            // a no-tip volley feeds only while the camera sees its cell, not facing down (a late partner tip may bring it down)
            out.feederOn &= !noTipVolley || targetSeenUp();
            out.gateOpen = co.gateOpen;
            gateKept = true;              // the shooting sequence looks after the gate now
            return false;
        }

        /** True if this frame shows tags of the cell this volley fires at, and that cell does not face down. */
        private boolean targetSeenUp() {
            for (ClusterView v : views) {
                if (v.cell.alliance == alliance && v.cell.side == target && v.orientation != ClusterView.Orientation.DOWN) {
                    return true;
                }
            }
            return false;
        }

        /** The gate part of the Shooter line: the refusal in FEED, else what the volley is doing. */
        private String gateText(AutoShootController.Outputs co) {
            if (co.state != AutoShootController.State.FEED) {
                return "- (" + co.state + ")";
            }
            if (!controller.gateChecked()) {
                return "- (starting)";   // FEED began this loop: the gate has not been checked yet
            }
            return co.refusal == AutoShootController.Refusal.NONE ? "open" : String.valueOf(co.refusal);
        }

        /**
         * Once per volley, the first FEED loop with a camera range: logs if it is far from the odometry range at the same spot (a camera
         * mount or tag size problem).
         */
        private void checkCameraRange(AutoShootController.Outputs co) {
            if (rangeChecked || co.state != AutoShootController.State.FEED) {
                return;
            }
            double camera = controller.cameraRangeAtFeed();
            double odometry = controller.odometryRangeAtFeed();
            if (Double.isNaN(camera) || Double.isNaN(odometry)) {
                return;                  // no camera range yet: try again next loop
            }
            rangeChecked = true;
            if (Math.abs(camera - odometry) > CAMERA_RANGE_CHECK_IN) {
                cameraRangeNote = String.format(Locale.ROOT, "camera range %.1f in vs odometry range %.1f in at the same spot: check the camera "
                        + "mount (CAMERA_*) and the Limelight tag size", camera, odometry);
                event(index + 1, cameraRangeNote);
            }
        }

        private boolean endVolley(int shots) {
            gate.close();                 // the volley is over: the gate closes
            shooterLine = "";
            held = Math.max(0, held - shots);
            anyShotFired |= shots > 0;
            fill.fired(target, shots);
            // the count and the plan disagree (no tip seen during the volley): logged once per volley
            if (tracker.changeCount() == changesAtStart && shots > 0 && info.tipped != fill.full()) {
                event(index + 1, "HIVE count: " + fill + (info.tipped ? ": the plan tips here but our count is short"
                        : ": our count says it should tip, the plan does not"));
            }
            if (waitConfirmedSide != null && tracker.upSide() != waitConfirmedSide) {
                waitConfirmedSide = null;
            }
            holdPose = here();
            return true;
        }
    }
}
