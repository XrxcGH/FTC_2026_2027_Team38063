package org.firstinspires.ftc.teamcode.logic.driving;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.run.FlowerSeat;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/**
 * Hold a button next to a FLOWER: the FLOWER COLLECT. The robot drives to the spot CENTERED on the NEAREST FLOWER, front (the intake)
 * toward it, far enough out that the shovel clears the FLOWER; puts the shovel out; drives straight in slowly until the shovel stops
 * against the FLOWER's back wall (or a set distance); waits there with the intake on while the POLLEN roll into the robot; wiggles COLLECT_WIGGLE_COUNT times
 * (backs up {@code COLLECT_WIGGLE_IN} and pushes in again) to knock POLLEN into the intake; backs straight out until the shovel is clear and only then stows it. Settings: {@code BioBuzzConstants.Shovel}.
 * Let go part way: the robot stops and the intake stops, but the shovel STAYS OUT until odometry shows the robot clear of the FLOWER (or
 * a time limit passes), so it never swings back inside the FLOWER. No trusted field pose, no FLOWER close by, or a stop on the way:
 * the button puts the shovel out by hand (intake on) and you drive. Rule G407: come EMPTY (a robot may hold at most 4 POLLEN).
 * State machine like {@link ParkAssist}: {@link Inputs} in, {@link Outputs} out, no hardware. The spot and the straight drive are
 * {@link FlowerCollect}'s, the same as AUTO's FLOWER collect.
 */
public final class FlowerAssist {

    /**
     * IDLE (the driver drives), LINE_UP (drive to the spot in front of the FLOWER), EXTEND (shovel out, robot still), DRIVE_IN (straight
     * in, slowly), COLLECT (still against the back wall, intake on), WIGGLE (back a little, in again; wiggleCount times), BACK_OUT (straight out, then the shovel stows), DONE (collected:
     * the driver drives until the button is let go), HAND (refused or stopped: the button puts the shovel out by hand, intake on).
     */
    public enum State { IDLE, LINE_UP, EXTEND, DRIVE_IN, COLLECT, WIGGLE, BACK_OUT, DONE, HAND }

    /**
     * Why it went to HAND: NO_POSE (no trusted field pose), TOO_FAR (no FLOWER within reach), TIMEOUT (the line-up took too long),
     * STUCK (the robot could not back out), DRIVER_OVERRIDE (stick pushed hard).
     */
    public enum Fault { NONE, NO_POSE, TOO_FAR, TIMEOUT, STUCK, DRIVER_OVERRIDE }

    /** Every number the assist uses (defaults from the constants files). Units: in, deg, s, in/s, power 0-1. */
    public static final class Config {
        /** The nearest FLOWER's center must be within this distance of the robot's center (in). */
        public double maxRangeIn;
        /** Lined up = within lineUpTolIn (in), lineUpDeg (deg) and arriveSpeedInS (in/s) of the spot in front of the FLOWER. */
        public double lineUpTolIn, lineUpDeg, arriveSpeedInS;
        /** Line-up time allowed = distance / timeoutSpeedInS + timeoutExtraSec (s). */
        public double timeoutSpeedInS, timeoutExtraSec;
        /** Stick (0 to 1) held beyond overrideStick for overrideSec (s) cancels the assist. */
        public double overrideStick, overrideSec;
        /** Robot center to its FRONT edge (in), and the FLOWER plate's outer edge from the wall (in). */
        public double frontExtentIn, plateEdgeFromWallIn;
        /** Gap (in) front edge to plate edge where the shovel goes out; longest drive in (in); gap before the shovel may stow (in). */
        public double standoffIn, driveInMaxIn, clearIn;
        /** The wiggle after the wait: back up this far (in), then in again; done wiggleCount times. 0 = no wiggle. */
        public double wiggleIn;
        /** At the back wall: shovel jogs (up and down) and the time (s) of each half. */
        public int jogCount;
        public int wiggleCount;
        public double jogHalfSec;
        /** Wiggle and drive-out power (0-1); sideways power per in off the centerline; turn power per deg off facing the FLOWER. */
        public double drivePower, centerKpPerIn, headingKpPerDeg;
        /** Least sideways power (0-1) while off the centerline (Shovel.COLLECT_CENTER_MIN_POWER). */
        public double centerMinPower;
        /** Power (0-1) of the first drive in. */
        public double driveInPower;
        /** Less than progressIn (in) of progress for stallSec (s) = stopped against the back wall (in) or stuck (out). */
        public double progressIn, stallSec;
        /** As stallSec, for each wiggle's back-up (s): it may take a moment to start from a stop. */
        public double wiggleStallSec;
        /** Time (s) for the shovel to swing out; time (s) with the intake on at the back wall; shovel stays out at most this long after a let-go (s). */
        public double extendSec, collectSec, stowTimeoutSec;

        public static Config fromConstants() {
            Config c = new Config();
            c.maxRangeIn = AutoAimSettings.FlowerAssist.MAX_RANGE_IN;
            c.lineUpTolIn = AutoPlanning.Run.FLOWER_LINEUP_TOL_IN;
            c.lineUpDeg = AutoPlanning.Run.TURN_DONE_DEG;
            c.arriveSpeedInS = AutoPlanning.Run.ARRIVE_SPEED_IN_S;
            c.timeoutSpeedInS = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S;
            c.timeoutExtraSec = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC;
            c.overrideStick = AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_STICK;
            c.overrideSec = AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_SEC;
            c.frontExtentIn = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
            c.plateEdgeFromWallIn = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN;
            c.standoffIn = BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN;
            c.driveInMaxIn = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN;
            c.clearIn = BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN;
            c.wiggleIn = BioBuzzConstants.Shovel.COLLECT_WIGGLE_IN;
            c.jogCount = BioBuzzConstants.Shovel.COLLECT_JOG_COUNT;
            c.wiggleCount = BioBuzzConstants.Shovel.COLLECT_WIGGLE_COUNT;
            c.jogHalfSec = BioBuzzConstants.Shovel.COLLECT_JOG_HALF_SEC;
            c.drivePower = BioBuzzConstants.Shovel.COLLECT_DRIVE_POWER;
            c.driveInPower = BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_POWER;
            c.centerKpPerIn = BioBuzzConstants.Shovel.COLLECT_CENTER_KP_PER_IN;
            c.headingKpPerDeg = BioBuzzConstants.Shovel.COLLECT_HEADING_KP_PER_DEG;
            c.centerMinPower = BioBuzzConstants.Shovel.COLLECT_CENTER_MIN_POWER;
            c.progressIn = BioBuzzConstants.Shovel.COLLECT_PROGRESS_IN;
            c.stallSec = BioBuzzConstants.Shovel.COLLECT_STALL_SEC;
            c.wiggleStallSec = BioBuzzConstants.Shovel.COLLECT_WIGGLE_STALL_SEC;
            c.extendSec = BioBuzzConstants.Shovel.EXTEND_SEC;
            c.collectSec = BioBuzzConstants.Shovel.COLLECT_SEC;
            c.stowTimeoutSec = BioBuzzConstants.Shovel.STOW_TIMEOUT_SEC;
            return c;
        }
    }

    /** Everything measured this loop; build a fresh one every loop. Units: s, in, in/s. */
    public static final class Inputs {
        /** Logic clock (s); only differences between loops matter. */
        public double nowSec;
        /** True while the FLOWER button is held. */
        public boolean held;
        /** True while something with priority runs (shoot, jam-clear, auto-shoot or park); the assist stops and needs a fresh press. */
        public boolean otherFeatureActive;
        /** Field pose (in, rad); null if there is none. */
        public Pose2 pose;
        /** Translation speed (in/s). */
        public double speedInS;
        /** False = the field pose cannot be trusted: the assist goes to HAND (NO_POSE), the FLOWERS are field places. */
        public boolean poseTrusted;
        /** Magnitude (0 to 1) of the driver's translation stick. */
        public double stickMagnitude;
    }

    /** Everything to command. Defaults are safe: manual drive, shovel stowed, intake off, no cue. */
    public static final class Outputs {
        /** MANUAL, FOLLOW (line up), HOLD (shovel going out) or ROBOT (robot-centric power: in, wait, out). */
        public AutoShootController.DriveMode driveMode = AutoShootController.DriveMode.MANUAL;
        /** FOLLOW: the points to drive through; the last is the line-up spot. Same list instance for the whole line-up. */
        public List<double[]> waypoints = Collections.emptyList();
        /** FOLLOW and HOLD: the line-up spot. ROBOT: the pose the power drives toward (for the screen). */
        public Pose2 holdPose;
        /** ROBOT: forward, strafe (+ = left) and turn (+ = counter-clockwise) power, each -1..1. */
        public double cmdForward, cmdStrafe, cmdTurn;
        /** True while the shovel must be OUT (it never stows while it may be inside the FLOWER). */
        public boolean shovelOut;
        /** True while the out shovel is lifted a little (the jogs at the back wall). */
        public boolean shovelLift;
        /** True while the intake roller should pull in. */
        public boolean intakeOn;
        /** One-time driver notification: DONE when the shovel is stowed after a collect, FAULT when it refused or stopped. */
        public AutoShootController.Cue cue = AutoShootController.Cue.NONE;
        public State state = State.IDLE;
        public Fault fault = Fault.NONE;
        /** The FLOWER being collected (index into FieldGeometry.FLOWER_CENTERS_IN), or -1. */
        public int flower = -1;
        /** Gap (in) between the robot's front edge and that FLOWER's plate; NaN if unknown. */
        public double gapIn = Double.NaN;
        public String message = "";

        /** The drive command for {@code PedroDrive.apply}. The waypoint list stays the same instance while the line-up is the same. */
        public AutoShootController.Outputs toDriveCommand() {
            AutoShootController.Outputs drive = new AutoShootController.Outputs();
            drive.driveMode = driveMode;
            drive.waypoints = waypoints;
            drive.holdPose = holdPose;
            drive.cmdForward = cmdForward;
            drive.cmdStrafe = cmdStrafe;
            drive.cmdTurn = cmdTurn;
            return drive;
        }
    }

    private final AllianceField field;
    private final Config cfg;

    private State state = State.IDLE;
    private Fault fault = Fault.NONE;
    private final ButtonPress press = new ButtonPress();
    /** False until the button was seen released once, so holding it through INIT or a priority feature cannot start the assist. */
    private boolean releasedSeen = false;
    /** True while the button is held but a priority feature has stopped the assist (shown on screen). */
    private boolean blocked;
    private double stateSince;
    private double timeoutSec;
    // LINE_UP's last few inches: slow robot-power seating on the spot (as in AUTO), from when (s); NaN = still following the road
    private FlowerSeat seat;
    private double seatSince = Double.NaN;
    // when (s) the shovel started out early, during the seating close to the spot; NaN = not yet
    private double earlyOutSec = Double.NaN;
    private double overrideSince = Double.NaN;
    /** The FLOWER of this collect (-1 = none) and the spot in front of it where the shovel goes out. */
    private int flower = -1;
    private Pose2 start;
    private List<double[]> road = Collections.emptyList();
    /** Drive in and out: depth from the wall (in) at the start, and the stall check (progress since then). */
    private double startDepthIn;
    // depth (in) at the back wall after the first drive in: each wiggle pushes back in to here
    private double wallDepthIn;
    /** A wiggle's push in counts as back at the wall within this (in). */
    private static final double WIGGLE_WALL_TOL_IN = 0.25;
    /** WIGGLE: true once it has backed up (now pushing in again). */
    private boolean wiggleBacked;
    /** Wiggles still to do after this one. */
    private int wigglesLeft;
    private FlowerCollect.Stall stall;
    /**
     * The shovel may still be inside a FLOWER ({@code watchFlower}): it stays out until a trusted pose shows the robot clear, or
     * stowTimeoutSec after {@code watchSince} (NaN = the button is still held: no time limit yet).
     */
    private boolean watch;
    private int watchFlower = -1;
    private double watchSince = Double.NaN;
    // True = the watch came from AUTO (shovel left in a FLOWER): no time limit, it ends only when clear (or clearOfFlower()).
    private boolean watchFromAuto;
    /**
     * True while the button is still held after a priority feature stopped HAND: the shovel put out by hand stays out (the robot may
     * be inside the FLOWER) until the button is let go.
     */
    private boolean handOut;
    private AutoShootController.Cue pendingCue = AutoShootController.Cue.NONE;

    /** {@code cfg} is normally {@link Config#fromConstants()}. */
    public FlowerAssist(AllianceField field, Config cfg) {
        this.field = field;
        this.cfg = cfg;
    }

    public State state() {
        return state;
    }

    /** The reason for the last HAND, or NONE (cleared on release). */
    public Fault fault() {
        return fault;
    }

    /** True while the assist drives the robot (LINE_UP, EXTEND, DRIVE_IN, COLLECT or BACK_OUT). */
    public boolean driving() {
        return collecting(state);
    }

    /** True for the states in which the assist drives the robot (the violet light). */
    public static boolean collecting(State s) {
        return s == State.LINE_UP || s == State.EXTEND || s == State.DRIVE_IN || s == State.COLLECT || s == State.WIGGLE
                || s == State.BACK_OUT;
    }

    /** True while the shovel is kept out after a let-go because it may still be inside a FLOWER. */
    public boolean waitingToStow() {
        return watch;
    }

    /** True while the shovel put out by hand stays out because the button is still held (the robot may be inside the FLOWER). */
    public boolean handOutNow() {
        return handOut;
    }

    /**
     * AUTO ended with the shovel out in a FLOWER: keep it out until a trusted pose shows the robot clear of FLOWER {@code flower}
     * (-1 = not known: only {@link #clearOfFlower} ends it). No time limit.
     */
    public void holdShovelFromAuto(int flower) {
        watch = true;
        watchFlower = flower;
        watchSince = Double.NaN;
        watchFromAuto = true;
    }

    /** The robot has backed clear of the FLOWER (the OpMode measured it): the shovel may stow. */
    public void clearOfFlower() {
        watch = false;
        watchSince = Double.NaN;
        watchFromAuto = false;
    }

    /**
     * Auto-score or park has put the shovel in: forget the wait to stow and the hand shovel, so the shovel does not swing back out by
     * itself when they end (a fresh press of the button is needed).
     */
    public void forceStowed() {
        watch = false;
        watchSince = Double.NaN;
        watchFromAuto = false;
        handOut = false;
    }

    /** Priority rule: the FLOWER assist yields to the shoot button, a jam-clear button, a running auto-shoot and a running park. */
    public static boolean otherFeatureActive(boolean shootButtonHeld, boolean unjamHeld, boolean autoShootActive, boolean parkActive) {
        return shootButtonHeld || unjamHeld || autoShootActive || parkActive;
    }

    /** The FLOWER nearest the robot's center, or -1 if none is within {@code Config.maxRangeIn}. */
    public int nearestFlower(Pose2 robot) {
        Point2 at = new Point2(robot.x, robot.y);
        int best = -1;
        double bestIn = cfg.maxRangeIn;
        for (int i = 0; i < FieldGeometry.FLOWER_CENTERS_IN.length; i++) {
            double d = field.flowerCenter(i).distanceTo(at);
            if (d <= bestIn) {
                bestIn = d;
                best = i;
            }
        }
        return best;
    }

    /**
     * The spot where the shovel goes out for FLOWER {@code flower}: the robot's center on the FLOWER's centerline, its front (the
     * intake) facing the FLOWER squarely, the front edge {@code standoffIn} out from the plate's outer edge.
     */
    public Pose2 collectStart(int flower) {
        return FlowerCollect.spot(field, flower, cfg.frontExtentIn, cfg.plateEdgeFromWallIn, cfg.standoffIn);
    }

    /** Gap (in) between the robot's front edge and FLOWER {@code flower}'s plate (negative = the front edge is over the plate). */
    public double gapIn(int flower, Pose2 robot) {
        return FlowerCollect.gapIn(field, flower, robot, cfg.frontExtentIn, cfg.plateEdgeFromWallIn);
    }

    /**
     * The road to the collect spot: straight there, or first straight out from the wall when the robot is closer to the wall than the
     * spot (so it never swings across the FLOWER).
     */
    List<double[]> roadTo(Pose2 robot, int flower, Pose2 spot) {
        List<double[]> pts = new ArrayList<double[]>();
        double depth = field.flowerWallDistance(flower, new Point2(robot.x, robot.y));
        double spotDepth = field.flowerWallDistance(flower, new Point2(spot.x, spot.y));
        if (depth < spotDepth - cfg.lineUpTolIn) {
            Point2 n = field.flowerInward(flower);
            double out = spotDepth - depth;
            pts.add(new double[]{robot.x + n.x * out, robot.y + n.y * out});
        }
        pts.add(new double[]{spot.x, spot.y});
        return pts;
    }

    /** Runs one loop and returns what to command. Call once per loop, even when the button is not held (it must see the release). */
    public Outputs update(Inputs in) {
        boolean rising = press.pressed(in.held);
        Outputs out = new Outputs();
        blocked = false;

        if (!in.held) {
            // Button let go: hand back control now and forget this press (the shovel may stay out: see finish).
            releasedSeen = true;
            handOut = false;
            stop(in.nowSec);
            return finish(in, out);
        }
        if (in.otherFeatureActive) {
            // Shoot, jam-clear or park has priority: stop and wait for a fresh press.
            releasedSeen = false;
            blocked = true;
            handOut = handOut || state == State.HAND;     // the hand shovel stays out while the button is held
            stop(in.nowSec);
            return finish(in, out);
        }
        if (state == State.IDLE) {
            // Button held while idle: start only on a fresh press after a release.
            if (!(rising && releasedSeen)) {
                return finish(in, out);
            }
            releasedSeen = false;
            plan(in);
        }
        if (state == State.DONE || state == State.HAND) {
            return finish(in, out);
        }
        // Without a trusted field pose the robot cannot find the FLOWER.
        if (!in.poseTrusted || in.pose == null) {
            fail(Fault.NO_POSE, in.nowSec);
            return finish(in, out);
        }
        // Driver override: translation stick pushed hard for a moment = "I want to drive".
        if (in.stickMagnitude > cfg.overrideStick) {
            if (Double.isNaN(overrideSince)) {
                overrideSince = in.nowSec;
            }
            if (in.nowSec - overrideSince >= cfg.overrideSec) {
                fail(Fault.DRIVER_OVERRIDE, in.nowSec);
                return finish(in, out);
            }
        } else {
            overrideSince = Double.NaN;
        }
        switch (state) {
            case LINE_UP:
                lineUp(in, out);
                break;
            case EXTEND:
                extend(in, out);
                break;
            case DRIVE_IN:
                driveIn(in, out);
                break;
            case COLLECT:
                collect(in, out);
                break;
            case WIGGLE:
                wiggle(in, out);
                break;
            case BACK_OUT:
                backOut(in, out);
                break;
            default:
                break;
        }
        return finish(in, out);
    }

    /** Picks the FLOWER and starts the line-up (or puts the shovel out at once if already on the spot). */
    private void plan(Inputs in) {
        fault = Fault.NONE;
        if (!in.poseTrusted || in.pose == null) {
            fail(Fault.NO_POSE, in.nowSec);
            return;
        }
        int f = nearestFlower(in.pose);
        if (f < 0) {
            fail(Fault.TOO_FAR, in.nowSec);
            return;
        }
        flower = f;
        start = collectStart(f);
        if (onSpot(in)) {
            enter(State.EXTEND, in.nowSec);
            return;
        }
        road = roadTo(in.pose, f, start);
        double travel = 0.0;
        double x = in.pose.x;
        double y = in.pose.y;
        for (double[] pt : road) {
            travel += Math.hypot(pt[0] - x, pt[1] - y);
            x = pt[0];
            y = pt[1];
        }
        timeoutSec = travel / cfg.timeoutSpeedInS + cfg.timeoutExtraSec;
        enter(State.LINE_UP, in.nowSec);
    }

    /** True if the robot is on the collect spot: close, turned to face the FLOWER and slow. */
    private boolean onSpot(Inputs in) {
        return in.pose.distanceTo(start) <= cfg.lineUpTolIn
                && Math.toDegrees(Angles.distance(in.pose.heading, start.heading)) <= cfg.lineUpDeg
                && in.speedInS <= cfg.arriveSpeedInS;
    }

    /** LINE_UP: follow the road to the spot in front of the FLOWER (shovel stowed). */
    private void lineUp(Inputs in, Outputs out) {
        if (onSpot(in)) {
            enter(State.EXTEND, in.nowSec);
            extend(in, out);
            return;
        }
        if (in.nowSec - stateSince > timeoutSec) {
            fail(Fault.TIMEOUT, in.nowSec);
            return;
        }
        // the last few inches: seat slowly with robot power (the road ends fast and often stops 1-2 in off, then timed out)
        if (Double.isNaN(seatSince) && in.pose.distanceTo(start) <= AutoPlanning.Run.ARRIVE_LOOSE_IN
                && Math.toDegrees(Angles.distance(in.pose.heading, start.heading)) <= SEAT_START_DEG) {
            seatSince = in.nowSec;
            seat = FlowerSeat.seat();
        }
        if (!Double.isNaN(seatSince)) {
            double[] a = seat.power(in.nowSec, in.pose, start, BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN);
            boolean close = in.pose.distanceTo(start) <= cfg.lineUpTolIn
                    && Math.toDegrees(Angles.distance(in.pose.heading, start.heading)) <= cfg.lineUpDeg;
            // close enough that the swing (4.42 in past the front) stays clear of the plate: the shovel starts out while it seats
            if (Double.isNaN(earlyOutSec) && in.pose.distanceTo(start) <= FlowerCollect.earlyOutIn(cfg.standoffIn, cfg.frontExtentIn)
                    && Math.toDegrees(Angles.distance(in.pose.heading, start.heading)) <= cfg.lineUpDeg) {
                earlyOutSec = in.nowSec;
            }
            if (seat.seated() || (close && in.nowSec - seatSince >= AutoPlanning.Run.FLOWER_SEAT_MAX_SEC)) {
                enter(State.EXTEND, in.nowSec);
                extend(in, out);
                return;
            }
            out.driveMode = AutoShootController.DriveMode.ROBOT;
            out.cmdForward = a[0];
            out.cmdStrafe = a[1];
            out.cmdTurn = a[2];
            out.holdPose = start;
            return;
        }
        out.driveMode = AutoShootController.DriveMode.FOLLOW;
        out.waypoints = road;
        out.holdPose = start;
    }

    /** The seating starts within ARRIVE_LOOSE_IN of the spot and turned to it within this (deg). */
    private static final double SEAT_START_DEG = 10.0;

    /** EXTEND: hold the spot while the shovel swings out (it is clear of the FLOWER here), then drive in. */
    private void extend(Inputs in, Outputs out) {
        double since = Double.isNaN(earlyOutSec) ? stateSince : Math.min(stateSince, earlyOutSec);   // a swing begun in the seating counts
        if (in.nowSec - since >= cfg.extendSec) {
            startMove(State.DRIVE_IN, in);
            driveIn(in, out);
            return;
        }
        out.driveMode = AutoShootController.DriveMode.HOLD;
        out.holdPose = start;
    }

    /** DRIVE_IN: straight in, slowly and centered, until the shovel stops against the back wall (stall) or the longest drive in. */
    private void driveIn(Inputs in, Outputs out) {
        double depth = depth(in.pose);
        // the longest drive in, and never past the planned end (as in AUTO: deeper scrapes the FLOWER's back legs)
        boolean limit = startDepthIn - depth >= cfg.driveInMaxIn || depth <= plannedEndDepth();
        if (limit || stall.stalled(in.nowSec, depth, -1.0)) {
            enter(State.COLLECT, in.nowSec);
            collect(in, out);
            return;
        }
        straight(in.pose, cfg.driveInPower, out);
    }

    /**
     * COLLECT: wait against the back wall with the intake on while the POLLEN roll into the robot, jogging the shovel up and down at
     * the start; then wiggle (or back out).
     */
    private void collect(Inputs in, Outputs out) {
        if (in.nowSec - stateSince >= Math.max(cfg.collectSec, FlowerCollect.jogSec(cfg.jogCount, cfg.jogHalfSec))) {
            if (cfg.wiggleIn > 0.0) {
                wallDepthIn = depth(in.pose);
                startMove(State.WIGGLE, in);
                wiggleBacked = false;
                wigglesLeft = Math.max(1, cfg.wiggleCount) - 1;
                wiggle(in, out);
            } else {
                startMove(State.BACK_OUT, in);
                backOut(in, out);
            }
            return;
        }
        out.driveMode = AutoShootController.DriveMode.ROBOT;
        out.holdPose = in.pose;
    }

    /** WIGGLE: back up wiggleIn (in), then straight in again until wiggleIn or the back wall; then back out. Shovel out, intake on. */
    private void wiggle(Inputs in, Outputs out) {
        double depth = depth(in.pose);
        if (!wiggleBacked) {
            if (depth - startDepthIn >= cfg.wiggleIn || stall.stalled(in.nowSec, depth, 1.0)) {
                wiggleBacked = true;
                startDepthIn = depth;
                // the push in starts from a stop too: the longer stuck time
                stall = new FlowerCollect.Stall(cfg.progressIn, cfg.wiggleStallSec);
                stall.start(depth, in.nowSec);
            } else {
                straight(in.pose, -cfg.drivePower, out);
                return;
            }
        }
        if (depth > startDepthIn) {
            // still coasting out after the turn-around: measure the push in from the farthest point
            startDepthIn = depth;
            stall.start(depth, in.nowSec);
        }
        // all the way back in under the FLOWER (the deeper of the first drive in and the planned end), or until the wall stops it
        if (depth <= Math.min(wallDepthIn, plannedEndDepth()) + WIGGLE_WALL_TOL_IN || stall.stalled(in.nowSec, depth, -1.0)) {
            if (wigglesLeft > 0) {
                // the next wiggle: back up again from here
                wigglesLeft--;
                startMove(State.WIGGLE, in);
                wiggleBacked = false;
                wiggle(in, out);          // this loop drives too (no loop on the sticks)
                return;
            }
            startMove(State.BACK_OUT, in);
            backOut(in, out);
            return;
        }
        straight(in.pose, cfg.drivePower, out);
    }

    /** BACK_OUT: straight out, centered, until the front edge is clearIn from the plate; then the shovel stows (DONE). */
    private void backOut(Inputs in, Outputs out) {
        if (gapIn(flower, in.pose) >= cfg.clearIn) {
            enter(State.DONE, in.nowSec);
            pendingCue = AutoShootController.Cue.DONE;      // the shovel is stowed: collected
            return;
        }
        if (depth(in.pose) < startDepthIn) {
            // still rolling in after the wiggle's push: measure the back out from the deepest point
            startDepthIn = depth(in.pose);
            stall.start(startDepthIn, in.nowSec);
        }
        if (stall.stalled(in.nowSec, depth(in.pose), 1.0)) {
            fail(Fault.STUCK, in.nowSec);
            return;
        }
        straight(in.pose, -cfg.drivePower, out);
    }

    /** Starts a straight move (in or out): progress is measured from here. */
    private void startMove(State next, Inputs in) {
        enter(next, in.nowSec);
        startDepthIn = depth(in.pose);
        // a wiggle or the back out starts from a stop against the FLOWER: the longer stuck time (else a false STUCK)
        stall = new FlowerCollect.Stall(cfg.progressIn, next == State.DRIVE_IN ? cfg.stallSec : cfg.wiggleStallSec);
        stall.start(startDepthIn, in.nowSec);
    }

    /** Depth (in) where the first drive in ends at the latest. */
    private double plannedEndDepth() {
        return FlowerCollect.plannedEndDepthIn(cfg.frontExtentIn, cfg.plateEdgeFromWallIn, cfg.standoffIn, cfg.driveInMaxIn);
    }

    /** Robot center out from the FLOWER's wall (in). */
    private double depth(Pose2 p) {
        return FlowerCollect.depthIn(field, flower, p);
    }

    /**
     * Robot-centric power: {@code forward} (+ = toward the FLOWER), with sideways power back onto the FLOWER's centerline and turn
     * power back to facing it squarely, each no bigger than the drive power.
     */
    private void straight(Pose2 p, double forward, Outputs out) {
        double[] power = FlowerCollect.straightPower(field, flower, p, forward, cfg.centerKpPerIn, cfg.headingKpPerDeg, 0.0, cfg.centerMinPower);
        out.driveMode = AutoShootController.DriveMode.ROBOT;
        out.cmdForward = power[0];
        out.cmdStrafe = power[1];
        out.cmdTurn = power[2];
        out.holdPose = FlowerCollect.onLine(field, flower, p);
    }

    /** True in the states in which the sequence has the shovel out (it may be inside the FLOWER). */
    private static boolean shovelOutState(State s) {
        return s == State.EXTEND || s == State.DRIVE_IN || s == State.COLLECT || s == State.WIGGLE || s == State.BACK_OUT;
    }

    /** Leaving the sequence early with the shovel out: keep it out until clear ({@code timed} = the time limit starts now). */
    private void startWatch(double now, boolean timed) {
        if (shovelOutState(state)) {
            watch = true;
            watchFlower = flower;
            watchSince = timed ? now : Double.NaN;
            watchFromAuto = false;
        } else if (watch && timed && Double.isNaN(watchSince) && !watchFromAuto) {
            watchSince = now;
        }
    }

    /** Back to IDLE (if not already) with no cue and no fault, and forget this press; the shovel may stay out (watch). */
    private void stop(double now) {
        startWatch(now, true);
        if (state != State.IDLE) {
            enter(State.IDLE, now);
            pendingCue = AutoShootController.Cue.NONE;
            fault = Fault.NONE;
            flower = -1;
            start = null;
            road = Collections.emptyList();
        }
    }

    private void enter(State next, double now) {
        state = next;
        stateSince = now;
        overrideSince = Double.NaN;
        seatSince = Double.NaN;
        if (next != State.EXTEND) {
            earlyOutSec = Double.NaN;     // only EXTEND carries on the swing that started in the seating
        }
    }

    /** Gives up: records why and goes to HAND (the button now puts the shovel out by hand) until the button is let go. */
    private void fail(Fault why, double now) {
        startWatch(now, false);
        fault = why;
        enter(State.HAND, now);
        pendingCue = AutoShootController.Cue.FAULT;
    }

    /** Fills in the shovel, intake, state and screen words; ends a watch once the robot is clear or its time is up. */
    private Outputs finish(Inputs in, Outputs out) {
        if (watch && watchFlower >= 0 && in.poseTrusted && in.pose != null && gapIn(watchFlower, in.pose) >= cfg.clearIn) {
            watch = false;
            watchFromAuto = false;
        }
        if (watch && !Double.isNaN(watchSince) && in.nowSec - watchSince >= cfg.stowTimeoutSec) {
            watch = false;
        }
        boolean hand = state == State.HAND;
        out.shovelOut = shovelOutState(state) || (state == State.LINE_UP && !Double.isNaN(earlyOutSec)) || hand || watch || handOut;
        out.shovelLift = state == State.COLLECT && FlowerCollect.jogLifted(in.nowSec - stateSince, cfg.jogCount, cfg.jogHalfSec);
        out.intakeOn = state == State.DRIVE_IN || state == State.COLLECT || state == State.WIGGLE || state == State.BACK_OUT || hand
                || (handOut && !in.otherFeatureActive);
        out.state = state;
        out.fault = fault;
        out.cue = pendingCue;
        pendingCue = AutoShootController.Cue.NONE;
        out.flower = flower;
        int gapFlower = flower >= 0 ? flower : watch ? watchFlower : -1;
        out.gapIn = gapFlower >= 0 && in.pose != null ? gapIn(gapFlower, in.pose) : Double.NaN;
        out.message = describe();
        return out;
    }

    private String describe() {
        String button = Controls.FLOWER_BUTTON == null ? "the FLOWER button" : Controls.FLOWER_BUTTON.label();
        switch (state) {
            case IDLE:
                if (handOut) {
                    return "FLOWER: shovel still OUT while you hold " + button + " (let go to stow it)";
                }
                if (watch) {
                    return "FLOWER: shovel still OUT until the robot is clear of the FLOWER: drive straight back";
                }
                return blocked
                        ? "FLOWER off: shoot, park or a jam-clearing button has priority (let go of " + button + ", then press it again)"
                        : "Ready: come EMPTY (at most 4 POLLEN, G407), drive up to a FLOWER and hold " + button;
            case LINE_UP:
                return "FLOWER: lining up in front of it";
            case EXTEND:
                return "FLOWER: shovel going out";
            case DRIVE_IN:
                return "FLOWER: driving in slowly";
            case COLLECT:
                return "FLOWER: collecting, intake on";
            case WIGGLE:
                return "FLOWER: wiggling, intake on";
            case BACK_OUT:
                return "FLOWER: backing out, the shovel stows when clear";
            case DONE:
                return "FLOWER: collected and stowed (let go of " + button + ")";
            case HAND:
            default:
                return faultText() + ". Holding " + button + " = shovel out and intake on, you drive";
        }
    }

    private String faultText() {
        switch (fault) {
            case NO_POSE:
                return "FLOWER assist off: the robot does not know where it is on the field (let the camera see HIVE tags)";
            case TOO_FAR:
                return String.format(Locale.ROOT, "FLOWER assist off: no FLOWER within %.0f in", cfg.maxRangeIn);
            case TIMEOUT:
                return "FLOWER assist stopped: lining up took too long (is something blocking it?)";
            case STUCK:
                return "FLOWER assist stopped: the robot could not back out (is something blocking it?)";
            case DRIVER_OVERRIDE:
                return "FLOWER assist cancelled: you pushed the stick, so you are driving";
            case NONE:
            default:
                return "FLOWER assist stopped";
        }
    }
}
