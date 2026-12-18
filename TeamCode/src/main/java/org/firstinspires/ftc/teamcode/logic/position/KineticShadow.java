package org.firstinspires.ftc.teamcode.logic.position;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * A second pose filter, run NEXT TO the robot's own one to compare them in the hub log: Kinetic's KineticPoseEstimator
 * (through {@link FusedPoseFilter}), a
 * Kalman-style filter. Unlike the fixed shares of FieldPoseEstimator, it trusts a camera image more when the tags are close or
 * 2+, and the odometry less the longer it has gone without a camera fix.
 * It gets the same odometry and the same camera images (solved by its own TagPoseSolver), and starts from the AUTO start pose or
 * its own first 2-tag image, never from the other filter. It moves nothing: the caller uses {@link #pose()} only when
 * Positioning.POSE_FILTER is KINETIC. Every few images it writes a "PoseCmp" line (see {@link #drainLines()});
 * tools/compare-pose-logs.py reads them.
 * The odometry is fed through a fixed turn and shift (its "input frame"), so an odometry reset or a gyro correction does not look
 * like the robot jumped. Pure Java. Inches, radians, seconds.
 */
public final class KineticShadow {

    /** The settings; defaults come from {@link AutoAimSettings.Positioning}. */
    public static final class Config {
        /** Odometry std dev one second after a camera fix (in, deg); it grows with the time since. */
        public double odometryStdIn;
        public double odometryStdDeg;
        /** Camera std dev for one tag up close (in, deg). */
        public double visionStdIn;
        public double visionStdDeg;
        /** Camera std devs times this for 2+ tags. */
        public double multiTagScale;
        /** Camera std devs times (1 + range^2 / this) (in^2). */
        public double distanceScaleIn2;
        /** A camera position this far from the filter is refused (in) unless this many images in a row agree. */
        public double maxJumpIn;
        public int jumpRecoverFrames;
        /** No camera while turning faster than this (deg/s) or driving faster than this (in/s). */
        public double maxTurnDegS;
        public double maxSpeedInS;
        /** Odometry kept to match a camera image to where the robot was (s); older images are not used. */
        public double historySec;
        /** A heading counts only from tags this far apart (in); closer ones are used at the filter's heading. */
        public double minHeadingSpanIn;
        /** Hub log: a FIX line at most this often, a TICK line this often (s); 0 = every one. */
        public double fixLineSec;
        public double tickLineSec;
        /** A camera start (or a heading check) needs this many images in a row that agree within these (in, deg). */
        public int firstLockFrames;
        public double firstLockAgreeIn;
        public double firstLockAgreeDeg;
        /** A start pose counts once the odometry shows it within these (in, deg). */
        public double startTolIn;
        public double startTolDeg;

        public static Config fromConstants() {
            Config c = new Config();
            c.odometryStdIn = AutoAimSettings.Positioning.KINETIC_ODOMETRY_STD_IN;
            c.odometryStdDeg = AutoAimSettings.Positioning.KINETIC_ODOMETRY_STD_DEG;
            c.visionStdIn = AutoAimSettings.Positioning.KINETIC_VISION_STD_IN;
            c.visionStdDeg = AutoAimSettings.Positioning.KINETIC_VISION_STD_DEG;
            c.multiTagScale = AutoAimSettings.Positioning.KINETIC_MULTI_TAG_SCALE;
            c.distanceScaleIn2 = AutoAimSettings.Positioning.KINETIC_DISTANCE_SCALE_IN2;
            c.maxJumpIn = AutoAimSettings.Positioning.POSITION_OUTLIER_IN;
            c.jumpRecoverFrames = AutoAimSettings.Positioning.POSITION_OUTLIER_FRAMES;
            c.maxTurnDegS = AutoAimSettings.Positioning.CAMERA_MAX_OMEGA_DEG_S;
            c.maxSpeedInS = AutoAimSettings.Positioning.CAMERA_MAX_SPEED_IN_S;
            c.historySec = AutoAimSettings.Positioning.HISTORY_SEC;
            c.minHeadingSpanIn = AutoAimSettings.Positioning.MIN_HEADING_SPAN_IN;
            c.fixLineSec = AutoAimSettings.Positioning.POSE_LOG_FIX_SEC;
            c.tickLineSec = AutoAimSettings.Positioning.POSE_LOG_TICK_SEC;
            c.firstLockFrames = AutoAimSettings.Positioning.FIRST_LOCK_FRAMES;
            c.firstLockAgreeIn = AutoAimSettings.Positioning.FIRST_LOCK_AGREE_IN;
            c.firstLockAgreeDeg = AutoAimSettings.Positioning.FIRST_LOCK_AGREE_DEG;
            c.startTolIn = AutoPlanning.Run.START_POSE_TOL_IN;
            c.startTolDeg = AutoPlanning.Run.START_POSE_TOL_DEG;
            return c;
        }
    }

    /** Name on the laptop dashboard (Field/KineticShadow). */
    public static final String NAME = "KineticShadow";
    /** Most lines kept between two {@link #drainLines()} calls (the oldest go first). */
    private static final int MAX_LINES = 200;
    /** What {@link FusedPoseFilter#addVision} says for a taken image. */
    public static final String ACCEPTED = "accepted";
    /** Odometry kept at least this long (s). */
    private static final double MIN_HISTORY_SEC = 0.1;
    /** A one-tag span (infinite) is logged as this (in). */
    private static final double MAX_LOGGED_SPAN_IN = 999.0;
    private static final double NANOS_PER_SEC = 1e9;
    /** An image up to this much older than the oldest odometry pose still uses it (s): one loop. */
    private static final double CAPTURE_SLACK_SEC = 0.03;
    /** An odometry set not seen in the odometry after this many loops is dropped. */
    private static final int PENDING_MAX_LOOPS = 10;
    /** A start pose not seen in the odometry after this many loops is dropped (the camera can still start it). */
    private static final int START_WAIT_LOOPS = 50;
    /** One nanosecond: the step after this loop's odometry that hands a camera correction to the filter (see takeCorrection). */
    private static final long ONE_NANO = 1L;

    private final FusedPoseFilter est;
    private final TagPoseSolver solver;
    private final Config cfg;
    // Odometry as read (to find where the robot was when an image was taken), before and after the start.
    private final OdomHistory odomHistory;

    // Input frame: input = (cx, cy) + turn(ct) of the odometry (x, y); heading + ct.
    private double ct;
    private double cx;
    private double cy;
    private boolean started;
    // True once a 2+ tag image with a usable heading was accepted: one tag leans on the heading, so it waits for this.
    private boolean headingChecked;
    private Pose2 lastOdom;
    private double lastNowSec = Double.NaN;
    private double lastGyroTurn;
    private boolean gyroSeen;
    // An odometry set waiting to show up in the odometry (null = none).
    private Pose2 pendingBefore;
    private Pose2 pendingAfter;
    private int pendingLoops;
    // A start pose waiting for the odometry to show it (null = none).
    private Pose2 startField;
    private Pose2 startOdom;
    private boolean startTrusted;
    private String startWhy;
    private int startLoops;
    // Camera images in a row that agree, as where each puts the robot NOW (for a camera start or a heading check).
    private final List<Pose2> lockRun = new ArrayList<Pose2>();
    // Gyro turn (rad) since the last TICK line.
    private double gyroSinceTick;

    private int accepted;
    private int refused;
    private String lastDecision = "";
    private double lastAcceptedSec = Double.NEGATIVE_INFINITY;
    private double lastFixLineSec = Double.NEGATIVE_INFINITY;
    private double lastTickSec = Double.NEGATIVE_INFINITY;
    private final List<String> lines = new ArrayList<String>();

    /** {@code filter} = the filter inside (the robot: dashboard/KineticFusedPose, built from the same {@code cfg}). */
    public KineticShadow(FieldModel field, Config cfg, FusedPoseFilter filter) {
        this.cfg = cfg;
        this.solver = new TagPoseSolver(field, TagPoseSolver.Config.fromConstants());
        this.odomHistory = new OdomHistory(Math.max(MIN_HISTORY_SEC, cfg.historySec));
        this.est = filter;
    }

    // =========================================================================================
    // Inputs
    // =========================================================================================

    /**
     * Starts (or restarts) the filter: the robot stood at {@code field} when the odometry read {@code odomThen}; the odometry reads
     * {@code odomNow} now. AUTO: its start pose (all three the same, {@code headingTrusted} true: the robot was placed on it).
     * TeleOp: a carried-over pose, heading not trusted until 2+ tags check it.
     */
    public void start(Pose2 field, Pose2 odomThen, Pose2 odomNow, boolean headingTrusted, String why) {
        startAt(field, odomThen, odomNow, headingTrusted, why, Double.NaN);
    }

    /**
     * As {@link #start}, once the odometry shows {@code odomExpected} (within startTolIn / startTolDeg): TeleOp sets the Pinpoint to
     * it, and the first loop may still read the old pose. The robot stood at {@code field} when the odometry read odomExpected.
     */
    public void startWhenOdometryShows(Pose2 field, Pose2 odomExpected, boolean headingTrusted, String why) {
        if (field == null || !valid(field) || !valid(odomExpected)) {
            return;
        }
        startField = field;
        startOdom = odomExpected;
        startTrusted = headingTrusted;
        startWhy = why;
        startLoops = 0;
    }

    // As start; nowSec = the loop time odomNow was read (NaN = before the next update), so the filter has it at once.
    private void startAt(Pose2 field, Pose2 odomThen, Pose2 odomNow, boolean headingTrusted, String why, double nowSec) {
        if (field == null || !valid(field) || !valid(odomThen) || !valid(odomNow)) {
            return;
        }
        pendingBefore = null;
        pendingAfter = null;
        startField = null;
        lockRun.clear();
        ct = Angles.normalize(field.heading - odomThen.heading);
        double c = Math.cos(ct);
        double s = Math.sin(ct);
        cx = field.x - (c * odomThen.x - s * odomThen.y);
        cy = field.y - (s * odomThen.x + c * odomThen.y);
        Pose2 now = input(odomNow);
        est.reset(now.x, now.y, now.heading);
        if (isFinite(nowSec)) {
            est.addOdometry(now.x, now.y, now.heading, nanos(nowSec));
        }
        started = true;
        headingChecked = headingTrusted;
        line("START " + why + " shadow=" + fmt(now));
    }

    /**
     * The odometry is being SET from {@code before} to {@code after} (the robot stands still): the input frame takes the jump
     * back, so the filter sees no motion. AUTO: the shooting-stop reset. It counts from the first loop whose odometry is nearer
     * {@code after} than {@code before} (the Pinpoint may show the new pose a loop late); until then no odometry is fed.
     */
    public void odometrySet(Pose2 before, Pose2 after) {
        if (!started || !valid(before) || !valid(after)) {
            return;
        }
        pendingBefore = before;
        pendingAfter = after;
        pendingLoops = 0;
        line("ODOM_SET before=" + fmt(before) + " after=" + fmt(after));
    }

    // Takes an odometry set into the input frame (the odometry now shows it).
    private void applyOdometrySet(Pose2 before, Pose2 after) {
        Pose2 was = input(before);
        ct = Angles.normalize(ct + before.heading - after.heading);
        double c = Math.cos(ct);
        double s = Math.sin(ct);
        cx = was.x - (c * after.x - s * after.y);
        cy = was.y - (s * after.x + c * after.y);
        odomHistory.clear();
    }

    /**
     * The other filter's gyro check has turned its heading by {@code totalTurnRad} in all (it follows the hub IMU): the same turn,
     * about the robot, so both filters get the same gyro. Call every loop before {@link #update}.
     */
    public void followGyro(double totalTurnRad) {
        if (!isFinite(totalTurnRad)) {
            return;
        }
        if (!gyroSeen) {
            gyroSeen = true;
            lastGyroTurn = totalTurnRad;
            return;
        }
        double d = totalTurnRad - lastGyroTurn;
        lastGyroTurn = totalTurnRad;
        if (d != 0.0) {
            turnAboutRobot(d);
            gyroSinceTick += d;           // in the next TICK line (it can change every loop)
        }
    }

    /** The driver says the robot faces {@code fieldHeadingRad} now (View hold): turns about the robot. It needs a camera check again. */
    public void setHeading(double fieldHeadingRad) {
        if (!started || !isFinite(fieldHeadingRad)) {
            return;
        }
        Pose2 p = pose();
        if (lastOdom == null) {
            ct = Angles.normalize(ct + fieldHeadingRad - est.heading());
        } else {
            // the odometry's motion from now on runs along the new heading too, not only the reported heading
            turnAboutRobot(Angles.normalize(fieldHeadingRad - input(lastOdom).heading));
        }
        est.reset(p.x, p.y, fieldHeadingRad);
        if (lastOdom != null && isFinite(lastNowSec)) {
            Pose2 in = input(lastOdom);
            est.addOdometry(in.x, in.y, in.heading, nanos(lastNowSec));
        }
        headingChecked = false;
        lockRun.clear();
        line(String.format(Locale.ROOT, "HEADING driver=%.1f deg", Math.toDegrees(fieldHeadingRad)));
    }

    /**
     * Once per loop. {@code odom} = odometry pose, {@code speedInS} in/s, {@code omegaRadS} rad/s (for the log), {@code frame} =
     * this loop's camera snapshot, {@code current} = the other filter's pose BEFORE it took this loop's image (null if unknown),
     * for the log only.
     */
    public void update(double nowSec, Pose2 odom, double speedInS, double omegaRadS, VisionFrame frame, Pose2 current) {
        if (!valid(odom) || !isFinite(nowSec) || (isFinite(lastNowSec) && nowSec <= lastNowSec)) {
            return;
        }
        lastNowSec = nowSec;
        if (pendingAfter != null) {
            if (odom.distanceTo(pendingAfter) <= odom.distanceTo(pendingBefore)) {
                applyOdometrySet(pendingBefore, pendingAfter);
                pendingBefore = null;
                pendingAfter = null;
            } else if (++pendingLoops > PENDING_MAX_LOOPS) {
                line("ODOM_SET never showed up: dropped");
                pendingBefore = null;
                pendingAfter = null;
            } else {
                return;       // the old pose still: feed nothing this loop
            }
        }
        lastOdom = odom;
        odomHistory.add(nowSec, odom);
        if (startField != null) {
            if (odom.distanceTo(startOdom) <= cfg.startTolIn
                    && Math.abs(Angles.error(startOdom.heading, odom.heading)) <= Math.toRadians(cfg.startTolDeg)) {
                odomHistory.clear();      // the loops before showed the old pose: no image may use them
                odomHistory.add(nowSec, odom);
                startAt(startField, startOdom, odom, startTrusted, startWhy, nowSec);
            } else if (++startLoops > START_WAIT_LOOPS) {
                line("START " + startWhy + " never showed up in the odometry: dropped");
                startField = null;
            }
        }
        if (started) {
            Pose2 in = input(odom);
            est.addOdometry(in.x, in.y, in.heading, nanos(nowSec));
        }
        if (frame != null && frame.usable() && frame.newFrame) {
            useCamera(nowSec, odom, frame, current, speedInS, omegaRadS);
        }
        if (nowSec - lastTickSec >= cfg.tickLineSec) {
            lastTickSec = nowSec;
            line(String.format(Locale.ROOT, "TICK speed=%.1f turn=%.0f gyro=%.2f odom=%s cur=%s shadow=%s", speedInS,
                    Math.toDegrees(omegaRadS), Math.toDegrees(gyroSinceTick), fmt(odom), fmt(current), fmt(pose())));
            gyroSinceTick = 0.0;
        }
    }

    private void useCamera(double nowSec, Pose2 odom, VisionFrame frame, Pose2 current, double speedInS, double omegaRadS) {
        double age = Math.max(0.0, frame.ageSec);
        if (!isFinite(age) || age > cfg.historySec || odomHistory.size() == 0) {
            return;
        }
        double capture = nowSec - age;
        if (capture < odomHistory.oldestTime() - CAPTURE_SLACK_SEC) {
            return;           // taken before the odometry was set (or before the first pose): no odometry for it
        }
        Pose2 odomCap = odomHistory.at(capture);
        if (odomCap == null) {
            return;
        }
        // The filter's own heading when the image was taken: a hint for one-tag cells, and the heading for short spans.
        double headingCap = started ? Angles.normalize(input(odomCap).heading + (est.heading() - input(odom).heading)) : Double.NaN;
        TagPoseSolver.Fix fix = TagPoseSolver.best(solver.solve(frame.tags, headingCap));
        if (fix == null) {
            return;
        }
        boolean ownHeading = fix.hasHeading && fix.spanIn >= cfg.minHeadingSpanIn;
        if (!started || !headingChecked) {
            // No camera-checked heading yet: one tag leans on it, so wait; 2+ tags are taken whole (like the first lock of
            // FieldPoseEstimator) once firstLockFrames images in a row agree, while slow.
            if (ownHeading) {
                lock(nowSec, odomCap, odom, fix, speedInS, omegaRadS);
            }
            return;
        }
        Pose2 cam = ownHeading ? fix.robot : fix.atHeading(headingCap);
        Pose2 before = pose();
        lastDecision = String.valueOf(est.addVision(cam.x, cam.y, cam.heading, nanos(capture), fix.tagCount, fix.rangeIn));
        if (ACCEPTED.equals(lastDecision)) {
            accepted++;
            lastAcceptedSec = nowSec;
            takeCorrection(nowSec, odom);
        } else {
            refused++;
        }
        if (nowSec - lastFixLineSec >= cfg.fixLineSec) {
            lastFixLineSec = nowSec;
            line(String.format(Locale.ROOT, "FIX tags=%d range=%.1f span=%.1f own=%s age=%.3f kin=%s odom=%s cur=%s shadow=%s cam=%s",
                    fix.tagCount, fix.rangeIn, Math.min(fix.spanIn, MAX_LOGGED_SPAN_IN), ownHeading ? "yes" : "no", age, lastDecision,
                    fmt(odom), fmt(current), fmt(before), fmt(cam)));
        }
    }

    /**
     * Camera start or heading check: the image counts once firstLockFrames in a row (slow, each 2+ tags with their own heading) put
     * the robot within firstLockAgreeIn / firstLockAgreeDeg of each other now. Then the newest is taken whole.
     */
    private void lock(double nowSec, Pose2 odomCap, Pose2 odom, TagPoseSolver.Fix fix, double speedInS, double omegaRadS) {
        if (!(Math.abs(speedInS) <= cfg.maxSpeedInS) || !(Math.abs(Math.toDegrees(omegaRadS)) <= cfg.maxTurnDegS)) {
            lockRun.clear();
            return;
        }
        Pose2 now = through(fix.robot, odomCap, odom);
        if (!lockRun.isEmpty()) {
            Pose2 first = lockRun.get(0);
            if (now.distanceTo(first) > cfg.firstLockAgreeIn
                    || Math.abs(Angles.error(first.heading, now.heading)) > Math.toRadians(cfg.firstLockAgreeDeg)) {
                lockRun.clear();
            }
        }
        lockRun.add(now);
        if (lockRun.size() >= Math.max(1, cfg.firstLockFrames)) {
            startAt(fix.robot, odomCap, odom, true, started ? "camera heading" : "camera", nowSec);
        }
    }

    /**
     * Kinetic's offset moves the pose but not the direction the odometry drives it in. So each camera correction is handed back like
     * a localizer setPose (APPLY): the input frame turns and shifts by it, and one nanosecond on, the filter sees that jump as its
     * own correction and takes it into its buffer. The pose does not change; motion from now on runs along the corrected heading.
     */
    private void takeCorrection(double nowSec, Pose2 odom) {
        if (!est.correctedThisLoop()) {
            return;
        }
        turnAboutRobot(est.correctionHeading());
        cx += est.correctionX();
        cy += est.correctionY();
        Pose2 in = input(odom);
        est.addOdometry(in.x, in.y, in.heading, nanos(nowSec) + ONE_NANO);
        headingChecked = true;
    }

    /** Where the robot is now if it stood at {@code field} when the odometry read {@code odomThen} (it reads {@code odomNow} now). */
    private static Pose2 through(Pose2 field, Pose2 odomThen, Pose2 odomNow) {
        double t = Angles.normalize(field.heading - odomThen.heading);
        double c = Math.cos(t);
        double s = Math.sin(t);
        double dx = odomNow.x - odomThen.x;
        double dy = odomNow.y - odomThen.y;
        return new Pose2(field.x + c * dx - s * dy, field.y + s * dx + c * dy, Angles.normalize(odomNow.heading + t));
    }

    // =========================================================================================
    // Outputs
    // =========================================================================================

    /** True once started (AUTO start pose, or a 2-tag image). */
    public boolean started() {
        return started;
    }

    /** The filter's field pose now; null until started. */
    public Pose2 pose() {
        if (!started) {
            return null;
        }
        return new Pose2(est.x(), est.y(), est.heading());
    }

    /** Camera images taken and refused since INIT. */
    public int acceptedCount() {
        return accepted;
    }

    public int refusedCount() {
        return refused;
    }

    /** Seconds since an image was last taken; +infinity if never. */
    public double secondsSinceAccepted(double nowSec) {
        return lastAcceptedSec == Double.NEGATIVE_INFINITY ? Double.POSITIVE_INFINITY : nowSec - lastAcceptedSec;
    }

    /** True if an image was taken in the loop at {@code nowSec}. */
    public boolean acceptedAt(double nowSec) {
        return lastAcceptedSec == nowSec;
    }

    /** "accepted" or why the newest image was refused ("jump", "moving", ...); "" before the first. */
    public String lastDecision() {
        return lastDecision;
    }

    /** Adds a line for the hub log (the caller's RESET lines). */
    public void note(String text) {
        line(text);
    }

    /** The PoseCmp lines since the last call, oldest first; the list is emptied. */
    public List<String> drainLines() {
        List<String> out = new ArrayList<String>(lines);
        lines.clear();
        return out;
    }

    /** Sends the shadow pose to the laptop dashboard (nothing in competition mode). Never throws. */
    public void send() {
        est.send();
    }

    /** One short line for the screen. */
    public String status() {
        if (!started) {
            return "Kinetic shadow: waiting for 2+ tags";
        }
        return String.format(Locale.ROOT, "Kinetic shadow %s | %d taken, %d refused%s", fmt(pose()), accepted, refused,
                lastDecision.isEmpty() ? "" : " (last: " + lastDecision + ")");
    }

    /** "x,y,deg" with 2 decimals (1 for the heading), or "?" for null. */
    public static String fmt(Pose2 p) {
        return p == null ? "?" : String.format(Locale.ROOT, "%.2f,%.2f,%.1f", p.x, p.y, Math.toDegrees(p.heading));
    }

    // =========================================================================================
    // Helpers
    // =========================================================================================

    /** The odometry pose in the input frame. */
    Pose2 input(Pose2 odom) {
        double c = Math.cos(ct);
        double s = Math.sin(ct);
        return new Pose2(cx + c * odom.x - s * odom.y, cy + s * odom.x + c * odom.y, Angles.normalize(odom.heading + ct));
    }

    /** Turns the input frame by {@code d} about the robot's input position now (its position stays, its heading turns). */
    private void turnAboutRobot(double d) {
        if (lastOdom == null) {
            ct = Angles.normalize(ct + d);
            return;
        }
        Pose2 p = input(lastOdom);
        double c = Math.cos(d);
        double s = Math.sin(d);
        double rx = cx - p.x;
        double ry = cy - p.y;
        cx = p.x + c * rx - s * ry;
        cy = p.y + s * rx + c * ry;
        ct = Angles.normalize(ct + d);
    }

    private void line(String text) {
        if (lines.size() >= MAX_LINES) {
            lines.remove(0);
        }
        lines.add(text);
    }

    private static long nanos(double sec) {
        return Math.round(sec * NANOS_PER_SEC);
    }

    private static boolean valid(Pose2 p) {
        return p != null && isFinite(p.x) && isFinite(p.y) && isFinite(p.heading);
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
