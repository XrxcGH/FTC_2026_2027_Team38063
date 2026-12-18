package org.firstinspires.ftc.teamcode.logic.position;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings.Positioning.HeadingSource;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.TagPoseSolver;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Where the robot is on the FIELD, from the odometry (Pinpoint), the two gyros and every HIVE AprilTag the camera sees.
 * It keeps a correction T from the odometry frame to the field: field x, y = turn(theta) of odom x, y + (tx, ty);
 * field heading = odom heading + theta. The camera only changes T (smoothed, with outlier checks); it NEVER writes the odometry.
 * A start pose is optional and trusted less than the camera. Inches, radians, seconds. Pure Java (no FTC SDK).
 * Field-centric drive uses its own heading ({@link #driveHeading()}): only the AUTO hand-off, the driver's View hold and the
 * gyros change it, never the camera, so an auto-shoot can never turn the driver's "up".
 */
public final class FieldPoseEstimator {

    /** What last set the estimate. */
    public enum Source { NONE, START_POSE, CAMERA, DRIVER_HEADING }

    /** Text for {@link #usingGyro()}. */
    private static final String GYRO_PINPOINT = "Pinpoint";
    private static final String GYRO_HUB_IMU = "hub IMU";

    /** The settings; defaults come from {@link AutoAimSettings.Positioning}. */
    public static final class Config {
        /** Which gyro turns the heading between camera fixes. */
        public HeadingSource headingSource;
        /** The gyros disagree if their turns differ by more than this (deg) ... */
        public double imuDisagreeDeg;
        /** ... plus this percent of the Pinpoint's turn (a gyro's scale error grows with the turn) ... */
        public double imuDisagreePct;
        /** ... within this window (s). */
        public double imuWindowSec;
        /** Seconds of odometry kept to match a camera image to where the robot was. Older images are not used. */
        public double historySec;
        /** Images are not used while the robot turns faster than this (deg/s) ... */
        public double cameraMaxOmegaDegS;
        /** ... or drives faster than this (in/s). */
        public double cameraMaxSpeedInS;
        /** Share (0-1) of each camera heading taken. */
        public double headingFilterAlpha;
        /** A camera heading farther than this (deg) from the estimate is an outlier ... */
        public double headingOutlierDeg;
        /** ... unless this many outlier images in a row agree: then it is taken at once. */
        public int headingOutlierFrames;
        /** Share (0-1) of each camera position taken. */
        public double positionFilterAlpha;
        /** A camera position farther than this (in) from the estimate is an outlier ... */
        public double positionOutlierIn;
        /** ... unless this many outlier images in a row agree: then it is taken at once. */
        public int positionOutlierFrames;
        /** The first camera fix (or one replacing a start pose) needs this many images in a row that agree ... */
        public int firstLockFrames;
        /** ... within this many inches ... */
        public double firstLockAgreeIn;
        /** ... and this many degrees. */
        public double firstLockAgreeDeg;
        /** Once locked, a fix's own heading counts only if its tags span at least this far (in) along the row; 0 = always. */
        public double minHeadingSpanIn;

        /** The values from {@code AutoAimSettings.Positioning}. */
        public static Config fromConstants() {
            Config c = new Config();
            c.headingSource = AutoAimSettings.Positioning.HEADING_SOURCE;
            c.imuDisagreeDeg = AutoAimSettings.Positioning.IMU_DISAGREE_DEG;
            c.imuDisagreePct = AutoAimSettings.Positioning.IMU_DISAGREE_PCT;
            c.imuWindowSec = AutoAimSettings.Positioning.IMU_WINDOW_SEC;
            c.historySec = AutoAimSettings.Positioning.HISTORY_SEC;
            c.cameraMaxOmegaDegS = AutoAimSettings.Positioning.CAMERA_MAX_OMEGA_DEG_S;
            c.cameraMaxSpeedInS = AutoAimSettings.Positioning.CAMERA_MAX_SPEED_IN_S;
            c.headingFilterAlpha = AutoAimSettings.Positioning.HEADING_FILTER_ALPHA;
            c.headingOutlierDeg = AutoAimSettings.Positioning.HEADING_OUTLIER_DEG;
            c.headingOutlierFrames = AutoAimSettings.Positioning.HEADING_OUTLIER_FRAMES;
            c.positionFilterAlpha = AutoAimSettings.Positioning.POSITION_FILTER_ALPHA;
            c.positionOutlierIn = AutoAimSettings.Positioning.POSITION_OUTLIER_IN;
            c.positionOutlierFrames = AutoAimSettings.Positioning.POSITION_OUTLIER_FRAMES;
            c.firstLockFrames = AutoAimSettings.Positioning.FIRST_LOCK_FRAMES;
            c.firstLockAgreeIn = AutoAimSettings.Positioning.FIRST_LOCK_AGREE_IN;
            c.firstLockAgreeDeg = AutoAimSettings.Positioning.FIRST_LOCK_AGREE_DEG;
            c.minHeadingSpanIn = AutoAimSettings.Positioning.MIN_HEADING_SPAN_IN;
            return c;
        }
    }

    private final TagPoseSolver solver;
    private final Config cfg;
    private final OdomHistory history;

    // The correction T (odom -> field): turn theta (rad), then shift (tx, ty) in inches.
    private double tx;
    private double ty;
    private double theta;
    // The drive heading turn (odom -> field, rad) for field-centric drive. Set only by the AUTO hand-off and the View hold, then
    // moved by the gyro checks. The camera never changes it.
    private double driveTheta;
    private boolean driveHeadingKnown;

    private boolean headingKnown;
    private boolean positionKnown;
    // Locked = set by the camera or the driver. A start pose alone is not locked: the camera replaces it without outlier checks.
    private boolean headingLocked;
    private boolean positionLocked;
    // True once the camera has set the position (a start pose or a driver heading alone does not count).
    private boolean cameraConfirmed;
    // True once the camera has measured the heading (2+ tags of a cell); false after a driver heading or a start pose.
    private boolean headingFromCamera;
    private Source source = Source.NONE;

    // The newest odometry pose (from update, seedStart or setHeading); null before the first one.
    private Pose2 lastOdom;

    // Runs of camera images waiting to be trusted.
    // First lock: candidate corrections {theta, tx, ty}.
    private final List<double[]> lockRun = new ArrayList<double[]>();
    // Heading outliers: candidate theta values (rad).
    private final List<Double> headingOutliers = new ArrayList<Double>();
    // Position first lock (heading already locked): position errors {dx, dy} (in).
    private final List<double[]> positionLockRun = new ArrayList<double[]>();
    // Position outliers: position errors {dx, dy} (in).
    private final List<double[]> positionOutliers = new ArrayList<double[]>();

    // Gyro watchdog: total turn of each gyro since the IMU appeared (rad), and {time, imu turn, odom turn} over the window.
    private double prevImu = Double.NaN;
    private double prevOdomHeading = Double.NaN;
    private double imuTurn;
    private double odomTurn;
    private final List<double[]> gyroWindow = new ArrayList<double[]>();
    private boolean imuValid;
    private boolean gyrosTripped;
    // True once the hub IMU turned the other way from the Pinpoint (wrong mount setting?): AUTO never follows it then.
    private boolean imuWrongWay;
    private double gyroDiffRad = Double.NaN;
    // Everything the gyro check turned T by (rad), for the Kinetic shadow (it follows the same gyro).
    private double gyroTurnTotal;

    // For the screen.
    private double lastNowSec;
    private double lastCameraSec = Double.NEGATIVE_INFINITY;
    private int lastTagCount;
    private String note = "";

    /** {@code solver} null = a solver for {@code field} with the shipped settings. */
    public FieldPoseEstimator(FieldModel field, TagPoseSolver solver, Config cfg) {
        this.solver = solver != null ? solver : new TagPoseSolver(field, TagPoseSolver.Config.fromConstants());
        this.cfg = cfg;
        this.history = new OdomHistory(cfg.historySec);
    }

    // =========================================================================================
    // Inputs
    // =========================================================================================

    /**
     * Optional start pose on the field (in, rad). Sets T so the current odometry pose maps onto it. Trusted less than the camera:
     * the first camera fix replaces it after FIRST_LOCK_FRAMES agreeing images, however far off the start pose was.
     */
    public void seedStart(Pose2 fieldStart, Pose2 odomNow) {
        if (fieldStart == null || !isValid(odomNow)) {
            return;
        }
        lastOdom = odomNow;
        setPose(fieldStart, odomNow);
        setDriveHeading(fieldStart.heading, odomNow);
        headingKnown = true;
        positionKnown = true;
        headingLocked = false;
        positionLocked = false;
        cameraConfirmed = false;
        headingFromCamera = false;
        source = Source.START_POSE;
        clearRuns();
        note = "start pose (waiting for the camera)";
    }

    /**
     * The driver says the robot faces {@code fieldHeadingRad} now (View hold). T turns about the robot, so its field position
     * stays where it was. For auto-aim the camera still wins if HEADING_OUTLIER_FRAMES images in a row disagree by more than
     * HEADING_OUTLIER_DEG; the drive heading keeps what the driver set.
     */
    public void setHeading(double fieldHeadingRad, Pose2 odomNow) {
        if (!isFinite(fieldHeadingRad) || !isValid(odomNow)) {
            return;
        }
        lastOdom = odomNow;
        setTheta(fieldHeadingRad - odomNow.heading);
        setDriveHeading(fieldHeadingRad, odomNow);
        headingKnown = true;
        headingLocked = true;
        headingFromCamera = false;
        source = Source.DRIVER_HEADING;
        clearRuns();
        note = "heading set by the driver";
    }

    /**
     * Once per loop. {@code odom} = odometry pose (odom frame), {@code speedInS} in/s, {@code omegaRadS} rad/s (NaN counts as too
     * fast), {@code imuYawRad} = hub IMU yaw with any zero (NaN if there is no IMU), {@code frame} = this loop's camera snapshot.
     */
    public void update(double nowSec, Pose2 odom, double speedInS, double omegaRadS, double imuYawRad, VisionFrame frame) {
        if (!isValid(odom)) {
            note = "odometry pose is not valid";
            return;
        }
        lastOdom = odom;
        lastNowSec = nowSec;
        history.add(nowSec, odom);
        updateGyros(nowSec, odom, imuYawRad, omegaRadS);
        useCamera(nowSec, speedInS, omegaRadS, frame);
    }

    // =========================================================================================
    // Outputs
    // =========================================================================================

    public boolean headingKnown() {
        return headingKnown;
    }

    public boolean positionKnown() {
        return positionKnown;
    }

    /** True when both the heading and the position are known. */
    public boolean poseKnown() {
        return headingKnown && positionKnown;
    }

    /** True once the camera has set the position (a start pose alone is not). */
    public boolean cameraConfirmed() {
        return cameraConfirmed;
    }

    /** The robot's field pose now (T applied to the newest odometry pose); null unless {@link #poseKnown()}. */
    public Pose2 fieldPose() {
        return poseKnown() ? toField(lastOdom) : null;
    }

    /** The robot's field heading now (rad); NaN unless {@link #headingKnown()}. */
    public double fieldHeading() {
        if (!headingKnown || lastOdom == null) {
            return Double.NaN;
        }
        return Angles.normalize(lastOdom.heading + theta);
    }

    /** True once the AUTO hand-off or the driver's View hold set the drive heading. */
    public boolean driveHeadingKnown() {
        return driveHeadingKnown;
    }

    /** The heading for field-centric drive (rad); NaN until {@link #driveHeadingKnown()}. The camera never changes it. */
    public double driveHeading() {
        if (!driveHeadingKnown || lastOdom == null) {
            return Double.NaN;
        }
        return Angles.normalize(lastOdom.heading + driveTheta);
    }

    /** An odometry pose turned into a field pose (T); null if the heading is not known yet. */
    public Pose2 toField(Pose2 odom) {
        if (!headingKnown || odom == null) {
            return null;
        }
        return new Pose2(fieldX(odom.x, odom.y), fieldY(odom.x, odom.y), odom.heading + theta);
    }

    /** A field pose turned into the odometry frame (for drive targets); null if the heading is not known yet. */
    public Pose2 toOdom(Pose2 field) {
        if (!headingKnown || field == null) {
            return null;
        }
        return OdomTargets.toOdom(field, correction());
    }

    /** The correction T: {tx (in), ty (in), theta (rad)}. */
    public double[] correction() {
        return new double[]{tx, ty, theta};
    }

    /** What last set the estimate. */
    public Source source() {
        return source;
    }

    /** Seconds since a camera image last changed the estimate; +infinity if never. */
    public double secondsSinceCamera(double nowSec) {
        return lastCameraSec == Double.NEGATIVE_INFINITY ? Double.POSITIVE_INFINITY : nowSec - lastCameraSec;
    }

    /** Tags in the best cell of the newest camera image (0 if it gave no fix). */
    public int lastTagCount() {
        return lastTagCount;
    }

    /** True once the Pinpoint and hub IMU have disagreed this run (stays true). */
    public boolean gyrosDisagree() {
        return gyrosTripped;
    }

    /**
     * True = the heading may follow the hub IMU, so read it every loop: HUB_IMU is chosen, or the gyros have disagreed. Uses the
     * setting, not whether the IMU was read last loop, so a skipped read never turns itself into "skip again".
     */
    public boolean needsImuEveryLoop() {
        return cfg.headingSource == HeadingSource.HUB_IMU || gyrosTripped;
    }

    /** Everything the gyro check (hub IMU) turned the heading by so far (rad); 0 while it follows the Pinpoint. */
    public double gyroTurnTotal() {
        return gyroTurnTotal;
    }

    /** How far (deg) the two gyros' turns differ over the newest window; NaN without an IMU. */
    public double gyroDisagreeDeg() {
        return Math.toDegrees(gyroDiffRad);
    }

    /** The gyro the heading follows now: "Pinpoint" or "hub IMU". */
    public String usingGyro() {
        return followsImu() ? GYRO_HUB_IMU : GYRO_PINPOINT;
    }

    /** One short line for the driver's screen. */
    public String status() {
        StringBuilder sb = new StringBuilder();
        if (!headingKnown) {
            sb.append("pose UNKNOWN: let the camera see 2+ tags of a HIVE cell, or hold View");
        } else if (!positionKnown) {
            sb.append(String.format(Locale.US, "heading %.0f deg (%s), position UNKNOWN: let the camera see 2+ tags of a HIVE cell",
                    Math.toDegrees(fieldHeading()), source));
        } else {
            sb.append(source).append(' ').append(fieldPose());
        }
        if (lastCameraSec != Double.NEGATIVE_INFINITY) {
            sb.append(String.format(Locale.US, " | camera %.1f s ago, %d tags", secondsSinceCamera(lastNowSec), lastTagCount));
        }
        sb.append(" | gyro ").append(usingGyro());
        if (gyrosTripped) {
            sb.append(imuWrongWay ? " (gyros disagreed: hub IMU turns the wrong way, check HUB_USB_FACING)" : " (gyros disagreed)");
        }
        if (!note.isEmpty()) {
            sb.append(" | ").append(note);
        }
        return sb.toString();
    }

    // =========================================================================================
    // Gyros
    // =========================================================================================

    /** Compares the Pinpoint and hub IMU turns; follows the IMU when the settings say so (see HeadingSource). */
    private void updateGyros(double nowSec, Pose2 odom, double imuYaw, double omegaRadS) {
        if (!isFinite(imuYaw)) {
            // No IMU: the Pinpoint alone. Start the comparison over when it comes back.
            imuValid = false;
            prevImu = Double.NaN;
            gyroWindow.clear();
            gyroDiffRad = Double.NaN;
            return;
        }
        imuValid = true;
        if (Double.isNaN(prevImu)) {
            prevImu = imuYaw;
            prevOdomHeading = odom.heading;
            imuTurn = 0.0;
            odomTurn = 0.0;
            gyroWindow.clear();
            gyroWindow.add(new double[]{nowSec, 0.0, 0.0});
            return;
        }
        double dImu = Angles.error(prevImu, imuYaw);
        double dOdom = Angles.error(prevOdomHeading, odom.heading);
        prevImu = imuYaw;
        prevOdomHeading = odom.heading;
        imuTurn += dImu;
        odomTurn += dOdom;
        gyroWindow.add(new double[]{nowSec, imuTurn, odomTurn});
        while (gyroWindow.size() > 1 && gyroWindow.get(0)[0] < nowSec - cfg.imuWindowSec) {
            gyroWindow.remove(0);
        }
        double[] oldest = gyroWindow.get(0);
        double imuWin = imuTurn - oldest[1];
        double odomWin = odomTurn - oldest[2];
        gyroDiffRad = imuWin - odomWin;

        boolean wasFollowing = followsImu();
        // Compared only while turning slowly: in a fast spin the two gyros are read at slightly different times.
        // The limit grows with the turn, as a gyro's scale error does.
        double limit = Math.toRadians(cfg.imuDisagreeDeg) + cfg.imuDisagreePct / 100.0 * Math.abs(odomWin);
        boolean slow = Math.abs(omegaRadS) <= Math.toRadians(cfg.cameraMaxOmegaDegS);
        if (slow && Math.abs(gyroDiffRad) > limit) {
            if (!gyrosTripped) {
                // Nothing tells which gyro is right: 1-tag fixes wait until the camera checks the heading (2+ tags).
                headingFromCamera = false;
            }
            gyrosTripped = true;
            // Both turned a real amount (each over a quarter of the gap), opposite ways: the IMU is wrong, keep the Pinpoint.
            if (imuWin * odomWin < 0.0 && 4 * Math.min(Math.abs(imuWin), Math.abs(odomWin)) > Math.abs(gyroDiffRad)) {
                imuWrongWay = true;
            }
        }
        if (wasFollowing && followsImu()) {
            // Turn T by what the IMU turned minus what the Pinpoint turned this loop.
            turnBy(dImu - dOdom);
            gyroTurnTotal += dImu - dOdom;
            driveTheta = Angles.normalize(driveTheta + dImu - dOdom);
        } else if (!wasFollowing && followsImu()) {
            // AUTO just switched to the IMU: also take back what the Pinpoint got wrong within the window.
            turnBy(gyroDiffRad);
            gyroTurnTotal += gyroDiffRad;
            driveTheta = Angles.normalize(driveTheta + gyroDiffRad);
        }
    }

    /**
     * True when the heading follows the hub IMU: HUB_IMU, or AUTO after the gyros disagreed (unless the IMU turned the wrong way);
     * never without an IMU.
     */
    private boolean followsImu() {
        return imuValid && (cfg.headingSource == HeadingSource.HUB_IMU
                || (cfg.headingSource == HeadingSource.AUTO && gyrosTripped && !imuWrongWay));
    }

    // =========================================================================================
    // Camera
    // =========================================================================================

    /** Uses a new camera image if the robot is slow enough: first lock, or heading and position steps. */
    private void useCamera(double nowSec, double speedInS, double omegaRadS, VisionFrame frame) {
        if (frame == null || !frame.usable() || !frame.newFrame) {
            return;
        }
        // Motion blur, and a bigger error from the image's age.
        if (!(Math.abs(omegaRadS) <= Math.toRadians(cfg.cameraMaxOmegaDegS)) || !(speedInS <= cfg.cameraMaxSpeedInS)) {
            note = "camera skipped: robot moving fast";
            return;
        }
        double age = Math.max(0.0, frame.ageSec);
        if (Double.isNaN(age) || age > cfg.historySec) {
            note = "camera skipped: image too old";
            return;
        }
        // Where the odometry was when the image was taken.
        Pose2 odomCap = history.at(nowSec - age);
        double hint = headingKnown ? odomCap.heading + theta : Double.NaN;
        TagPoseSolver.Fix fix = TagPoseSolver.best(solver.solve(frame.tags, hint));
        lastTagCount = fix == null ? 0 : fix.tagCount;
        if (fix == null) {
            String why = solver.lastSkipReason();
            note = frame.tags.isEmpty() ? "no tags in view" : "no camera fix" + (why.isEmpty() ? "" : ": " + why);
            return;
        }
        if (!headingLocked) {
            firstLock(nowSec, fix, odomCap);
            return;
        }
        // One tag leans on the heading. A driver heading can be half a turn wrong, which mirrors the robot through the tag to the
        // far side of the HIVE, and one tag cannot tell. So one tag is used only after the camera checked the heading (2+ tags).
        if (!fix.hasHeading && !headingFromCamera) {
            note = "one tag needs a camera-checked heading: let the camera see 2+ tags of a cell";
            return;
        }
        if (headingUsable(fix)) {
            headingStep(nowSec, fix, odomCap);
        }
        positionStep(nowSec, fix, odomCap);
    }

    /**
     * No heading yet, or only a start pose: FIRST_LOCK_FRAMES images in a row must agree, then the camera's pose is taken at once.
     * Needs 2+ tags of one cell (a measured heading): a 1-tag fix leans on the start heading, so it cannot check it.
     */
    private void firstLock(double nowSec, TagPoseSolver.Fix fix, Pose2 odomCap) {
        if (!fix.hasHeading) {
            note = "need 2+ tags of one cell for the heading";
            return;
        }
        // The correction this image alone gives: it puts odomCap onto the camera's pose.
        double[] cand = correctionFor(fix.robot, odomCap);
        // Compare where each correction puts the robot NOW (so the odometry's origin does not matter).
        Pose2 now = apply(cand, lastOdom);
        if (!lockRun.isEmpty()) {
            Pose2 mean = meanPose(lockRun, lastOdom);
            if (mean.distanceTo(now) > cfg.firstLockAgreeIn
                    || Angles.distance(mean.heading, now.heading) > Math.toRadians(cfg.firstLockAgreeDeg)) {
                lockRun.clear();
            }
        }
        lockRun.add(cand);
        if (lockRun.size() < cfg.firstLockFrames) {
            note = "camera locking " + lockRun.size() + "/" + cfg.firstLockFrames;
            return;
        }
        setPose(meanPose(lockRun, lastOdom), lastOdom);
        headingKnown = true;
        positionKnown = true;
        headingLocked = true;
        positionLocked = true;
        cameraConfirmed = true;
        headingFromCamera = true;
        clearRuns();
        cameraUsed(nowSec, "camera locked");
    }

    /**
     * True if a fix's own heading may steer the estimate: measured from 2+ tags spread at least MIN_HEADING_SPAN_IN apart.
     * Robot check 2026-12-11: two tags 3.75 in apart seen face-on from about 45 in gave a few degrees of heading error, and the
     * position (placed at that heading around the tags) moved about 0.8 in sideways per degree.
     */
    private boolean headingUsable(TagPoseSolver.Fix fix) {
        return fix.hasHeading && fix.spanIn >= cfg.minHeadingSpanIn;
    }

    /** Heading known: small differences are smoothed in; big ones only after HEADING_OUTLIER_FRAMES agreeing images. */
    private void headingStep(double nowSec, TagPoseSolver.Fix fix, Pose2 odomCap) {
        double thC = Angles.normalize(fix.robot.heading - odomCap.heading);
        double err = Angles.error(theta, thC);
        double gate = Math.toRadians(cfg.headingOutlierDeg);
        if (Math.abs(err) <= gate) {
            headingOutliers.clear();
            turnBy(cfg.headingFilterAlpha * err);
            headingFromCamera = true;
            cameraUsed(nowSec, "");
            return;
        }
        if (!headingOutliers.isEmpty() && Angles.distance(meanAngle(headingOutliers), thC) > gate) {
            headingOutliers.clear();
        }
        headingOutliers.add(thC);
        if (headingOutliers.size() < cfg.headingOutlierFrames) {
            note = String.format(Locale.US, "camera heading %.0f deg off, ignored %d/%d", Math.toDegrees(err),
                    headingOutliers.size(), cfg.headingOutlierFrames);
            return;
        }
        setTheta(meanAngle(headingOutliers));
        headingOutliers.clear();
        headingFromCamera = true;
        // Position errors measured with the old heading are no longer valid.
        positionLockRun.clear();
        positionOutliers.clear();
        cameraUsed(nowSec, "camera heading taken");
    }

    /**
     * Heading known: compares the camera's position with T(odomCap). Not locked yet: taken after FIRST_LOCK_FRAMES agreeing images;
     * locked: smoothed in, or taken after POSITION_OUTLIER_FRAMES agreeing outliers. Skipped while the image's heading is an outlier.
     */
    private void positionStep(double nowSec, TagPoseSolver.Fix fix, Pose2 odomCap) {
        double heading = odomCap.heading + theta;
        boolean ownHeading = headingUsable(fix);
        double off = ownHeading ? Angles.distance(fix.robot.heading, heading) : 0.0;
        if (off > Math.toRadians(cfg.headingOutlierDeg)) {
            return;
        }
        // Locked, and this image's heading is far from the estimate: skip it (its own pose would move the position by
        // its heading error times the range).
        if (positionLocked && off > Math.toRadians(cfg.firstLockAgreeDeg)) {
            return;
        }
        // Once locked, and if the image agrees with the estimated heading, use the tags at the ESTIMATED heading: it is smoother
        // than one image's heading, whose error times the range is most of a fix's position error. Else the image's own pose.
        boolean atEstimate = !ownHeading || positionLocked;
        Pose2 cam = atEstimate ? fix.atHeading(heading) : fix.robot;
        double ex = cam.x - fieldX(odomCap.x, odomCap.y);
        double ey = cam.y - fieldY(odomCap.x, odomCap.y);

        if (!positionLocked) {
            if (!positionLockRun.isEmpty()) {
                double[] m = meanXY(positionLockRun);
                if (Math.hypot(ex - m[0], ey - m[1]) > cfg.firstLockAgreeIn) {
                    positionLockRun.clear();
                }
            }
            positionLockRun.add(new double[]{ex, ey});
            if (positionLockRun.size() < cfg.firstLockFrames) {
                note = "camera position locking " + positionLockRun.size() + "/" + cfg.firstLockFrames;
                return;
            }
            double[] m = meanXY(positionLockRun);
            tx += m[0];
            ty += m[1];
            positionKnown = true;
            positionLocked = true;
            cameraConfirmed = true;
            positionLockRun.clear();
            positionOutliers.clear();
            cameraUsed(nowSec, "camera position locked");
            return;
        }

        if (Math.hypot(ex, ey) <= cfg.positionOutlierIn) {
            positionOutliers.clear();
            tx += cfg.positionFilterAlpha * ex;
            ty += cfg.positionFilterAlpha * ey;
            cameraUsed(nowSec, "");
            return;
        }
        if (!positionOutliers.isEmpty()) {
            double[] m = meanXY(positionOutliers);
            if (Math.hypot(ex - m[0], ey - m[1]) > cfg.positionOutlierIn) {
                positionOutliers.clear();
            }
        }
        positionOutliers.add(new double[]{ex, ey});
        if (positionOutliers.size() < cfg.positionOutlierFrames) {
            note = String.format(Locale.US, "camera position %.0f in off, ignored %d/%d", Math.hypot(ex, ey),
                    positionOutliers.size(), cfg.positionOutlierFrames);
            return;
        }
        double[] m = meanXY(positionOutliers);
        tx += m[0];
        ty += m[1];
        positionOutliers.clear();
        cameraUsed(nowSec, "camera position taken");
    }

    /** Marks a camera image as used. */
    private void cameraUsed(double nowSec, String what) {
        lastCameraSec = nowSec;
        source = Source.CAMERA;
        note = what;
    }

    // =========================================================================================
    // Maths on T
    // =========================================================================================

    private double fieldX(double ox, double oy) {
        return Math.cos(theta) * ox - Math.sin(theta) * oy + tx;
    }

    private double fieldY(double ox, double oy) {
        return Math.sin(theta) * ox + Math.cos(theta) * oy + ty;
    }

    /** Sets the drive heading: the robot faces {@code fieldHeadingRad} (rad) now. */
    private void setDriveHeading(double fieldHeadingRad, Pose2 odom) {
        driveTheta = Angles.normalize(fieldHeadingRad - odom.heading);
        driveHeadingKnown = true;
    }

    /**
     * Takes the camera's field position {@code cameraField} (in) at once, keeping the heading: TeleOp's reset while it stands to shoot
     * (several agreeing images, {@link OdometryFix}). Only T changes: a "stay here" hold in odometry terms does not move the robot, but a
     * planned field spot is moved with T (the robot drives to the corrected spot). {@code nowSec} = the clock of {@link #update} (s):
     * the camera age on screen starts again, and the position counts as camera-checked.
     */
    public void snapPosition(Pose2 cameraField, Pose2 odomNow) {
        snapPosition(cameraField, odomNow, lastNowSec);      // the time of the last update (s)
    }

    /** As {@link #snapPosition(Pose2, Pose2)} at TeleOp time {@code nowSec} (s). */
    public void snapPosition(Pose2 cameraField, Pose2 odomNow, double nowSec) {
        if (cameraField == null || !isValid(odomNow) || !headingKnown) {
            return;
        }
        lastOdom = odomNow;
        setPose(new Pose2(cameraField.x, cameraField.y, odomNow.heading + theta), odomNow);
        positionKnown = true;
        positionLocked = true;
        cameraConfirmed = true;
        clearRuns();
        cameraUsed(nowSec, "position reset by the AprilTags while shooting");
    }

    /**
     * Positioning.POSE_FILTER = KINETIC: the field pose follows another filter's pose {@code field} (Kinetic's) from now on; call it
     * every loop after {@link #update}. {@code cameraThisLoop} = that filter took a camera image this loop (the camera age on
     * screen starts again). The drive heading and the gyro check stay this estimator's.
     */
    public void followPose(Pose2 field, Pose2 odomNow, double nowSec, boolean cameraThisLoop) {
        if (field == null || !isValid(odomNow) || !isFinite(field.x) || !isFinite(field.y) || !isFinite(field.heading)) {
            return;
        }
        lastOdom = odomNow;
        setPose(field, odomNow);
        headingKnown = true;
        positionKnown = true;
        headingLocked = true;
        positionLocked = true;
        cameraConfirmed = true;
        headingFromCamera = true;
        clearRuns();
        if (cameraThisLoop) {
            cameraUsed(nowSec, "Kinetic filter");
        }
    }

    /** Sets T so that the odometry pose {@code odom} maps exactly onto the field pose {@code field}. */
    private void setPose(Pose2 field, Pose2 odom) {
        double[] t = correctionFor(field, odom);
        theta = t[0];
        tx = t[1];
        ty = t[2];
    }

    /** The correction {theta (rad), tx (in), ty (in)} that maps the odometry pose {@code odom} exactly onto {@code field}. */
    private static double[] correctionFor(Pose2 field, Pose2 odom) {
        double th = Angles.normalize(field.heading - odom.heading);
        double c = Math.cos(th);
        double s = Math.sin(th);
        return new double[]{th, field.x - (c * odom.x - s * odom.y), field.y - (s * odom.x + c * odom.y)};
    }

    /** Sets theta, turning T about the robot's current field position (so the position does not jump). */
    private void setTheta(double newTheta) {
        if (lastOdom == null) {
            theta = Angles.normalize(newTheta);
            return;
        }
        double px = fieldX(lastOdom.x, lastOdom.y);
        double py = fieldY(lastOdom.x, lastOdom.y);
        setPose(new Pose2(px, py, lastOdom.heading + newTheta), lastOdom);
    }

    /** Turns T by {@code dTheta} (rad) about the robot's current field position. */
    private void turnBy(double dTheta) {
        setTheta(theta + dTheta);
    }

    /** The field pose a correction {theta, tx, ty} gives for an odometry pose. */
    private static Pose2 apply(double[] t, Pose2 odom) {
        double c = Math.cos(t[0]);
        double s = Math.sin(t[0]);
        return new Pose2(c * odom.x - s * odom.y + t[1], s * odom.x + c * odom.y + t[2], odom.heading + t[0]);
    }

    /** Mean of where each correction puts the odometry pose {@code odom}: x, y averaged, heading averaged the short way. */
    private static Pose2 meanPose(List<double[]> run, Pose2 odom) {
        double sx = 0.0;
        double sy = 0.0;
        List<Double> headings = new ArrayList<Double>();
        for (double[] t : run) {
            Pose2 p = apply(t, odom);
            sx += p.x;
            sy += p.y;
            headings.add(p.heading);
        }
        return new Pose2(sx / run.size(), sy / run.size(), meanAngle(headings));
    }

    /** Mean of angles (rad) that are close together: the first one plus the mean of the others' differences from it. */
    private static double meanAngle(List<Double> angles) {
        double first = angles.get(0);
        double sum = 0.0;
        for (double a : angles) {
            sum += Angles.error(first, a);
        }
        return Angles.normalize(first + sum / angles.size());
    }

    /** Mean of {x, y} pairs. */
    private static double[] meanXY(List<double[]> run) {
        double sx = 0.0;
        double sy = 0.0;
        for (double[] e : run) {
            sx += e[0];
            sy += e[1];
        }
        return new double[]{sx / run.size(), sy / run.size()};
    }

    /** Forgets every run of images waiting to be trusted. */
    private void clearRuns() {
        lockRun.clear();
        headingOutliers.clear();
        positionLockRun.clear();
        positionOutliers.clear();
    }

    /** True for a pose with real numbers. */
    private static boolean isValid(Pose2 p) {
        return p != null && isFinite(p.x) && isFinite(p.y) && isFinite(p.heading);
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
