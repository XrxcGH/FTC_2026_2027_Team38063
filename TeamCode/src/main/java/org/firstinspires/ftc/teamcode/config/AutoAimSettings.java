// ADVANCED (ask a mentor): TeleOp auto-aim, park assist, AprilTag filters and field positioning.
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

/**
 * Settings of the BioBuzzRobot auto-aim TeleOp: where to stand and how to drive there (AutoShoot), park assist (Park),
 * which AprilTag sightings count (Tags) and the fused field position (Positioning).
 */
public final class AutoAimSettings {
    private AutoAimSettings() {
    }

    /** AUTO-SHOOT: choosing where to stand and driving there. */
    public static final class AutoShoot {
        private AutoShoot() {
        }

        /** TUNE: TeleOp clearance from the HIVE frame and FLOWERS (in); autos use Checker.HIVE_KEEPOUT_MARGIN_IN. */
        public static double KEEPOUT_MARGIN_IN = 1.5;
        /** TUNE (G409, G417): may the planner drive under the HIVE between its foot bars? Keep false. */
        public static boolean ALLOW_UNDER_HIVE = false;
        /** TUNE: closest the robot's edge may stand to a wall (in; 0 = touching). */
        public static double WALL_CLEARANCE_IN = 0.25;
        /** MEASURED: the shooter may stand within this angle of the cell opening's center line (deg); 50 chosen 2026-12-17 after A1 scored at ~49 deg. Shot model: 90%+ to ~62 deg at 34-46 in. */
        @KineticTunable(units = "deg", min = 0, max = 60)
        public static double SHOOT_CONE_HALF_ANGLE_DEG = 50.0;
        /** TUNE: search step over the cone (deg) and over range (in). */
        @KineticTunable(units = "deg", min = 0.01)
        public static double SHOOT_CONE_STEP_DEG = 2.5;
        @KineticTunable(units = "in", min = 0.01)
        public static double SHOOT_RANGE_STEP_IN = 1.0;
        /** TUNE: range the planner prefers (in), same as Shooter.TUNER_START_RANGE_IN; the anchor start is 40.1 in since the wedges (2026-12-16). */
        public static double PREFERRED_RANGE_IN = 39.0;
        /** TUNE: plan cost of turning (in of travel per deg). */
        public static double PLAN_ROTATION_COST_IN_PER_DEG = 0.15;
        /** TUNE: plan cost of being off the preferred range (in of travel per in). */
        public static double PLAN_RANGE_COST_IN_PER_IN = 0.40;
        /** TUNE: plan cost of standing off the opening's center line (in of travel per deg). */
        public static double PLAN_AZIMUTH_COST_IN_PER_DEG = 0.20;

        // ---- driving to the scoring pose ----
        /** TUNE: hand over to fine alignment within this distance (in), heading (deg) and speed (in/s). */
        public static double APPROACH_HANDOFF_IN = 6.0;
        public static double APPROACH_HANDOFF_DEG = 25.0;
        public static double APPROACH_HANDOFF_SPEED_IN_S = 14.0;
        /** TUNE: approach time-out = distance / this speed (in/s) + APPROACH_TIMEOUT_EXTRA_SEC (s). */
        public static double APPROACH_TIMEOUT_SPEED_IN_S = 25.0;
        public static double APPROACH_TIMEOUT_EXTRA_SEC = 2.0;
        /** TUNE: slower than this (in/s) for APPROACH_STALL_SEC (s) while far away = stuck. */
        public static double APPROACH_STALL_SPEED_IN_S = 1.6;
        public static double APPROACH_STALL_SEC = 0.7;
        /** TUNE: no stall check this soon after the approach starts (s). */
        public static double APPROACH_STALL_GRACE_SEC = 0.8;
        /** TUNE: the stall check applies only farther than this from the pose (in). */
        public static double APPROACH_STALL_MIN_DIST_IN = 4.0;
        /** TUNE: a Pedro path waypoint closer than this to the previous one is dropped (in). */
        @KineticTunable(units = "in", min = 0.01)
        public static double PATH_MIN_LEG_IN = 0.5;

        // ---- route wall check (logic/driving/RouteSweep slides the robot's real outline along the route) ----
        /** TUNE: TeleOp wall check step (in, deg); the auto route checker uses Checker.PATH_SAMPLE_STEP_IN. */
        @KineticTunable(units = "in", min = 0.01)
        public static double PATH_SWEEP_STEP_IN = 1.0;
        @KineticTunable(units = "deg", min = 0.01)
        public static double PATH_SWEEP_STEP_DEG = 3.0;
        /** VERIFY: rounding the wall check forgives (in); keep far below WALL_CLEARANCE_IN. */
        @KineticTunable(units = "in", min = 0)
        public static double PATH_SWEEP_TOLERANCE_IN = 0.05;
        /** TUNE: finest step the wall check refines to near an obstacle (in). */
        @KineticTunable(units = "in", min = 0.01)
        public static double PATH_SWEEP_MIN_STEP_IN = 0.02;
        /** TUNE: most turning per inch driven when a turn is squeezed into a route (deg/in). */
        @KineticTunable(units = "deg/in", min = 0.01)
        public static double PATH_MAX_TURN_DEG_PER_IN = 4.0;
        /** TUNE: a squeezed-in turn ends this early so the heading can catch up (in). */
        @KineticTunable(units = "in", min = 0)
        public static double PATH_TURN_SETTLE_IN = 3.0;
        /** TUNE: angle step of the detour points tried for a long turn near a wall (deg). */
        @KineticTunable(units = "deg", min = 0.01, max = 180)
        public static double PATH_DETOUR_ANGLE_STEP_DEG = 15.0;

        // ---- fine alignment and camera trim ----
        /** TUNE: aligned when position (in), heading (deg), speed (in/s) and turn rate (deg/s) stay inside these for ALIGN_SETTLE_SEC. */
        @KineticTunable(units = "in", min = 0.01)
        public static double ALIGN_POS_TOL_IN = 1.5;
        @KineticTunable(units = "deg", min = 0.01)
        public static double ALIGN_HEADING_TOL_DEG = 2.0;
        public static double ALIGN_SPEED_TOL_IN_S = 1.5;
        public static double ALIGN_OMEGA_TOL_DEG_S = 8.0;
        /** TUNE: how long the robot must stay inside the align limits (s). */
        public static double ALIGN_SETTLE_SEC = 0.15;     // 0.15 (was 0.20, 2026-12-16): FEED re-checks aim and stillness every ball
        /** TUNE: alignment gives up after this (s); it still shoots inside the relaxed tolerance. */
        public static double ALIGN_TIMEOUT_SEC = 3.0;
        /** TUNE: pushed this far from the scoring pose after alignment = drive back (in). */
        public static double REAPPROACH_IN = 8.0;
        /** TUNE: turned this far from the hold heading = plan a new route (deg); must be more than APPROACH_HANDOFF_DEG. */
        public static double REAPPROACH_HEADING_DEG = 45.0;
        /** TUNE: let the camera nudge the hold pose (heading to the aim point, range to the planned range). */
        public static boolean VISION_TRIM_ENABLED = true;
        /** TUNE: share of the camera heading error used per update (0-1). */
        public static double VISION_HEADING_GAIN = 0.8;
        /** TUNE: largest heading trim per update (deg) and in total (deg). */
        public static double VISION_HEADING_STEP_DEG = 8.0;
        public static double VISION_HEADING_TRIM_MAX_DEG = 30.0;
        /** TUNE: share of the camera range error used per update (0-1). */
        public static double VISION_RANGE_GAIN = 0.5;
        /** TUNE: largest range trim per update (in) and in total (in). */
        public static double VISION_RANGE_STEP_IN = 1.5;
        public static double VISION_RANGE_TRIM_MAX_IN = 4.0;
        /** TUNE: least time between two camera trims (s). */
        public static double VISION_TRIM_PERIOD_SEC = 0.10;
        /** TUNE: the camera trims only within ALIGN_POS_TOL_IN x this factor and within this heading error (deg). */
        public static double VISION_TRIM_ENTER_POS_FACTOR = 6.0;
        public static double VISION_TRIM_ENTER_HEADING_DEG = 30.0;
        /** TUNE: the logic clock advances at most this per loop, so one slow loop cannot trip a timer (s). */
        public static double MAX_LOOP_DT_SEC = 0.2;

        // ---- the shot gate ----
        /** TUNE: feed only below this speed (in/s), turn rate (deg/s) and aim error (deg). */
        public static double SHOT_MAX_SPEED_IN_S = 3.0;
        public static double SHOT_MAX_OMEGA_DEG_S = 15.0;
        public static double SHOT_HEADING_TOL_DEG = 4.0;
        /** TUNE: after an alignment time-out, still shoot within this distance of the pose (in). */
        public static double SHOT_RELAXED_POS_TOL_IN = 3.0;
        /** TUNE: AUTO (and the 00 Robot Check flywheel step time-out): the flywheel must reach speed this soon once in place, or the volley is dropped (s); TeleOp waits while RT is held. 5.0 (2026-12-07, was 4.0): the robot needed longer. */
        public static double SPINUP_TIMEOUT_SEC = 5.0;
        /** TUNE: feeder pause when the UP cell's tags vanish (it may be tipping) (s). */
        public static double VISION_LOSS_PAUSE_SEC = 0.15;
        /** VERIFY: with a working camera, feed only after the camera or driver confirmed which cell is up. */
        public static boolean REQUIRE_HIVE_CONFIRMATION = true;
        /** TUNE: no HIVE tags seen at the scoring pose for this long = assume the other cell is up (s). */
        public static double HIVE_UNSEEN_FLIP_SEC = 1.0;
        /** TUNE: flips to the other side per press when no tags are seen (0 = stop at once; safe for first tests). */
        public static int MAX_UNSEEN_FLIPS = 0;
        /** TUNE: left stick beyond this (0-1) for DRIVER_OVERRIDE_SEC (s) cancels the automatic drive. */
        @KineticTunable(min = 0.01, max = 1)
        public static double DRIVER_OVERRIDE_STICK = 0.6;
        public static double DRIVER_OVERRIDE_SEC = 0.15;

        // ---- TeleOp pre-spin (BioBuzzRobot: the flywheel spins up before RT, so the auto-score starts with a fast wheel) ----
        /**
         * TUNE: true = while RT is not held and nothing else uses the flywheel, it spins to the shot-table speed whenever the camera
         * sees our UP cell within PRESPIN_MAX_RANGE_IN. The gate stays closed and the feeder off. It does not pause for intake or driving.
         */
        public static boolean PRESPIN_ENABLED = true;
        /** TUNE: pre-spin only when the camera's range from the ball exit to the UP cell's aim point is at most this (in). */
        @KineticTunable(units = "in", min = 0, max = 144)
        public static double PRESPIN_MAX_RANGE_IN = 72.0;
        /** TUNE: the pre-spin keeps the wheel this long after the camera last saw the cell in range (s), so a short tag gap does not brake it. */
        @KineticTunable(units = "s", min = 0, max = 2)
        public static double PRESPIN_HOLD_SEC = 1.0;
    }

    /** PARK ASSIST (hold Controls.PARK_BUTTON: drive into the own LOADING ZONE and hold; uses the AutoShoot drive). */
    public static final class Park {
        private Park() {
        }

        /** TUNE: park with at least this much robot in the LOADING ZONE (in); above Checker.PARK_MIN_OVERLAP_IN for drift. */
        @KineticTunable(units = "in", min = 0.01)
        public static double MIN_OVERLAP_IN = 8.0;
        /** TUNE: spacing of the park spots tried (in) and their headings (deg; 90 = square to the walls). */
        @KineticTunable(units = "in", min = 0.01)
        public static double GRID_STEP_IN = 1.0;
        @KineticTunable(units = "deg", min = 0.01, max = 360)
        public static double HEADING_STEP_DEG = 90.0;
        /** TUNE: most park spots wall-checked (nearest first) before "no safe route". */
        @KineticTunable(min = 1)
        public static int MAX_ROUTE_CHECKS = 150;
        /** TUNE: parked within this distance (in), heading (deg) and speed (in/s); the screen says "Parked". */
        @KineticTunable(units = "in", min = 0.01)
        public static double ARRIVE_IN = 2.0;
        @KineticTunable(units = "deg", min = 0.01)
        public static double ARRIVE_DEG = 10.0;
        @KineticTunable(units = "in/s", min = 0.01)
        public static double ARRIVE_SPEED_IN_S = 4.0;
        /** TUNE: TeleOp park cue ("PARK: leave in X s"): extra time for the driver to react (s). */
        @KineticTunable(units = "s", min = 0, max = 10)
        public static double PARK_CUE_LEAD_SEC = 2.0;
        /** TUNE: TeleOp park cue: time to settle in the zone after the drive (s). */
        @KineticTunable(units = "s", min = 0, max = 2)
        public static double PARK_CUE_SETTLE_SEC = 0.3;
        /**
         * The park cue searches the road again at most this often (s), and only after the robot moved more than this (in): one search
         * took up to 60 ms on a PC (more on the hub). In between, the last road is timed from where the robot is.
         */
        public static final double PARK_CUE_REPLAN_SEC = 1.0;
        public static final double PARK_CUE_REPLAN_IN = 12.0;
    }

    /**
     * FLOWER ASSIST (BioBuzzRobot, hold Controls.FLOWER_BUTTON next to a FLOWER): the shovel collect. The line-up uses the AUTO
     * numbers, the collect the Shovel.* numbers.
     */
    public static final class FlowerAssist {
        private FlowerAssist() {
        }

        /** TUNE: works only when the robot's center is within this distance of a FLOWER's center (in); farther = "drive closer". */
        @KineticTunable(units = "in", min = 0.01)
        public static double MAX_RANGE_IN = 36.0;
    }

    /** APRILTAG SIGHTINGS (which Limelight results count, and HIVE up/down/tip belief). */
    public static final class Tags {
        private Tags() {
        }

        /** TUNE: a Limelight result older than this is ignored (ms); CameraServo.MAX_FRAME_AGE_SEC limits steering. */
        public static double MAX_FRAME_AGE_MS = 250.0;
        /** TUNE: no NEW frame for this long with the link up = vision stalled (ms). */
        @KineticTunable(units = "ms", whileRunning = false)  // read at INIT: Kinetic locks it while RUNNING
        public static double FRAME_STALL_MS = 400.0;
        /** TUNE: stop trusting the camera timestamp after this many contradicting replies in a row (at least 1). */
        @KineticTunable(min = 1, whileRunning = false)  // read at INIT: Kinetic locks it while RUNNING
        public static int TS_DISTRUST_AFTER_REPLIES = 3;
        /** TUNE: tags nearer than this or farther than TAG_MAX_RANGE_IN are ignored (in). */
        public static double TAG_MIN_RANGE_IN = 8.0;
        public static double TAG_MAX_RANGE_IN = 110.0;
        /** TUNE: a tag this far from an UP or DOWN tag row height is rejected (in). */
        public static double TAG_HEIGHT_TOLERANCE_IN = 7.0;
        /** TUNE: judge UP/DOWN from the tag ID order only if the tags are this far apart (deg of tx). */
        public static double ORDER_MIN_TX_SPAN_DEG = 1.0;
        /** TUNE: the HIVE belief changes after this many NEW frames agree, over at least HIVE_CONFIRM_SEC (s). */
        @KineticTunable(units = "frames", min = 1)
        public static int HIVE_CONFIRM_FRAMES = 3;
        public static double HIVE_CONFIRM_SEC = 0.15;
        /** TUNE: UP cell seen this long = steady; also the AUTO settle time before shooting after a tip (s). */
        public static double HIVE_STABLE_SEEN_SEC = 0.5;
        /** TUNE: tags missing this long after a steady sighting = suspected tip (s). */
        public static double HIVE_LOST_SEC = 0.6;
    }

    /** POSITIONING: where the robot is (Pinpoint + gyros + every HIVE AprilTag the Limelight sees). */
    public static final class Positioning {
        private Positioning() {
        }

        /** Gyro for the odometry heading: AUTO = Pinpoint, switching to the hub IMU if they disagree (not if it turns the other way). */
        public enum HeadingSource { AUTO, PINPOINT, HUB_IMU }

        /** TUNE: which gyro the heading follows between camera fixes. */
        public static HeadingSource HEADING_SOURCE = HeadingSource.AUTO;
        /** TUNE: AUTO switches to the hub IMU if the gyros disagree by this (deg) within IMU_WINDOW_SEC (s). */
        public static double IMU_DISAGREE_DEG = 5.0;
        public static double IMU_WINDOW_SEC = 2.0;
        /** TUNE: plus this percent of the turn in the window (gyro scale errors grow with the turn; 3 % of 360 deg = 10.8 deg). */
        public static double IMU_DISAGREE_PCT = 3.0;
        /** TUNE: an auto's saved start pose is offered to the TeleOp only this soon after (s). */
        public static double START_CARRYOVER_MAX_AGE_SEC = 30.0;
        /** TUNE: odometry history kept to match a camera image to where the robot was (s). */
        public static double HISTORY_SEC = 1.0;
        /** TUNE: no camera fixes above this turn rate (deg/s) or speed (in/s): motion blur. */
        public static double CAMERA_MAX_OMEGA_DEG_S = 90.0;
        public static double CAMERA_MAX_SPEED_IN_S = 40.0;
        /** TUNE: tags of ONE cell needed to measure the heading. */
        public static int MIN_TAGS_FOR_HEADING = 2;
        /** TUNE: a cell's tags must fit the field map this well (RMS in). */
        public static double TAG_FIT_MAX_RESIDUAL_IN = 2.0;
        /** TUNE: a camera position this far outside the field is thrown away (in). */
        public static double FIELD_MARGIN_IN = 6.0;
        /** TUNE: share of each camera heading taken (0.01-1; small = smooth). */
        @KineticTunable(min = 0.01, max = 1)
        public static double HEADING_FILTER_ALPHA = 0.2;
        /** TUNE: a camera heading this far off is an outlier (deg), unless HEADING_OUTLIER_FRAMES (2 or more images) agree. */
        @KineticTunable(units = "deg", min = 0.01)
        public static double HEADING_OUTLIER_DEG = 12.0;
        @KineticTunable(min = 2)
        public static int HEADING_OUTLIER_FRAMES = 5;
        /** TUNE: share of each camera position taken (0.01-1). */
        @KineticTunable(min = 0.01, max = 1)
        public static double POSITION_FILTER_ALPHA = 0.3;
        /** TUNE: a camera position this far off is an outlier (in), unless POSITION_OUTLIER_FRAMES (2 or more images) agree. */
        @KineticTunable(units = "in", min = 0.01)
        public static double POSITION_OUTLIER_IN = 10.0;
        @KineticTunable(min = 2)
        public static int POSITION_OUTLIER_FRAMES = 3;
        /** TUNE: the first camera fix needs this many images (2 or more) that agree within these inches and degrees. */
        @KineticTunable(min = 2)
        public static int FIRST_LOCK_FRAMES = 3;
        @KineticTunable(units = "in", min = 0.01)
        public static double FIRST_LOCK_AGREE_IN = 4.0;
        @KineticTunable(units = "deg", min = 0.01)
        public static double FIRST_LOCK_AGREE_DEG = 6.0;
        /**
         * TUNE: TELEOP, once locked: a camera heading counts only from tags at least this far apart along the row (in). Two
         * neighbours (3.75 in) seen face-on gave a shaky heading that moved the FLOWER line-up several inches sideways.
         */
        @KineticTunable(units = "in", min = 0, max = 20)
        public static double MIN_HEADING_SPAN_IN = 9.0;
        /**
         * Which pose filter steers. Kinetic's filter (KineticShadow) always runs next to ours and writes "PoseCmp" lines to the hub
         * log; compare them first (tools/compare-pose-logs.py).
         */
        public enum PoseFilter {
            CURRENT,  // TeleOp: FieldPoseEstimator; AUTO: the camera average at each shooting stop resets the odometry
            KINETIC   // TeleOp: the field pose follows Kinetic's filter; AUTO: the shooting-stop reset moves the odometry to it
        }

        /** VERIFY (compare the hub logs first): which pose filter steers. CURRENT until the logs show KINETIC is better. */
        public static PoseFilter POSE_FILTER = PoseFilter.CURRENT;
        /** TUNE: Kinetic filter. Odometry std dev one second after a camera fix (in, deg); it grows with the time since. */
        public static double KINETIC_ODOMETRY_STD_IN = 1.0;
        public static double KINETIC_ODOMETRY_STD_DEG = 3.0;
        /** TUNE: Kinetic filter. Camera std dev for ONE tag up close (in, deg); 2+ tags: times KINETIC_MULTI_TAG_SCALE. */
        public static double KINETIC_VISION_STD_IN = 8.0;
        public static double KINETIC_VISION_STD_DEG = 29.0;
        public static double KINETIC_MULTI_TAG_SCALE = 0.25;
        /** TUNE: Kinetic filter. Camera std devs grow with the tag range: times (1 + range^2 / this) (in^2; 46500 = x1.03 at 40 in). */
        public static double KINETIC_DISTANCE_SCALE_IN2 = 46500.0;
        /** TUNE: hub log: a PoseCmp FIX line (camera image) at most this often, a TICK line this often (s). */
        public static double POSE_LOG_FIX_SEC = 0.1;
        public static double POSE_LOG_TICK_SEC = 0.5;
        /** TUNE: re-plan a route when the correction moved it more than this (in) or turned it (deg). */
        public static double ROUTE_REBUILD_SHIFT_IN = 3.0;
        public static double ROUTE_REBUILD_SHIFT_DEG = 3.0;
        /** TUNE: re-aim a hold spot or route end moved more than this (in, deg); keep under the arrive tolerances. */
        public static double TARGET_REBUILD_SHIFT_IN = 0.75;
        public static double TARGET_REBUILD_SHIFT_DEG = 1.0;
        /** TUNE: auto-aim stands on the PREFERRED_RANGE_IN arc within this angle of the cell's center line (deg); same as the shooting cone. */
        public static double ARC_HALF_ANGLE_DEG = 50.0;
        /**
         * TUNE: auto-aim may stand up to this much closer or farther than PREFERRED_RANGE_IN (in), inside the shot table's range. At
         * exactly 39 in a straight-on spot does not clear the wall, and after a tip the FLOWER blocks the right side at 38-39 in; the
         * shot table covers 33-43 in, so the whole band lets it shoot from the left, the right and straight on.
         */
        @KineticTunable(units = "in", min = 0, max = 15)
        public static double ARC_RANGE_BAND_IN = 10.0;
        /** TUNE: range step inside that band (in); PREFERRED_RANGE_IN is always one of the ranges tried. */
        @KineticTunable(units = "in", min = 0.1, max = 2)
        public static double ARC_RANGE_STEP_IN = 0.5;
        /** TUNE: cost of each inch closer than PREFERRED_RANGE_IN, in inches of driving (keeps 39 whenever it fits nearby). */
        @KineticTunable(units = "in/in", min = 0, max = 10)
        public static double ARC_RANGE_COST_IN_PER_IN = 1.5;

        // ---- the TeleOp START PLACE choice and saved poses ----
        /**
         * VERIFY: TeleOp START PLACE (RED): middle of tile C1, front on the audience wall, back to the HIVE (in, deg).
         * X and Y are computed at start-up from FieldGeometry and Robot.FRONT_EXTENT_IN; a Kinetic change of those does not reach them.
         */
        public static double DEFAULT_START_X_IN = FieldGeometry.CENTER_IN - FieldGeometry.TILE_PITCH_IN / 2.0;
        public static double DEFAULT_START_Y_IN = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        public static double DEFAULT_START_HEADING_DEG = -90.0;
        /** TUNE: a pose saved by an earlier OpMode is trusted only this soon after (s); not the START choice. */
        public static double POSE_CARRYOVER_MAX_AGE_SEC = 300.0;
    }
}
