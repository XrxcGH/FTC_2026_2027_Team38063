package org.firstinspires.ftc.teamcode.config;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.HiveSolid;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.StartRules;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/**
 * Checks the config/ constants for values that cannot work, so a typo shows up at INIT. It only READS them.
 * Errors stop the TeleOp from starting; warnings are suspicious values (a unit test fails on them); placeholders wait for a measurement.
 * Kinetic can save any value inside a {@code @KineticTunable} range, so a one-setting rule here is the same as that range, and a rule
 * between two settings is only a warning for an OpMode that does not need it (Manual TeleOp, the autos).
 */
public final class ConstantsCheck {

    /** The result of a check. */
    public static final class Report {
        /** Problems that make the robot unsafe or unable to run; INIT stops if there is any. */
        public final List<String> errors = new ArrayList<String>();
        /** Suspicious-but-legal values; shown to the team, does not stop the robot. */
        public final List<String> warnings = new ArrayList<String>();
        /** Names ("Group.NAME") of constants still marked ADD, i.e. waiting for a real measurement. */
        public final List<String> placeholders = new ArrayList<String>();

        /** True if there are no errors (warnings and placeholders do not count). */
        public boolean ok() {
            return errors.isEmpty();
        }
    }

    private ConstantsCheck() {
    }

    /**
     * Auto Route Picker (at INIT and again at PLAY): runs every check. A setting only the TeleOps use (buttons, park assist,
     * Manual controls, default start) is only a WARNING here, so it can never stop an auto.
     */
    public static Report run() {
        return runAll(false);
    }

    /**
     * BioBuzzRobot: every check of run() with the TeleOp settings as errors and the auto-only settings (route planner, FLOWER
     * seating, tip model) only as warnings, plus the camera position filter (never stops an auto).
     */
    public static Report runBioBuzz() {
        Report r = runAll(true);
        checkPositioning(r, AutoAimSettings.Positioning.HEADING_FILTER_ALPHA, AutoAimSettings.Positioning.POSITION_FILTER_ALPHA,
                AutoAimSettings.Positioning.HEADING_OUTLIER_FRAMES, AutoAimSettings.Positioning.POSITION_OUTLIER_FRAMES,
                AutoAimSettings.Positioning.FIRST_LOCK_FRAMES, new double[]{AutoAimSettings.Positioning.HEADING_OUTLIER_DEG,
                        AutoAimSettings.Positioning.POSITION_OUTLIER_IN, AutoAimSettings.Positioning.FIRST_LOCK_AGREE_IN,
                        AutoAimSettings.Positioning.FIRST_LOCK_AGREE_DEG});
        return r;
    }

    /**
     * Every check. {@code teleOpIsError}: true = BioBuzzRobot (a TeleOp setting problem is an error, an auto-only one a warning),
     * false = the autos (the other way round).
     */
    private static Report runAll(boolean teleOpIsError) {
        Report r = new Report();
        r.placeholders.addAll(Arrays.asList(BioBuzzConstants.PLACEHOLDERS));
        // Settings only the autos use (route planner, FLOWER seating, tip model, diagrams) go here: errors for the autos,
        // only warnings for BioBuzzRobot (it never uses them).
        Report autoOnly = new Report();

        // ---- the shot table and the planner band
        // Building the table also validates its rows; a bad table throws.
        ShotTable table = null;
        try {
            table = ShotTable.fromConstants();
        } catch (IllegalArgumentException e) {
            r.errors.add("Shooter.SHOT_TABLE: " + e.getMessage());
        }
        if (table != null) {
            // The planner stays RANGE_MARGIN_IN inside both ends of the table; the margins must not eat the whole table.
            double lo = table.minRange() + BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
            double hi = table.maxRange() - BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
            if (hi <= lo) {
                r.errors.add("Shooter.RANGE_MARGIN_IN is too large for the shot table: no range is left to shoot from.");
            }
            // A preferred range outside the usable band is only a warning: the planner still works.
            double preferred = AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN;
            if (preferred < lo || preferred > hi) {
                r.warnings.add("AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN (" + preferred + ") is outside the usable shot range ["
                        + lo + ", " + hi + "].");
            }
            // The route checker's standoff band must stay inside the table, or a route may shoot from a range with no measured speed.
            checkStandoffBand(autoOnly, AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN, AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN, table.minRange(), table.maxRange());
            checkNominalStandoff(autoOnly, AutoPlanning.Checker.SHOOT_STANDOFF_NOMINAL_IN, AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN,
                    AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN, BioBuzzConstants.Shooter.RANGE_MARGIN_IN);
        }

        // ---- shooter timing and windows
        // The "at speed" window is a fraction of the target speed (0.06 = 6 %): above 0 and at most AT_SPEED_FRAC_MAX (0.5),
        // the same limit Kinetic uses, so a live edit Kinetic accepts never fails the next INIT.
        double fracMax = BioBuzzConstants.Shooter.AT_SPEED_FRAC_MAX;
        if (!(BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC > 0 && BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC <= fracMax
                && BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC > 0 && BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC <= fracMax)) {
            r.errors.add("Shooter.AT_SPEED_BELOW_FRAC and AT_SPEED_ABOVE_FRAC must be above 0 and at most " + fracMax + ".");
        }
        // A dip as deep as the "at speed" window closes the window (the feeder pauses) before the dip is seen, so shots go uncounted.
        if (BioBuzzConstants.Shooter.SHOT_DIP_FRAC <= 0 || BioBuzzConstants.Shooter.SHOT_DIP_FRAC >= 0.5) {
            r.errors.add("Shooter.SHOT_DIP_FRAC must be between 0 and 0.5.");
        } else if (BioBuzzConstants.Shooter.SHOT_DIP_FRAC >= BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC) {
            r.warnings.add("Shooter.SHOT_DIP_FRAC is not smaller than AT_SPEED_BELOW_FRAC: the speed window will close"
                    + " before a dip is counted, so shots may be missed by the counter.");
        }
        if (BioBuzzConstants.Shooter.AT_SPEED_RISE_SEC < 0 || BioBuzzConstants.Shooter.AT_SPEED_FALL_SEC < 0
                || BioBuzzConstants.Shooter.SHOT_REFRACTORY_SEC < 0) {
            r.errors.add("Shooter times (AT_SPEED_RISE_SEC, AT_SPEED_FALL_SEC, SHOT_REFRACTORY_SEC) cannot be negative.");
        }
        // Rule G407: a robot may control at most 4 SCORING ELEMENTS (POLLEN + NECTAR). We only take POLLEN, so more than 4 shots is never legal.
        if (GameRules.POLLEN_CAPACITY < 1 || GameRules.POLLEN_CAPACITY > 4) {
            r.errors.add("GameRules.POLLEN_CAPACITY must be 1 to 4 (rule G407: a robot may control at most 4 SCORING ELEMENTS, POLLEN and NECTAR together).");
        }
        if (BioBuzzConstants.Shooter.FEED_SECONDS_PER_SHOT <= 0 || BioBuzzConstants.Shooter.VOLLEY_MAX_SEC <= 0) {
            r.errors.add("Shooter.FEED_SECONDS_PER_SHOT and VOLLEY_MAX_SEC must be positive.");
        } else if (BioBuzzConstants.Shooter.VOLLEY_MAX_SEC
                < BioBuzzConstants.Shooter.FEED_SECONDS_PER_SHOT * GameRules.POLLEN_CAPACITY) {
            r.warnings.add("Shooter.VOLLEY_MAX_SEC is shorter than FEED_SECONDS_PER_SHOT x GameRules.POLLEN_CAPACITY: a full"
                    + " volley may be cut short.");
        }
        within(r, "Shooter.EMPTY_AFTER_LAST_SHOT_SEC", BioBuzzConstants.Shooter.EMPTY_AFTER_LAST_SHOT_SEC, 0.7, 3.0, "s",
                "no new POLLEN this long while feeding = the hopper is empty");
        checkHopperEmptyTime(r, BioBuzzConstants.Shooter.EMPTY_AFTER_LAST_SHOT_SEC, BioBuzzConstants.Auto.TIME_PER_SHOT_SEC);
        // Servo power is -1..1; anything larger is a typo.
        if (Math.abs(BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER) > 1.0 || Math.abs(BioBuzzConstants.Shooter.FEEDER_REVERSE_POWER) > 1.0) {
            r.errors.add("Shooter.FEEDER_*_POWER must be between -1 and 1.");
        }
        within(r, "Shovel.COLLECT_WIGGLE_STALL_SEC", BioBuzzConstants.Shovel.COLLECT_WIGGLE_STALL_SEC, 0.05, 2.0, "s",
                "how long a wiggle's back-up may make no progress before it counts as stuck");
        within(r, "Shooter.FEEDER_FLOWER_CREEP_POWER", BioBuzzConstants.Shooter.FEEDER_FLOWER_CREEP_POWER, 0.0, 0.2, "",
                "the very slow feeder push while the shovel collects a FLOWER (gate closed)");
        // The jam-clearing reverse must be slow (a fast one can throw the ball or hurt the mechanism) and must run.
        checkJamPowers(r, BioBuzzConstants.Shooter.FEEDER_REVERSE_POWER, BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER,
                Controls.UNJAM_MAX_POWER);
        // The gate arm: BioBuzzRobot and the autos both use it.
        checkGate(r, BioBuzzConstants.Gate.OPEN_SEC, BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC, BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC,
                BioBuzzConstants.Gate.STILL_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_SPEED_IN_S, AutoAimSettings.AutoShoot.SHOT_MAX_OMEGA_DEG_S);
        // The shovel: both TeleOps put it out; the autos put it out at a FLOWER collect. BioBuzzRobot and the autos collect the same way.
        checkShovel(r, true);
        checkShovelCollect(r);

        // ---- robot size (rule R102: the start configuration fits an 18 in cube)
        if (BioBuzzConstants.Robot.LENGTH_IN <= 0 || BioBuzzConstants.Robot.WIDTH_IN <= 0) {
            r.errors.add("Robot.LENGTH_IN and WIDTH_IN must be positive.");
        } else {
            if (BioBuzzConstants.Robot.LENGTH_IN > 18.0 || BioBuzzConstants.Robot.WIDTH_IN > 18.0
                    || BioBuzzConstants.Robot.HEIGHT_IN > 18.0) {
                r.warnings.add("The robot is larger than the 18 in start cube (rule R102).");
            }
            checkRobotEdges(r, BioBuzzConstants.Robot.FRONT_EXTENT_IN, BioBuzzConstants.Robot.REAR_EXTENT_IN,
                    BioBuzzConstants.Robot.LEFT_EXTENT_IN, BioBuzzConstants.Robot.RIGHT_EXTENT_IN,
                    BioBuzzConstants.Robot.LENGTH_IN, BioBuzzConstants.Robot.WIDTH_IN, BioBuzzConstants.Robot.FRAME_FRONT_IN,
                    BioBuzzConstants.Robot.WEDGE_INNER_SIDE_IN, BioBuzzConstants.Robot.WEDGE_OUTER_SIDE_IN,
                    BioBuzzConstants.Robot.SHOVEL_EXTENDED_REACH_IN, BioBuzzConstants.Robot.SHOVEL_SWING_REACH_IN,
                    BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN);
        }
        // The shooter fires out the back, so the ball exit is at negative forward.
        if (BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN >= 0) {
            r.warnings.add("Robot.LAUNCH_POINT_FORWARD_IN is not negative, but the shooter fires out the BACK.");
        }

        // ---- the FLOWER collect seating (logic.run.FlowerSeat)
        checkFlowerSeat(autoOnly, BioBuzzConstants.Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN, BioBuzzConstants.Auto.FLOWER_SEAT_HEADING_TOLERANCE_DEG);

        // ---- planner
        // The cone half-angle is allowed either side of the opening's center line; 60 degrees is already extreme.
        if (AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG < 0 || AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG > 60) {
            r.errors.add("AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG must be between 0 and 60.");
        }
        if (AutoAimSettings.AutoShoot.SHOOT_CONE_STEP_DEG <= 0 || AutoAimSettings.AutoShoot.SHOOT_RANGE_STEP_IN <= 0) {
            r.errors.add("AutoAimSettings.AutoShoot.SHOOT_CONE_STEP_DEG and SHOOT_RANGE_STEP_IN must be positive.");
        }
        if (AutoAimSettings.AutoShoot.ALIGN_POS_TOL_IN <= 0 || AutoAimSettings.AutoShoot.ALIGN_HEADING_TOL_DEG <= 0) {
            r.errors.add("AutoAimSettings.AutoShoot.ALIGN_*_TOL must be positive.");
        }
        if (AutoAimSettings.AutoShoot.ALIGN_TIMEOUT_SEC <= AutoAimSettings.AutoShoot.ALIGN_SETTLE_SEC) {
            r.errors.add("AutoAimSettings.AutoShoot.ALIGN_TIMEOUT_SEC must be longer than ALIGN_SETTLE_SEC.");
        }
        checkReapproachHeading(r, AutoAimSettings.AutoShoot.REAPPROACH_HEADING_DEG, AutoAimSettings.AutoShoot.APPROACH_HANDOFF_DEG);
        checkSpillZone(autoOnly, GameRules.TIP_SPILL_REACH_IN, FieldGeometry.DOWN_CELL_PLAN_OUT_FAR_IN,
                GameRules.TIP_SPILL_MARGIN_IN, GameRules.TIP_FALL_WINDOW_SEC);
        checkTipStop(autoOnly, BioBuzzConstants.Auto.BALL_FLIGHT_SEC, BioBuzzConstants.Auto.TIP_STOP_LATENCY_SEC, BioBuzzConstants.Auto.TIME_PER_SHOT_SEC);
        checkAimAfterPreSpin(autoOnly, BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC, BioBuzzConstants.Auto.AIM_SPINUP_SEC);
        checkGentle(autoOnly, BioBuzzConstants.Auto.GENTLE_STOP_IN_PER_SEC2, BioBuzzConstants.Auto.GENTLE_START_IN_PER_SEC2);
        checkGardenWiggle(autoOnly, BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT, BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN,
                BioBuzzConstants.Auto.GARDEN_WALL_STALL_SEC);
        // Shared: BioBuzzRobot feeds with FEEDER_FORWARD_POWER too.
        checkPlanningNumbers(r, BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER, BioBuzzConstants.Auto.PLAN_SHOT_SUCCESS, BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC);
        checkStartSearch(autoOnly, AutoPlanning.Checker.START_SEARCH_STEP_IN, AutoPlanning.Checker.START_SEARCH_HEADING_STEP_DEG);
        checkStartPlacementMargin(autoOnly, AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN, AutoPlanning.Checker.START_PLACEMENT_MARGIN_DEG);
        checkStartSearchLimits(autoOnly, AutoPlanning.Checker.START_SEARCH_MAX_VALIDATIONS, AutoPlanning.Checker.START_SEARCH_TIE_SEC);
        checkPlacementWords(autoOnly, AutoPlanning.Checker.PLACEMENT_ALIGNED_TOLERANCE_DEG);
        checkRenderStartBands(autoOnly, AutoPlanning.Diagram.RENDER_START_BAND_THICKNESS_IN, AutoPlanning.Diagram.RENDER_START_BAND_OPACITY);
        // A stick value is 0..1: 0 or less would cancel the drive on stick noise, more than 1 could never be reached.
        if (AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_STICK <= 0 || AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_STICK > 1) {
            r.errors.add("AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_STICK must be between 0 and 1.");
        }

        // ---- route wall-safety check (RouteSweep): how finely the whole robot is checked along a drive
        if (AutoAimSettings.AutoShoot.PATH_SWEEP_STEP_IN <= 0 || AutoAimSettings.AutoShoot.PATH_SWEEP_STEP_DEG <= 0
                || AutoAimSettings.AutoShoot.PATH_SWEEP_MIN_STEP_IN <= 0 || AutoAimSettings.AutoShoot.PATH_MIN_LEG_IN <= 0) {
            r.errors.add("AutoAimSettings.AutoShoot.PATH_SWEEP_STEP_IN, PATH_SWEEP_STEP_DEG, PATH_SWEEP_MIN_STEP_IN and PATH_MIN_LEG_IN"
                    + " must be positive.");
        } else if (AutoAimSettings.AutoShoot.PATH_SWEEP_MIN_STEP_IN > AutoAimSettings.AutoShoot.PATH_SWEEP_STEP_IN) {
            r.errors.add("AutoAimSettings.AutoShoot.PATH_SWEEP_MIN_STEP_IN must not be larger than PATH_SWEEP_STEP_IN.");
        }
        if (AutoAimSettings.AutoShoot.PATH_MAX_TURN_DEG_PER_IN <= 0) {
            r.errors.add("AutoAimSettings.AutoShoot.PATH_MAX_TURN_DEG_PER_IN must be positive (the planner could never turn the robot"
                    + " away from a wall).");
        }
        if (AutoAimSettings.AutoShoot.PATH_TURN_SETTLE_IN < 0) {
            r.errors.add("AutoAimSettings.AutoShoot.PATH_TURN_SETTLE_IN cannot be negative.");
        }
        if (AutoAimSettings.AutoShoot.PATH_DETOUR_ANGLE_STEP_DEG <= 0
                || AutoAimSettings.AutoShoot.PATH_DETOUR_ANGLE_STEP_DEG > 180) {
            r.errors.add("AutoAimSettings.AutoShoot.PATH_DETOUR_ANGLE_STEP_DEG must be between 0 (exclusive) and 180 degrees.");
        }
        if (AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN < 0) {
            r.errors.add("AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN cannot be negative.");
        } else if (AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN >= AutoAimSettings.AutoShoot.WALL_CLEARANCE_IN) {
            // The forgiven amount comes off the wall clearance, so it must be smaller, or a route could touch the wall.
            r.warnings.add("AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN is not smaller than WALL_CLEARANCE_IN: a route that passes"
                    + " the check may touch the wall.");
        }

        // ---- vision
        if (AutoAimSettings.Tags.TAG_MIN_RANGE_IN >= AutoAimSettings.Tags.TAG_MAX_RANGE_IN) {
            r.errors.add("AutoAimSettings.Tags.TAG_MIN_RANGE_IN must be smaller than TAG_MAX_RANGE_IN.");
        }
        // Pitch is the camera's upward tilt in degrees (negative looks down). -20..80 is believable and catches typos such as 350 or -35.
        if (BioBuzzConstants.Vision.CAMERA_PITCH_UP_DEG < -20 || BioBuzzConstants.Vision.CAMERA_PITCH_UP_DEG > 80) {
            r.errors.add("Vision.CAMERA_PITCH_UP_DEG is outside -20..80 degrees.");
        }
        if (BioBuzzConstants.Vision.CAMERA_HEIGHT_IN <= 0) {
            r.errors.add("Vision.CAMERA_HEIGHT_IN must be positive.");
        }
        // The Limelight can be polled 1 to 250 times per second.
        if (HardwareNames.POLL_RATE_HZ < 1 || HardwareNames.POLL_RATE_HZ > 250) {
            r.errors.add("HardwareNames.POLL_RATE_HZ must be between 1 and 250.");
        }
        if (AutoAimSettings.Tags.HIVE_CONFIRM_FRAMES < 1) {
            r.errors.add("AutoAimSettings.Tags.HIVE_CONFIRM_FRAMES must be at least 1.");
        }
        // The camera timestamp is given up on after this many contradicting results in a row; 0 or less would mean "never trust it".
        if (AutoAimSettings.Tags.TS_DISTRUST_AFTER_REPLIES < 1) {
            r.errors.add("AutoAimSettings.Tags.TS_DISTRUST_AFTER_REPLIES must be at least 1.");
        }

        // ---- the camera-first aim timing (AutoShootController: BioBuzzRobot and the autos)
        checkCameraAimTimes(r, BioBuzzConstants.CameraServo.GAP_MAX_SEC, BioBuzzConstants.CameraServo.MAX_FRAME_AGE_SEC);

        // ---- the field numbers must fit each other (size, tiles, HIVE, FLOWERS, zones)
        checkFieldNumbers(r, FieldGeometry.SIZE_IN, FieldGeometry.TILE_PITCH_IN, FieldGeometry.TILES_PER_SIDE,
                FieldGeometry.HIVE_FRAME_WIDTH_X_IN, FieldGeometry.HIVE_FRAME_DEPTH_Y_IN,
                FieldGeometry.RED_HIVE_AXIS_X_IN, FieldGeometry.CELL_OPENING_WIDTH_IN,
                FieldGeometry.FLOWER_CENTERS_IN, FieldGeometry.FLOWER_POLLEN_CENTER_FROM_WALL_IN,
                FieldGeometry.RED_LOADING_ZONE_X_MIN_IN, FieldGeometry.RED_LOADING_ZONE_X_MAX_IN,
                FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN, FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN);

        checkHiveSolid(r, AutoPlanning.Checker.HIVE_SOLID_HEIGHT_IN, Math.max(BioBuzzConstants.Robot.HEIGHT_IN, BioBuzzConstants.Vision.CAMERA_HEIGHT_IN),
                FieldGeometry.HIVE_LOWEST_CELL_POINT_IN, AutoPlanning.Checker.HIVE_LANE_MARGIN_IN, BioBuzzConstants.Robot.WIDTH_IN);
        checkClusterGeometry(r, FieldGeometry.UP_CELL_TAG_ROW_OUT_IN, FieldGeometry.UP_CELL_TAG_ROW_Z_IN,
                FieldGeometry.UP_CELL_ORIGIN_OUT_IN, FieldGeometry.UP_CELL_ORIGIN_Z_IN,
                FieldGeometry.DOWN_CELL_TAG_ROW_OUT_IN, FieldGeometry.DOWN_CELL_TAG_ROW_Z_IN,
                FieldGeometry.HIVE_PIVOT_Z_IN, FieldGeometry.HIVE_TIP_ANGLE_DEG, FieldGeometry.CELL_TILT_DEG,
                FieldGeometry.TAG_ROW_BEHIND_CELL_FRONT_IN, FieldGeometry.CLUSTER_ORIGIN_ABOVE_STICKER_IN);

        // ---- the HIVE tip arithmetic must reproduce FIRST's own calibration table
        checkTipModel(autoOnly, GameRules.NECTAR_STAGED_IN_UP_CELL, GameRules.NECTAR_POLLEN_EQUIVALENT_NUMERATOR,
                GameRules.NECTAR_POLLEN_EQUIVALENT_DENOMINATOR, GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD,
                AutoPlanning.Checker.TIP_PLANNING_MARGIN_POLLEN, GameRules.PRELOAD_POLLEN);

        // ---- the field model must hold together
        // Build the field from the constants and check every aim point is on it; this catches a typo in the HIVE geometry.
        try {
            FieldModel f = new FieldModel();
            for (Alliance a : Alliance.values()) {
                for (Side s : Side.values()) {
                    CellSpec c = f.cell(a, s);
                    if (!f.fieldRect().contains(c.originX, c.originY)) {
                        r.errors.add("Field geometry puts the " + c + " aim point outside the field.");
                    }
                }
            }
        } catch (RuntimeException e) {
            r.errors.add("Field geometry is invalid: " + e.getMessage());
        }

        // ---- settings only the TeleOps use: errors for BioBuzzRobot, only warnings for the autos (they never use them)
        Report teleOp = new Report();
        checkTeleOpSettings(teleOp);
        if (teleOpIsError) {
            r.errors.addAll(teleOp.errors);
        } else {
            r.warnings.addAll(teleOp.errors);
        }
        r.warnings.addAll(teleOp.warnings);
        if (teleOpIsError) {
            r.warnings.addAll(autoOnly.errors);
        } else {
            r.errors.addAll(autoOnly.errors);
        }
        r.warnings.addAll(autoOnly.warnings);
        return r;
    }

    /** Settings only the TeleOps use: buttons, park assist, Manual controls and default start. */
    private static void checkTeleOpSettings(Report r) {
        Button indexerButton = Controls.UNJAM_INDEXER_BUTTON;
        Button shooterButton = Controls.UNJAM_SHOOTER_BUTTON;
        if (indexerButton == shooterButton) {
            r.errors.add("Controls.UNJAM_INDEXER_BUTTON and UNJAM_SHOOTER_BUTTON are the same button.");
        }
        for (Button unjam : new Button[]{indexerButton, shooterButton}) {
            if (unjam == Controls.SHOOT_BUTTON || unjam == Controls.HAND_SHOOT_BUTTON || unjam == Controls.MANUAL_SHOOT_BUTTON
                    || unjam == Controls.FLOWER_BUTTON || unjam == Controls.DRIVE_MODE_BUTTON || unjam == Controls.HEADING_RESET_BUTTON) {
                r.errors.add("A jam-clearing button (" + unjam + ") is also used for shooting, the FLOWER assist, the drive-mode switch or the heading zero.");
            }
        }
        // Two jobs on one button clash only if both are read at the same time: after PLAY, or at INIT (the alliance choice; SHOOT also
        // steps the start choice at INIT). An INIT-only button may share a PLAY-only one.
        Button[][] sameTime = {
                {Controls.SHOOT_BUTTON, Controls.FLOWER_BUTTON, Controls.HAND_SHOOT_BUTTON, Controls.DRIVE_MODE_BUTTON,
                        Controls.HEADING_RESET_BUTTON, Controls.INTAKE_BUTTON, Controls.SLOW_MODE_BUTTON},
                {Controls.SHOOT_BUTTON, Controls.ALLIANCE_RED_BUTTON, Controls.ALLIANCE_BLUE_BUTTON}};
        for (Button[] buttons : sameTime) {
            for (int i = 0; i < buttons.length; i++) {
                for (int j = i + 1; j < buttons.length; j++) {
                    if (buttons[i] == buttons[j]) {
                        r.errors.add("Controls assigns the button " + buttons[i] + " to two functions.");
                    }
                }
            }
        }
        List<Button> taken = new ArrayList<Button>(Arrays.asList(Controls.SHOOT_BUTTON, Controls.FLOWER_BUTTON, Controls.HAND_SHOOT_BUTTON,
                Controls.DRIVE_MODE_BUTTON, Controls.HEADING_RESET_BUTTON,
                Controls.ALLIANCE_RED_BUTTON, Controls.ALLIANCE_BLUE_BUTTON,
                Controls.UNJAM_INDEXER_BUTTON, Controls.UNJAM_SHOOTER_BUTTON,
                Controls.INTAKE_BUTTON));
        List<String> takenBy = new ArrayList<String>(Arrays.asList("Controls.SHOOT_BUTTON", "Controls.FLOWER_BUTTON", "Controls.HAND_SHOOT_BUTTON", "Controls.DRIVE_MODE_BUTTON",
                "Controls.HEADING_RESET_BUTTON", "Controls.ALLIANCE_RED_BUTTON", "Controls.ALLIANCE_BLUE_BUTTON", "Controls.UNJAM_INDEXER_BUTTON",
                "Controls.UNJAM_SHOOTER_BUTTON", "Controls.INTAKE_BUTTON"));
        checkParkButton(r, Controls.PARK_BUTTON, taken.toArray(new Button[0]), takenBy.toArray(new String[0]));
        checkManualSettings(r, true);
        checkParkButton(r, Controls.PARK_BUTTON, new Button[]{Controls.REVERSE_INTAKE_BUTTON},
                new String[]{"Controls.REVERSE_INTAKE_BUTTON"});
        for (Button reverse : new Button[]{Controls.REVERSE_INTAKE_BUTTON}) {
            // the alliance buttons are read only at INIT, the reverse buttons only after PLAY: no clash
            if (reverse == Controls.SHOOT_BUTTON || reverse == Controls.FLOWER_BUTTON || reverse == Controls.HAND_SHOOT_BUTTON
                    || reverse == Controls.MANUAL_SHOOT_BUTTON || reverse == Controls.DRIVE_MODE_BUTTON
                    || reverse == Controls.HEADING_RESET_BUTTON) {
                r.errors.add("An intake reverse button (" + reverse + ") is also used for auto-shooting, the drive-mode switch or the heading zero.");
            }
        }
        checkParkSettings(r, AutoAimSettings.Park.MIN_OVERLAP_IN, AutoPlanning.Checker.PARK_MIN_OVERLAP_IN, AutoAimSettings.Park.ARRIVE_IN,
                AutoAimSettings.Park.ARRIVE_DEG, AutoAimSettings.Park.ARRIVE_SPEED_IN_S, AutoAimSettings.Park.GRID_STEP_IN,
                AutoAimSettings.Park.HEADING_STEP_DEG, AutoAimSettings.Park.MAX_ROUTE_CHECKS,
                FieldGeometry.RED_LOADING_ZONE_X_MAX_IN - FieldGeometry.RED_LOADING_ZONE_X_MIN_IN,
                AutoAimSettings.AutoShoot.WALL_CLEARANCE_IN);
        checkPreSpin(r);
        checkBioBuzzSticks(r, BioBuzzConstants.Driving.BIOBUZZROBOT_STICK_DEADBAND, BioBuzzConstants.Driving.BIOBUZZROBOT_TURN_WHILE_DRIVING);

        // The TeleOp default start must be on the field, clear of the HIVE and FLOWERS, and a legal set-up place (G304).
        try {
            FieldModel f = new FieldModel();
            Pose2 defaultStart = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN,
                    AutoAimSettings.Positioning.DEFAULT_START_Y_IN, AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG);
            checkStartPose(r, f, "AutoAimSettings.Positioning.DEFAULT_START_*", defaultStart);
            checkLegalStart(r, f, "AutoAimSettings.Positioning.DEFAULT_START_*", defaultStart);
        } catch (RuntimeException e) {
            r.errors.add("Field geometry is invalid, so AutoAimSettings.Positioning.DEFAULT_START_* cannot be checked: " + e.getMessage());
        }
    }

    // FIRST's calibration of a HIVE cell (Event Field Setup Guide V1.0, section 12.3): an EMPTY cell tips with the 8th POLLEN, not 7;
    // a cell holding the 3 staged NECTAR tips with the 3rd, not 2. Field facts, not tuning.
    private static final int OFFICIAL_STAGED_NECTAR = 3;
    private static final int OFFICIAL_EMPTY_CELL_NO_TIP_POLLEN = 7;
    private static final int OFFICIAL_EMPTY_CELL_TIP_POLLEN = 8;
    private static final int OFFICIAL_STAGED_CELL_NO_TIP_POLLEN = 2;
    private static final int OFFICIAL_STAGED_CELL_TIP_POLLEN = 3;

    /** G409 spill zone: it must reach past the far end of the tipped cell ({@code downCellFarIn}); margin and fall time cannot be negative. */
    static void checkSpillZone(Report r, double reachIn, double downCellFarIn, double marginIn, double fallSec) {
        if (!(reachIn > downCellFarIn)) {
            r.errors.add("GameRules.TIP_SPILL_REACH_IN (" + reachIn + " in) must be more than the far end of the tipped cell (FieldGeometry.DOWN_CELL_PLAN_OUT_FAR_IN, "
                    + downCellFarIn + " in): what falls out of a tipped cell lands beyond its own mouth, so a zone that stops at the cell guards nothing.");
        }
        if (marginIn < 0.0 || fallSec < 0.0) {
            r.errors.add("GameRules.TIP_SPILL_MARGIN_IN (" + marginIn + ") and TIP_FALL_WINDOW_SEC (" + fallSec + ") cannot be negative.");
        }
    }

    /** The "hopper empty" wait must be longer than the time between two POLLEN, or a volley can end after 1 or 2 shots. */
    static void checkHopperEmptyTime(Report r, double emptyAfterSec, double secondsPerShot) {
        if (emptyAfterSec <= secondsPerShot) {
            r.warnings.add("Shooter.EMPTY_AFTER_LAST_SHOT_SEC (" + emptyAfterSec + " s) is not longer than Auto.TIME_PER_SHOT_SEC (" + secondsPerShot
                    + " s): the next POLLEN may not be seen in time, so a volley can end after only 1 or 2 shots.");
        }
    }

    /**
     * The camera heading trim must stay below the shot heading tolerance, or the gate (odometry only) can refuse forever.
     * Not called by run(): the shot gate reads the camera's own aim error while tags are seen.
     */
    static void checkTrimVsShotTolerance(Report r, double trimMaxDeg, double shotTolDeg) {
        if (trimMaxDeg >= shotTolDeg) {
            r.warnings.add("AutoAimSettings.AutoShoot.VISION_HEADING_TRIM_MAX_DEG (" + trimMaxDeg + " degrees) is not smaller than SHOT_HEADING_TOL_DEG (" + shotTolDeg
                    + " degrees): if the camera and odometry disagree, the robot turns away and the shot gate says HEADING_ERROR forever.");
        }
    }

    /** POLLEN flight time and time between POLLEN must be positive; the feeder stop delay cannot be negative. */
    static void checkTipStop(Report r, double flightSec, double stopLatencySec, double secondsPerShot) {
        if (!(flightSec > 0.0) || !(secondsPerShot > 0.0)) {
            r.errors.add("Auto.BALL_FLIGHT_SEC (" + flightSec + ") and TIME_PER_SHOT_SEC (" + secondsPerShot + ") must be positive: they are the seconds a POLLEN is in the"
                    + " air and the seconds between two POLLEN of a volley.");
        }
        if (stopLatencySec < 0.0) {
            r.errors.add("Auto.TIP_STOP_LATENCY_SEC (" + stopLatencySec + ") cannot be negative: it is the time from the tipping POLLEN landing until the feeder has stopped.");
        }
    }

    /** Kinetic's limits for the shovel angles (deg from the hard stop) and its extend time (s). */
    // 300 deg servo minus the smallest EXTENDED_DEG (45)
    static final double SHOVEL_STOP_MAX_DEG = 255.0;
    static final double SHOVEL_STOWED_MAX_DEG = 15.0;
    static final double SHOVEL_EXTENDED_MIN_DEG = 45.0;
    static final double SHOVEL_EXTENDED_MAX_DEG = 180.0;
    static final double SHOVEL_EXTEND_MIN_SEC = 0.05;
    static final double SHOVEL_EXTEND_MAX_SEC = 2.0;
    /** Kinetic's limits for the FLOWER collect: distances (in), power (0-1), gains, times (s). */
    static final double COLLECT_DISTANCE_MAX_IN = 24.0;
    /** Smallest gap (in) to the plate where the shovel swings: it reaches Robot.SHOVEL_SWING_REACH_IN - FRONT_EXTENT_IN (4.42 in) past the front. */
    static final double COLLECT_SWING_GAP_MIN_IN = 4.5;
    static final double COLLECT_DRIVE_IN_MIN_IN = 0.5;
    static final double COLLECT_POWER_MIN = 0.05;
    static final double COLLECT_POWER_MAX = 0.6;
    static final double COLLECT_CENTER_KP_MAX = 0.5;
    static final double COLLECT_HEADING_KP_MAX = 0.2;
    static final double COLLECT_PROGRESS_MIN_IN = 0.01;
    static final double COLLECT_STALL_MIN_SEC = 0.05;
    static final double COLLECT_STALL_MAX_SEC = 2.0;
    static final double COLLECT_HOLD_MAX_SEC = 10.0;
    static final double COLLECT_STOW_TIMEOUT_MIN_SEC = 0.5;

    /**
     * The shovel (both TeleOps and the AUTO FLOWER collect put it out): each setting inside its Kinetic range, and EXTENDED inside the
     * servo's 300 deg (else it silently stops short). {@code crossFieldIsError}: false (Manual TeleOp) = that two-setting rule is only a
     * warning. The jog rule is in {@link #checkShovelCollect} (Manual TeleOp never jogs).
     */
    static void checkShovel(Report r, boolean crossFieldIsError) {
        within(r, "Shovel.STOP_SERVO_DEG", BioBuzzConstants.Shovel.STOP_SERVO_DEG, 0.0, SHOVEL_STOP_MAX_DEG, "deg",
                "where the hard stop is, from the servo's end");
        within(r, "Shovel.STOWED_DEG", BioBuzzConstants.Shovel.STOWED_DEG, 0.0, SHOVEL_STOWED_MAX_DEG, "deg",
                "how far stowed is off the hard stop");
        within(r, "Shovel.EXTENDED_DEG", BioBuzzConstants.Shovel.EXTENDED_DEG, SHOVEL_EXTENDED_MIN_DEG, SHOVEL_EXTENDED_MAX_DEG, "deg",
                "how far the shovel swings out from the hard stop");
        within(r, "Shovel.EXTEND_SEC", BioBuzzConstants.Shovel.EXTEND_SEC, SHOVEL_EXTEND_MIN_SEC, SHOVEL_EXTEND_MAX_SEC, "s",
                "the time the shovel needs to swing out");
        double stop = BioBuzzConstants.Shovel.STOP_SERVO_DEG;
        double out = BioBuzzConstants.Shovel.EXTENDED_DEG;
        if (stop + out > BioBuzzConstants.Shovel.SERVO_RANGE_DEG) {
            (crossFieldIsError ? r.errors : r.warnings).add(String.format(Locale.ROOT, "Shovel.STOP_SERVO_DEG + Shovel.EXTENDED_DEG = %.0f + %.0f deg is past the servo's %.0f deg:"
                    + " the shovel stops short of EXTENDED.", stop, out, BioBuzzConstants.Shovel.SERVO_RANGE_DEG));
        }
    }

    /** The FLOWER collect (BioBuzzRobot and AUTO): each setting inside its Kinetic range, and the drive in no longer than the standoff. */
    /**
     * Two settings: the AUTO collect and TeleOp FlowerAssist put the shovel out anywhere within {@code lineUpTolIn} (in) and
     * {@code turnDeg} (deg) of the collect spot. So the gap {@code standoffIn} (in) must hold the swing past the front (4.42 in), that
     * tolerance, and the shovel corner turned by {@code turnDeg} (6.6 in x sin 4 deg = 0.46 in): 5.88 in today.
     */
    static void checkCollectSwingGap(Report r, double standoffIn, double lineUpTolIn, double turnDeg) {
        double swingIn = BioBuzzConstants.Robot.SHOVEL_SWING_REACH_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN;
        double cornerIn = BioBuzzConstants.Robot.SHOVEL_HALF_WIDTH_IN * Math.sin(Math.toRadians(turnDeg));
        double needIn = swingIn + lineUpTolIn + cornerIn;
        if (standoffIn < needIn) {
            r.errors.add(String.format(Locale.ROOT, "Shovel.COLLECT_STANDOFF_IN = %.2f in is too small for AutoPlanning.Run."
                    + "FLOWER_LINEUP_TOL_IN = %.2f in and TURN_DONE_DEG = %.1f deg: the shovel goes out up to that far off the spot and swings"
                    + " %.2f in past the front, so it could hit the FLOWER plate. Make the gap at least %.2f in or the tolerance smaller.",
                    standoffIn, lineUpTolIn, turnDeg, swingIn + cornerIn, needIn));
        }
    }

    static void checkShovelCollect(Report r) {
        double out = BioBuzzConstants.Shovel.EXTENDED_DEG;
        if (BioBuzzConstants.Shovel.COLLECT_JOG_DEG > 0.0 && out - BioBuzzConstants.Shovel.COLLECT_JOG_DEG < BioBuzzConstants.Shovel.STOWED_DEG) {
            r.errors.add(String.format(Locale.ROOT, "Shovel.EXTENDED_DEG - Shovel.COLLECT_JOG_DEG = %.0f - %.0f deg is below STOWED_DEG (%.0f deg):"
                    + " a jog would stow the shovel inside the FLOWER.", out, BioBuzzConstants.Shovel.COLLECT_JOG_DEG, BioBuzzConstants.Shovel.STOWED_DEG));
        }
        within(r, "Shovel.COLLECT_STANDOFF_IN", BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN, COLLECT_SWING_GAP_MIN_IN, COLLECT_DISTANCE_MAX_IN,
                "in", "the gap to the FLOWER plate where the shovel goes out (it swings out up to 4.42 in past the front)");
        within(r, "Shovel.COLLECT_DRIVE_IN_MAX_IN", BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN, COLLECT_DRIVE_IN_MIN_IN,
                COLLECT_DISTANCE_MAX_IN, "in", "the longest drive in");
        within(r, "Shovel.CLEAR_BEFORE_STOW_IN", BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN, COLLECT_SWING_GAP_MIN_IN, COLLECT_DISTANCE_MAX_IN,
                "in", "the gap to the FLOWER plate before the shovel may stow (it swings in up to 4.42 in past the front)");
        if (BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN > BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN) {
            // two settings: Kinetic's ranges cannot hold this rule, so its words differ from the one-setting errors above
            r.errors.add("The longest drive in, Shovel.COLLECT_DRIVE_IN_MAX_IN = " + BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN
                    + " in, is more than the gap it starts from, Shovel.COLLECT_STANDOFF_IN = " + BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN
                    + " in: the front would end over the FLOWER plate.");
        }
        checkCollectSwingGap(r, BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN, AutoPlanning.Run.FLOWER_LINEUP_TOL_IN, AutoPlanning.Run.TURN_DONE_DEG);
        within(r, "Shovel.COLLECT_DRIVE_POWER", BioBuzzConstants.Shovel.COLLECT_DRIVE_POWER, COLLECT_POWER_MIN, COLLECT_POWER_MAX, "",
                "the power of the wiggles and the drive out");
        within(r, "Shovel.COLLECT_DRIVE_IN_POWER", BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_POWER, COLLECT_POWER_MIN, COLLECT_POWER_MAX, "",
                "the power of the slow drive in");
        within(r, "Shovel.COLLECT_CENTER_KP_PER_IN", BioBuzzConstants.Shovel.COLLECT_CENTER_KP_PER_IN, 0.0, COLLECT_CENTER_KP_MAX, "per in",
                "the sideways power that keeps the robot centered");
        within(r, "Shovel.COLLECT_HEADING_KP_PER_DEG", BioBuzzConstants.Shovel.COLLECT_HEADING_KP_PER_DEG, 0.0, COLLECT_HEADING_KP_MAX,
                "per deg", "the turn power that keeps the robot straight");
        within(r, "Shovel.COLLECT_PROGRESS_IN", BioBuzzConstants.Shovel.COLLECT_PROGRESS_IN, COLLECT_PROGRESS_MIN_IN, 1.0, "in",
                "the progress that counts as still moving");
        within(r, "Shovel.COLLECT_STALL_SEC", BioBuzzConstants.Shovel.COLLECT_STALL_SEC, COLLECT_STALL_MIN_SEC, COLLECT_STALL_MAX_SEC, "s",
                "the time without progress that means the shovel hit the back wall");
        within(r, "Shovel.AUTO_STOW_DELAY_SEC", BioBuzzConstants.Shovel.AUTO_STOW_DELAY_SEC, 0.0, 2.0, "s",
                "how long the AUTO shovel stays down after backing clear of the FLOWER");
        within(r, "Shovel.COLLECT_CENTER_MIN_POWER", BioBuzzConstants.Shovel.COLLECT_CENTER_MIN_POWER, 0.0, 0.2, "power",
                "least sideways power while off the FLOWER's centerline");
        within(r, "Shovel.COLLECT_FLOWER1_RIGHT_TRIM_IN", BioBuzzConstants.Shovel.COLLECT_FLOWER1_RIGHT_TRIM_IN, -3.0, 3.0, "in",
                "AUTO side trim at FLOWER 1");
        within(r, "Shovel.COLLECT_FLOWER2_RIGHT_TRIM_IN", BioBuzzConstants.Shovel.COLLECT_FLOWER2_RIGHT_TRIM_IN, -3.0, 3.0, "in",
                "AUTO side trim at FLOWER 2");
        within(r, "Auto.ODOMETRY_FIX_MAX_IN", BioBuzzConstants.Auto.ODOMETRY_FIX_MAX_IN, 0.0, 24.0, "in",
                "how far the camera may move the odometry at a shot (0 = never)");
        within(r, "Auto.ODOMETRY_FIX_FRAMES", BioBuzzConstants.Auto.ODOMETRY_FIX_FRAMES, 1, 10, "images",
                "camera images in a row that must agree before the odometry reset");
        within(r, "Auto.ODOMETRY_FIX_AGREE_IN", BioBuzzConstants.Auto.ODOMETRY_FIX_AGREE_IN, 0.1, 4.0, "in",
                "how close those images must agree");
        within(r, "Auto.ODOMETRY_FIX_HEADING_DEG", BioBuzzConstants.Auto.ODOMETRY_FIX_HEADING_DEG, 0.5, 10.0, "deg",
                "the tags' heading must agree with the Pinpoint's this closely for the reset");
        within(r, "Auto.ODOMETRY_FIX_STILL_IN_S", BioBuzzConstants.Auto.ODOMETRY_FIX_STILL_IN_S, 0.1, 10.0, "in/s",
                "standing still for the odometry reset: speed");
        within(r, "Auto.ODOMETRY_FIX_STILL_DEG_S", BioBuzzConstants.Auto.ODOMETRY_FIX_STILL_DEG_S, 1.0, 60.0, "deg/s",
                "standing still for the odometry reset: turn rate");
        within(r, "Shovel.COLLECT_JOG_DEG", BioBuzzConstants.Shovel.COLLECT_JOG_DEG, 0.0, 90.0, "deg",
                "how far the shovel lifts on each jog at the back wall (0 = no jog)");
        within(r, "Shovel.COLLECT_JOG_COUNT", BioBuzzConstants.Shovel.COLLECT_JOG_COUNT, 0.0, 4.0, "",
                "how many jogs at the back wall (0 = no jog)");
        within(r, "Shovel.COLLECT_JOG_HALF_SEC", BioBuzzConstants.Shovel.COLLECT_JOG_HALF_SEC, 0.05, 1.0, "s",
                "time up, then down, for one jog");
        within(r, "Shovel.COLLECT_WIGGLE_IN", BioBuzzConstants.Shovel.COLLECT_WIGGLE_IN, 0.0, 4.0, "in",
                "how far the robot backs up and pushes in again after the wait (0 = no wiggle)");
        within(r, "Shovel.COLLECT_WIGGLE_COUNT", BioBuzzConstants.Shovel.COLLECT_WIGGLE_COUNT, 1.0, 4.0, "",
                "how many wiggles after the wait");
        within(r, "Shovel.COLLECT_SEC", BioBuzzConstants.Shovel.COLLECT_SEC, 0.0, COLLECT_HOLD_MAX_SEC, "s",
                "the wait at the back wall with the intake on");
        within(r, "Shovel.STOW_TIMEOUT_SEC", BioBuzzConstants.Shovel.STOW_TIMEOUT_SEC, COLLECT_STOW_TIMEOUT_MIN_SEC, COLLECT_HOLD_MAX_SEC, "s",
                "how long the shovel stays out after LT is let go before it stows anyway");
    }

    /** Kinetic's limits for BioBuzzRobot's pre-spin: range (in, the field's width) and hold (s). */
    static final double PRESPIN_RANGE_MAX_IN = 144.0;
    static final double PRESPIN_HOLD_MAX_SEC = 2.0;

    /** BioBuzzRobot's pre-spin: range 0 to 144 in, hold 0 to 2 s (the same as their Kinetic range). */
    static void checkPreSpin(Report r) {
        within(r, "AutoShoot.PRESPIN_MAX_RANGE_IN", AutoAimSettings.AutoShoot.PRESPIN_MAX_RANGE_IN, 0.0, PRESPIN_RANGE_MAX_IN, "in",
                "the farthest camera range to the UP cell at which the flywheel spins up before RT");
        within(r, "AutoShoot.PRESPIN_HOLD_SEC", AutoAimSettings.AutoShoot.PRESPIN_HOLD_SEC, 0.0, PRESPIN_HOLD_MAX_SEC, "s",
                "how long the pre-spin keeps the wheel after the camera last saw the cell");
    }

    /** A one-setting rule: {@code value} from {@code min} to {@code max} ({@code units}), else an error that names it and its meaning. */
    private static void within(Report r, String name, double value, double min, double max, String units, String meaning) {
        if (!(value >= min && value <= max)) {
            r.errors.add(name + " (" + value + ") must be " + min + " to " + max + (units.isEmpty() ? "" : " " + units) + ": " + meaning + ".");
        }
    }

    /** Kinetic's limits for the gate settings: opening time (s), still speed (in/s), still turn rate (deg/s), still time (s). */
    static final double GATE_OPEN_MAX_SEC = 2.0;
    static final double GATE_STILL_SPEED_MAX_IN_PER_SEC = 3.0;
    static final double GATE_STILL_TURN_MAX_DEG_PER_SEC = 15.0;
    static final double GATE_STILL_MIN_SEC = 0.05;
    static final double GATE_STILL_MAX_SEC = 1.0;

    /**
     * Gate arm: opening time 0 to 2 s; still speed above 0 and at most 3 in/s; still turn rate above 0 and at most 15 deg/s; still
     * time 0.05 to 1 s (the same as their Kinetic range). A still limit above the feeder's own limit (AutoShoot.SHOT_MAX_SPEED_IN_S,
     * SHOT_MAX_OMEGA_DEG_S) is an error too: the gate could then open while the robot moves.
     */
    static void checkGate(Report r, double openSec, double stillSpeedInPerSec, double stillTurnDegPerSec, double stillSec,
                          double shotMaxSpeedInPerSec, double shotMaxTurnDegPerSec) {
        if (!(openSec >= 0.0 && openSec <= GATE_OPEN_MAX_SEC)) {
            r.errors.add("Gate.OPEN_SEC (" + openSec + ") must be 0 to " + GATE_OPEN_MAX_SEC + " s: the time the gate arm needs to open.");
        }
        if (!(stillSpeedInPerSec > 0.0 && stillSpeedInPerSec <= GATE_STILL_SPEED_MAX_IN_PER_SEC)) {
            r.errors.add("Gate.STILL_SPEED_IN_PER_SEC (" + stillSpeedInPerSec + ") must be above 0 and at most "
                    + GATE_STILL_SPEED_MAX_IN_PER_SEC + " in/s: below it the robot counts as not moving.");
        } else if (stillSpeedInPerSec > shotMaxSpeedInPerSec) {
            r.errors.add("Gate.STILL_SPEED_IN_PER_SEC (" + stillSpeedInPerSec + " in/s) is above AutoShoot.SHOT_MAX_SPEED_IN_S ("
                    + shotMaxSpeedInPerSec + " in/s): the gate could open while the robot moves too fast to shoot.");
        }
        if (!(stillTurnDegPerSec > 0.0 && stillTurnDegPerSec <= GATE_STILL_TURN_MAX_DEG_PER_SEC)) {
            r.errors.add("Gate.STILL_TURN_DEG_PER_SEC (" + stillTurnDegPerSec + ") must be above 0 and at most "
                    + GATE_STILL_TURN_MAX_DEG_PER_SEC + " deg/s: below it the robot counts as not turning.");
        } else if (stillTurnDegPerSec > shotMaxTurnDegPerSec) {
            r.errors.add("Gate.STILL_TURN_DEG_PER_SEC (" + stillTurnDegPerSec + " deg/s) is above AutoShoot.SHOT_MAX_OMEGA_DEG_S ("
                    + shotMaxTurnDegPerSec + " deg/s): the gate could open while the robot turns too fast to shoot.");
        }
        if (!(stillSec >= GATE_STILL_MIN_SEC && stillSec <= GATE_STILL_MAX_SEC)) {
            r.errors.add("Gate.STILL_SEC (" + stillSec + ") must be " + GATE_STILL_MIN_SEC + " to " + GATE_STILL_MAX_SEC
                    + " s: how long the robot stands still before the gate opens early.");
        }
    }

    /**
     * Aim time after a pre-spin (s): not negative. Longer than AIM_SPINUP_SEC only warns: the plan then uses AIM_SPINUP_SEC
     * (a warning, so a value Kinetic accepts never stops an auto at INIT).
     */
    static void checkAimAfterPreSpin(Report r, double aimAfterPreSpinSec, double aimSpinUpSec) {
        if (!(aimAfterPreSpinSec >= 0.0)) {
            r.errors.add("Auto.AIM_AFTER_PRESPIN_SEC (" + aimAfterPreSpinSec + ") cannot be negative: it is the time to aim once the flywheel is already at speed.");
        } else if (aimAfterPreSpinSec > aimSpinUpSec) {
            r.warnings.add("Auto.AIM_AFTER_PRESPIN_SEC (" + aimAfterPreSpinSec + " s) is longer than Auto.AIM_SPINUP_SEC (" + aimSpinUpSec
                    + " s): a flywheel that already spins cannot make a volley slower, so the route plan uses " + aimSpinUpSec + " s.");
        }
    }

    /** Lowest and highest gentle stop, lowest gentle start (in/s^2): the same as their Kinetic range. */
    static final double GENTLE_STOP_MIN = 15.0;
    static final double GENTLE_STOP_MAX = 30.0;
    static final double GENTLE_START_MIN = 40.0;

    /**
     * Gentle stop 15-30 in/s^2: less makes some routes longer than the 30 s AUTO, more than the robot can brake by itself.
     * Gentle start 40 in/s^2 or more: less makes some routes too long.
     */
    static void checkGentle(Report r, double stop, double start) {
        if (!(stop >= GENTLE_STOP_MIN && stop <= GENTLE_STOP_MAX)) {
            r.errors.add("Auto.GENTLE_STOP_IN_PER_SEC2 (" + stop + ") must be " + GENTLE_STOP_MIN + " to " + GENTLE_STOP_MAX
                    + " in/s^2: less makes some routes too long for the 30 s AUTO; more is harder than the robot can brake by itself (about 31).");
        }
        if (!(start >= GENTLE_START_MIN)) {
            r.errors.add("Auto.GENTLE_START_IN_PER_SEC2 (" + start + ") must be at least " + GENTLE_START_MIN
                    + " in/s^2: less makes some routes too long for the 30 s AUTO.");
        }
    }

    /** Most GARDEN wiggles, longest wiggle back-up (in) and the wall stop time range (s): the same as their Kinetic range. */
    static final int GARDEN_WIGGLE_MAX = 1;
    static final double GARDEN_WIGGLE_BACK_MAX_IN = 7.0;
    static final double GARDEN_WALL_STALL_MIN_SEC = 0.05;
    static final double GARDEN_WALL_STALL_MAX_SEC = 0.5;

    /**
     * GARDEN wiggle: 0 to 1 wiggles, a back-up of 0 to 7 in (the line-up standoff), so a GARDEN route still fits the 30 s AUTO. The wall
     * stop time is 0.05 to 0.5 s: shorter could end a drive in that only slowed down, longer pushes on the wall too long.
     */
    static void checkGardenWiggle(Report r, int count, double backIn, double stallSec) {
        if (count < 0 || count > GARDEN_WIGGLE_MAX) {
            r.errors.add("Auto.GARDEN_WIGGLE_COUNT (" + count + ") must be 0 to " + GARDEN_WIGGLE_MAX
                    + ": front-back wiggles at the GARDEN; more may make the longest GARDEN route too long.");
        }
        if (!(backIn >= 0.0 && backIn <= GARDEN_WIGGLE_BACK_MAX_IN)) {
            r.errors.add("Auto.GARDEN_WIGGLE_BACK_IN (" + backIn + ") must be 0 to " + GARDEN_WIGGLE_BACK_MAX_IN
                    + " in: how far a GARDEN wiggle backs up; never behind the 7 in line-up spot.");
        }
        if (!(stallSec >= GARDEN_WALL_STALL_MIN_SEC && stallSec <= GARDEN_WALL_STALL_MAX_SEC)) {
            r.errors.add("Auto.GARDEN_WALL_STALL_SEC (" + stallSec + ") must be " + GARDEN_WALL_STALL_MIN_SEC + " to " + GARDEN_WALL_STALL_MAX_SEC
                    + " s: how long the robot is stopped at the wall before it backs up.");
        }
    }

    /** Route estimate numbers: feeder power above 0, chance one POLLEN lands above 0 and at most 1, tip settle time not negative. */
    static void checkPlanningNumbers(Report r, double feederPower, double shotSuccess, double tipSettlePlanSec) {
        if (!(feederPower > 0.0)) {
            r.errors.add("Shooter.FEEDER_FORWARD_POWER (" + feederPower + ") must be above 0: the route estimate works out the time between two POLLEN (Auto.TIME_PER_SHOT_SEC) by dividing by it.");
        }
        if (!(shotSuccess > 0.0) || shotSuccess > 1.0) {
            r.errors.add("Auto.PLAN_SHOT_SUCCESS (" + shotSuccess + ") must be more than 0 and at most 1: it is the chance that one POLLEN lands in the cell.");
        }
        if (!(tipSettlePlanSec >= 0.0)) {
            r.errors.add("Auto.TIP_SETTLE_PLAN_SEC (" + tipSettlePlanSec + ") cannot be negative: it is the time a tip needs to settle after its POLLEN leaves the shooter.");
        }
    }

    /** Legal-start search steps (G304): both positive; the heading step is at most 90 and should divide 90 evenly. */
    static void checkStartSearch(Report r, double stepIn, double headingStepDeg) {
        if (!(stepIn > 0.0)) {
            r.errors.add("AutoPlanning.Checker.START_SEARCH_STEP_IN (" + stepIn + " in) must be positive: it is the distance between two places the search for a start tries along a wall.");
        }
        if (!(headingStepDeg > 0.0) || headingStepDeg > 90.0) {
            r.errors.add("AutoPlanning.Checker.START_SEARCH_HEADING_STEP_DEG (" + headingStepDeg + " degrees) must be more than 0 and at most 90: it is the distance between two headings the search tries.");
        } else {
            double times = 90.0 / headingStepDeg;
            if (Math.abs(times - Math.rint(times)) > 1e-9) {
                r.warnings.add("AutoPlanning.Checker.START_SEARCH_HEADING_STEP_DEG (" + headingStepDeg + " degrees) does not divide 90 evenly, so the search never tries the headings"
                        + " that point the robot straight at a wall (0, 90, 180 and -90 degrees). Use 1, 2, 3, 5, 6, 9, 10 or 15.");
            }
        }
    }

    /** How far off a hand-placed start may be ({@code marginIn} along the wall, {@code marginDeg} in heading): not negative. */
    static void checkStartPlacementMargin(Report r, double marginIn, double marginDeg) {
        if (!(marginIn >= 0.0) || !(marginDeg >= 0.0)) {
            r.errors.add("AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN (" + marginIn + " in) and START_PLACEMENT_MARGIN_DEG (" + marginDeg + " degrees) cannot be negative:"
                    + " they are how far off a hand-placed start may be.");
            return;
        }
        if (marginIn > 3.0 || marginDeg > 15.0) {
            r.warnings.add("AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN (" + marginIn + " in) or START_PLACEMENT_MARGIN_DEG (" + marginDeg + " degrees) is so large that almost no"
                    + " start passes the placement check; a person places a robot to about 1 in and 3 degrees.");
        }
    }

    /** Legal-start strips in a route diagram: thickness above 0 and below 18 in; tint above 0 (invisible) and at most 1 (solid). */
    static void checkRenderStartBands(Report r, double thicknessIn, double opacity) {
        if (!(thicknessIn > 0.0) || thicknessIn >= 18.0) {
            r.errors.add("AutoPlanning.Diagram.RENDER_START_BAND_THICKNESS_IN (" + thicknessIn + " in) must be more than 0 and less than 18: it is how thick the tinted legal-start strip along a wall is.");
        }
        if (!(opacity > 0.0) || opacity > 1.0) {
            r.errors.add("AutoPlanning.Diagram.RENDER_START_BAND_OPACITY (" + opacity + ") must be more than 0 and at most 1: it is how strongly the legal-start strips are tinted.");
        }
    }

    /** How far from straight at a wall a start may be and still be called straight: 0 or more, below 45 degrees. */
    static void checkPlacementWords(Report r, double alignedToleranceDeg) {
        if (!(alignedToleranceDeg >= 0.0) || alignedToleranceDeg >= 45.0) {
            r.errors.add("AutoPlanning.Checker.PLACEMENT_ALIGNED_TOLERANCE_DEG (" + alignedToleranceDeg + " degrees) must be at least 0 and less than 45: it is how far from straight at a wall"
                    + " a robot may be and still be told \"Facing the audience wall\" instead of a turn.");
        }
    }

    /** Best-start search limits: at least 1 start is fully validated, and times closer than {@code tieSec} (0 or more) count as a tie. */
    static void checkStartSearchLimits(Report r, int maxValidations, double tieSec) {
        if (maxValidations < 1) {
            r.errors.add("AutoPlanning.Checker.START_SEARCH_MAX_VALIDATIONS (" + maxValidations + ") must be at least 1: it is how many starts the search checks with the full validator.");
        }
        if (!(tieSec >= 0.0)) {
            r.errors.add("AutoPlanning.Checker.START_SEARCH_TIE_SEC (" + tieSec + " s) cannot be negative: it is how close two route times must be for the search to call them a tie.");
        }
    }

    /** Camera-first aim times (s): both above 0, or the camera is never trusted. */
    static void checkCameraAimTimes(Report r, double gapMaxSec, double maxFrameAgeSec) {
        if (!(gapMaxSec > 0.0)) {
            r.errors.add("CameraServo.GAP_MAX_SEC (" + gapMaxSec + ") must be above 0.");
        }
        if (!(maxFrameAgeSec > 0.0)) {
            r.errors.add("CameraServo.MAX_FRAME_AGE_SEC (" + maxFrameAgeSec + ") must be above 0.");
        }
    }

    // Names of the limits passed to checkPositioning, in order; each must be above 0.
    private static final String[] POSITIONING_LIMITS = {"Positioning.HEADING_OUTLIER_DEG", "Positioning.POSITION_OUTLIER_IN",
            "Positioning.FIRST_LOCK_AGREE_IN", "Positioning.FIRST_LOCK_AGREE_DEG"};

    /**
     * Camera position filter: each alpha (share of a camera image taken) above 0 and at most 1 (above 1 overshoots);
     * outlier and first-lock image counts at least 2 (1 lets a single bad image move the pose); {@code limits} (see
     * POSITIONING_LIMITS, deg or in) above 0.
     */
    static void checkPositioning(Report r, double headingAlpha, double positionAlpha, int headingFrames, int positionFrames,
                                 int firstLockFrames, double[] limits) {
        if (!(headingAlpha > 0.0 && headingAlpha <= 1.0)) {
            r.errors.add("Positioning.HEADING_FILTER_ALPHA (" + headingAlpha + ") must be above 0 and at most 1.");
        }
        if (!(positionAlpha > 0.0 && positionAlpha <= 1.0)) {
            r.errors.add("Positioning.POSITION_FILTER_ALPHA (" + positionAlpha + ") must be above 0 and at most 1.");
        }
        int[] frames = {headingFrames, positionFrames, firstLockFrames};
        String[] frameNames = {"Positioning.HEADING_OUTLIER_FRAMES", "Positioning.POSITION_OUTLIER_FRAMES", "Positioning.FIRST_LOCK_FRAMES"};
        for (int i = 0; i < frames.length; i++) {
            if (frames[i] < 2) {
                r.errors.add(frameNames[i] + " (" + frames[i] + ") must be at least 2: one image alone must not move the pose.");
            }
        }
        for (int i = 0; i < limits.length; i++) {
            if (!(limits[i] > 0.0)) {
                r.errors.add(POSITIONING_LIMITS[i] + " (" + limits[i] + ") must be above 0.");
            }
        }
    }

    /**
     * Checks only what the Manual TeleOp uses, so a typo in other constants (camera, field, routes) cannot stop the competition OpMode.
     * Errors: one-setting rules (Kinetic's ranges refuse those values first). A rule between two settings is only a warning.
     */
    public static Report runManual() {
        Report r = new Report();
        checkJamPowers(r, BioBuzzConstants.Shooter.FEEDER_REVERSE_POWER, BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER,
                Controls.UNJAM_MAX_POWER);
        checkManualSettings(r, false);
        checkShovel(r, false);
        return r;
    }

    /**
     * Manual-control checks (Manual TeleOp; BioBuzzRobot uses the same mechanisms). A one-setting rule is always an error.
     * {@code crossFieldIsError}: a rule between two settings (no Kinetic range can hold it) is an error if true, else a warning;
     * runManual() uses false: Manual TeleOp still starts and clamps or ignores the bad value.
     */
    private static void checkManualSettings(Report r, boolean crossFieldIsError) {
        checkManualControls(r, crossFieldIsError, BioBuzzConstants.Driving.SLOW_MODE_SCALE, BioBuzzConstants.Shooter.MANUAL_SPEED_STEP_TPS,
                BioBuzzConstants.Shooter.MANUAL_SPEED_MIN_TPS, BioBuzzConstants.Shooter.MANUAL_SPEED_MAX_TPS,
                BioBuzzConstants.Shooter.MANUAL_TARGET_TPS,
                new Button[]{Controls.SLOW_MODE_BUTTON, Controls.SPEED_UP_BUTTON,
                        Controls.SPEED_DOWN_BUTTON, Controls.SPEED_RESET_BUTTON,
                        Controls.UNJAM_INDEXER_BUTTON, Controls.UNJAM_SHOOTER_BUTTON,
                        Controls.REVERSE_INTAKE_BUTTON, Controls.SHOVEL_BUTTON,
                        Controls.DRIVE_MODE_BUTTON, Controls.HEADING_RESET_BUTTON, Controls.MANUAL_SHOOT_BUTTON},
                new String[]{"Controls.SLOW_MODE_BUTTON", "Controls.SPEED_UP_BUTTON", "Controls.SPEED_DOWN_BUTTON", "Controls.SPEED_RESET_BUTTON",
                        "Controls.UNJAM_INDEXER_BUTTON", "Controls.UNJAM_SHOOTER_BUTTON", "Controls.REVERSE_INTAKE_BUTTON",
                        "Controls.SHOVEL_BUTTON", "Controls.DRIVE_MODE_BUTTON", "Controls.HEADING_RESET_BUTTON", "Controls.MANUAL_SHOOT_BUTTON"});
        checkHeadingReset(r, BioBuzzConstants.Driving.HEADING_RESET_HOLD_SEC);
        checkImuLostAfter(r, BioBuzzConstants.Driving.IMU_LOST_AFTER_FAILED_READS);
        checkImuBack(r, BioBuzzConstants.Driving.IMU_BACK_AFTER_GOOD_READS, BioBuzzConstants.Driving.IMU_BACK_MAX_JUMP_DEG);
        checkHubOrientation(r, HardwareNames.HUB_LOGO_FACING, HardwareNames.HUB_USB_FACING);
        checkReversePowers(r, BioBuzzConstants.IntakePower.ROLLER_REVERSE_POWER);
        checkTriggerThreshold(r, BioBuzzConstants.Driving.TRIGGER_THRESHOLD);
        checkFeedGate(r, BioBuzzConstants.Shooter.MANUAL_MIN_TPS, BioBuzzConstants.Shooter.MANUAL_TARGET_TPS, crossFieldIsError);
    }

    /**
     * Right-trigger feed gate (ticks/s), as ManualMechanisms uses it: above 0 and below the target speed.
     * At or above the target the flywheel never gets past the gate, so the feeder never runs.
     * {@code asError}: true = an error, false = a warning (the robot still runs, only the RT feeder stays off).
     * Kinetic keeps MANUAL_MIN_TPS at 1 or more; "below the target" compares two settings, so no Kinetic range can hold it: this check does.
     */
    static void checkFeedGate(Report r, double minTps, double targetTps, boolean asError) {
        if (!(minTps > 0.0 && minTps < targetTps)) {
            String problem = "Shooter.MANUAL_MIN_TPS (" + minTps + ") must be above 0 and below Shooter.MANUAL_TARGET_TPS (" + targetTps
                    + "), or the right-trigger shot never feeds.";
            if (asError) {
                r.errors.add(problem);
            } else {
                r.warnings.add(problem);
            }
        }
    }

    /** The hub's logo face and USB edge are at right angles, so they must point along different lines on the robot. */
    static void checkHubOrientation(Report r, HubFacing logo, HubFacing usb) {
        if (logo == null || usb == null) {
            r.errors.add("HardwareNames.HUB_LOGO_FACING and HardwareNames.HUB_USB_FACING must both be set.");
        } else if (!HubFacing.atRightAngles(logo, usb)) {
            r.errors.add("HardwareNames.HUB_LOGO_FACING (" + logo + ") and HardwareNames.HUB_USB_FACING (" + usb
                    + ") point along the same line: the hub's logo face and its USB edge are at right angles, so pick two directions that are not opposites or equal.");
        }
    }

    /** The heading reset (field-centric drive) hold time: above 0 (else a brush fires it) and not too long for a match. */
    public static void checkHeadingReset(Report r, double holdSec) {
        if (!(holdSec > 0.0 && holdSec <= 5.0)) {
            r.errors.add("Driving.HEADING_RESET_HOLD_SEC (" + holdSec + ") must be above 0 and at most 5 seconds.");
        }
    }

    /** Failed IMU reads in a row before IMU LOST: at least 1, and at most 200 (about 2 to 4 s of a frozen heading). */
    public static void checkImuLostAfter(Report r, int reads) {
        if (reads < 1 || reads > 200) {
            r.errors.add("Driving.IMU_LOST_AFTER_FAILED_READS (" + reads + ") must be 1 to 200 reads.");
        }
    }

    /** End of IMU LOST: 1 to 200 good reads in a row, and a heading jump limit above 0 and at most 180 deg. */
    public static void checkImuBack(Report r, int goodReads, double maxJumpDeg) {
        if (goodReads < 1 || goodReads > 200) {
            r.errors.add("Driving.IMU_BACK_AFTER_GOOD_READS (" + goodReads + ") must be 1 to 200 reads.");
        }
        if (!(maxJumpDeg > 0.0 && maxJumpDeg <= 180.0)) {
            r.errors.add("Driving.IMU_BACK_MAX_JUMP_DEG (" + maxJumpDeg + ") must be above 0 and at most 180 degrees.");
        }
    }

    /** Jam-clearing reverse powers: above 0 and at most {@code max} (a fast reverse can hurt the mechanism). */
    public static void checkJamPowers(Report r, double feederReverse, double flywheelUnjam, double max) {
        if (feederReverse <= 0.0 || feederReverse > max) {
            r.errors.add("Shooter.FEEDER_REVERSE_POWER must be above 0 and at most " + max
                    + ": the jam-clearing reverse is meant to be slow.");
        }
        if (flywheelUnjam <= 0.0 || flywheelUnjam > max) {
            r.errors.add("Shooter.FLYWHEEL_UNJAM_POWER must be above 0 and at most " + max
                    + ": the jam-clearing reverse is meant to be slow.");
        }
    }

    /**
     * BioBuzzRobot sticks: the dead zone {@code deadband} is 0 or more and below 1 (1 = the sticks never count), and the kept turn share
     * {@code turnWhileDriving} is 0 to 1 (its Kinetic range; a file edit is not checked by Kinetic).
     */
    static void checkBioBuzzSticks(Report r, double deadband, double turnWhileDriving) {
        if (!(deadband >= 0.0 && deadband < 1.0)) {
            r.errors.add("Driving.BIOBUZZROBOT_STICK_DEADBAND (" + deadband + ") must be 0 or more and below 1: stick values below it count as zero.");
        }
        within(r, "Driving.BIOBUZZROBOT_TURN_WHILE_DRIVING", turnWhileDriving, 0.0, 1.0, "",
                "the share of the turn stick kept while driving at full power");
    }

    /** Trigger threshold: above 0 (a resting trigger reads a little above zero) and below 1 (1 never counts). */
    public static void checkTriggerThreshold(Report r, double threshold) {
        if (!(threshold > 0.0 && threshold < 1.0)) {
            r.errors.add("Driving.TRIGGER_THRESHOLD (" + threshold + ") must be above 0 and below 1: it is how far a trigger must be pulled to count as pressed.");
        }
    }

    /** Reverse power of the intake roller: above 0 (0 does nothing), at most 1 (power is -1 to 1). */
    public static void checkReversePowers(Report r, double intakePower) {
        if (!(intakePower > 0.0 && intakePower <= 1.0)) {
            r.errors.add("IntakePower.ROLLER_REVERSE_POWER (" + intakePower + ") must be above 0 and at most 1.");
        }
    }

    /**
     * Manual TeleOp settings: slow mode can move the robot; the speed range (ticks/s) is above 0 and at most
     * Shooter.MANUAL_SPEED_TOP_TPS and holds the normal speed; the step per press fits it; no two buttons are the same.
     * {@code names[i]} names {@code buttons[i]}. {@code crossFieldIsError}: false = a rule between two settings is only a warning.
     */
    public static void checkManualControls(Report r, boolean crossFieldIsError, double slowScale, double stepTps, double minTps, double maxTps,
                                           double normalTps, Button[] buttons, String[] names) {
        // One-setting rules: Kinetic's ranges are the same, so these never come from a Kinetic edit.
        if (!(slowScale >= 0.1 && slowScale <= 1.0)) {
            r.errors.add("Driving.SLOW_MODE_SCALE (" + slowScale + ") must be between 0.1 and 1: it is the share of full speed that slow mode drives at.");
        }
        if (!(minTps > 0.0)) {
            r.errors.add("Shooter.MANUAL_SPEED_MIN_TPS (" + minTps + ") must be above 0.");
        }
        double top = BioBuzzConstants.Shooter.MANUAL_SPEED_TOP_TPS;
        if (!(maxTps > 0.0 && maxTps <= top)) {
            r.errors.add("Shooter.MANUAL_SPEED_MAX_TPS (" + maxTps + ") must be above 0 and at most " + top
                    + " (Shooter.MANUAL_SPEED_TOP_TPS; the flywheel motor tops out near 2800 ticks per second).");
        }
        if (!(stepTps > 0.0)) {
            r.errors.add("Shooter.MANUAL_SPEED_STEP_TPS (" + stepTps + ") must be above 0.");
        }
        // Rules between two settings: no Kinetic range can hold them. Manual TeleOp clamps or ignores the bad value.
        List<String> crossField = crossFieldIsError ? r.errors : r.warnings;
        if (!(minTps < maxTps)) {
            crossField.add("Shooter.MANUAL_SPEED_MIN_TPS (" + minTps + ") must be below Shooter.MANUAL_SPEED_MAX_TPS (" + maxTps
                    + "): Manual TeleOp ignores the D-pad speed buttons until it is.");
        } else {
            if (!(normalTps >= minTps && normalTps <= maxTps)) {
                crossField.add("Shooter.MANUAL_TARGET_TPS (" + normalTps + ") must be between Shooter.MANUAL_SPEED_MIN_TPS (" + minTps
                        + ") and Shooter.MANUAL_SPEED_MAX_TPS (" + maxTps + "): Manual TeleOp shoots at the nearest end instead.");
            }
            if (!(stepTps <= (maxTps - minTps) / 2.0)) {
                crossField.add("Shooter.MANUAL_SPEED_STEP_TPS (" + stepTps + ") must be at most half of the speed range ("
                        + minTps + " to " + maxTps + ").");
            }
        }
        for (int i = 0; i < buttons.length; i++) {
            for (int j = i + 1; j < buttons.length; j++) {
                if (buttons[i] == buttons[j]) {
                    crossField.add(names[i] + " and " + names[j] + " are both " + buttons[i] + ": two jobs on one button would fire together.");
                }
            }
        }
    }

    /** The park button must not be any other TeleOp button; {@code names[i]} says who uses {@code others[i]}. */
    static void checkParkButton(Report r, Button park, Button[] others, String[] names) {
        for (int i = 0; i < others.length; i++) {
            if (park == others[i]) {
                r.errors.add("Controls.PARK_BUTTON (" + park + ") is also used by " + names[i] + ": pick a button nothing else uses, or the robot would"
                        + " park and do that job at the same time.");
            }
        }
    }

    /** Park assist settings must fit the zone ({@code minOverlap} below zone depth minus wall clearance); every step and limit above 0. */
    static void checkParkSettings(Report r, double minOverlap, double safeOverlap, double arriveIn, double arriveDeg, double arriveSpeed,
                                  double gridStep, double headingStep, int maxChecks, double zoneDepth, double wallClearance) {
        if (!(minOverlap > 0.0) || !(safeOverlap > 0.0)) {
            r.errors.add("AutoAimSettings.Park.MIN_OVERLAP_IN (" + minOverlap + ") and AutoPlanning.Checker.PARK_MIN_OVERLAP_IN (" + safeOverlap + ") must be above 0: they say how deep"
                    + " the robot must reach into the LOADING ZONE.");
        }
        if (!(arriveIn > 0.0) || !(arriveDeg > 0.0) || !(arriveSpeed > 0.0)) {
            r.errors.add("AutoAimSettings.Park.ARRIVE_IN, ARRIVE_DEG and ARRIVE_SPEED_IN_S must be above 0 (they are how close, how well turned and how slow the robot"
                    + " must be to count as parked).");
        }
        if (!(gridStep > 0.0) || !(headingStep > 0.0) || headingStep > Math.toDegrees(Angles.TWO_PI) || maxChecks < 1) {
            r.errors.add("AutoAimSettings.Park.GRID_STEP_IN and HEADING_STEP_DEG must be above 0 (the heading step at most one turn) and AutoAimSettings.Park.MAX_ROUTE_CHECKS at least 1:"
                    + " they decide which park spots are tried.");
        }
        if (minOverlap < safeOverlap + arriveIn) {
            r.errors.add("AutoAimSettings.Park.MIN_OVERLAP_IN (" + minOverlap + " in) must be at least AutoPlanning.Checker.PARK_MIN_OVERLAP_IN (" + safeOverlap + " in) plus AutoAimSettings.Park.ARRIVE_IN ("
                    + arriveIn + " in): the robot may stop that far short of its spot and must still count as parked.");
        }
        if (minOverlap > zoneDepth - wallClearance) {
            r.errors.add("AutoAimSettings.Park.MIN_OVERLAP_IN (" + minOverlap + " in) is more than the LOADING ZONE is deep (" + zoneDepth + " in) minus the wall clearance ("
                    + wallClearance + " in): the robot could never stand that deep in the zone, so the assist would never find a park spot.");
        }
    }

    /** {@code reapproachDeg} must be larger than {@code handoffDeg}, or PLAN and ALIGN loop for ever. */
    static void checkReapproachHeading(Report r, double reapproachDeg, double handoffDeg) {
        if (reapproachDeg <= handoffDeg) {
            r.errors.add("AutoAimSettings.AutoShoot.REAPPROACH_HEADING_DEG (" + reapproachDeg
                    + ") must be larger than APPROACH_HANDOFF_DEG (" + handoffDeg + "), or a robot handed over from APPROACH would be re-planned at once and the controller would loop between PLAN and ALIGN.");
        }
    }

    /** WARN if the route checker's standoff band (in) reaches past the shot table's ranges (in). */
    static void checkStandoffBand(Report r, double bandMin, double bandMax, double tableMin, double tableMax) {
        if (bandMin < tableMin || bandMax > tableMax) {
            r.warnings.add("AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN and SHOOT_STANDOFF_MAX_IN (" + bandMin + " to " + bandMax
                    + " in) reach past Shooter.SHOT_TABLE (" + tableMin + " to " + tableMax + " in): a route may shoot from a range with no measured speed.");
        }
    }

    /**
     * WARN if the standoff (in) of a SHOOT without its own pose is outside the robot's own range band: the band less {@code margin}
     * (in) at each end. The robot never shoots from there, so the plan would time and draw a spot it never uses.
     */
    static void checkNominalStandoff(Report r, double nominal, double bandMin, double bandMax, double margin) {
        if (nominal < bandMin + margin || nominal > bandMax - margin) {
            r.warnings.add("AutoPlanning.Checker.SHOOT_STANDOFF_NOMINAL_IN (" + nominal + " in) is outside the robot's range band ("
                    + (bandMin + margin) + " to " + (bandMax - margin) + " in): a SHOOT without its own pose is drawn where the robot never shoots.");
        }
    }

    /**
     * The planner's tip maths must match FIRST: with {@code staged} NECTAR a cell tips with 3 POLLEN, not 2; an empty cell with 8, not 7.
     * One NECTAR = numerator / denominator POLLEN; tips at threshold. margin = spare for a NECTAR cell; preloads = POLLEN at the start.
     */
    static void checkTipModel(Report r, int staged, int numerator, int denominator, int threshold, int margin, int preloads) {
        if (numerator <= 0 || denominator <= 0 || threshold <= 0) {
            r.errors.add("GameRules.NECTAR_POLLEN_EQUIVALENT_NUMERATOR / DENOMINATOR and TIP_POLLEN_EQUIVALENT_THRESHOLD must be positive whole numbers"
                    + " (a NECTAR counts numerator / denominator POLLEN, a cell tips at threshold POLLEN).");
            return;
        }
        if (staged != OFFICIAL_STAGED_NECTAR) {
            r.errors.add("GameRules.NECTAR_STAGED_IN_UP_CELL (" + staged + ") must be " + OFFICIAL_STAGED_NECTAR
                    + ": the manual (Fig 10-2) puts 3 NECTAR in the UP cell of each HIVE, and FIRST's tip table is written for them.");
        }
        String weight = "NECTAR = " + numerator + "/" + denominator + " POLLEN, a cell tips at " + threshold + " POLLEN-equivalents";
        if (cellTips(0, OFFICIAL_EMPTY_CELL_NO_TIP_POLLEN, numerator, denominator, threshold)) {
            r.errors.add("The tip constants (" + weight + ") say that " + OFFICIAL_EMPTY_CELL_NO_TIP_POLLEN
                    + " POLLEN tip an empty HIVE cell, but FIRST's field calibration says they do not (the 8th POLLEN tips it).");
        }
        if (!cellTips(0, OFFICIAL_EMPTY_CELL_TIP_POLLEN, numerator, denominator, threshold)) {
            r.errors.add("The tip constants (" + weight + ") say that " + OFFICIAL_EMPTY_CELL_TIP_POLLEN
                    + " POLLEN do not tip an empty HIVE cell, but FIRST's field calibration says they do.");
        }
        if (cellTips(OFFICIAL_STAGED_NECTAR, OFFICIAL_STAGED_CELL_NO_TIP_POLLEN, numerator, denominator, threshold)) {
            r.errors.add("The tip constants (" + weight + ") say that 3 NECTAR + " + OFFICIAL_STAGED_CELL_NO_TIP_POLLEN
                    + " POLLEN tip a HIVE cell, but FIRST's field calibration says they do not (the 3rd POLLEN tips it).");
        }
        if (!cellTips(OFFICIAL_STAGED_NECTAR, OFFICIAL_STAGED_CELL_TIP_POLLEN, numerator, denominator, threshold)) {
            r.errors.add("The tip constants (" + weight + ") say that 3 NECTAR + " + OFFICIAL_STAGED_CELL_TIP_POLLEN
                    + " POLLEN do not tip a HIVE cell, but FIRST's field calibration says they do (the first tip needs only 3 POLLEN).");
        }
        if (margin < 0) {
            r.errors.add("AutoPlanning.Checker.TIP_PLANNING_MARGIN_POLLEN (" + margin
                    + ") cannot be negative: it is the spare POLLEN planned beyond the minimum for a cell that holds NECTAR.");
        } else if (OFFICIAL_STAGED_CELL_TIP_POLLEN + margin > preloads) {
            r.warnings.add("AutoPlanning.Checker.TIP_PLANNING_MARGIN_POLLEN (" + margin + ") asks for "
                    + (OFFICIAL_STAGED_CELL_TIP_POLLEN + margin) + " POLLEN into the first cell, more than the " + preloads + " pre-loads: no route can have that spare on the first tip.");
        }
    }

    /** Same test as {@code TipModel.tips}, in whole numbers so rounding never loses an exact match. */
    private static boolean cellTips(int nectar, int pollen, int numerator, int denominator, int threshold) {
        return nectar * numerator + pollen * denominator >= threshold * denominator;
    }

    /** The field numbers must fit each other (tiles, HIVE frame, FLOWER distance from a wall, red LOADING ZONE). Lengths are in inches. */
    static void checkFieldNumbers(Report r, double size, double tilePitch, int tiles, double frameWidth, double frameDepth,
                                  double redAxisX, double openingWidth, double[][] flowerCenters, double pollenFromWall,
                                  double zoneXMin, double zoneXMax, double zoneYMin, double zoneYMax) {
        final double tolerance = 0.01;
        if (size <= 0 || tilePitch <= 0 || tiles <= 0) {
            r.errors.add("FieldGeometry.SIZE_IN, TILE_PITCH_IN and TILES_PER_SIDE must be positive.");
            return;
        }
        // Tiles may leave a sliver of the field uncovered (never more than a couple of inches) but cannot be longer than the field.
        double tiled = tilePitch * tiles;
        if (tiled > size + tolerance || size - tiled > 2.0) {
            r.errors.add("FieldGeometry.TILE_PITCH_IN (" + tilePitch + ") x TILES_PER_SIDE (" + tiles + ") = " + String.format(Locale.ROOT, "%.2f", tiled)
                    + " in does not fit FieldGeometry.SIZE_IN (" + size + " in): the tiles must cover the floor between the walls to within about 2 in.");
        }
        double center = size / 2.0;
        if (frameWidth <= 0 || frameDepth <= 0 || frameWidth >= size || frameDepth >= size) {
            r.errors.add("FieldGeometry.HIVE_FRAME_WIDTH_X_IN and HIVE_FRAME_DEPTH_Y_IN (" + frameWidth + " x " + frameDepth
                    + " in) must be positive and smaller than the field.");
        } else {
            double frameMinX = center - frameWidth / 2.0;
            if (redAxisX - openingWidth / 2.0 < frameMinX - tolerance || redAxisX + openingWidth / 2.0 > center + tolerance) {
                r.errors.add("FieldGeometry.RED_HIVE_AXIS_X_IN (" + redAxisX + ") puts the red cell opening (" + openingWidth + " in wide) outside the red half"
                        + " of the HIVE frame (x " + String.format(Locale.ROOT, "%.2f", frameMinX) + " to " + String.format(Locale.ROOT, "%.2f", center)
                        + "): was a number typed in the old 144 in frame, or measured from the field center instead of the wall corner?");
            }
        }
        // Every FLOWER stands against one wall: its POLLEN center is pollenFromWall in from that wall.
        for (int i = 0; i < flowerCenters.length; i++) {
            double x = flowerCenters[i][0];
            double y = flowerCenters[i][1];
            double[] fromWall = {x, size - x, y, size - y};
            boolean onAWall = false;
            for (double d : fromWall) {
                onAWall |= Math.abs(d - pollenFromWall) < tolerance;
            }
            if (!onAWall || x < 0 || y < 0 || x > size || y > size) {
                r.errors.add("FieldGeometry.FLOWER_CENTERS_IN[" + i + "] = (" + x + ", " + y + ") is not " + pollenFromWall
                        + " in (FieldGeometry.FLOWER_POLLEN_CENTER_FROM_WALL_IN) from a wall of the " + size + " in field.");
            }
        }
        if (Math.abs(zoneXMin) > tolerance || zoneXMax <= zoneXMin || zoneXMax >= center || zoneYMin < 0 || zoneYMax <= zoneYMin || zoneYMax > size) {
            r.errors.add("The red LOADING ZONE (FieldGeometry.RED_LOADING_ZONE_*: x " + zoneXMin + " to " + zoneXMax + ", y " + zoneYMin + " to " + zoneYMax
                    + ") must touch the red wall (x = 0), lie on the red half and inside the field.");
        }
    }

    /**
     * The solid height must be at least the robot's tallest part and below the lowest cell. The lane between the feet must fit the robot
     * plus the lane margin on both sides (a warning only).
     */
    static void checkHiveSolid(Report r, double solidHeight, double robotTallest, double lowestCell, double laneMargin, double robotWidth) {
        if (solidHeight < robotTallest) {
            r.errors.add("AutoPlanning.Checker.HIVE_SOLID_HEIGHT_IN (" + solidHeight
                    + " in) is lower than the tallest part of the robot (" + robotTallest + " in, the camera included): the legs of the HIVE would look shorter than the robot can reach them.");
        }
        if (solidHeight >= lowestCell) {
            r.errors.add("AutoPlanning.Checker.HIVE_SOLID_HEIGHT_IN (" + solidHeight + " in) reaches the lowest cell of the HIVE ("
                    + lowestCell + " in): the exact solid has no cells in it.");
            return;
        }
        double[] lane = HiveSolid.of(0.0, solidHeight).narrowestLane();
        double room = lane[1] - lane[0] - robotWidth - 2.0 * laneMargin;
        if (room <= 0.0) {
            r.warnings.add("The lane under the HIVE (" + String.format(Locale.ROOT, "%.1f", lane[1] - lane[0]) + " in) is not wide enough for the robot ("
                    + robotWidth + " in) with AutoPlanning.Checker.HIVE_LANE_MARGIN_IN (" + laneMargin + " in) on both sides: no route may use allowUnderHive.");
        }
    }

    /**
     * Cluster numbers must follow the HIVE: aim point = tag row moved up the cell axis (tilted {@code tiltDeg}) and out of the sticker;
     * a DOWN cell = the UP cell turned by {@code tipDeg} about the pivot axle. "Out" is measured from the pivot plane.
     */
    public static void checkClusterGeometry(Report r, double tagRowOut, double tagRowZ, double originOut, double originZ, double downOut,
                                     double downZ, double pivotZ, double tipDeg, double tiltDeg, double rowBehindFront, double originAbove) {
        final double tolerance = 0.02;
        double tilt = Math.toRadians(tiltDeg);
        double expectedOriginOut = tagRowOut + rowBehindFront * Math.cos(tilt) - originAbove * Math.sin(tilt);
        double expectedOriginZ = tagRowZ + rowBehindFront * Math.sin(tilt) + originAbove * Math.cos(tilt);
        if (Math.abs(expectedOriginOut - originOut) > tolerance || Math.abs(expectedOriginZ - originZ) > tolerance) {
            r.errors.add("FieldGeometry.UP_CELL_ORIGIN_* (the aim point: " + originOut + " in out, " + originZ + " in up) does not follow from the tag row ("
                    + tagRowOut + " in out, " + tagRowZ + " in up): moving " + rowBehindFront + " in up the cell's " + tiltDeg + " degree axis and "
                    + originAbove + " in out of the sticker plane gives " + String.format(Locale.ROOT, "%.3f out, %.3f up", expectedOriginOut, expectedOriginZ) + ".");
        }
        // A tip turns the UP tag row by tipDeg about the pivot axle onto the DOWN row.
        double tip = Math.toRadians(tipDeg);
        double up = tagRowZ - pivotZ;
        double expectedDownOut = tagRowOut * Math.cos(tip) + up * Math.sin(tip);
        double expectedDownZ = pivotZ - tagRowOut * Math.sin(tip) + up * Math.cos(tip);
        if (Math.abs(expectedDownOut - downOut) > tolerance || Math.abs(expectedDownZ - downZ) > tolerance) {
            r.errors.add("FieldGeometry.DOWN_CELL_TAG_ROW_* (" + downOut + " in out, " + downZ + " in up) is not the UP tag row turned " + tipDeg
                    + " degrees about the pivot axle (" + pivotZ + " in up): that gives " + String.format(Locale.ROOT, "%.3f out, %.3f up", expectedDownOut, expectedDownZ) + ".");
        }
    }

    /** The FLOWER collect seating tolerances (in, deg) must be more than 0: the robot is seated only that close to its spot. */
    static void checkFlowerSeat(Report r, double positionTolIn, double headingTolDeg) {
        if (!(positionTolIn > 0.0)) {
            r.errors.add("Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN (" + positionTolIn + ") must be more than 0: the robot is seated only this close (in) to its spot.");
        }
        if (!(headingTolDeg > 0.0)) {
            r.errors.add("Auto.FLOWER_SEAT_HEADING_TOLERANCE_DEG (" + headingTolDeg + ") must be more than 0: the robot is seated only this square (deg) to the FLOWER.");
        }
    }

    /**
     * Robot edges around the center of rotation (see {@link RobotShape}): the four distances are positive and add up to the overall size,
     * the frame, wedges and shovel fit the front (in) and the ball exit lies on the robot.
     */
    static void checkRobotEdges(Report r, double front, double rear, double left, double right, double length, double width,
                                double frameFront, double wedgeInner, double wedgeOuter, double shovelReach, double shovelSwing,
                                double lf, double ll) {
        final double sumTolerance = 0.01;
        if (front <= 0 || rear <= 0 || left <= 0 || right <= 0) {
            r.errors.add("Robot.FRONT_EXTENT_IN, REAR_EXTENT_IN, LEFT_EXTENT_IN and RIGHT_EXTENT_IN (how far each edge of the"
                    + " robot is from its center of rotation) must all be positive.");
            return;
        }
        if (Math.abs(front + rear - length) > sumTolerance) {
            r.errors.add("Robot.FRONT_EXTENT_IN (" + front + ") + REAR_EXTENT_IN (" + rear + ") = " + String.format(Locale.ROOT, "%.2f", front + rear)
                    + " in, but Robot.LENGTH_IN is " + length + " in: the distances from the center"
                    + " of rotation to the front and rear edges must add up to the robot's length. Re-measure the center of"
                    + " rotation, or fix the typo.");
        }
        if (Math.abs(left + right - width) > sumTolerance) {
            r.errors.add("Robot.LEFT_EXTENT_IN (" + left + ") + RIGHT_EXTENT_IN (" + right + ") = " + String.format(Locale.ROOT, "%.2f", left + right)
                    + " in, but Robot.WIDTH_IN is " + width + " in: the distances from the center"
                    + " of rotation to the left and right edges must add up to the robot's width. Re-measure the center of"
                    + " rotation, or fix the typo.");
        }
        // The corner wedges stick out past the frame: frame front < wedge tip (the front edge), and each wedge fits inside its side edge.
        if (frameFront <= 0 || frameFront >= front) {
            r.errors.add("Robot.FRAME_FRONT_IN (" + frameFront + ") must be more than 0 and less than FRONT_EXTENT_IN (" + front
                    + "): the frame front is behind the wedge tips, and the wedge tips are the robot's front edge.");
        }
        if (wedgeInner <= 0 || wedgeInner >= wedgeOuter || wedgeOuter > Math.min(left, right) + sumTolerance) {
            r.errors.add("Robot.WEDGE_INNER_SIDE_IN (" + wedgeInner + ") must be more than 0 and less than WEDGE_OUTER_SIDE_IN ("
                    + wedgeOuter + "), and the outer side at most the robot's side edge (" + Math.min(left, right) + " in).");
        }
        // The extended shovel reaches past the wedge tips (it scoops in front of the robot), and swinging reaches at least as far.
        if (shovelReach <= front || shovelSwing < shovelReach) {
            r.errors.add("Robot.SHOVEL_EXTENDED_REACH_IN (" + shovelReach + ") must be more than FRONT_EXTENT_IN (" + front
                    + "), and SHOVEL_SWING_REACH_IN (" + shovelSwing + ") at least SHOVEL_EXTENDED_REACH_IN.");
        }
        // The ball exit must lie on the robot. This also catches wrong units (mm typed as inches)
        // and a sign error (the shooter is at the back = NEGATIVE forward).
        double eps = 1e-9;
        if (lf < -rear - eps || lf > front + eps || ll > left + eps || ll < -right - eps) {
            r.warnings.add("Robot.LAUNCH_POINT_* (" + lf + " in forward, " + ll + " in left) is outside the robot's perimeter"
                    + " (" + (-rear) + " to " + front + " in forward, " + (-right) + " to " + left + " in left of the center of"
                    + " rotation).");
        }
    }

    /**
     * A start pose (RED frame) must be a legal AUTO start (G304): inside the field on its own half, touching a wall, clear of the HIVE
     * frame, the FLOWERS and the LOADING ZONE. Uses {@code StartRules}; checks both alliances. {@code what} names the pose in the message.
     */
    static void checkLegalStart(Report r, FieldModel field, String what, Pose2 redStart) {
        Set<StartRules.Part> reported = EnumSet.noneOf(StartRules.Part.class);
        for (Alliance alliance : Alliance.values()) {
            AllianceField f = new AllianceField(field, alliance);
            for (StartRules.Finding finding : StartRules.check(f, alliance.fromRed(redStart, field.size()))) {
                if (!reported.add(finding.part)) {
                    continue;
                }
                String text = what + " is not a legal start (" + finding.part.rule + ", rule G304)" + (alliance == Alliance.BLUE ? " for the BLUE alliance" : "") + ": " + finding.message;
                if (finding.error) {
                    r.errors.add(text);
                } else {
                    r.warnings.add(text);
                }
            }
        }
    }

    /**
     * A start pose (RED frame) must be one the REAL footprint can stand on: inside the field at its heading, clear of the HIVE frame and
     * FLOWER plates. {@code what} names the pose in the message.
     */
    static void checkStartPose(Report r, FieldModel field, String what, Pose2 start) {
        Footprint fp = Footprint.of(start);
        double tolerance = AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN;
        double outside = fp.overshootOutside(field.fieldRect());
        if (outside > tolerance) {
            RobotShape shape = RobotShape.fromConstants();
            r.errors.add(what + " puts the robot's real footprint " + String.format(Locale.ROOT, "%.2f", outside) + " in through a field wall (the start pose is "
                    + start + "). The pose is the robot's center of rotation, which must be at least as far from a wall as the"
                    + " robot's edge that faces it: front " + shape.frontIn() + " in, rear " + shape.rearIn() + " in, each side "
                    + shape.leftIn() + " in. A robot that stands with its FRONT on the audience wall (heading -90 degrees)"
                    + " has its center of rotation " + shape.frontIn() + " in from it.");
        }
        for (Rect o : field.hardObstacles()) {
            if (fp.overlaps(o)) {
                r.errors.add(what + " puts the robot on top of " + o + " (the HIVE frame or a FLOWER plate).");
            }
        }
    }
}
