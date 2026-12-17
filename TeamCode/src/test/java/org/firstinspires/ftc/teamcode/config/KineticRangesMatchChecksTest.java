package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import com.kinetic.KineticTunable;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckConfig;
import org.firstinspires.ftc.teamcode.logic.run.RunSettingsCheck;

/**
 * Kinetic can change and SAVE every setting, and a saved value is used at every start (even in competition mode). So for every
 * setting the INIT check refuses with a one-setting rule, the {@code @KineticTunable} range must be the same rule: Kinetic's
 * min and max pass the check, and a value just outside is refused by Kinetic before it can be saved.
 */
public class KineticRangesMatchChecksTest {
    /** Which INIT check reports the setting as an error. */
    private enum Check {
        RUN,      // ConstantsCheck.run(): the Auto Route Picker
        ROUTE,    // RunSettingsCheck.run(): the route runner settings, also checked by the Auto Route Picker
        MANUAL,   // ConstantsCheck.runManual(): Manual TeleOp
        BIOBUZZ,  // ConstantsCheck.runBioBuzz(): BioBuzzRobot (TeleOp-only settings)
        ROBOT_CHECK  // RobotCheckConfig.problems(): 00 Robot Check runs nothing if there is one
    }

    /** One setting, the check that reports it, and words found only in its one-setting error. */
    private static final class Rule {
        final Class<?> owner;
        final String field;
        final Check check;
        final String[] keys;
        /** True if Kinetic's min only keeps the value above a rule between two settings (checked in its own test below). */
        boolean minIsAFloor;
        /** True if Kinetic's max only keeps the value below a rule between two settings (checked in its own test below). */
        boolean maxIsACeiling;

        Rule(Class<?> owner, String field, Check check, String... keys) {
            this.owner = owner;
            this.field = field;
            this.check = check;
            this.keys = keys;
        }

        Rule minIsAFloor() {
            minIsAFloor = true;
            return this;
        }

        Rule maxIsACeiling() {
            maxIsACeiling = true;
            return this;
        }

        String name() {
            return owner.getSimpleName() + "." + field;
        }
    }

    private static final Class<?> SHOOTER = BioBuzzConstants.Shooter.class;
    private static final Class<?> VISION = BioBuzzConstants.Vision.class;
    private static final Class<?> CAMERA_SERVO = BioBuzzConstants.CameraServo.class;
    private static final Class<?> DRIVING = BioBuzzConstants.Driving.class;
    private static final Class<?> INTAKE = BioBuzzConstants.IntakePower.class;
    private static final Class<?> AUTO = BioBuzzConstants.Auto.class;
    private static final Class<?> SHOOT = AutoAimSettings.AutoShoot.class;
    private static final Class<?> PARK = AutoAimSettings.Park.class;
    private static final Class<?> TAGS = AutoAimSettings.Tags.class;
    private static final Class<?> POSITIONING = AutoAimSettings.Positioning.class;
    private static final Class<?> CHECKER = AutoPlanning.Checker.class;
    private static final Class<?> DIAGRAM = AutoPlanning.Diagram.class;
    private static final Class<?> RUNNER = AutoPlanning.Run.class;
    private static final Class<?> ROBOT_CHECK = DiagnosticsSettings.RobotCheck.class;
    private static final Class<?> GATE = BioBuzzConstants.Gate.class;
    private static final Class<?> SHOVEL = BioBuzzConstants.Shovel.class;

    /** Every one-setting ERROR rule of run(), RunSettingsCheck.run(), runManual(), the TeleOp part of runBioBuzz() and Robot Check. */
    private static final Rule[] RULES = {
            // ---- run(): shooter
            new Rule(SHOOTER, "AT_SPEED_BELOW_FRAC", Check.RUN, "AT_SPEED_ABOVE_FRAC must be above 0"),
            new Rule(SHOOTER, "AT_SPEED_ABOVE_FRAC", Check.RUN, "AT_SPEED_ABOVE_FRAC must be above 0"),
            new Rule(SHOOTER, "SHOT_DIP_FRAC", Check.RUN, "SHOT_DIP_FRAC must be between"),
            new Rule(SHOOTER, "AT_SPEED_RISE_SEC", Check.RUN, "SHOT_REFRACTORY_SEC) cannot be negative"),
            new Rule(SHOOTER, "AT_SPEED_FALL_SEC", Check.RUN, "SHOT_REFRACTORY_SEC) cannot be negative"),
            new Rule(SHOOTER, "SHOT_REFRACTORY_SEC", Check.RUN, "SHOT_REFRACTORY_SEC) cannot be negative"),
            new Rule(SHOOTER, "FEED_SECONDS_PER_SHOT", Check.RUN, "FEED_SECONDS_PER_SHOT and VOLLEY_MAX_SEC must be positive"),
            new Rule(SHOOTER, "VOLLEY_MAX_SEC", Check.RUN, "FEED_SECONDS_PER_SHOT and VOLLEY_MAX_SEC must be positive"),
            new Rule(SHOOTER, "FEEDER_FORWARD_POWER", Check.RUN, "FEEDER_*_POWER must be between", "Shooter.FEEDER_FORWARD_POWER ("),
            new Rule(SHOOTER, "FEEDER_REVERSE_POWER", Check.RUN, "FEEDER_*_POWER must be between", "Shooter.FEEDER_REVERSE_POWER must be"),
            new Rule(SHOOTER, "FLYWHEEL_UNJAM_POWER", Check.RUN, "Shooter.FLYWHEEL_UNJAM_POWER must be"),
            new Rule(SHOOTER, "FEEDER_FLOWER_CREEP_POWER", Check.RUN, "Shooter.FEEDER_FLOWER_CREEP_POWER ("),
            new Rule(SHOOTER, "EMPTY_AFTER_LAST_SHOT_SEC", Check.RUN, "Shooter.EMPTY_AFTER_LAST_SHOT_SEC ("),
            // ---- run(): the gate arm
            new Rule(GATE, "OPEN_SEC", Check.RUN, "the time the gate arm needs to open"),
            new Rule(GATE, "STILL_SPEED_IN_PER_SEC", Check.RUN, "in/s: below it the robot counts as not moving"),
            new Rule(GATE, "STILL_TURN_DEG_PER_SEC", Check.RUN, "deg/s: below it the robot counts as not turning"),
            new Rule(GATE, "STILL_SEC", Check.RUN, "how long the robot stands still before the gate opens early"),
            // ---- run(): the shovel
            new Rule(SHOVEL, "STOP_SERVO_DEG", Check.RUN, "Shovel.STOP_SERVO_DEG ("),
            new Rule(SHOVEL, "STOWED_DEG", Check.RUN, "Shovel.STOWED_DEG ("),
            new Rule(SHOVEL, "EXTENDED_DEG", Check.RUN, "Shovel.EXTENDED_DEG ("),
            new Rule(SHOVEL, "EXTEND_SEC", Check.RUN, "Shovel.EXTEND_SEC ("),
            // ---- run(): robot size, camera mount, Limelight
            new Rule(VISION, "CAMERA_PITCH_UP_DEG", Check.RUN, "CAMERA_PITCH_UP_DEG is outside"),
            new Rule(VISION, "CAMERA_HEIGHT_IN", Check.RUN, "CAMERA_HEIGHT_IN must be positive"),
            new Rule(CAMERA_SERVO, "GAP_MAX_SEC", Check.RUN, "CameraServo.GAP_MAX_SEC ("),
            new Rule(CAMERA_SERVO, "MAX_FRAME_AGE_SEC", Check.RUN, "CameraServo.MAX_FRAME_AGE_SEC ("),
            new Rule(HardwareNames.class, "POLL_RATE_HZ", Check.RUN, "POLL_RATE_HZ must be between"),
            new Rule(TAGS, "HIVE_CONFIRM_FRAMES", Check.RUN, "HIVE_CONFIRM_FRAMES must be at least 1"),
            new Rule(TAGS, "TS_DISTRUST_AFTER_REPLIES", Check.RUN, "TS_DISTRUST_AFTER_REPLIES must be at least 1"),
            // ---- run(): planner and route sweep
            new Rule(SHOOT, "SHOOT_CONE_HALF_ANGLE_DEG", Check.RUN, "SHOOT_CONE_HALF_ANGLE_DEG must be between"),
            new Rule(SHOOT, "SHOOT_CONE_STEP_DEG", Check.RUN, "SHOOT_RANGE_STEP_IN must be positive"),
            new Rule(SHOOT, "SHOOT_RANGE_STEP_IN", Check.RUN, "SHOOT_RANGE_STEP_IN must be positive"),
            new Rule(SHOOT, "ALIGN_POS_TOL_IN", Check.RUN, "ALIGN_*_TOL must be positive"),
            new Rule(SHOOT, "ALIGN_HEADING_TOL_DEG", Check.RUN, "ALIGN_*_TOL must be positive"),
            new Rule(SHOOT, "DRIVER_OVERRIDE_STICK", Check.RUN, "DRIVER_OVERRIDE_STICK must be between"),
            new Rule(SHOOT, "PATH_SWEEP_STEP_IN", Check.RUN, "PATH_MIN_LEG_IN must be positive"),
            new Rule(SHOOT, "PATH_SWEEP_STEP_DEG", Check.RUN, "PATH_MIN_LEG_IN must be positive"),
            new Rule(SHOOT, "PATH_SWEEP_MIN_STEP_IN", Check.RUN, "PATH_MIN_LEG_IN must be positive"),
            new Rule(SHOOT, "PATH_MIN_LEG_IN", Check.RUN, "PATH_MIN_LEG_IN must be positive"),
            new Rule(SHOOT, "PATH_MAX_TURN_DEG_PER_IN", Check.RUN, "PATH_MAX_TURN_DEG_PER_IN must be positive"),
            new Rule(SHOOT, "PATH_TURN_SETTLE_IN", Check.RUN, "PATH_TURN_SETTLE_IN cannot be negative"),
            new Rule(SHOOT, "PATH_DETOUR_ANGLE_STEP_DEG", Check.RUN, "PATH_DETOUR_ANGLE_STEP_DEG must be between"),
            new Rule(SHOOT, "PATH_SWEEP_TOLERANCE_IN", Check.RUN, "PATH_SWEEP_TOLERANCE_IN cannot be negative"),
            // ---- run(): auto timings and the FLOWER seating
            new Rule(AUTO, "BALL_FLIGHT_SEC", Check.RUN, "Auto.BALL_FLIGHT_SEC ("),
            new Rule(AUTO, "TIME_PER_SHOT_SEC", Check.RUN, "Auto.BALL_FLIGHT_SEC ("),
            new Rule(AUTO, "TIP_STOP_LATENCY_SEC", Check.RUN, "Auto.TIP_STOP_LATENCY_SEC ("),
            new Rule(AUTO, "AIM_AFTER_PRESPIN_SEC", Check.RUN, "Auto.AIM_AFTER_PRESPIN_SEC ("),
            new Rule(AUTO, "GENTLE_STOP_IN_PER_SEC2", Check.RUN, "Auto.GENTLE_STOP_IN_PER_SEC2 ("),
            new Rule(AUTO, "GENTLE_START_IN_PER_SEC2", Check.RUN, "Auto.GENTLE_START_IN_PER_SEC2 ("),
            new Rule(AUTO, "PLAN_SHOT_SUCCESS", Check.RUN, "Auto.PLAN_SHOT_SUCCESS ("),
            new Rule(AUTO, "TIP_SETTLE_PLAN_SEC", Check.RUN, "Auto.TIP_SETTLE_PLAN_SEC ("),
            new Rule(AUTO, "FLOWER_SEAT_POSITION_TOLERANCE_IN", Check.RUN, "Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN ("),
            new Rule(AUTO, "FLOWER_SEAT_HEADING_TOLERANCE_DEG", Check.RUN, "Auto.FLOWER_SEAT_HEADING_TOLERANCE_DEG ("),
            new Rule(AUTO, "GARDEN_WIGGLE_COUNT", Check.RUN, "Auto.GARDEN_WIGGLE_COUNT ("),
            new Rule(AUTO, "GARDEN_WIGGLE_BACK_IN", Check.RUN, "Auto.GARDEN_WIGGLE_BACK_IN ("),
            new Rule(AUTO, "GARDEN_WALL_STALL_SEC", Check.RUN, "Auto.GARDEN_WALL_STALL_SEC ("),
            // ---- run(): the camera odometry reset at a shot, the AUTO FLOWER collect
            new Rule(AUTO, "ODOMETRY_FIX_MAX_IN", Check.RUN, "Auto.ODOMETRY_FIX_MAX_IN ("),
            new Rule(AUTO, "ODOMETRY_FIX_FRAMES", Check.RUN, "Auto.ODOMETRY_FIX_FRAMES ("),
            new Rule(AUTO, "ODOMETRY_FIX_AGREE_IN", Check.RUN, "Auto.ODOMETRY_FIX_AGREE_IN ("),
            new Rule(AUTO, "ODOMETRY_FIX_HEADING_DEG", Check.RUN, "Auto.ODOMETRY_FIX_HEADING_DEG ("),
            new Rule(AUTO, "ODOMETRY_FIX_STILL_IN_S", Check.RUN, "Auto.ODOMETRY_FIX_STILL_IN_S ("),
            new Rule(AUTO, "ODOMETRY_FIX_STILL_DEG_S", Check.RUN, "Auto.ODOMETRY_FIX_STILL_DEG_S ("),
            new Rule(SHOVEL, "AUTO_STOW_DELAY_SEC", Check.RUN, "Shovel.AUTO_STOW_DELAY_SEC ("),
            new Rule(SHOVEL, "COLLECT_FLOWER1_RIGHT_TRIM_IN", Check.RUN, "Shovel.COLLECT_FLOWER1_RIGHT_TRIM_IN ("),
            new Rule(SHOVEL, "COLLECT_FLOWER2_RIGHT_TRIM_IN", Check.RUN, "Shovel.COLLECT_FLOWER2_RIGHT_TRIM_IN ("),
            // ---- run(): game rules and the route checker
            new Rule(GameRules.class, "TIP_SPILL_REACH_IN", Check.RUN, "GameRules.TIP_SPILL_REACH_IN ("),
            new Rule(GameRules.class, "TIP_SPILL_MARGIN_IN", Check.RUN, "GameRules.TIP_SPILL_MARGIN_IN ("),
            new Rule(GameRules.class, "TIP_FALL_WINDOW_SEC", Check.RUN, "GameRules.TIP_SPILL_MARGIN_IN ("),
            new Rule(GameRules.class, "NECTAR_POLLEN_EQUIVALENT_NUMERATOR", Check.RUN, "must be positive whole numbers"),
            new Rule(GameRules.class, "NECTAR_POLLEN_EQUIVALENT_DENOMINATOR", Check.RUN, "must be positive whole numbers"),
            new Rule(GameRules.class, "TIP_POLLEN_EQUIVALENT_THRESHOLD", Check.RUN, "must be positive whole numbers"),
            new Rule(CHECKER, "TIP_PLANNING_MARGIN_POLLEN", Check.RUN, "Checker.TIP_PLANNING_MARGIN_POLLEN ("),
            new Rule(CHECKER, "HIVE_SOLID_HEIGHT_IN", Check.RUN, "reaches the lowest cell of the HIVE").minIsAFloor(),
            new Rule(CHECKER, "START_SEARCH_STEP_IN", Check.RUN, "Checker.START_SEARCH_STEP_IN ("),
            new Rule(CHECKER, "START_SEARCH_HEADING_STEP_DEG", Check.RUN, "Checker.START_SEARCH_HEADING_STEP_DEG ("),
            new Rule(CHECKER, "START_PLACEMENT_MARGIN_IN", Check.RUN, "Checker.START_PLACEMENT_MARGIN_IN ("),
            new Rule(CHECKER, "START_PLACEMENT_MARGIN_DEG", Check.RUN, "Checker.START_PLACEMENT_MARGIN_IN ("),
            new Rule(CHECKER, "START_SEARCH_MAX_VALIDATIONS", Check.RUN, "Checker.START_SEARCH_MAX_VALIDATIONS ("),
            new Rule(CHECKER, "START_SEARCH_TIE_SEC", Check.RUN, "Checker.START_SEARCH_TIE_SEC ("),
            new Rule(CHECKER, "PLACEMENT_ALIGNED_TOLERANCE_DEG", Check.RUN, "Checker.PLACEMENT_ALIGNED_TOLERANCE_DEG ("),
            new Rule(DIAGRAM, "RENDER_START_BAND_THICKNESS_IN", Check.RUN, "Diagram.RENDER_START_BAND_THICKNESS_IN ("),
            new Rule(DIAGRAM, "RENDER_START_BAND_OPACITY", Check.RUN, "Diagram.RENDER_START_BAND_OPACITY ("),
            // ---- RunSettingsCheck.run(): the route runner (INIT menu, moves, FLOWER, SHOOT step, odometry checks)
            new Rule(RUNNER, "ARRIVE_POS_TOL_IN", Check.ROUTE, "or a move could never count as arrived"),
            new Rule(RUNNER, "ARRIVE_SPEED_IN_S", Check.ROUTE, "or a move could never count as arrived"),
            new Rule(RUNNER, "ARRIVE_SPEED_GENTLE_IN_S", Check.ROUTE, "ARRIVE_SPEED_GENTLE_IN_S ("),
            new Rule(RUNNER, "ARRIVE_LOOSE_STILL_SEC", Check.ROUTE, "or a move could never count as arrived"),
            new Rule(RUNNER, "TURN_DONE_DEG", Check.ROUTE, "or a move could never count as arrived"),
            new Rule(RUNNER, "TURN_TIMEOUT_SEC", Check.ROUTE, "a move that is stuck must give up some day"),
            new Rule(RUNNER, "MOVE_TIMEOUT_SPEED_IN_S", Check.ROUTE, "a move that is stuck must give up some day"),
            new Rule(RUNNER, "FLOWER_LINEUP_TOL_IN", Check.ROUTE, "FLOWER_LINEUP_TOL_IN must be above 0"),
            new Rule(RUNNER, "SHOOT_STEP_TIMEOUT_SEC", Check.ROUTE, "SHOOT_STEP_TIMEOUT_SEC must be above 0"),
            new Rule(RUNNER, "START_POSE_TOL_IN", Check.ROUTE, "ODOMETRY_FAULT_LOOPS must be above 0", "Run.START_POSE_TOL_IN ("),
            new Rule(RUNNER, "START_POSE_TOL_DEG", Check.ROUTE, "ODOMETRY_FAULT_LOOPS must be above 0", "Run.START_POSE_TOL_DEG ("),
            new Rule(RUNNER, "START_POSE_CONFIRM_SEC", Check.ROUTE, "ODOMETRY_FAULT_LOOPS must be above 0"),
            new Rule(RUNNER, "ODOMETRY_FAULT_LOOPS", Check.ROUTE, "ODOMETRY_FAULT_LOOPS must be above 0", "Run.ODOMETRY_FAULT_LOOPS ("),
            new Rule(RUNNER, "PLAY_GRACE_SEC", Check.ROUTE, "ODOMETRY_FAULT_LOOPS must be above 0", "Run.PLAY_GRACE_SEC ("),
            new Rule(RUNNER, "PARK_GUARD_MARGIN_SEC", Check.ROUTE, "Run.PARK_GUARD_MARGIN_SEC ("),
            new Rule(RUNNER, "LATE_VOLLEY_RUN_MARGIN_SEC", Check.ROUTE, "Run.LATE_VOLLEY_RUN_MARGIN_SEC ("),
            new Rule(RUNNER, "LATE_VOLLEY_PARK_MARGIN_SEC", Check.ROUTE, "Run.LATE_VOLLEY_PARK_MARGIN_SEC ("),
            new Rule(RUNNER, "PARK_GUARD_TIME_FACTOR", Check.ROUTE, "Run.PARK_GUARD_TIME_FACTOR ("),
            new Rule(RUNNER, "LINEAR_TURN_DONE_SHARE", Check.ROUTE, "Run.LINEAR_TURN_DONE_SHARE ("),
            // ---- runManual(): Manual TeleOp
            new Rule(SHOOTER, "FEEDER_REVERSE_POWER", Check.MANUAL, "Shooter.FEEDER_REVERSE_POWER must be"),
            new Rule(SHOOTER, "FLYWHEEL_UNJAM_POWER", Check.MANUAL, "Shooter.FLYWHEEL_UNJAM_POWER must be"),
            new Rule(SHOOTER, "MANUAL_SPEED_MIN_TPS", Check.MANUAL, "Shooter.MANUAL_SPEED_MIN_TPS ("),
            new Rule(SHOOTER, "MANUAL_SPEED_MAX_TPS", Check.MANUAL, "Shooter.MANUAL_SPEED_MAX_TPS ("),
            new Rule(SHOOTER, "MANUAL_SPEED_STEP_TPS", Check.MANUAL, "Shooter.MANUAL_SPEED_STEP_TPS ("),
            new Rule(DRIVING, "SLOW_MODE_SCALE", Check.MANUAL, "Driving.SLOW_MODE_SCALE ("),
            new Rule(DRIVING, "HEADING_RESET_HOLD_SEC", Check.MANUAL, "Driving.HEADING_RESET_HOLD_SEC ("),
            new Rule(DRIVING, "IMU_LOST_AFTER_FAILED_READS", Check.MANUAL, "Driving.IMU_LOST_AFTER_FAILED_READS ("),
            new Rule(DRIVING, "IMU_BACK_AFTER_GOOD_READS", Check.MANUAL, "Driving.IMU_BACK_AFTER_GOOD_READS ("),
            new Rule(DRIVING, "IMU_BACK_MAX_JUMP_DEG", Check.MANUAL, "Driving.IMU_BACK_MAX_JUMP_DEG ("),
            new Rule(DRIVING, "TRIGGER_THRESHOLD", Check.MANUAL, "Driving.TRIGGER_THRESHOLD ("),
            new Rule(INTAKE, "ROLLER_REVERSE_POWER", Check.MANUAL, "IntakePower.ROLLER_REVERSE_POWER ("),
            // ---- runBioBuzz(): park assist and the camera position filter (BioBuzzRobot only)
            new Rule(PARK, "MIN_OVERLAP_IN", Check.BIOBUZZ, ") must be above 0: they say how deep"),
            new Rule(CHECKER, "PARK_MIN_OVERLAP_IN", Check.BIOBUZZ, ") must be above 0: they say how deep"),
            new Rule(PARK, "ARRIVE_IN", Check.BIOBUZZ, "ARRIVE_SPEED_IN_S must be above 0"),
            new Rule(PARK, "ARRIVE_DEG", Check.BIOBUZZ, "ARRIVE_SPEED_IN_S must be above 0"),
            new Rule(PARK, "ARRIVE_SPEED_IN_S", Check.BIOBUZZ, "ARRIVE_SPEED_IN_S must be above 0"),
            new Rule(PARK, "GRID_STEP_IN", Check.BIOBUZZ, "GRID_STEP_IN and HEADING_STEP_DEG must be above 0"),
            new Rule(PARK, "HEADING_STEP_DEG", Check.BIOBUZZ, "GRID_STEP_IN and HEADING_STEP_DEG must be above 0"),
            new Rule(PARK, "MAX_ROUTE_CHECKS", Check.BIOBUZZ, "GRID_STEP_IN and HEADING_STEP_DEG must be above 0"),
            new Rule(POSITIONING, "HEADING_FILTER_ALPHA", Check.BIOBUZZ, "Positioning.HEADING_FILTER_ALPHA ("),
            new Rule(POSITIONING, "POSITION_FILTER_ALPHA", Check.BIOBUZZ, "Positioning.POSITION_FILTER_ALPHA ("),
            new Rule(POSITIONING, "HEADING_OUTLIER_FRAMES", Check.BIOBUZZ, "Positioning.HEADING_OUTLIER_FRAMES ("),
            new Rule(DRIVING, "BIOBUZZROBOT_STICK_DEADBAND", Check.BIOBUZZ, "Driving.BIOBUZZROBOT_STICK_DEADBAND ("),
            new Rule(DRIVING, "BIOBUZZROBOT_TURN_WHILE_DRIVING", Check.BIOBUZZ, "Driving.BIOBUZZROBOT_TURN_WHILE_DRIVING ("),
            new Rule(POSITIONING, "POSITION_OUTLIER_FRAMES", Check.BIOBUZZ, "Positioning.POSITION_OUTLIER_FRAMES ("),
            new Rule(POSITIONING, "FIRST_LOCK_FRAMES", Check.BIOBUZZ, "Positioning.FIRST_LOCK_FRAMES ("),
            new Rule(POSITIONING, "HEADING_OUTLIER_DEG", Check.BIOBUZZ, "Positioning.HEADING_OUTLIER_DEG ("),
            new Rule(POSITIONING, "POSITION_OUTLIER_IN", Check.BIOBUZZ, "Positioning.POSITION_OUTLIER_IN ("),
            new Rule(POSITIONING, "FIRST_LOCK_AGREE_IN", Check.BIOBUZZ, "Positioning.FIRST_LOCK_AGREE_IN ("),
            new Rule(POSITIONING, "FIRST_LOCK_AGREE_DEG", Check.BIOBUZZ, "Positioning.FIRST_LOCK_AGREE_DEG ("),
            // ---- runBioBuzz(): the FLOWER collect (BioBuzzRobot only)
            new Rule(SHOVEL, "COLLECT_STANDOFF_IN", Check.BIOBUZZ, "Shovel.COLLECT_STANDOFF_IN ("),
            new Rule(SHOVEL, "COLLECT_DRIVE_IN_MAX_IN", Check.BIOBUZZ, "Shovel.COLLECT_DRIVE_IN_MAX_IN ("),
            new Rule(SHOVEL, "CLEAR_BEFORE_STOW_IN", Check.BIOBUZZ, "Shovel.CLEAR_BEFORE_STOW_IN ("),
            new Rule(SHOVEL, "COLLECT_DRIVE_POWER", Check.BIOBUZZ, "Shovel.COLLECT_DRIVE_POWER ("),
            new Rule(SHOVEL, "COLLECT_DRIVE_IN_POWER", Check.BIOBUZZ, "Shovel.COLLECT_DRIVE_IN_POWER ("),
            new Rule(SHOVEL, "COLLECT_CENTER_KP_PER_IN", Check.BIOBUZZ, "Shovel.COLLECT_CENTER_KP_PER_IN ("),
            new Rule(SHOVEL, "COLLECT_HEADING_KP_PER_DEG", Check.BIOBUZZ, "Shovel.COLLECT_HEADING_KP_PER_DEG ("),
            new Rule(SHOVEL, "COLLECT_CENTER_MIN_POWER", Check.BIOBUZZ, "Shovel.COLLECT_CENTER_MIN_POWER ("),
            new Rule(SHOVEL, "COLLECT_PROGRESS_IN", Check.BIOBUZZ, "Shovel.COLLECT_PROGRESS_IN ("),
            new Rule(SHOVEL, "COLLECT_STALL_SEC", Check.BIOBUZZ, "Shovel.COLLECT_STALL_SEC ("),
            new Rule(SHOVEL, "COLLECT_WIGGLE_STALL_SEC", Check.BIOBUZZ, "Shovel.COLLECT_WIGGLE_STALL_SEC ("),
            new Rule(SHOVEL, "COLLECT_SEC", Check.BIOBUZZ, "Shovel.COLLECT_SEC ("),
            new Rule(SHOVEL, "COLLECT_WIGGLE_IN", Check.BIOBUZZ, "Shovel.COLLECT_WIGGLE_IN ("),
            new Rule(SHOVEL, "COLLECT_WIGGLE_COUNT", Check.BIOBUZZ, "Shovel.COLLECT_WIGGLE_COUNT ("),
            new Rule(SHOVEL, "COLLECT_JOG_DEG", Check.BIOBUZZ, "Shovel.COLLECT_JOG_DEG ("),
            new Rule(SHOVEL, "COLLECT_JOG_COUNT", Check.BIOBUZZ, "Shovel.COLLECT_JOG_COUNT ("),
            new Rule(SHOVEL, "COLLECT_JOG_HALF_SEC", Check.BIOBUZZ, "Shovel.COLLECT_JOG_HALF_SEC ("),
            new Rule(SHOVEL, "STOW_TIMEOUT_SEC", Check.BIOBUZZ, "Shovel.STOW_TIMEOUT_SEC ("),
            // ---- runBioBuzz(): the TeleOp pre-spin (BioBuzzRobot only)
            new Rule(SHOOT, "PRESPIN_MAX_RANGE_IN", Check.BIOBUZZ, "AutoShoot.PRESPIN_MAX_RANGE_IN ("),
            new Rule(SHOOT, "PRESPIN_HOLD_SEC", Check.BIOBUZZ, "AutoShoot.PRESPIN_HOLD_SEC ("),
            // ---- RobotCheckConfig.problems(): 00 Robot Check
            new Rule(ROBOT_CHECK, "BUTTON_LOCKOUT_SEC", Check.ROBOT_CHECK, "BUTTON_LOCKOUT_SEC cannot be negative"),
            new Rule(ROBOT_CHECK, "DRIVE_TEST_POWER", Check.ROBOT_CHECK, "every test power"),
            new Rule(ROBOT_CHECK, "INTAKE_MOTOR_POWER", Check.ROBOT_CHECK, "every test power"),
            new Rule(ROBOT_CHECK, "FEEDER_TEST_POWER", Check.ROBOT_CHECK, "every test power"),
            new Rule(ROBOT_CHECK, "DRIVE_TEST_SEC", Check.ROBOT_CHECK, "every time (seconds)").minIsAFloor(),
            new Rule(ROBOT_CHECK, "INTAKE_RUN_SEC", Check.ROBOT_CHECK, "every time (seconds)").minIsAFloor(),
            new Rule(ROBOT_CHECK, "FEEDER_FORWARD_SEC", Check.ROBOT_CHECK, "every time (seconds)"),
            new Rule(ROBOT_CHECK, "FEEDER_REVERSE_SEC", Check.ROBOT_CHECK, "every time (seconds)"),
            new Rule(ROBOT_CHECK, "GATE_OPEN_HOLD_SEC", Check.ROBOT_CHECK, "every time (seconds)"),
            new Rule(ROBOT_CHECK, "GATE_CLOSED_SEC", Check.ROBOT_CHECK, "every time (seconds)"),
            new Rule(ROBOT_CHECK, "SHOVEL_HOLD_SEC", Check.ROBOT_CHECK, "every time (seconds)"),
            new Rule(ROBOT_CHECK, "SHOVEL_STOWED_SEC", Check.ROBOT_CHECK, "every time (seconds)"),
            new Rule(ROBOT_CHECK, "LIMELIGHT_CHECK_SEC", Check.ROBOT_CHECK, "every time (seconds)"),
            new Rule(ROBOT_CHECK, "LIMELIGHT_TAG_TIMEOUT_SEC", Check.ROBOT_CHECK, "every time (seconds)"),
            new Rule(ROBOT_CHECK, "GAMEPAD_TIMEOUT_SEC", Check.ROBOT_CHECK, "every time (seconds)"),
            new Rule(ROBOT_CHECK, "ENCODER_SILENT_TPS", Check.ROBOT_CHECK, "ENCODER_SILENT_TPS must be above 0"),
            new Rule(ROBOT_CHECK, "ENCODER_CHECK_AFTER_SEC", Check.ROBOT_CHECK, "ENCODER_SILENT_TPS must be above 0").maxIsACeiling(),
            new Rule(ROBOT_CHECK, "LIMELIGHT_MIN_NEW_FRAMES", Check.ROBOT_CHECK, "LIMELIGHT_MIN_NEW_FRAMES must be at least 1"),
            new Rule(ROBOT_CHECK, "SUMMARY_LINES_PER_PAGE", Check.ROBOT_CHECK, "SUMMARY_LINES_PER_PAGE must be at least 4"),
            new Rule(ROBOT_CHECK, "BATTERY_PASS_VOLTS", Check.ROBOT_CHECK, "BATTERY_FAIL_VOLTS must be above 0").minIsAFloor(),
            new Rule(ROBOT_CHECK, "BATTERY_FAIL_VOLTS", Check.ROBOT_CHECK, "BATTERY_FAIL_VOLTS must be above 0").maxIsACeiling(),
            new Rule(ROBOT_CHECK, "PINPOINT_NO_MOVEMENT_IN", Check.ROBOT_CHECK, "PINPOINT_NO_MOVEMENT_IN distances must be positive"),
            new Rule(ROBOT_CHECK, "FLYWHEEL_NOT_TURNING_TPS", Check.ROBOT_CHECK, "above FLYWHEEL_NOT_TURNING_TPS"),
    };

    /** Kinetic's own rule (see KineticTunable): a value below min or above max is refused. */
    private static boolean kineticRefuses(KineticTunable a, double value) {
        return value < a.min() || value > a.max();
    }

    /** True if the rule's check reports an error with one of the rule's words. */
    private static boolean checkRefuses(Rule rule) {
        if (rule.check == Check.ROBOT_CHECK) {
            return anyContains(RobotCheckConfig.fromConstants().problems(), rule.keys);
        }
        ConstantsCheck.Report r = rule.check == Check.RUN ? ConstantsCheck.run()
                : rule.check == Check.ROUTE ? RunSettingsCheck.run()
                : rule.check == Check.MANUAL ? ConstantsCheck.runManual() : ConstantsCheck.runBioBuzz();
        return anyContains(r.errors, rule.keys);
    }

    private static boolean anyContains(List<String> lines, String[] keys) {
        for (String line : lines) {
            for (String key : keys) {
                if (line.contains(key)) {
                    return true;
                }
            }
        }
        return false;
    }

    /** Sets a whole-number or decimal setting. */
    private static void set(Field f, double value) throws Exception {
        if (f.getType() == int.class) {
            f.setInt(null, (int) value);
        } else {
            f.setDouble(null, value);
        }
    }

    /**
     * Situation: each setting at Kinetic's min and max, then one Kinetic step outside (1 for a whole number, 0.01 for a decimal).
     * Expected: the edge passes the INIT check; just outside it Kinetic refuses; one step outside the INIT check refuses too, so the
     * two agree (a "> 0" rule becomes Kinetic min 0.01).
     */
    @Test
    public void kineticsRangeIsTheSameRuleAsTheInitCheck() throws Exception {
        for (Rule rule : RULES) {
            Field f = rule.owner.getField(rule.field);
            KineticTunable a = f.getAnnotation(KineticTunable.class);
            assertNotNull(rule.name() + " needs @KineticTunable with a range", a);
            boolean hasMin = a.min() > Double.NEGATIVE_INFINITY;
            boolean hasMax = a.max() < Double.POSITIVE_INFINITY;
            assertTrue(rule.name() + " needs a Kinetic min or max", hasMin || hasMax);
            assertFalse(rule.name() + " (shipped value) is refused", checkRefuses(rule));
            boolean whole = f.getType() == int.class;
            double step = whole ? 1.0 : 0.01 + 1e-9;   // 1e-9: rounding of the decimal edge
            double nudge = whole ? 1.0 : 1e-6;
            Object shipped = f.get(null);
            try {
                if (hasMin && !rule.minIsAFloor) {
                    checkEdge(rule, f, a, a.min(), -nudge, -step);
                }
                if (hasMax && !rule.maxIsACeiling) {
                    checkEdge(rule, f, a, a.max(), nudge, step);
                }
            } finally {
                f.set(null, shipped);
            }
        }
    }

    private static void checkEdge(Rule rule, Field f, KineticTunable a, double edge, double nudge, double step) throws Exception {
        set(f, edge);
        assertFalse(rule.name() + " = " + edge + " is allowed by Kinetic but refused by the INIT check", checkRefuses(rule));
        assertTrue(rule.name() + " = " + (edge + nudge) + " must be refused by Kinetic", kineticRefuses(a, edge + nudge));
        set(f, edge + step);
        assertTrue(rule.name() + " = " + (edge + step) + " passes the INIT check: Kinetic's range is tighter than the rule",
                checkRefuses(rule));
    }

    /** The classes given to Kinetic (as in TunableRangesTest.REGISTERED). */
    private static final Class<?>[] REGISTERED = {BioBuzzConstants.class, Controls.class, AutoAimSettings.class, AutoPlanning.class,
            DiagnosticsSettings.class, GameRules.class, FieldGeometry.class, HardwareNames.class};

    /** Settings whose only INIT rules are between two settings (not one-setting rules, so not in RULES). */
    private static final List<String> TWO_SETTING_ONLY = Arrays.asList("Shooter.MANUAL_TARGET_TPS", "Shooter.MANUAL_MIN_TPS",
            "Run.ARRIVE_LOOSE_IN", "Run.PRE_TURN_MIN_DEG");

    /** Every errors line of the five INIT checks (a check that throws counts as one line). */
    private static List<String> allErrors() {
        List<String> out = new ArrayList<String>();
        try {
            out.addAll(ConstantsCheck.run().errors);
            out.addAll(RunSettingsCheck.run().errors);
            out.addAll(ConstantsCheck.runManual().errors);
            out.addAll(ConstantsCheck.runBioBuzz().errors);
            out.addAll(RobotCheckConfig.fromConstants().problems());
        } catch (RuntimeException e) {
            out.add("threw " + e);
        }
        return out;
    }

    /** Every non-final int or double field with a Kinetic min or max, in the registered classes and their nested classes. */
    private static void addRanged(Class<?> c, List<Field> out) {
        for (Field f : c.getDeclaredFields()) {
            int mod = f.getModifiers();
            boolean number = f.getType() == int.class || f.getType() == double.class;
            KineticTunable a = f.getAnnotation(KineticTunable.class);
            if (Modifier.isStatic(mod) && Modifier.isPublic(mod) && !Modifier.isFinal(mod) && number && a != null
                    && (a.min() > Double.NEGATIVE_INFINITY || a.max() < Double.POSITIVE_INFINITY)) {
                out.add(f);
            }
        }
        for (Class<?> nested : c.getDeclaredClasses()) {
            if (Modifier.isStatic(nested.getModifiers()) && !nested.isEnum()) {
                addRanged(nested, out);
            }
        }
    }

    /**
     * Situation: every ranged setting NOT in RULES, one Kinetic step outside its min, then its max.
     * Expected: no INIT check gives a new error (TWO_SETTING_ONLY skipped). If one does, that setting has an INIT rule:
     * add it to RULES, so its range is checked against the rule above.
     */
    @Test
    public void everySettingWithAnInitRuleIsInRules() throws Exception {
        Set<Field> listed = new HashSet<Field>();
        for (Rule rule : RULES) {
            listed.add(rule.owner.getField(rule.field));
        }
        List<Field> ranged = new ArrayList<Field>();
        for (Class<?> c : REGISTERED) {
            addRanged(c, ranged);
        }
        List<String> base = allErrors();
        List<String> missing = new ArrayList<String>();
        for (Field f : ranged) {
            String name = f.getDeclaringClass().getSimpleName() + "." + f.getName();
            if (listed.contains(f) || TWO_SETTING_ONLY.contains(name)) {
                continue;
            }
            KineticTunable a = f.getAnnotation(KineticTunable.class);
            double step = f.getType() == int.class ? 1.0 : 0.01 + 1e-9;
            Object shipped = f.get(null);
            try {
                for (double outside : new double[]{a.min() - step, a.max() + step}) {
                    if (Double.isInfinite(outside)) {
                        continue;
                    }
                    set(f, outside);
                    for (String line : allErrors()) {
                        if (!base.contains(line)) {   // any new error, even one that does not name the setting
                            missing.add(name + " = " + outside + ": " + line);
                        }
                    }
                }
            } finally {
                f.set(null, shipped);
            }
        }
        assertTrue("settings with an INIT rule but no Rule here: " + missing, missing.isEmpty());
    }

    /**
     * Situation: Robot Check's encoder wait at Kinetic's max, the wheel and roller test times at Kinetic's min.
     * Expected: no settings problem, so every pair Kinetic allows works (the wait always ends inside the test).
     */
    @Test
    public void theRobotCheckEncoderWaitAlwaysFitsInsideTheTests() throws Exception {
        Field wait = ROBOT_CHECK.getField("ENCODER_CHECK_AFTER_SEC");
        Field drive = ROBOT_CHECK.getField("DRIVE_TEST_SEC");
        Field intake = ROBOT_CHECK.getField("INTAKE_RUN_SEC");
        Object[] shipped = {wait.get(null), drive.get(null), intake.get(null)};
        try {
            set(wait, wait.getAnnotation(KineticTunable.class).max());
            set(drive, drive.getAnnotation(KineticTunable.class).min());
            set(intake, intake.getAnnotation(KineticTunable.class).min());
            List<String> problems = RobotCheckConfig.fromConstants().problems();
            assertTrue(problems.toString(), problems.isEmpty());
        } finally {
            wait.set(null, shipped[0]);
            drive.set(null, shipped[1]);
            intake.set(null, shipped[2]);
        }
    }

    /**
     * Situation: Robot Check's battery FAIL level at Kinetic's max, the PASS level at Kinetic's min.
     * Expected: no settings problem, so every pair Kinetic allows works (FAIL is always below PASS).
     */
    @Test
    public void theRobotCheckBatteryFailLevelIsAlwaysBelowThePassLevel() throws Exception {
        Field pass = ROBOT_CHECK.getField("BATTERY_PASS_VOLTS");
        Field fail = ROBOT_CHECK.getField("BATTERY_FAIL_VOLTS");
        Object[] shipped = {pass.get(null), fail.get(null)};
        try {
            set(pass, pass.getAnnotation(KineticTunable.class).min());
            set(fail, fail.getAnnotation(KineticTunable.class).max());
            List<String> problems = RobotCheckConfig.fromConstants().problems();
            assertTrue(problems.toString(), problems.isEmpty());
        } finally {
            pass.set(null, shipped[0]);
            fail.set(null, shipped[1]);
        }
    }

    /**
     * Situation: the odometry safety settings of the route runner.
     * Expected: Kinetic caps them small (at most 10 bad loops, 6 in, 15 deg), so a saved value can never let a dead Pinpoint
     * drive on for long or pass the start pose check far from the start. The edges themselves are tested above.
     */
    @Test
    public void theOdometrySafetySettingsHaveSmallKineticMaxes() throws Exception {
        String[] fields = {"ODOMETRY_FAULT_LOOPS", "START_POSE_TOL_IN", "START_POSE_TOL_DEG", "PLAY_GRACE_SEC"};
        double[] caps = {10.0, 6.0, 15.0, 2.0};
        for (int i = 0; i < fields.length; i++) {
            KineticTunable a = RUNNER.getField(fields[i]).getAnnotation(KineticTunable.class);
            assertNotNull(fields[i] + " needs @KineticTunable", a);
            assertTrue(fields[i] + " Kinetic max " + a.max() + " must be at most " + caps[i], a.max() <= caps[i]);
        }
    }

    /**
     * Situation: Checker.HIVE_SOLID_HEIGHT_IN, whose lower rule is between two settings (at least the robot and camera height).
     * Expected: Kinetic's min is at most the lowest camera height Kinetic allows, so Kinetic never refuses a value the check
     * could pass; one step below the min the INIT check refuses it (the shipped robot is taller).
     */
    @Test
    public void theHiveSolidHeightMinIsBelowEveryRobotHeightKineticAllows() throws Exception {
        Field f = CHECKER.getField("HIVE_SOLID_HEIGHT_IN");
        KineticTunable a = f.getAnnotation(KineticTunable.class);
        KineticTunable camera = VISION.getField("CAMERA_HEIGHT_IN").getAnnotation(KineticTunable.class);
        assertTrue("HIVE_SOLID_HEIGHT_IN min " + a.min() + " <= CAMERA_HEIGHT_IN min " + camera.min(), a.min() <= camera.min());
        Object shipped = f.get(null);
        try {
            set(f, a.min() - 0.01);
            assertTrue("below the min the INIT check refuses it", anyContains(ConstantsCheck.run().errors,
                    new String[]{"HIVE_SOLID_HEIGHT_IN (" + (a.min() - 0.01) + " in) is lower than the tallest part"}));
        } finally {
            f.set(null, shipped);
        }
    }
}
