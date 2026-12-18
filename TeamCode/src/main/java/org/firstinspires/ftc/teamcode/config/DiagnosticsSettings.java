// RARELY changed: settings of the 00 Robot Check, Pinpoint Live and Shooter Tuner test OpModes (Robot Check buttons are in Controls; Shooter Tuner buttons are hard-wired in ShooterTuner).
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

/**
 * Settings of the test OpModes: the guided 00 Robot Check (RobotCheck), Pinpoint Live (PinpointLive) and the Shooter Tuner sliders.
 */
public final class DiagnosticsSettings {
    private DiagnosticsSettings() {
    }

    /** Derived: top of the Shooter Tuner speed slider on Kinetic (ticks/s) = Shooter.FLYWHEEL_MAX_TPS. */
    public static final double SHOOTER_TUNER_MAX_TPS = BioBuzzConstants.Shooter.FLYWHEEL_MAX_TPS;
    /** FIXED: top of the Shooter Tuner range slider on Kinetic (in); about one field width. */
    public static final double SHOOTER_TUNER_MAX_RANGE_IN = 144.0;
    /** FIXED: Shooter Tuner slider steps: speed (ticks/s) and range (in). */
    public static final double SHOOTER_TUNER_SPEED_STEP_TPS = 10.0;
    public static final double SHOOTER_TUNER_RANGE_STEP_IN = 1.0;
    /** FIXED: Driver Station line in INIT of the match OpModes while Kinetic competition mode is OFF (text). */
    public static final String KINETIC_LINK_ON_LINE = "Kinetic laptop link ON: run 'Kinetic Competition Mode' before matches";

    /** 00 ROBOT CHECK (logic in logic/robotcheck/RobotCheck*.java). */
    public static final class RobotCheck {
        private RobotCheck() {
        }

        /** TUNE: presses are ignored this soon after the screen changes (s), so a double click skips nothing. */
        @KineticTunable(units = "s", min = 0)
        public static double BUTTON_LOCKOUT_SEC = 0.4;
        /** FIXED (safety): no motor or servo power in this OpMode may exceed this (0-1). */
        public static final double POWER_LIMIT = 0.6;

        // ---- step 1: battery, step 3: drive wheels ----
        /** TUNE: battery PASS at or above this (V, at least 12), FAIL below BATTERY_FAIL_VOLTS (V, above 0, at most 11.9), WARN between. */
        @KineticTunable(units = "V", min = 12)
        public static double BATTERY_PASS_VOLTS = 12.4;
        @KineticTunable(units = "V", min = 0.01, max = 11.9)
        public static double BATTERY_FAIL_VOLTS = 11.0;
        /** TUNE: power (0.01 to POWER_LIMIT) and time (s, at least 0.6 so the encoder check fits) of each wheel test. */
        @KineticTunable(min = 0.01, max = POWER_LIMIT)
        public static double DRIVE_TEST_POWER = 0.25;
        @KineticTunable(units = "s", min = 0.6)
        public static double DRIVE_TEST_SEC = 0.6;
        /**
         * TUNE: a wheel or intake roller encoder slower than this (ticks/s) while its motor has power = its encoder cable is not
         * reporting (that motor runs away in Manual TeleOp). Read only after ENCODER_CHECK_AFTER_SEC (s) of power, so it can start.
         */
        @KineticTunable(units = "ticks/s", min = 0.01)
        public static double ENCODER_SILENT_TPS = 20.0;
        /** TUNE: 0-0.5 s, so it always ends before the shortest wheel or roller test (0.6 s). */
        @KineticTunable(units = "s", min = 0, max = 0.5)
        public static double ENCODER_CHECK_AFTER_SEC = 0.3;

        // ---- step 4: Pinpoint odometry ----
        /** FIXED: push the robot forward one ruler length (in), within PINPOINT_PUSH_TOLERANCE_IN (in). */
        public static final double PINPOINT_PUSH_DISTANCE_IN = 12.0;
        public static double PINPOINT_PUSH_TOLERANCE_IN = 3.0;
        /** TUNE: more sideways drift than this in the push is a WARN (in). */
        public static double PINPOINT_PUSH_SIDEWAYS_MAX_IN = 3.0;
        /** TUNE: less movement than this = nothing moved (in, above 0). */
        @KineticTunable(units = "in", min = 0.01)
        public static double PINPOINT_NO_MOVEMENT_IN = 1.0;
        /** FIXED: turn the robot a quarter turn counter-clockwise (deg), within PINPOINT_TURN_TOLERANCE_DEG (deg). */
        public static final double PINPOINT_TURN_DEG = 90.0;
        public static double PINPOINT_TURN_TOLERANCE_DEG = 15.0;
        /** TUNE: less heading change than this = it did not turn (deg). */
        public static double PINPOINT_NO_TURN_DEG = 5.0;
        /** TUNE: more position drift than this in the turn is a WARN (in); check the pod offsets. */
        public static double PINPOINT_TURN_DRIFT_WARN_IN = 3.0;

        // ---- step 5: intake, step 6: flywheel, step 7: feeder ----
        /** TUNE: test power of the intake roller (0.01 to POWER_LIMIT). */
        @KineticTunable(min = 0.01, max = POWER_LIMIT)
        public static double INTAKE_MOTOR_POWER = 0.4;
        /** TUNE: run time of the roller (s, at least 0.6 so the encoder check fits). */
        @KineticTunable(units = "s", min = 0.6)
        public static double INTAKE_RUN_SEC = 1.5;
        /** TUNE: a flywheel never faster than this counts as not turning (ticks/s, above 0). */
        @KineticTunable(units = "ticks/s", min = 0.01)
        public static double FLYWHEEL_NOT_TURNING_TPS = 50.0;
        /** TUNE: feeder test power (0.01 to POWER_LIMIT; same as Shooter.FEEDER_FORWARD_POWER today), forward then backward time (s). */
        @KineticTunable(min = 0.01, max = POWER_LIMIT)
        public static double FEEDER_TEST_POWER = 0.3;
        @KineticTunable(units = "s", min = 0.01)
        public static double FEEDER_FORWARD_SEC = 1.0;
        @KineticTunable(units = "s", min = 0.01)
        public static double FEEDER_REVERSE_SEC = 0.5;

        // ---- step 8: gate arm (it opens like a shot: Gate settings, waits Gate.OPEN_SEC to be fully open) ----
        /** TUNE: time (s) the arm stays fully open, then time (s) it stays closed before the question. */
        @KineticTunable(units = "s", min = 0.01)
        public static double GATE_OPEN_HOLD_SEC = 1.0;
        @KineticTunable(units = "s", min = 0.01)
        public static double GATE_CLOSED_SEC = 1.0;

        // ---- step 9: shovel (it swings out like in a FLOWER collect: Shovel settings, waits Shovel.EXTEND_SEC to be fully out) ----
        /** TUNE: time (s) the shovel stays fully out (it must hold), then time (s) it stays stowed before the question. */
        @KineticTunable(units = "s", min = 0.01)
        public static double SHOVEL_HOLD_SEC = 2.0;
        @KineticTunable(units = "s", min = 0.01)
        public static double SHOVEL_STOWED_SEC = 1.0;

        // ---- step 10: Limelight, step 11: gamepad, step 12: summary ----
        /** TUNE: watch the camera this long (s) for at least LIMELIGHT_MIN_NEW_FRAMES new pictures. */
        @KineticTunable(units = "s", min = 0.01)
        public static double LIMELIGHT_CHECK_SEC = 1.0;
        @KineticTunable(min = 1)
        public static int LIMELIGHT_MIN_NEW_FRAMES = 3;
        /** TUNE: time to hold a HIVE tag in front of the camera (s). */
        @KineticTunable(units = "s", min = 0.01)
        public static double LIMELIGHT_TAG_TIMEOUT_SEC = 20.0;
        /** FIXED (manual 9.9): lowest and highest HIVE AprilTag ID. */
        public static final int HIVE_TAG_ID_MIN = FieldGeometry.RED_REAR_BASE_TAG_ID;
        public static final int HIVE_TAG_ID_MAX = FieldGeometry.BLUE_REAR_BASE_TAG_ID + FieldGeometry.TAGS_PER_CLUSTER - 1;
        /** TUNE: the gamepad step ends by itself after this (s). */
        @KineticTunable(units = "s", min = 0.01)
        public static double GAMEPAD_TIMEOUT_SEC = 90.0;
        /** TUNE: summary lines shown at once (at least 4). 14 = a clean run (2 lines + 12 steps) fits on one screen. */
        @KineticTunable(min = 4)
        public static int SUMMARY_LINES_PER_PAGE = 14;
    }

    /** PINPOINT LIVE (shows what the two odometry pods count while the robot is pushed by hand). */
    public static final class PinpointLive {
        private PinpointLive() {
        }

        /** FIXED (goBILDA data sheet): encoder ticks per mm of the 4-BAR and SWINGARM odometry pods. */
        public static final double FOUR_BAR_TICKS_PER_MM = 19.89436789;
        public static final double SWINGARM_TICKS_PER_MM = 13.26291192;
        /** TUNE: how far the student pushes the robot by hand (in), as in the Pedro tuners. */
        public static double PUSH_DISTANCE_IN = 48.0;
    }
}
