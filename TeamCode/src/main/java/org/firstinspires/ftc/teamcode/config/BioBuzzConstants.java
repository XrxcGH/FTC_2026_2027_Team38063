// STUDENTS change this file: robot sizes, shooter, camera mount, driving feel, intake powers and auto timings.
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticRoles;
import com.kinetic.KineticTunable;

/**
 * Robot-day settings (RED frame; BLUE = RED turned 180 degrees). Units: _IN in, _DEG deg, _SEC s, _TPS ticks/s, _FRAC 0-1.
 * Markers: FIXED (manual, field CAD or team rule: do not change), ADD (measure it), VERIFY (check once), TUNE (adjust),
 * MEASURED (done), CAD (from the robot CAD), DRAWING (from the robot drawing), Derived (made from other numbers).
 * Non-final = live on Kinetic.
 * A {@code @KineticTunable} line gives Kinetic the units and the allowed range; Kinetic refuses an edit outside that range.
 * Each range is the same as the INIT check's rule for that one setting (min 0.01 = "above 0"), so Kinetic cannot save a value
 * that rule refuses. A rule between two settings (edges vs LENGTH_IN, tag min vs max range) can still refuse an auto at INIT.
 * Buttons: Controls. Rules: GameRules, FieldGeometry (ask a mentor). DS names: HardwareNames. Pedro drive tuning: pedro/Constants.java.
 * Advanced (ask a mentor): AutoAimSettings, AutoPlanning, DiagnosticsSettings.
 */
public final class BioBuzzConstants {
    private BioBuzzConstants() {
    }

    /** "Group.NAME" of each constant still marked ADD; INIT lists them. Remove a name when its marker changes. */
    @KineticTunable(exclude = true)  // hidden from Kinetic: it could still edit a final array
    public static final String[] PLACEHOLDERS = {
            "Auto.CRUISE_SPEED_IN_PER_SEC",
            "Auto.ACCEL_IN_PER_SEC2",
            "Auto.TURN_RATE_DEG_PER_SEC",
            "Auto.INTAKE_DWELL_FLOOR_SEC",
            "Auto.INTAKE_DWELL_GARDEN_SEC",
            "Auto.TIME_PER_SHOT_SEC",
            "Auto.TIP_STOP_LATENCY_SEC",
            "Shovel.EXTEND_SEC",
            "Shovel.COLLECT_STANDOFF_IN",
            "Shovel.COLLECT_DRIVE_IN_MAX_IN",
            "Shovel.CLEAR_BEFORE_STOW_IN"};

    /** ROBOT SIZE (the goBILDA StarterBot converted to mecanum). */
    public static final class Robot {
        private Robot() {
        }

        /** MEASURED (2026-12-16, user tape): wedge tips to the back bumper (in), 428.42 mm; FRONT + REAR add up to it. Start cube 18 in (R102). */
        public static final double LENGTH_IN = 16.867;
        /** DRAWING (2026-12-09): width over the side bumpers and hubcaps (in), 457.0 mm; LEFT + RIGHT add up to it. Start cube 18 in. */
        public static final double WIDTH_IN = 17.992;

        // Distances from the center of rotation (the robot's POSITION) to each edge; it is NOT the middle of the robot.
        // Final (code only): DashboardSetup sends them to Kinetic once when the robot app starts.
        /** MEASURED (2026-12-16): center of rotation (middle of the 4 mecanum wheels) to the FRONT edge, the wedge tips (in): 16.867 - 8.228 rear. */
        public static final double FRONT_EXTENT_IN = 8.639;
        /** DRAWING (2026-12-09): center of rotation to the REAR, the back bumper (in), 209.0 mm. */
        public static final double REAR_EXTENT_IN = 8.228;
        /** DRAWING (2026-12-09): center of rotation to the LEFT and RIGHT edges, the side bumpers and hubcaps (in), 228.5 mm. */
        public static final double LEFT_EXTENT_IN = 8.996;
        public static final double RIGHT_EXTENT_IN = 8.996;
        /** CAD (2026-12-07): height of the tallest part, the Limelight's top screw heads (in). */
        public static double HEIGHT_IN = 15.10;
        /** MEASURED: ball exit forward of the center of rotation (in), 2.65 in from the frame back (2.85 in from the bumper); negative = behind. */
        public static double LAUNCH_POINT_FORWARD_IN = -5.381;
        /** MEASURED (2026-12-02): ball path left of the center line (in); negative = right. The flywheel middle is 5 mm right. */
        public static double LAUNCH_POINT_LEFT_IN = -0.197;
        /** CAD (2026-12-16): front of the chassis U-channel, ahead of the center of rotation (in); the shovel's back edge. */
        public static final double FRAME_FRONT_IN = 7.087;
        // Two corner WEDGES (goBILDA triangles, left and right the same) stick out past the frame up to FRONT_EXTENT_IN.
        // Seen from above each is a triangle: (FRAME_FRONT_IN, inner side), (FRONT_EXTENT_IN, outer side), (FRAME_FRONT_IN, outer side).
        /** CAD (2026-12-16): wedge corner on the frame, nearest the center line (in, to the side); its slanted face funnels POLLEN in. */
        public static final double WEDGE_INNER_SIDE_IN = 5.197;
        /** CAD (2026-12-16): wedge outer edge and tip, from the center line (in, to the side). */
        public static final double WEDGE_OUTER_SIDE_IN = 8.583;
        /** CAD (2026-12-16): shovel tip ahead of the center of rotation when extended, plates level (in). */
        public static final double SHOVEL_EXTENDED_REACH_IN = 12.425;
        /** CAD (2026-12-16): farthest the shovel reaches ahead while it swings out or in, 30 deg above the extended pose (in). */
        public static final double SHOVEL_SWING_REACH_IN = 13.06;
        /** CAD (2026-12-16): half the shovel's width, its arms, from the center line (in). */
        public static final double SHOVEL_HALF_WIDTH_IN = 6.60;
    }

    /** SHOOTER (one fixed-angle flywheel and a feeder servo that pushes POLLEN into it). */
    public static final class Shooter {
        private Shooter() {
        }

        /** How the number of POLLEN fired is decided (SHOT_COUNT_MODE). */
        public enum ShotCountMode {
            TIMED,  // feed a fixed time per ball, at most GameRules.POLLEN_CAPACITY balls; never faults
            DIP,    // count the speed dip of each ball; faults if no dip is ever seen
            HYBRID  // count dips, but also stop at a timeout; never faults
        }

        /** How the feeder follows the flywheel (FEED_MODE). */
        public enum FeedMode {
            CONTINUOUS,     // after the first ball, keep feeding until the volley ends
            GATED_PER_BALL  // feed only while the flywheel is at speed, so every ball leaves at full speed
        }

        /** VERIFY (ask a mentor): fastest flywheel speed Kinetic accepts (ticks/s); the motor tops out near 2800. */
        public static final double FLYWHEEL_MAX_TPS = 2800.0;
        /**
         * TUNE: right-trigger shot speed (both TeleOps) and Robot Check (ticks/s); set separately from SHOT_TABLE.
         * Kinetic min 2: always above the lowest MANUAL_MIN_TPS (1). Keep it above MANUAL_MIN_TPS (the INIT check warns).
         */
        @KineticTunable(units = "ticks/s", min = 2, max = FLYWHEEL_MAX_TPS)
        public static int MANUAL_TARGET_TPS = 1125;   // squishy flywheel + weight (see SHOT_TABLE for the history)
        /** TUNE: the right-trigger shot feeds only above this flywheel speed (ticks/s), scaled with the speed trim. At least 1. */
        @KineticTunable(units = "ticks/s", min = 1, max = FLYWHEEL_MAX_TPS)
        public static int MANUAL_MIN_TPS = 822;       // same share of the target as 950 of 1300
        /** FIXED (ask a mentor): fastest speed the Manual TeleOp D-pad may reach (ticks/s); ConstantsCheck and Kinetic both use it. */
        public static final double MANUAL_SPEED_TOP_TPS = 2400.0;
        /** TUNE: Manual TeleOp shoot speed change per D-pad press (ticks/s). */
        @KineticTunable(units = "ticks/s", min = 0.01)
        public static double MANUAL_SPEED_STEP_TPS = 25.0;
        /**
         * TUNE: slowest and fastest shoot speed the Manual TeleOp D-pad can set (ticks/s). Keep MIN below MAX and MANUAL_TARGET_TPS
         * between them: if not, the INIT screen warns and Manual TeleOp uses the nearest end (or ignores the D-pad if MIN is not below MAX).
         */
        @KineticTunable(units = "ticks/s", min = 0.01)
        public static double MANUAL_SPEED_MIN_TPS = 800.0;
        @KineticTunable(units = "ticks/s", min = 0.01, max = MANUAL_SPEED_TOP_TPS)
        public static double MANUAL_SPEED_MAX_TPS = 1600.0;
        /**
         * TUNE: flywheel speed by range {range_in, velocity_tps}, sorted; range = ball exit to aim point. Used 33-43 in (user, 2026-12-16; it also scored at 30)
         * Speed that scored, same ranges, by flywheel (ticks/s): goBILDA flywheel 1300; goBILDA flywheel + weight 1175;
         * squishy flywheel + weight 1125 (now, 2026-12-04). Change the flywheel = re-check this table and MANUAL_TARGET_TPS.
         * The anchor start range (40.1 in with the wedges, 2026-12-16) is computed: re-measure the distance from the ball exit to the cell opening center with a tape.
         */
        @KineticTunable(units = "in, ticks/s", min = 0.01, max = FLYWHEEL_MAX_TPS)  // checks every number in the table
        public static double[][] SHOT_TABLE = {
                {33.0, 1125.0},
                {37.0, 1125.0},
                {43.0, 1125.0}};
        /** TUNE: Shooter Tuner steps: speed (ticks/s) and range (in), normal and big (left bumper held). */
        public static double TUNER_SPEED_STEP_TPS = 10.0;
        public static double TUNER_SPEED_BIG_STEP_TPS = 50.0;
        public static double TUNER_RANGE_STEP_IN = 0.5;
        public static double TUNER_RANGE_BIG_STEP_IN = 2.0;
        /** TUNE: range the Shooter Tuner starts at (in), near the anchor shot spot (40.1 in with the wedges, 2026-12-16). */
        public static double TUNER_START_RANGE_IN = 39.0;
        /** TUNE: the planner aims this far inside each end of the shot table (in). */
        public static double RANGE_MARGIN_IN = 1.5;
        /** VERIFY: send this flywheel PIDF to the motor at INIT and when a gain changes (goBILDA StarterBot values; max ~2800 ticks/s). */
        @KineticTunable(whileRunning = false)  // locked while RUNNING; gains are sent live only while this is on
        public static boolean FLYWHEEL_APPLY_PIDF = true;
        @KineticTunable(role = KineticRoles.GAIN, min = 0)  // GAIN in class Shooter: the Kinetic PID tuner finds all 4
        public static double FLYWHEEL_PIDF_P = 40.0;
        @KineticTunable(role = KineticRoles.GAIN, min = 0)
        public static double FLYWHEEL_PIDF_I = 0.0;
        @KineticTunable(role = KineticRoles.GAIN, min = 0)
        public static double FLYWHEEL_PIDF_D = 0.0;
        @KineticTunable(role = KineticRoles.GAIN, min = 0)
        public static double FLYWHEEL_PIDF_F = 12.5;
        /** FIXED (team rule): true = the flywheel BRAKES when stopped; coasting can throw a loose POLLEN out. Final, so Kinetic cannot change it. */
        public static final boolean FLYWHEEL_BRAKE_ON_STOP = true;
        /** TUNE: flywheel speed between volleys (ticks/s); 0 = stopped. */
        @KineticTunable(units = "ticks/s", min = 0, max = FLYWHEEL_MAX_TPS)
        public static double FLYWHEEL_IDLE_TPS = 0.0;
        /** Largest "at speed" window fraction allowed (0.5 = 50 %); ConstantsCheck and Kinetic both use it. */
        public static final double AT_SPEED_FRAC_MAX = 0.5;
        /** TUNE: "at speed" window below and above the target (fraction of target). Read at INIT: Kinetic locks them while RUNNING. */
        @KineticTunable(min = 0.01, max = AT_SPEED_FRAC_MAX, whileRunning = false)
        public static double AT_SPEED_BELOW_FRAC = 0.06;
        @KineticTunable(min = 0.01, max = AT_SPEED_FRAC_MAX, whileRunning = false)
        public static double AT_SPEED_ABOVE_FRAC = 0.06;
        /** TUNE: slack added to both ends of the window for encoder noise (ticks/s). Read at INIT. */
        @KineticTunable(units = "ticks/s", min = 0, whileRunning = false)
        public static double AT_SPEED_FLOOR_TPS = 20.0;
        /** TUNE: time inside the window before ready, then outside it before not ready (s; keep the second short). */
        @KineticTunable(units = "s", min = 0)
        public static double AT_SPEED_RISE_SEC = 0.10;
        @KineticTunable(units = "s", min = 0)
        public static double AT_SPEED_FALL_SEC = 0.03;
        /**
         * VERIFY on the robot (shop test): feeder servo power while feeding (0-1; the stock StarterBot uses 1.0). 0.3 (starter code);
         * 0.4 was tried 2026-12-16 and set back to 0.3 the same day.
         */
        @KineticTunable(min = 0.01, max = 1)
        public static double FEEDER_FORWARD_POWER = 0.3;
        /**
         * TUNE: feeder power (0-1) while the shovel collects a FLOWER (AUTO and LT), gate closed: a very slow push forward so the
         * POLLEN do not stick on the feeder (field 2026-12-16: the next volley jammed). 0 = off.
         */
        @KineticTunable(min = 0, max = 0.2)
        public static double FEEDER_FLOWER_CREEP_POWER = 0.05;
        /** VERIFY: feeder and flywheel power while clearing a jam backward (0 to Controls.UNJAM_MAX_POWER). Slow: free the ball. */
        @KineticTunable(min = 0.01, max = Controls.UNJAM_MAX_POWER)
        public static double FEEDER_REVERSE_POWER = 0.15;
        @KineticTunable(min = 0.01, max = Controls.UNJAM_MAX_POWER)
        public static double FLYWHEEL_UNJAM_POWER = 0.15;
        /** VERIFY: true if "forward" feeds the ball the wrong way. */
        public static boolean FEEDER_INVERTED = false;
        /** TUNE: how shots are counted, and how the feeder follows the flywheel. */
        public static ShotCountMode SHOT_COUNT_MODE = ShotCountMode.HYBRID;
        public static FeedMode FEED_MODE = FeedMode.GATED_PER_BALL;
        /** TUNE: a ball counts as fired when the speed dips this far below target (fraction). Measure with the Shooter Tuner. */
        @KineticTunable(min = 0.01, max = 0.49)
        public static double SHOT_DIP_FRAC = 0.05;
        /** TUNE: no second shot is counted this soon after a dip (s); keep below the time between balls. */
        @KineticTunable(units = "s", min = 0)
        public static double SHOT_REFRACTORY_SEC = 0.15;
        /** TUNE: feeder time per ball in TIMED and HYBRID mode (s). */
        @KineticTunable(units = "s", min = 0.01)
        public static double FEED_SECONDS_PER_SHOT = 0.9;
        /** TUNE: AUTO only: longest one volley may last, whatever the count says (s). TeleOp feeds until RT is let go. */
        @KineticTunable(units = "s", min = 0.01)
        public static double VOLLEY_MAX_SEC = 7.0;
        /**
         * TUNE: AUTO only: no new ball for this long while feeding = hopper empty (s); keep above the time between balls (about 0.55 s of
         * feeder time per ball, 2026-12-16). 1.2 (was 1.8: an empty hopper wasted 1.8 s). No ball at all: this + 0.5 s. TeleOp feeds until RT is let go.
         */
        @KineticTunable(units = "s", min = 0.7, max = 3)
        public static double EMPTY_AFTER_LAST_SHOT_SEC = 1.2;
    }

    /** goBILDA RGB INDICATOR LIGHT (3118-0808-0002) on a servo port: the servo position picks the color. */
    public static final class Light {
        private Light() {
        }

        /** FIXED (goBILDA): servo positions of each color (hub default pulse range; 0 = off). */
        public static final double OFF = 0.0;
        public static final double RED = 0.277;
        public static final double ORANGE = 0.333;
        public static final double YELLOW = 0.388;
        public static final double SAGE = 0.444;
        public static final double GREEN = 0.5;
        public static final double AZURE = 0.555;
        public static final double BLUE = 0.611;
        public static final double INDIGO = 0.666;
        public static final double VIOLET = 0.722;
        public static final double WHITE = 1.0;
        /** TUNE: false = light always off (the code still runs). */
        public static boolean ENABLED = true;
        /** TUNE: fast flash (faults, shooting) and slow flash (busy, end game), flashes per second. */
        @KineticTunable(units = "Hz", min = 0.5, max = 10)
        public static double FAST_FLASH_HZ = 5.0;
        @KineticTunable(units = "Hz", min = 0.5, max = 10)
        public static double SLOW_FLASH_HZ = 2.0;
        /** TUNE: TELEOP time (s after PLAY) from which the light flashes the end-game warning: 100 = the END GAME, the last 20 s of the 2:00. */
        @KineticTunable(units = "s", min = 0, max = 120)
        public static double END_GAME_FROM_SEC = 100.0;
        /** TUNE: the first this many seconds of the end game, the white flash shows over everything but a fault (s). */
        @KineticTunable(units = "s", min = 0, max = 30)
        public static double END_GAME_ALERT_SEC = 5.0;
    }

    /**
     * GATE: a servo arm between the feeder and the flywheel (goBILDA 2000-0025-0003 dual mode servo, in SERVO mode: programmer "S").
     * Seen from above: MIDDLE (1500 us, the programmer's "P" key) = arm straight up, toward the robot's FRONT.
     * CLOSED = arm 20 deg up from straight left (70 deg from middle, also at INIT). OPEN = arm 60 deg up from straight left (30 deg from middle).
     * It may open while the robot aims and spins up, but only while the robot stands still (STILL_*); with no speed reading
     * (no odometry) only once the flywheel is at speed. The feeder waits until it is fully open; it closes when shooting ends.
     */
    public static final class Gate {
        private Gate() {
        }

        /** VERIFY: the servo's pulse range (us). goBILDA dual mode servo: 500-2500 us = its full 300 deg; middle 1500 us = position 0.5. */
        public static final double PWM_MIN_US = 500.0;
        public static final double PWM_MAX_US = 2500.0;
        /** VERIFY: degrees the servo turns over that whole pulse range (goBILDA dual mode servo: 300). */
        public static final double SERVO_RANGE_DEG = 300.0;
        /** MEASURED (2026-12-09, set on the robot): closed = arm this far (deg) from the middle toward the LEFT: 70 = 20 deg up from straight left. */
        @KineticTunable(units = "deg", min = 0, max = 150)
        public static double CLOSED_FROM_MIDDLE_DEG = 70.0;
        /** MEASURED (2026-12-09, set on the robot): open = arm this far (deg) from the middle toward the LEFT: 30 = 60 deg up from straight left. */
        @KineticTunable(units = "deg", min = 0, max = 150)
        public static double OPEN_FROM_MIDDLE_DEG = 30.0;
        /** VERIFY: true = a LOWER servo position (shorter pulse) turns the arm toward the robot's LEFT. "Gate Servo Setup" shows it. */
        public static boolean LEFT_IS_LOWER_POSITION = true;
        /** MEASURED (2026-12-09, slow-motion video 240 fps: about 0.25 s): time from the open command until the arm is fully open (s); the feeder waits this long. */
        @KineticTunable(units = "s", min = 0, max = 2)
        public static double OPEN_SEC = 0.25;
        /**
         * TUNE: the robot counts as NOT MOVING at or below this speed (in/s) and turn rate (deg/s), with no drive command. Only then may
         * the gate open early (while aiming and spinning up), so a POLLEN cannot roll into the flywheel. Never above
         * AutoShoot.SHOT_MAX_SPEED_IN_S and SHOT_MAX_OMEGA_DEG_S (3 in/s, 15 deg/s), the feeder's own limits: the gate uses the
         * lower one. Lower than the ALIGN limits (1.5 in/s, 8 deg/s) makes every pre-spun auto volley wait the whole OPEN_SEC
         * (a volley from a stop still hides it in the spin-up).
         */
        @KineticTunable(units = "in/s", min = 0.01, max = 3)
        public static double STILL_SPEED_IN_PER_SEC = 3.0;
        @KineticTunable(units = "deg/s", min = 0.01, max = 15)
        public static double STILL_TURN_DEG_PER_SEC = 15.0;
        /**
         * TUNE: the robot must be still this long (s) before the gate starts to open early (one speed reading near 0 is not enough);
         * moving again before the first POLLEN closes it.
         */
        @KineticTunable(units = "s", min = 0.05, max = 1)
        public static double STILL_SEC = 0.05;     // 0.05 (was 0.1, 2026-12-16): the feeder still checks speed and aim per ball

        /** Servo position (0-1) for an arm turned {@code degTowardLeft} (deg) from the middle toward the left, kept inside 0-1. */
        public static double positionFromMiddle(double degTowardLeft) {
            double step = degTowardLeft / SERVO_RANGE_DEG;
            double p = 0.5 + (LEFT_IS_LOWER_POSITION ? -step : step);
            return Math.max(0.0, Math.min(1.0, p));
        }

        /** How far (deg) the closed arm is up from straight left: 90 minus CLOSED_FROM_MIDDLE_DEG (20 shipped). */
        public static double closedAboveLeftDeg() {
            return 90.0 - CLOSED_FROM_MIDDLE_DEG;
        }

        /** How far (deg) the open arm is up from straight left: 90 minus OPEN_FROM_MIDDLE_DEG (60 shipped). */
        public static double openAboveLeftDeg() {
            return 90.0 - OPEN_FROM_MIDDLE_DEG;
        }

        /** Servo position (0-1) for CLOSED: arm 20 deg up from straight left. */
        public static double closedPosition() {
            return positionFromMiddle(CLOSED_FROM_MIDDLE_DEG);
        }

        /** Servo position (0-1) for OPEN: arm 60 deg up from straight left. */
        public static double openPosition() {
            return positionFromMiddle(OPEN_FROM_MIDDLE_DEG);
        }
    }

    /**
     * THE SHOVEL: a goBILDA 2000-0025-0002 (25-2, torque) dual mode servo in SERVO mode (programmer "S"), Driver Station name "shovel",
     * Control Hub servo port 3. It rests against a hard stop and swings FORWARD and down over the front (servo straight on the pivot, no gears) to scoop a FLOWER's POLLEN into the
     * intake. Angles are measured from the hard stop. "Shovel Servo Setup" shows them; the FLOWER collect (BioBuzzRobot and AUTO) uses the rest.
     */
    public static final class Shovel {
        private Shovel() {
        }

        /** VERIFY: the servo's pulse range (us). goBILDA dual mode servo: 500-2500 us = its full 300 deg. */
        public static final double PWM_MIN_US = 500.0;
        public static final double PWM_MAX_US = 2500.0;
        /** VERIFY: degrees the servo turns over that whole pulse range (goBILDA dual mode servo: 300). */
        public static final double SERVO_RANGE_DEG = 300.0;
        /**
         * MEASURED (2026-12-16, "Shovel Servo Setup"): where the hard stop is (deg), counted from the servo's end of travel on the
         * hard-stop side (servo position 0 when FORWARD_IS_HIGHER_POSITION is true, 1 when false).
         */
        @KineticTunable(units = "deg", min = 0, max = 255)
        public static double STOP_SERVO_DEG = 140.0;
        /** TUNE: stowed = this far (deg) off the hard stop, so the servo never pushes (stalls) against it but still holds the shovel in. */
        @KineticTunable(units = "deg", min = 0, max = 15)
        public static double STOWED_DEG = 3.0;
        /** MEASURED (2026-12-16, "Shovel Servo Setup"): extended = this far (deg) from the hard stop, forward and down over the front. */
        @KineticTunable(units = "deg", min = 45, max = 180)
        public static double EXTENDED_DEG = 130.0;
        /** MEASURED (2026-12-16): true = a HIGHER servo position (longer pulse) swings the shovel OUT (forward and down over the front). */
        public static boolean FORWARD_IS_HIGHER_POSITION = false;
        /** ADD: time from the extend command until the shovel is fully out (s); 25-2: 0.20-0.25 s per 60 deg, so about 0.55 s for 135 deg. */
        @KineticTunable(units = "s", min = 0.05, max = 2)
        public static double EXTEND_SEC = 0.55;

        // ---- the FLOWER collect (BioBuzzRobot: hold LT at a FLOWER; AUTO: a FLOWER INTAKE step)
        /**
         * ADD: the gap (in) between the robot's FRONT edge and the FLOWER plate's outer edge where the robot stops, centered and facing
         * the FLOWER, before it puts the shovel out. Big enough that the extended shovel clears the FLOWER: check it on the field.
         * At least 4.5 in: while it swings the shovel reaches 13.06 - 8.639 = 4.42 in past the wedge tips. 8 = 2 in more room (2026-12-16).
         */
        @KineticTunable(units = "in", min = 4.5, max = 24)
        public static double COLLECT_STANDOFF_IN = 8.0;
        /**
         * ADD: the drive in stops after this far (in) even if the shovel never hits the FLOWER's back wall (the hard limit). At most
         * COLLECT_STANDOFF_IN. 8 (7 and 7.5 tried 2026-12-16; 8 again with the slower 0.2 drive in).
         */
        @KineticTunable(units = "in", min = 0.5, max = 24)
        public static double COLLECT_DRIVE_IN_MAX_IN = 8.0;
        /**
         * ADD: the shovel stows only once the robot's FRONT edge is this far (in) from the FLOWER plate's outer edge again (backed out,
         * or driven away after LT was let go), so it never swings back while it may be inside the FLOWER. At least 4.5 in (the swing).
         */
        @KineticTunable(units = "in", min = 4.5, max = 24)
        public static double CLEAR_BEFORE_STOW_IN = 8.0;
        /** TUNE: power (0-1) of the wiggles and the drive out (backward). 0.2 (field 2026-12-16, was 0.25). */
        @KineticTunable(min = 0.05, max = 0.6)
        public static double COLLECT_DRIVE_POWER = 0.2;
        /** TUNE: forward power (0-1) of the first slow drive in. 0.2 (field 2026-12-16, was 0.25). */
        @KineticTunable(min = 0.05, max = 0.6)
        public static double COLLECT_DRIVE_IN_POWER = 0.2;
        /** TUNE: sideways power per in off the FLOWER's centerline while driving in and out (keeps it centered). 0.1 (was 0.05, 2026-12-16). */
        @KineticTunable(units = "1/in", min = 0, max = 0.5)
        public static double COLLECT_CENTER_KP_PER_IN = 0.1;
        /** TUNE: turn power per deg off facing the FLOWER while driving in and out (keeps it straight). 0.04 (was 0.02: the FLOWER base twisted it 4 deg). */
        @KineticTunable(units = "1/deg", min = 0, max = 0.2)
        public static double COLLECT_HEADING_KP_PER_DEG = 0.04;
        /** TUNE: least sideways power (0-1) while more than 0.2 in off the centerline: a smaller power does not move a mecanum robot sideways. */
        @KineticTunable(min = 0, max = 0.2)
        public static double COLLECT_CENTER_MIN_POWER = 0.08;
        /**
         * TUNE: AUTO only: line up this far (in) to the ROBOT's right of FLOWER 1's center (negative = left), for odometry drift.
         * Live on Kinetic. The match log shows each collect stage's offset ("in to the robot's left of center").
         */
        @KineticTunable(units = "in", min = -3, max = 3)
        public static double COLLECT_FLOWER1_RIGHT_TRIM_IN = 0.0;
        /** TUNE: as COLLECT_FLOWER1_RIGHT_TRIM_IN for FLOWER 2. 0: the camera now resets the odometry at each shot (2026-12-16). */
        @KineticTunable(units = "in", min = -3, max = 3)
        public static double COLLECT_FLOWER2_RIGHT_TRIM_IN = 0.0;
        /** TUNE: forward progress (in) that counts as still moving; less than this for COLLECT_STALL_SEC = the shovel hit the back wall. */
        @KineticTunable(units = "in", min = 0.01, max = 1)
        public static double COLLECT_PROGRESS_IN = 0.05;
        @KineticTunable(units = "s", min = 0.05, max = 2)
        public static double COLLECT_STALL_SEC = 0.3;
        /**
         * TUNE: as COLLECT_STALL_SEC, for each wiggle's back-up (s): from a stop against the FLOWER at the slow power it may take a
         * moment to start moving (field 2026-12-16: FLOWER 1's wiggle ended at once, as "stuck").
         */
        @KineticTunable(units = "s", min = 0.05, max = 2)
        public static double COLLECT_WIGGLE_STALL_SEC = 0.8;
        /** TUNE: time (s) the robot waits against the back wall with the intake on while the POLLEN roll down into it. */
        @KineticTunable(units = "s", min = 0, max = 10)
        public static double COLLECT_SEC = 1.0;
        /** TUNE: after the wait, back up this far (in) and push in again, COLLECT_WIGGLE_COUNT times, shovel out, to knock POLLEN into the intake. 0 = no wiggle. */
        @KineticTunable(units = "in", min = 0, max = 4)
        public static double COLLECT_WIGGLE_IN = 4.0;
        /** TUNE: how many wiggles (back and in again) after the wait (2026-12-16: 2). */
        @KineticTunable(min = 1, max = 4)
        public static int COLLECT_WIGGLE_COUNT = 2;
        /**
         * TUNE: at the back wall, lift the shovel this far (deg, toward stowed) and back down, COLLECT_JOG_COUNT times. 0 = no jog.
         * 90: aims past the FLOWER's middle plate, so the plate stops the shovel (the servo can't sense a stall) (2026-12-16, was 60).
         */
        @KineticTunable(units = "deg", min = 0, max = 90)
        public static double COLLECT_JOG_DEG = 90.0;
        @KineticTunable(min = 0, max = 4)
        public static int COLLECT_JOG_COUNT = 2;
        /**
         * TUNE: time (s) up, then the same time back down, for one jog. Runs inside the COLLECT_SEC wait. 0.3 (was 0.15, too short).
         * The servo needs about 0.3-0.4 s for the full 90 deg, so the jog relies on the plate stopping the shovel first.
         */
        @KineticTunable(units = "s", min = 0.05, max = 1)
        public static double COLLECT_JOG_HALF_SEC = 0.3;
        /** MEASURED: time (s) the plan gives the seating on the FLOWER before the shovel goes out. Field 0.29-0.33 (2026-12-16 logs). */
        public static double COLLECT_SEAT_PLAN_SEC = 0.35;
        /** MEASURED: extra time (s) of the first drive in over its slow travel: the stall timer at the back wall and the slow end. Field 1.0-1.3 s in all (2026-12-16). */
        public static double COLLECT_DRIVE_IN_PLAN_EXTRA_SEC = 0.4;
        /** MEASURED: time (s) of one wiggle (back COLLECT_WIGGLE_IN and in again to the back wall). Field 1.33-1.48 (2026-12-16 logs). */
        public static double COLLECT_WIGGLE_PLAN_SEC = 1.4;
        /** TUNE: AUTO only: after backing clear of the FLOWER the shovel stays down this long (s), intake on, while the next drive starts: it pulls the last POLLEN in. 0 = stow at once. */
        @KineticTunable(units = "s", min = 0, max = 2)
        public static double AUTO_STOW_DELAY_SEC = 0.5;
        /** TUNE: after LT is let go mid-collect, the shovel stows anyway after this long (s) even if odometry never shows it clear. */
        @KineticTunable(units = "s", min = 0.5, max = 10)
        public static double STOW_TIMEOUT_SEC = 3.0;

        /** Servo position (0-1) for a shovel {@code degFromStop} (deg) from the hard stop toward OUT (forward over the front), kept inside 0-1. */
        public static double positionFromStop(double degFromStop) {
            double step = (STOP_SERVO_DEG + degFromStop) / SERVO_RANGE_DEG;
            double p = FORWARD_IS_HIGHER_POSITION ? step : 1.0 - step;
            return Math.max(0.0, Math.min(1.0, p));
        }

        /** Servo position (0-1) for STOWED: STOWED_DEG off the hard stop. */
        public static double stowedPosition() {
            return positionFromStop(STOWED_DEG);
        }

        /** Servo position (0-1) for EXTENDED: EXTENDED_DEG from the hard stop, forward over the front. */
        public static double extendedPosition() {
            return positionFromStop(EXTENDED_DEG);
        }

        /** Servo position (0-1) for a jog at the back wall: COLLECT_JOG_DEG up from EXTENDED (toward stowed). */
        public static double jogPosition() {
            return positionFromStop(Math.max(STOWED_DEG, EXTENDED_DEG - COLLECT_JOG_DEG));
        }
    }

    /** LIMELIGHT CAMERA MOUNT (on top, facing the REAR with the shooter). Tag filters: AutoAimSettings.Tags. */
    public static final class Vision {
        private Vision() {
        }

        /** Axes of the Limelight's camera-space poses (the docs disagree; Limelight Diagnostic shows which). */
        public enum CameraSpaceConvention {
            OPENCV_RIGHT_DOWN_FORWARD,  // x right, y DOWN, z forward out of the lens (OpenCV)
            NWU_FORWARD_LEFT_UP         // x forward, y LEFT, z up (LimelightLib)
        }

        /** VERIFY: the axes the Limelight uses; flip if Limelight Diagnostic shows left/right or up/down swapped. */
        public static CameraSpaceConvention CAMERA_SPACE_CONVENTION = CameraSpaceConvention.OPENCV_RIGHT_DOWN_FORWARD;
        /** VERIFY: true if a positive tx means the tag is RIGHT of the crosshair, and a positive ty means ABOVE it. */
        public static boolean TX_POSITIVE_IS_RIGHT = true;
        public static boolean TY_POSITIVE_IS_UP = true;
        /** VERIFY: true if the camera is mounted UPSIDE DOWN (tx, ty and 3D all flip). Do NOT flip the two above for this. */
        public static boolean CAMERA_RESULTS_ROLLED_180 = true;
        /** CAD (2026-12-07): lens forward of the center of rotation (4.426 in from the back of the frame), left of the center line, height (in). */
        public static double CAMERA_FORWARD_IN = -3.605;
        public static double CAMERA_LEFT_IN = 0.0;
        @KineticTunable(units = "in", min = 0.01)
        public static double CAMERA_HEIGHT_IN = 14.15;
        /** MEASURED (2026-12-02): the camera looks out the back (deg; 0 = front, counter-clockwise +). */
        public static final double CAMERA_YAW_DEG = 180.0;
        /**
         * MEASURED (2026-12-09, new mount): camera tilt UP from level (deg). Fit from Limelight Diagnostic at both start spots
         * (8 tags); the CAD says 40, but 40 left dy 3.5 in. Old mount: 35.
         */
        @KineticTunable(units = "deg", min = -20, max = 80)
        public static double CAMERA_PITCH_UP_DEG = 42.4;
        /**
         * MEASURED (2026-12-09): the Limelight's 3D distances are multiplied by this (1.0 = as the Limelight reports).
         * The camera reads about 4% long on both mounts, so this belongs to the camera, not the mount.
         * Check: Limelight Diagnostic on the start spot shows dy near 0 and the tag "up" near 49.8 in (each 0.01 moves dy about 0.4 in).
         */
        @KineticTunable(min = 0.8, max = 1.2)
        public static double CAMERA_DISTANCE_SCALE = 0.96;
    }

    /** CAMERA-FIRST AIM, MOVE AND TURN (the Limelight steers; the Pinpoint fills the gaps). */
    public static final class CameraServo {
        private CameraServo() {
        }

        /** TUNE: the camera aims, moves and turns the robot in the final alignment (false = odometry pose hold). */
        public static boolean ENABLED = true;
        /** TUNE: default config aims by camera only (needs ENABLED). BioBuzzRobot and the autos set their own mode. */
        public static boolean CAMERA_ONLY = true;
        /** TUNE: how long the Pinpoint may carry the aim point after the last camera frame (s). */
        @KineticTunable(units = "s", min = 0.01)
        public static double GAP_MAX_SEC = 3.0;
        /** TUNE (AUTO only): most the camera may turn (deg) and move (in) the robot away from the planned pose. */
        public static double LEASH_TURN_DEG = 15.0;
        public static double LEASH_MOVE_IN = 6.0;
        /** TUNE: drive power per inch of range error (0.04: 10 in off = 0.4). */
        public static double MOVE_KP = 0.04;
        /** TUNE: smallest drive power outside the dead band, and largest drive power (0-1). Max 0.45 -> 0.65 (2026-12-16): faster auto-score. */
        @KineticTunable(min = 0, max = 1)
        public static double MOVE_MIN_POWER = 0.12;
        @KineticTunable(min = 0, max = 1)
        public static double MOVE_MAX_POWER = 0.65;
        /** TUNE: turn power per degree of aim error (0.02: 10 deg off = 0.2). */
        public static double TURN_KP = 0.02;
        /** TUNE: smallest turn power outside the dead band, and largest turn power (0-1). Max 0.40 -> 0.55 (2026-12-16): faster auto-score. */
        @KineticTunable(min = 0, max = 1)
        public static double TURN_MIN_POWER = 0.10;
        @KineticTunable(min = 0, max = 1)
        public static double TURN_MAX_POWER = 0.55;
        /** TUNE: aim error (deg) and range error (in) that count as in place; aim below AutoShoot.SHOT_HEADING_TOL_DEG. */
        public static double AIM_DEADBAND_DEG = 1.0;
        public static double RANGE_DEADBAND_IN = 1.0;
        /** TUNE: once stopped, move again only past dead band x this (stops twitching at the edge). */
        public static double DEADBAND_EXIT_RATIO = 1.6;
        /** TUNE: most the drive and the turn power may change per second (power/s). 2.0/3.0 -> 3.0/4.5 (2026-12-16). */
        public static double MOVE_SLEW_PER_SEC = 3.0;
        public static double TURN_SLEW_PER_SEC = 4.5;
        /** TUNE: seconds the robot keeps turning after the turn power is cut (motor and robot lag). It swings past the aim: raise it. */
        @KineticTunable(units = "s", min = 0, max = 0.5)
        public static double TURN_COAST_SEC = 0.10;
        /** TUNE: the camera steers only while its newest frame is this new (s); then the Pinpoint holds. */
        @KineticTunable(units = "s", min = 0.01)
        public static double MAX_FRAME_AGE_SEC = 0.25;
    }

    /** DRIVING FEEL (both TeleOps, unless it says BioBuzzRobot only). Buttons are in Controls. */
    public static final class Driving {
        private Driving() {
        }

        /** TUNE: true = both TeleOps start field-centric (stick up = away from the driver); false = robot-centric (Menu switches). */
        public static boolean FIELD_CENTRIC_START = false;
        /**
         * FIXED (field): field direction of stick UP (deg, RED frame). The drive teams stand at the red and blue walls, so 0 = away
         * from the red wall (toward blue); BLUE adds 180 (away from the blue wall). 90 would be away from the AUDIENCE: wrong, the
         * camera then turns field-centric drive 90 deg the first time it sees the HIVE tags.
         */
        public static final double FIELD_CENTRIC_FORWARD_DEG = 0.0;
        /** TUNE: how long Controls.HEADING_RESET_BUTTON must be held (s), so a brush cannot fire it. */
        @KineticTunable(units = "s", min = 0.01, max = 5)
        public static double HEADING_RESET_HOLD_SEC = 0.5;
        /** TUNE: Manual TeleOp: this many failed IMU reads in a row = IMU LOST, drive switches to robot-centric (1-200 reads; 50 = about 1 s at 20 ms a loop). */
        @KineticTunable(units = "reads", min = 1, max = 200)
        public static int IMU_LOST_AFTER_FAILED_READS = 50;
        /** TUNE: Manual TeleOp: this many good IMU reads in a row end IMU LOST (1-200 reads; 25 = about 0.5 s). */
        @KineticTunable(units = "reads", min = 1, max = 200)
        public static int IMU_BACK_AFTER_GOOD_READS = 25;
        /** TUNE: Manual TeleOp: heading change while IMU LOST (deg) above this = a jump: field-centric stays off until the heading is zeroed. */
        @KineticTunable(units = "deg", min = 0.01, max = 180)
        public static double IMU_BACK_MAX_JUMP_DEG = 20.0;
        /** TUNE: a trigger counts as pressed above this (0-1). */
        @KineticTunable(min = 0.01, max = 0.99)
        public static double TRIGGER_THRESHOLD = 0.3;
        /** TUNE: slow mode multiplies every stick by this (0.1-1). */
        @KineticTunable(min = 0.1, max = 1)
        public static double SLOW_MODE_SCALE = 0.40;
        /** TUNE: BioBuzzRobot only: stick values below this count as zero (0 to 0.99). */
        @KineticTunable(min = 0, max = 0.99)
        public static double BIOBUZZROBOT_STICK_DEADBAND = 0.05;
        /** VERIFY: BioBuzzRobot only: true = this stick moves the robot the wrong way (forward, strafe or turn). */
        public static boolean BIOBUZZROBOT_FORWARD_REVERSED = false;
        public static boolean BIOBUZZROBOT_STRAFE_REVERSED = false;
        public static boolean BIOBUZZROBOT_TURN_REVERSED = false;
        /** TUNE: BioBuzzRobot only: stick multipliers for drive and turn (0-1). */
        @KineticTunable(min = 0, max = 1)
        public static double BIOBUZZROBOT_DRIVE_SCALE = 1.0;
        @KineticTunable(min = 0, max = 1)
        public static double BIOBUZZROBOT_TURN_SCALE = 1.0;
        /**
         * TUNE: BioBuzzRobot only: driving and turning at once. Full drive + full turn asks for 2x the power a wheel has; the DRIVE keeps
         * its power and the turn gets what is left, but at least this share of the turn stick (0.3: full drive + full turn = drive 0.7,
         * turn 0.3; the old even split was 0.5 each). 1 = the old even split. Team ask 2026-12-16: get there fast, then turn.
         */
        @KineticTunable(min = 0, max = 1)
        public static double BIOBUZZROBOT_TURN_WHILE_DRIVING = 0.3;
    }

    /** INTAKE POWER (both TeleOps). Buttons are in Controls. */
    public static final class IntakePower {
        private IntakePower() {
        }

        /** TUNE: roller power while REVERSE_INTAKE is held (0-1). */
        @KineticTunable(min = 0.01, max = 1)
        public static double ROLLER_REVERSE_POWER = 0.5;
    }

    /** AUTO TIMINGS (route time estimate) AND THE FLOWER SEATING. Route checker limits: AutoPlanning. */
    public static final class Auto {
        private Auto() {
        }

        /** ADD: cruise speed on a path (in/s). 56 = 0.92 x Pedro's 60.6 (was 48; field 2026-12-16: AUTO looked slow). */
        public static double CRUISE_SPEED_IN_PER_SEC = 56.0;
        /** ADD: acceleration and braking on a path (in/s^2). 130 (was 110, raised with the cruise 2026-12-16). */
        public static double ACCEL_IN_PER_SEC2 = 130.0;
        /** ADD: turn rate (deg/s); a turn overlaps the drive. Start 150 (100-200); later time a 90 deg turn. */
        public static double TURN_RATE_DEG_PER_SEC = 150.0;
        /** MEASURED: extra time (s) a leg that turns 60 deg or more while driving takes (less for a smaller turn). Field 0.5, simulation 0.5-0.7 (2026-12-16). */
        public static double TURN_WHILE_DRIVING_PLAN_SEC = 0.5;
        /**
         * TUNE: AUTO and BioBuzzRobot (auto-score) reset the odometry x, y from the HIVE AprilTags once per shooting stop, while it stands still to shoot (heading
         * stays the Pinpoint's). A camera position farther than this (in) from the odometry is not used. 0 = never reset.
         */
        @KineticTunable(units = "in", min = 0, max = 24)
        public static double ODOMETRY_FIX_MAX_IN = 4.0;
        /** TUNE: camera images in a row (2+ tags of one cell each) that must agree within ODOMETRY_FIX_AGREE_IN before the reset. */
        @KineticTunable(min = 1, max = 10)
        public static int ODOMETRY_FIX_FRAMES = 3;
        @KineticTunable(units = "in", min = 0.1, max = 4)
        public static double ODOMETRY_FIX_AGREE_IN = 1.0;
        /** TUNE: the tags' own heading must agree with the Pinpoint's within this (deg), else no reset (a wrong heading moves the position). */
        @KineticTunable(units = "deg", min = 0.5, max = 10)
        public static double ODOMETRY_FIX_HEADING_DEG = 3.0;
        /** TUNE: the robot counts as standing still for the reset below this speed (in/s) and turn rate (deg/s). */
        @KineticTunable(units = "in/s", min = 0.1, max = 10)
        public static double ODOMETRY_FIX_STILL_IN_S = 2.0;
        @KineticTunable(units = "deg/s", min = 1, max = 60)
        public static double ODOMETRY_FIX_STILL_DEG_S = 10.0;
        /** MEASURED: plan time (s) after every stop. 0.2 (was 0.4): field legs ended 0.1-0.5 s sooner than planned with 0.4 (2026-12-16 logs). */
        public static double SETTLE_SEC = 0.2;
        /**
         * TUNE: gentle stop (in/s^2): most braking at the end of a move that BACKS while the robot holds POLLEN, or M^2's creep to its
         * hold. More throws the POLLEN into the flywheel. Start 25 (15-30). At most 30: the robot cannot brake harder than about
         * 31 in/s^2 by itself (Pedro's naturalForwardDeceleration), so more would only make it late. Less than 15 makes routes too long.
         */
        @KineticTunable(units = "in/s^2", min = 15.0, max = 30.0)
        public static double GENTLE_STOP_IN_PER_SEC2 = 25.0;
        /**
         * TUNE: gentle start (in/s^2): most speeding up when a move starts FRONT first while the robot holds POLLEN. More rolls the
         * POLLEN back toward the flywheel. Start 75 (40-110). Used if lower than ACCEL_IN_PER_SEC2. Less than 40 makes routes too long.
         */
        @KineticTunable(units = "in/s^2", min = 40.0)
        public static double GENTLE_START_IN_PER_SEC2 = 75.0;
        /** ADD: time to scoop POLLEN off the floor (s); a step may override it. Start 2.0 (1.5-3.0). */
        public static double INTAKE_DWELL_FLOOR_SEC = 2.0;
        /**
         * ADD: the GARDEN INTAKE step's dwell (s). The GARDEN always wiggles (it never stands), so this changes nothing on the robot now:
         * with room for fewer than GARDEN_REACHABLE_POLLEN the G407 clock uses half the planned drive in time x taken / reachable,
         * counted from when the wedge tips reach the POLLEN. Start 3.0 (2.0-5.0).
         */
        public static double INTAKE_DWELL_GARDEN_SEC = 3.0;
        // GARDEN and floor pick-up: line up IN FRONT of the POLLEN, drive straight in slowly with the intake on, back straight out.
        // Never sideways into the row: that knocks the POLLEN away.
        /** TUNE: the line-up pose is this far behind the pick-up pose, along the heading (in). 7 = front edge 4.4 in from the 2.8 in POLLEN at the GARDEN (7.0 + 0.2 gap - 2.8). */
        public static final double INTAKE_LINEUP_STANDOFF_IN = 7.0;
        /** TUNE: share of cruise speed for the straight drive in (intake on) and the straight back-out (0-1). */
        public static final double INTAKE_APPROACH_SPEED_FRACTION = 0.3;
        /** TUNE: gap (in) from the wedge tips (front edge) to the audience wall at the GARDEN pick-up. 0.2 = almost on the wall, so the POLLEN reach the intake; 0 lets the robot's small overshoot touch the wall (2026-12-04). */
        public static final double GARDEN_FRONT_GAP_IN = 0.2;
        /**
         * TUNE: every GARDEN pick-up, intake on: drive in until the wall, wait GARDEN_WALL_PAUSE_SEC, back up GARDEN_WIGGLE_BACK_IN,
         * drive in again until the wall, wait again; this many times. Then back out. Knocks POLLEN off the wall. 0 = in, wait, out.
         * 1 wiggle of 6 in is about 1.9 s plus the waits. It always wiggles (2026-12-09). At most 1, so a GARDEN route fits the 30 s AUTO (none is in the menu since 2026-12-16).
         */
        @KineticTunable(min = 0, max = 1)
        public static int GARDEN_WIGGLE_COUNT = 1;
        /**
         * VERIFY (CAD plan 2026-12-16): GARDEN POLLEN the robot takes in AUTO. All 4: the wedges funnel the corner one in too
         * (was 3 with the corner wheels, measured 2026-12-09). Check on the field.
         */
        public static final int GARDEN_REACHABLE_POLLEN = 4;
        /** TUNE: the GARDEN pick-up stops this long (s) at the wall, intake on, each time before it backs up (robot test 2026-12-09). */
        @KineticTunable(units = "s", min = 0, max = 3)
        public static double GARDEN_WALL_PAUSE_SEC = 1.0;
        /** TUNE: how far (in) one GARDEN wiggle backs up before it drives in again. 0 = no wiggle. At most 7 (the line-up standoff). */
        @KineticTunable(units = "in", min = 0, max = 7)
        public static double GARDEN_WIGGLE_BACK_IN = 6.0;
        /**
         * TUNE: a GARDEN drive in counts as "at the wall" once the robot is this long (s) slower than GARDEN_WALL_STALL_SPEED_IN_S
         * near the wall: it is pushing on the wall or the POLLEN, so it backs up at once. 0.05-0.5.
         */
        @KineticTunable(units = "s", min = 0.05, max = 0.5)
        public static double GARDEN_WALL_STALL_SEC = 0.2;
        /** TUNE: slower than this (in/s) near the wall counts as stopped for GARDEN_WALL_STALL_SEC. */
        public static final double GARDEN_WALL_STALL_SPEED_IN_S = 2.0;
        /** MEASURED: time to aim and spin up before a volley (s). 1.1 (was 2.0): the field reached feeding in 0.82-0.86 s (2026-12-16 logs). */
        public static double AIM_SPINUP_SEC = 1.1;
        /**
         * MEASURED: time to aim and settle when the flywheel already spun up while the robot drove or waited (s). 0.8 (was 1.0):
         * field rear volleys of 4 took about 3.4 s in all (2026-12-16 logs). The plan never uses more than AIM_SPINUP_SEC.
         */
        @KineticTunable(units = "s", min = 0)
        public static double AIM_AFTER_PRESPIN_SEC = 0.8;
        /** MEASURED: feeder time for ONE POLLEN at full power (s). 0.21: route 1 on the field 2026-12-16 fed one every 0.69 s at power 0.3 (was 0.30, vendor). */
        public static double FEED_SEC_PER_POLLEN_AT_FULL_POWER = 0.21;
        /** TUNE: least time between two POLLEN of a volley (s): the flywheel must recover. */
        public static double TIME_PER_SHOT_MIN_SEC = 0.35;
        /** ADD: time per POLLEN of a volley (s), from timePerShotAt(feeder power): 0.7 at 0.3 (measured 0.69, 2026-12-16). Later: time 10 volleys of 4. */
        @KineticTunable(units = "s", min = 0.01)
        public static double TIME_PER_SHOT_SEC = timePerShotAt(Shooter.FEEDER_FORWARD_POWER);

        /** Time between two POLLEN (s) at feeder power 0-1: full-power time / power, at least TIME_PER_SHOT_MIN_SEC. */
        public static double timePerShotAt(double feederPower) {
            return feederPower > 0.0 ? Math.max(FEED_SEC_PER_POLLEN_AT_FULL_POWER / feederPower, TIME_PER_SHOT_MIN_SEC)
                    : Double.POSITIVE_INFINITY;
        }

        /** MEASURED (2026-12-15): chance one POLLEN scores (0-1), only for the expected-points estimate. AUTO shot accuracy is 100% (was 0.6). */
        @KineticTunable(min = 0.01, max = 1)
        public static double PLAN_SHOT_SUCCESS = 1.0;
        /** TUNE: time from the tipping POLLEN leaving the shooter until the tip is done (s). Start 5.5 (3.4-6.5). */
        @KineticTunable(units = "s", min = 0)
        public static double TIP_SETTLE_PLAN_SEC = 5.5;
        /** VERIFY: POLLEN flight time from the shooter into the cell (s). */
        @KineticTunable(units = "s", min = 0.01)
        public static double BALL_FLIGHT_SEC = 0.5;
        /** ADD: tipping POLLEN landing to the feeder stopped (s): the camera must see the cell swing first. */
        @KineticTunable(units = "s", min = 0)
        public static double TIP_STOP_LATENCY_SEC = 0.85;
        /** VERIFY: when the partner's first tip is done (s from AUTO start). A guess: agree it with the partner. */
        public static double PARTNER_FIRST_TIP_DONE_SEC = 12.0;

        // AUTO FLOWER collect: the shovel numbers are in Shovel (the same as the TeleOp collect); these seat the robot on its spot.
        /** TUNE: seating on the FLOWER collect spot: power per inch still to go (0-0.5); it also brakes on its speed (2026-12-09). */
        @KineticTunable(min = 0, max = 0.5)
        public static double FLOWER_SEAT_KP_PER_IN = 0.12;
        /** TUNE: seating: least push (0-0.5) when stopped short; it grows to 0.25 if the robot stays stuck. */
        @KineticTunable(min = 0, max = 0.5)
        public static double FLOWER_SEAT_MIN_POWER = 0.1;
        /** TUNE: seated = within this distance (in) of the collect spot, stopped and within FLOWER_SEAT_HEADING_TOLERANCE_DEG. */
        @KineticTunable(units = "in", min = 0.01)
        public static double FLOWER_SEAT_POSITION_TOLERANCE_IN = 0.4;
        /** TUNE: seated = turned to the collect heading within this (deg); farther off it turns back with at least 0.1 power. */
        @KineticTunable(units = "deg", min = 0.01)
        public static double FLOWER_SEAT_HEADING_TOLERANCE_DEG = 2.0;
        /**
         * TUNE: share of cruise speed (0-1) for M^2's (route 9) last slide along the side wall into the LOADING ZONE. 0.4 (2026-12-07,
         * was full speed: it slid in too fast). At least 0.3: slower would push the route past its time budget (0.3 with the slowest gentle stop already gives a TIME WARN).
         */
        @KineticTunable(min = 0.3, max = 1)
        public static double M2_SLIDE_SPEED_FRACTION = 0.4;
        /**
         * TUNE: share of cruise speed (0-1) for M^2's (route 9) creep from its shooting spot down to the hold above the HIVE; it
         * stops gently. 0.35 (2026-12-07, was full speed with a hard stop: it jerked). Only faster is allowed: slower is not 3 in
         * clear of Team M's spot by 13.5 s after the latest tip.
         */
        @KineticTunable(min = 0.35, max = 1)
        public static double M2_CREEP_SPEED_FRACTION = 0.35;
    }
}
