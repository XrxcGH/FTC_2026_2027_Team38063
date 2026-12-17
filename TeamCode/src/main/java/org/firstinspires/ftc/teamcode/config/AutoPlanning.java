// ADVANCED (ask a mentor): route checker limits, start search, the route runner and route diagram style.
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

/**
 * Settings of the autonomous route tools: the route checker and start search (Checker), how the robot follows a route
 * (Run, the Auto Route Picker) and the PC route diagrams (Diagram). Robot-day auto timings are in BioBuzzConstants.Auto.
 */
public final class AutoPlanning {
    private AutoPlanning() {
    }

    /** ROUTE CHECKER (logic.routes): planning margins, keep-outs, start search and shooting standoff. */
    public static final class Checker {
        private Checker() {
        }

        /** TUNE: spare POLLEN planned beyond the minimum for a cell that holds NECTAR (first tip 3 + 1 = 4); an empty cell gets none (8). */
        @KineticTunable(min = 0)
        public static int TIP_PLANNING_MARGIN_POLLEN = 1;
        /** TUNE: least slack of a route that waits for the partner's tip (s); WARN below it. */
        public static double PARTNER_TIP_MIN_SLACK_SEC = 3.0;
        /** TUNE: an INTAKE target this close to a FLOWER or GARDEN belongs to it (in). */
        public static double INTAKE_TARGET_MATCH_RADIUS_IN = 12.0;
        /** TUNE: a route must end this long before the 30 s limit, or WARN (s). 0 (2026-12-16, was 2): plan the full 30 s, the sims check it. */
        public static double TIME_SAFETY_MARGIN_SEC = 0.0;
        /** FIXED: coarse sample spacing of the route checker along a leg (in) and while turning (deg). */
        public static final double PATH_SAMPLE_STEP_IN = 1.0;
        public static final double TURN_SAMPLE_STEP_DEG = 5.0;
        /** FIXED: how finely a collision is measured once near one (in); numeric precision. */
        public static final double SWEEP_RESOLUTION_IN = 0.001;
        /** FIXED (numeric guard): most halvings of a gap between samples. */
        public static final int SWEEP_MAX_CUTS = 40;
        /** TUNE (G409, G417): clearance on every side of the HIVE frame footprint (in). */
        public static double HIVE_KEEPOUT_MARGIN_IN = 3.0;
        /**
         * TUNE: HIVE parts below this height are obstacles (in); robot height + 1, below HIVE_LOWEST_CELL_POINT_IN.
         * Kinetic min 0.01: the INIT check wants at least the robot and camera height, and the camera height is at least 0.01.
         */
        @KineticTunable(units = "in", min = 0.01, max = FieldGeometry.HIVE_LOWEST_CELL_POINT_IN - 0.01)
        public static double HIVE_SOLID_HEIGHT_IN = 16.1;
        /** TUNE (G409, G417): clearance beside the HIVE foot bars and legs (in). */
        public static double HIVE_LANE_MARGIN_IN = 3.0;
        /** TUNE: clearance around a FLOWER plate for the robot (in); a collect may bring its front onto the plate edge of that FLOWER. */
        public static double FLOWER_KEEPOUT_MARGIN_IN = 0.5;
        /**
         * FIXED (AUTO opponent interference): the whole robot stays this far on our side of the center line (in) at every pose
         * of every move. Columns A-C are red, D-F blue in AUTO. Final, so Kinetic can never make a route fail at INIT.
         */
        public static final double SIDE_LINE_MARGIN_IN = 0.5;

        // ---- legal starts (rule G304: touch an own wall, clear of the HIVE, FLOWERS and LOADING ZONE) ----
        /** TUNE (G304.C): a start this close to a wall counts as touching it (in). */
        public static double START_WALL_CONTACT_TOLERANCE_IN = 0.75;
        /** TUNE: start search step along each own wall (in). */
        @KineticTunable(units = "in", min = 0.01)
        public static double START_SEARCH_STEP_IN = 0.25;
        /** TUNE: start search heading step (deg); must divide 90. */
        @KineticTunable(units = "deg", min = 0.01, max = 90)
        public static double START_SEARCH_HEADING_STEP_DEG = 5.0;
        /** TUNE: a route must still work with the robot placed this far off by hand (in, deg). */
        @KineticTunable(units = "in", min = 0)
        public static double START_PLACEMENT_MARGIN_IN = 1.0;
        @KineticTunable(units = "deg", min = 0)
        public static double START_PLACEMENT_MARGIN_DEG = 3.0;
        /** TUNE: most full route checks the start search makes before it gives up. */
        @KineticTunable(min = 1)
        public static int START_SEARCH_MAX_VALIDATIONS = 3000;
        /** TUNE: route times closer than this are a tie; then the easier start wins (s). */
        @KineticTunable(units = "s", min = 0)
        public static double START_SEARCH_TIE_SEC = 0.001;
        /** TUNE: a heading this close to 0, 90, 180 or -90 is called straight (deg). */
        @KineticTunable(units = "deg", min = 0, max = 44.99)
        public static double PLACEMENT_ALIGNED_TOLERANCE_DEG = 1.0;
        /** TUNE: wall overlap forgiven for rounding (in); never clip a wall. */
        public static double FIELD_BOUNDS_TOLERANCE_IN = 0.1;

        // ---- end of AUTO and shooting ----
        /** TUNE: our safety gap off every wall at the end of AUTO (in). QA21: touching any wall loses LEAVE; 1.5 in is our margin, not a rule value. */
        public static double LEAVE_WALL_MARGIN_IN = 1.5;
        /** TUNE (manual Fig 10-7): a PARK overlapping the zone by less than this is a WARN (in). */
        @KineticTunable(units = "in", min = 0.01)
        public static double PARK_MIN_OVERLAP_IN = 3.0;
        /** TUNE: an INTAKE/SHOOT/PARK pose this far from the robot is a WARN: add a DRIVE (in). */
        public static double IMPLICIT_MOVE_WARN_IN = 3.0;
        /** TUNE (user, 2026-12-16): closest and farthest ball exit to aim point distance (in), the SHOT_TABLE ends (33 and 43 in). */
        public static double SHOOT_STANDOFF_MIN_IN = 33.0;
        public static double SHOOT_STANDOFF_MAX_IN = 43.0;
        /** TUNE: standoff of the pose drawn for a SHOOT without its own pose (in). 35 (2026-12-16, was 34): inside the 34.5-41.5 in range band. */
        public static double SHOOT_STANDOFF_NOMINAL_IN = 35.0;
        /** TUNE: largest aim error of the robot's back toward the cell before a WARN (deg). */
        public static double SHOOT_AIM_TOLERANCE_DEG = 15.0;
    }

    /** RUNNING A ROUTE (the Auto Route Picker and logic.run): INIT menu, arrival, time-outs. */
    public static final class Run {
        private Run() {
        }

        /** TUNE: an auto move has arrived within this distance (in) and below this speed (in/s). */
        @KineticTunable(units = "in", min = 0.01)
        public static double ARRIVE_POS_TOL_IN = 1.5;
        @KineticTunable(units = "in/s", min = 0.01)
        public static double ARRIVE_SPEED_IN_S = 6.0;
        /** TUNE: a gentle-stop leg (backing with POLLEN held, or M^2's creep to its hold) has arrived only below this speed (in/s). */
        @KineticTunable(units = "in/s", min = 0.01)
        public static double ARRIVE_SPEED_GENTLE_IN_S = 3.0;
        /** TUNE: a turn on the spot is done within this heading error (deg). */
        @KineticTunable(units = "deg", min = 0.01)
        public static double TURN_DONE_DEG = 4.0;
        /** TUNE: also arrived within this distance (in) after standing still ARRIVE_LOOSE_STILL_SEC (s). */
        @KineticTunable(units = "in", min = 0.01)
        public static double ARRIVE_LOOSE_IN = 4.0;
        @KineticTunable(units = "s", min = 0.01)
        public static double ARRIVE_LOOSE_STILL_SEC = 0.6;
        /**
         * TUNE: a DRIVE leg followed by another DRIVE counts as done this close to its end (in), still moving, if its heading is within
         * PASS_THROUGH_DEG: the robot flows into the next leg instead of stopping and settling (2026-12-16). 0 = always stop. A gentle
         * stop (backing with POLLEN held) always stops.
         */
        @KineticTunable(units = "in", min = 0, max = 8)
        public static double PASS_THROUGH_IN = 3.0;
        @KineticTunable(units = "deg", min = 1, max = 45)
        public static double PASS_THROUGH_DEG = 15.0;
        /**
         * TUNE: a LINEAR-heading DRIVE leg finishes its turn by this share (0-1) of the leg, then drives on square. 1 = turn over the
         * whole leg. 0.65 tried 2026-12-16: no time saved in the simulation and the checker found new wall/FLOWER hits on routes 1, 2, 4
         * and 5, so 1. The routes are only checked at 1.
         */
        @KineticTunable(min = 0.3, max = 1)
        public static double LINEAR_TURN_DONE_SHARE = 1.0;
        /** TUNE: a turn in place before a DRIVE leg smaller than this is skipped (deg). */
        @KineticTunable(units = "deg", min = 0.01)
        public static double PRE_TURN_MIN_DEG = 5.0;
        /** TUNE: a turn on the spot gives up after this (s) and the route goes on. */
        @KineticTunable(units = "s", min = 0.01)
        public static double TURN_TIMEOUT_SEC = 2.5;
        /**
         * TUNE: a move gives up after length / this speed (in/s) + AutoShoot.APPROACH_TIMEOUT_EXTRA_SEC.
         * Starts as AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S; a Kinetic change of that one does not reach this one.
         */
        @KineticTunable(units = "in/s", min = 0.01)
        public static double MOVE_TIMEOUT_SPEED_IN_S = AutoAimSettings.AutoShoot.APPROACH_TIMEOUT_SPEED_IN_S;
        /** TUNE: the FLOWER collect spot counts as reached within this distance (in); the seating then puts the robot on it. */
        @KineticTunable(units = "in", min = 0.01)
        public static double FLOWER_LINEUP_TOL_IN = 1.0;
        /**
         * TUNE: after the move to the FLOWER collect spot, at most this long (s) to seat the robot on it with slow robot power, within
         * Auto.FLOWER_SEAT_POSITION_TOLERANCE_IN, before the shovel goes out. Then it goes on anyway. 0 = no seating.
         */
        @KineticTunable(units = "s", min = 0, max = 3)
        public static double FLOWER_SEAT_MAX_SEC = 1.0;
        /** TUNE: GARDEN or floor pick-up: lined up within this distance (in) of the straight line in. Up to ARRIVE_POS_TOL_IN off it drives in on a parallel line; farther, no pick-up. */
        public static final double INTAKE_LINEUP_TOL_IN = 1.0;
        /** TUNE: one SHOOT step (drive, wait, aim, volley) gives up after this (s). 14.5 (2026-12-07, was 12.5): longer spin-up and volley. */
        @KineticTunable(units = "s", min = 0.01)
        public static double SHOOT_STEP_TIMEOUT_SEC = 14.5;
        /**
         * TUNE: PLANS only: time (s) the switch and give-up times of a tip wait keep for PARK after a late tip (PartnerTipRoutes,
         * RouteAnalysis). The runner's own spare is LATE_VOLLEY_RUN_MARGIN_SEC.
         */
        @KineticTunable(units = "s", min = 0, max = 2)
        public static double LATE_VOLLEY_PARK_MARGIN_SEC = 0.0;     // 0 (2026-12-16, was 0.3): plan the full 30 s
        /**
         * TUNE: RUN TIME only: time (s) kept for PARK by the late checks: a volley cut for time ends this much earlier, a FLOWER collect
         * or GARDEN pick-up that does not fit with it is shortened or skipped. Plans stay on the full 30 s. 0.2 (user, 2026-12-17): the
         * largest step of 0.05 s that changes no on-plan simulated run (0.25 shortens route 1's rear FLOWER collect, LEFT park).
         */
        @KineticTunable(units = "s", min = 0, max = 2)
        public static double LATE_VOLLEY_RUN_MARGIN_SEC = 0.2;
        /** TUNE: park guard: when the robot runs late, cut the steps that may be cut and drive on to PARK. false = off. */
        public static boolean PARK_GUARD_ON = true;
        /**
         * TUNE: park guard: leave for PARK this much earlier (s), a run-time spare (plans stay on the full 30 s). 0.2 (user, 2026-12-17):
         * on-plan simulated runs are never cut (0.3 fires the guard on route 1, LEFT park).
         */
        @KineticTunable(units = "s", min = 0, max = 2)
        public static double PARK_GUARD_MARGIN_SEC = 0.2;
        /** TUNE: park guard: the planned driving and step times to PARK times this (a wait until a clock time is not). 1 = the plan's model; raise it only if logs show slower legs. */
        @KineticTunable(min = 1, max = 2)
        public static double PARK_GUARD_TIME_FACTOR = 1.0;

        // ---- odometry and camera checks (a dead Pinpoint once made the robot run away) ----
        /** Fixed safety caps (not tunable): a bigger start pose tolerance would accept a wrong pose (in, deg). */
        public static final double START_POSE_TOL_IN_MAX = 6.0;
        public static final double START_POSE_TOL_DEG_MAX = 15.0;
        /** TUNE: after START the odometry must show the start pose within this (in, deg), or the robot stops. */
        @KineticTunable(units = "in", min = 0.01, max = START_POSE_TOL_IN_MAX)
        public static double START_POSE_TOL_IN = 3.0;
        @KineticTunable(units = "deg", min = 0.01, max = START_POSE_TOL_DEG_MAX)
        public static double START_POSE_TOL_DEG = 5.0;
        /** TUNE: how long the robot holds still for the odometry to show the start pose before it stops (s). */
        @KineticTunable(units = "s", min = 0.01)
        public static double START_POSE_CONFIRM_SEC = 0.5;
        /** Fixed safety cap (not tunable): more bad loops would let a dead Pinpoint drive the robot longer (10 loops is about 0.2 s). */
        public static final int ODOMETRY_FAULT_LOOPS_MAX = 10;
        /** TUNE: after this many loops in a row without a READY Pinpoint the route stops for good, zero drive power (one bad read is normal). */
        @KineticTunable(min = 1, max = ODOMETRY_FAULT_LOOPS_MAX)
        public static int ODOMETRY_FAULT_LOOPS = 5;
        /** Fixed safety cap (not tunable): a longer grace would accept a camera or Pinpoint that failed long before PLAY (s). */
        public static final double PLAY_GRACE_SEC_MAX = 2.0;
        /** TUNE: at PLAY a camera or Pinpoint that was OK this recently still counts as OK (s); one bad read must not refuse the route. */
        @KineticTunable(units = "s", min = 0, max = PLAY_GRACE_SEC_MAX)
        public static double PLAY_GRACE_SEC = 1.0;
        /**
         * FIXED (user, 2026-12-17): no AprilTag odometry reset until the robot has once been this far from its start pose (in). Near the
         * start the odometry is the hand-placed start pose: a camera reset there only adds error (M^2's hold is 0.5 in off the center line).
         */
        public static final double ODOMETRY_FIX_LEAVE_START_IN = 12.0;
    }

    /** ROUTE DIAGRAMS (logic.render; SVG top view, audience at the bottom; PC only). */
    public static final class Diagram {
        private Diagram() {
        }

        /** TUNE: SVG width and height (px). */
        public static double RENDER_CANVAS_PX = 900.0;
        /** TUNE: pixels per field inch (px/in). */
        public static double RENDER_FIELD_SCALE_PX_PER_IN = 4.6;
        /** TUNE: SVG top to the rear wall (px). */
        public static double RENDER_FIELD_TOP_PX = 64.0;
        /** TUNE: how much of the ALLIANCE AREA is drawn outside the wall (in). */
        public static double RENDER_ALLIANCE_AREA_SHOWN_IN = 20.0;
        /** TUNE: route ink per alliance. */
        public static String RENDER_INK_RED = "#c62828";
        public static String RENDER_INK_BLUE = "#1565c0";
        /** TUNE: color of the robot outline's FRONT (intake) and BACK (shooter) end. */
        public static String RENDER_FRONT_COLOR = "#2e7d32";
        public static String RENDER_BACK_COLOR = "#ef6c00";
        /** TUNE: tile, page background and text colors. */
        public static String RENDER_TILE_LIGHT = "#f3f1ea";
        public static String RENDER_TILE_DARK = "#e0ddd2";
        public static String RENDER_BACKGROUND = "#ffffff";
        public static String RENDER_TEXT_COLOR = "#222222";
        /** TUNE: base label font size (px). */
        public static double RENDER_FONT_PX = 11.0;
        /** TUNE: average glyph width (share of the font size), to keep labels apart. */
        public static double RENDER_LABEL_CHAR_WIDTH_EM = 0.58;
        /** TUNE: radius of the numbered step circles (px). */
        public static double RENDER_BADGE_RADIUS_PX = 8.5;
        /** TUNE: radius of the dot at the center of rotation (px). */
        public static double RENDER_POSE_MARK_RADIUS_PX = 3.4;
        /** TUNE: radius of the dashed ring around a floor, FLOWER and GARDEN INTAKE target (in). */
        public static double RENDER_INTAKE_RING_FLOOR_IN = 5.0;
        public static double RENDER_INTAKE_RING_FLOWER_IN = 7.5;
        public static double RENDER_INTAKE_RING_GARDEN_IN = 7.0;
        /** TUNE: route findings listed under a diagram; the rest are counted. */
        public static int RENDER_MAX_ISSUE_LINES = 5;
        /** TUNE: gap between the field labels and the legend (px). */
        public static double RENDER_LEGEND_GAP_PX = 56.0;
        /** TUNE: thickness (in) and tint (0-1) of the legal-start strips along the walls. */
        @KineticTunable(units = "in", min = 0.01, max = 17.99)
        public static double RENDER_START_BAND_THICKNESS_IN = 2.5;
        @KineticTunable(min = 0.01, max = 1)
        public static double RENDER_START_BAND_OPACITY = 0.35;
        /** TUNE: the programmer gallery (tools/render-autos.sh --debug) shows the legal-start strips. The print gallery never does. */
        public static boolean RENDER_GALLERY_SHOWS_START_BANDS = true;
    }
}
