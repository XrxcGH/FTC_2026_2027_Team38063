package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Routes made for one partner team each (menu group PARTNER TEAMS, at the end of the menu). In all three the partner tips the HIVE
 * first and we shoot into the cell that comes up; WATER BEARS and M&Ms then collect the rear FLOWER and shoot its 4 too (our tip; a
 * collect needs an empty robot, so M^2, which keeps 2, uses no FLOWER). Every route parks: the user gave the exact endings. Partner times come from the user's match videos (2026-12-05; match clock 2:30 counts down, AUTO time = 150 s - clock).
 * RED frame (BLUE is the half turn). Run {@code tools/render-autos.sh} after a change.
 */
public final class PartnerTeamRoutes {
    /** M^2 (for TEAM M): tiny settle by the rear wall, wait for their tip, shoot 2, creep to the hold, round the HIVE on our side, park at the zone's HIVE end. */
    public static final String M2 = "team_m2";
    /** WATER BEARS (for COASTSIDE CIRCUITS): up the side outside the HIVE early, wait, shoot 4, rear FLOWER, shoot its 4 (our tip), park at the zone's corner end. */
    public static final String WATER_BEARS = "team_water_bears";
    /** M&Ms (for TEAM 18233): 18233 tips, shoot 4, collect the rear FLOWER, shoot its 4 (our tip), park at the zone's HIVE end. */
    public static final String M_AND_MS = "team_m_and_ms";

    /** True for a route made for one partner team (the TEAM ROUTES set). */
    public static boolean isTeamRoute(String routeId) {
        return M2.equals(routeId) || WATER_BEARS.equals(routeId) || M_AND_MS.equals(routeId);
    }

    // ---- partner timelines (s of AUTO, from the user's match videos) ----

    /** TEAM M: the HIVE is fully flipped up by 2:22 (8 s). */
    public static final double M2_TIP_SEC = 8.0;
    /** TEAM M's first-tip volley into the audience cell ends by about 2:25 (5 s). */
    public static final double TEAM_M_FIRST_VOLLEY_END_SEC = 5.0;
    /** TEAM M drives up our side corridor (between the HIVE and the red wall) from about 8.5 s ... */
    public static final double TEAM_M_CORRIDOR_FROM_SEC = 8.5;
    /** ... to about 12.5 s. */
    public static final double TEAM_M_CORRIDOR_TO_SEC = 12.5;
    /** TEAM M's 8th POLLEN tips the rear cell at about 2:10 (20 s), when our robot is far away. */
    public static final double TEAM_M_REAR_TIP_SEC = 20.0;
    /** TEAM M is parked at the corner end of the LOADING ZONE by 2:05 (25 s). */
    public static final double TEAM_M_PARKED_BY_SEC = 25.0;
    /** TEAM M stands in front of the rear-wall FLOWER, ready to shoot, by 2:16 (14 s). */
    public static final double TEAM_M_AT_REAR_FLOWER_SEC = 14.0;
    /**
     * TEAM M's earliest 4th rear shot (s): arrive 14.0, first shot 14.5, one every 0.5 s. With our 2 it makes 6 (no tip); kept as an
     * extra-safe time to be out of the rear spill zone by.
     */
    public static final double TEAM_M_FOURTH_REAR_SHOT_SEC = 16.0;
    /** Safety margin (s) on every Team M time below. */
    public static final double M2_SAFETY_MARGIN_SEC = 0.5;
    /** TEAM M may be on its way in ({@link #TEAM_M_WAY}) from this time (s): 8.5 - 0.5. */
    public static final double TEAM_M_WAY_FROM_SEC = TEAM_M_CORRIDOR_FROM_SEC - M2_SAFETY_MARGIN_SEC;
    /** ... until this time (s): in its spot by 14.0, plus 0.5. */
    public static final double TEAM_M_WAY_TO_SEC = TEAM_M_AT_REAR_FLOWER_SEC + M2_SAFETY_MARGIN_SEC;
    /** The time (s) the M^2 robot must be 3 in clear of Team M's spot in front of the rear FLOWER by: 14.0 - 0.5. */
    public static final double M2_SPOT_CLEAR_BY_SEC = TEAM_M_AT_REAR_FLOWER_SEC - M2_SAFETY_MARGIN_SEC;
    /** The M^2 robot holds above the HIVE until this route time (s), then crosses right below Team M's spot: 14.0 + 0.5. */
    public static final double M2_HOLD_UNTIL_SEC = TEAM_M_AT_REAR_FLOWER_SEC + M2_SAFETY_MARGIN_SEC;
    /** The time (s) the M^2 robot must be out of the rear cell's spill zone by (extra safe, no tip planned then): 16.0 - 0.5. */
    public static final double M2_SAFE_BY_SEC = TEAM_M_FOURTH_REAR_SHOT_SEC - M2_SAFETY_MARGIN_SEC;
    /**
     * M^2 volley: 2 of the 4 pre-loads (2026-12-07, was 3). It shoots by the rear wall where it starts, inside Team M's spot, and creeps
     * slowly to the hold: 2 leaves room to be 3 in clear of Team M's spot by {@link #M2_SPOT_CLEAR_BY_SEC} (since the 56 in/s cruise, 3 fits
     * with only 0.5 s to spare; not tried). Our 2 + Team M's
     * first 4 = 6 do not tip the rear cell; their next 2 (about 20 s) tip it when our robot is far away.
     */
    public static final int M2_VOLLEY = 2;

    /** COASTSIDE CIRCUITS: our HIVE has tipped by 2:22 (8 s). */
    public static final double WATER_BEARS_TIP_SEC = 8.0;
    /** COASTSIDE crosses from the top of the HIVE lane into the LOADING ZONE from about 9 s ... */
    public static final double COASTSIDE_CROSSING_FROM_SEC = 9.0;
    /** ... and is parked by 2:19 (11 s). */
    public static final double COASTSIDE_PARKED_SEC = 11.0;
    /** WATER BEARS volley: all 4 pre-loads (decision 27). */
    public static final int WATER_BEARS_VOLLEY = 4;

    /**
     * The latest partner tip the text promises is this much (s) before the real limit: the camera sees the first UP frame a little
     * after the tip, so a tip right at the limit can miss the give-up time.
     */
    public static final double TIP_TEXT_MARGIN_SEC = 0.3;

    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double REAR = BioBuzzConstants.Robot.REAR_EXTENT_IN;
    private static final double SIDE = BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final double CENTER = FieldGeometry.CENTER_IN;
    /** Tile seam 3 (in): the center line in x, and the A3/A4 row seam in y. */
    private static final double SEAM_3 = TileGrid.seamIn(3);

    /** FLOWER index in {@code FieldGeometry.FLOWER_CENTERS_IN}: the rear-wall one (ours). */
    static final int REAR_WALL_FLOWER = 1;

    // ---- partner places on the field (RED frame, in) ----

    /** TEAM M's robot (assumed): 18 x 18 in, the most a robot may be (in). */
    public static final double TEAM_M_ROBOT_IN = 18.0;
    /** Our outline keeps at least this far (in) from TEAM M's robot: the same 3 in as the gap past the parked Coastside. */
    public static final double TEAM_M_CLEARANCE_IN = 3.0;
    /**
     * TEAM M's robot in front of the rear-wall FLOWER, ready to shoot (RED frame): 18 x 18 in, facing the FLOWER, centered on it, its
     * front ON the FLOWER plate's edge (5.0 in off the rear wall, the closest it can stand). x 38.3-56.3, y 118.3-136.3.
     */
    public static final Rect TEAM_M_SPOT = teamMSpot();
    /** TEAM M's way up our side: between the HIVE and the red wall, from the top of the GARDEN tiles to the zone's audience end. */
    public static final Rect TEAM_M_CORRIDOR = new Rect(0.0, CENTER - FieldGeometry.HIVE_FRAME_WIDTH_X_IN / 2.0, TileGrid.seamIn(1),
            FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN);
    /**
     * TEAM M's way into its spot: the strip between the top of its corridor and its spot (x 0-56.3, y 94.6-118.3). The M^2 robot holds and
     * crosses here; the text tells Team M when.
     */
    public static final Rect TEAM_M_APPROACH = new Rect(0.0, TEAM_M_SPOT.maxX, TEAM_M_CORRIDOR.maxY, TEAM_M_SPOT.minY);
    /**
     * Where TEAM M's robot can be while it drives in (from {@link #TEAM_M_WAY_FROM_SEC} to {@link #TEAM_M_WAY_TO_SEC}): up its corridor
     * and on up to its spot's height, no farther right than the corridor (the HIVE frame's side): it comes in from the side wall's
     * side, then slides right into its spot. x 0-45.9, y 23.6-136.3.
     */
    public static final Rect TEAM_M_WAY = new Rect(0.0, TEAM_M_CORRIDOR.maxX, TEAM_M_CORRIDOR.minY, TEAM_M_SPOT.maxY);
    /**
     * COASTSIDE's crossing from the top of the HIVE lane into the zone, about 9 to 11 s: our half, from the HIVE frame's top edge
     * (y 90.1: Coastside may turn as soon as it is clear of the frame) to y 120.
     */
    public static final Rect COASTSIDE_CROSSING = new Rect(0.0, CENTER, redField().hiveFrame().maxY, 120.0);
    /**
     * COASTSIDE parked (asked of them): an 18 in wide robot against the red wall at the zone's HIVE end, reaching no more than
     * 16.4 in into the zone (top edge y 111; was 113, 2026-12-07: our robot now parks 2 in deeper, past the zone's tape).
     */
    public static final Rect COASTSIDE_PARKED = new Rect(0.0, 18.0, 95.0, 111.0);

    /**
     * M^2 start: front ON the rear wall, facing it, right edge ON the center line (the C6/D6 seam), never over it (G304.A: touching the
     * line from our side is on our side). The left edge is then 2.1 in right of the rear FLOWER's bracket. The first move takes the
     * robot 0.5 in or more off the line (SIDE_LINE_MARGIN_IN).
     */
    static final Pose2 M2_START = Pose2.ofDegrees(SEAM_3 - SIDE, SIZE - FRONT, 90.0);
    /** M^2 shooting spot: gap (in) from the front corners to the rear wall, the same as the shot planner keeps from a wall. */
    static final double M2_SHOT_WALL_GAP_IN = AutoAimSettings.AutoShoot.WALL_CLEARANCE_IN;
    /**
     * M^2 shooting spot: the camera stops its turn anywhere this close (deg) to the aim (AutoShoot.ALIGN_HEADING_TOL_DEG, 2), so the
     * spot must be legal over that whole band, not only at the exact aim.
     */
    public static final double M2_AIM_BAND_DEG = 2.0;
    /** WATER BEARS start: front ON the red wall, facing it, right edge ON the A3/A4 seam, above the red-wall FLOWER. */
    static final Pose2 WATER_BEARS_START = Pose2.ofDegrees(FRONT, SEAM_3 - SIDE, 180.0);

    /**
     * M^2 shooting spot (in, rad), by the rear wall where it starts (user, 2026-12-07): the back points at the rear cell (about 86 deg).
     * Turning ON the start would push a front corner into the wall and the right corner over the center line, so it settles the
     * least it must: front corners {@link #M2_SHOT_WALL_GAP_IN} off the wall, the whole robot 0.5 in or more left of the center line,
     * at any heading the camera may stop at ({@link #M2_AIM_BAND_DEG}). It is inside Team M's spot, so the robot is 3 in clear of it by
     * {@link #M2_SPOT_CLEAR_BY_SEC}.
     */
    static final Pose2 M2_SHOT = m2ShotPose();
    /**
     * M^2 hold (in) above the HIVE, facing the rear wall: 1.0 in above the HIVE keep-out (4.0 in above the HIVE), 7.3 in below Team M's
     * robot in its spot (3 in needed), right edge 0.7 in left of the center line. It waits here until Team M is in its spot. y 102.4 (was
     * 106, then 103): the robot is 3 in clear of Team M's spot sooner, so a tip at the latest time still works (0.6 in less for the CAD
     * turn center, so the body stays put).
     */
    static final Pose2 M2_HOLD = Pose2.ofDegrees(61.0, 102.4, 90.0);
    /**
     * M^2: the two Bezier control points (in) of the one curve from the hold down the side corridor: nearly straight sideways above the
     * HIVE first (out of the rear cell's spill zone, x 41.4, as fast as a straight move), then a round corner down the side corridor.
     * y 103.4 (was 104): 0.6 in lower, like the hold.
     */
    static final double M2_BEND1_X = 24.0;
    static final double M2_BEND1_Y = 103.4;
    static final double M2_BEND2_X = 18.0;
    static final double M2_BEND2_Y = 103.4;
    /**
     * M^2 rotation target: the robot keeps facing the rear wall (90 deg) until this share (0-1) of the curve, so no corner swings into
     * the HIVE keep-out while it is above the HIVE; then it turns a quarter turn to face the red wall by the end.
     */
    static final double M2_SQUARE_UNTIL = 0.4;
    /**
     * WATER BEARS: the point (in) up the side corridor the robot drives to first, outside the HIVE, turning to face the rear wall; then
     * east below the rear FLOWER at {@link #WB_ACROSS_Y}. All of it is over by about 4 s, long before Coastside crosses (9 to 11 s).
     */
    static final double WB_SIDE_X = 28.0;
    static final double WB_SIDE_Y = 100.0;
    static final double WB_ACROSS_Y = 123.0;
    /**
     * WATER BEARS first shooting spot (in, facing the rear wall): right of the rear FLOWER, the front 1.5 in off the rear wall, so the
     * back edge is above Coastside's crossing (y 120) while Coastside crosses. 38.7 in from the rear cell's aim point.
     */
    static final Pose2 WB_SHOT = Pose2.ofDegrees(60.5, FieldGeometry.SIZE_IN - FRONT - 1.5, 90.0);
    /** WATER BEARS: y (in) of the bend on the leg from {@link #WB_SHOT} to the rear FLOWER: down off the wall first, below the plate. */
    static final double WB_FLOWER_BEND_Y = 118.5;
    /**
     * PATH A (under the HIVE, not used), in our column C: center x (in) up the HIVE lane, the most our half allows (right edge 0.5 in
     * from the center line), and the y (in) below the HIVE where it turns into the lane.
     */
    static final double PATH_A_LANE_X = SEAM_3 - SIDE - AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
    private static final double PATH_A_BELOW_Y = 36.0;
    /** PATH A: y (in) above the HIVE where the lane drive ends. */
    private static final double PATH_A_ABOVE_Y = 104.0;

    /** M^2 park overlap (in): as little as PARK allows with a 0.5 in margin, so Team M keeps most of the zone. */
    static final double M2_PARK_OVERLAP_IN = AutoPlanning.Checker.PARK_MIN_OVERLAP_IN + 0.5;
    /** M^2 park: facing the red wall at the zone's HIVE end, the wedge tips 3.9 in off the wall (LEAVE needs 1.5). */
    static final Pose2 M2_PARK = Pose2.ofDegrees(ParkPoses.LOW_FACING_WALL.x,
            FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN - SIDE + M2_PARK_OVERLAP_IN, 180.0);
    /**
     * M^2: how far (in) the slow slide into the zone is: the curve down the side corridor ends this far below {@link #M2_PARK}. Long
     * enough that the slow speed shows (at full speed a short slide is mostly speeding up and braking).
     */
    static final double M2_SLIDE_IN = 28.0;
    /** M^2: where the curve down the side corridor ends and the slow slide into the zone starts (facing the red wall, below the zone). */
    static final Pose2 M2_SLIDE_FROM = Pose2.ofDegrees(M2_PARK.x, M2_PARK.y - M2_SLIDE_IN, 180.0);
    /**
     * WATER BEARS park overlap (in): 2 in more than PARK needs, so the frame is past the zone's tape line, inside the zone
     * (2026-12-07: at 3.1 in it stood on the tape). Coastside parks 2 in shallower to keep the gap.
     */
    static final double WATER_BEARS_PARK_OVERLAP_IN = AutoPlanning.Checker.PARK_MIN_OVERLAP_IN + 2.1;
    /** WATER BEARS park: facing the rear wall at the zone's corner end, the left side bumper 3.8 in off the red wall (12.8 - 8.996; LEAVE needs 1.5). */
    static final Pose2 WATER_BEARS_PARK = Pose2.ofDegrees(ParkPoses.LOW_FACING_FIELD.x + 0.8,
            FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - WATER_BEARS_PARK_OVERLAP_IN + REAR, 90.0);

    // ---- TEAM 18233 (M&Ms), RED frame ----

    /** 18233 runs on timers only (no failsafes), so every time asked of them has this much (s) to spare: more than Team M's 0.5. */
    public static final double T18233_SAFETY_MARGIN_SEC = 1.0;
    /** 18233 must be parked by this time (s, asked of them, NEEDS 18233's OK). Our robot crosses 18233's way in only from {@link #MM_HOLD_UNTIL_SEC}. */
    public static final double T18233_PARKED_BY_SEC = 20.0;
    /** The M&Ms robot holds in the side corridor below the zone until this route time (s) before it slides in: parked-by + 1.0 s. */
    public static final double MM_HOLD_UNTIL_SEC = T18233_PARKED_BY_SEC + T18233_SAFETY_MARGIN_SEC;
    /** Our outline keeps at least this far (in) from 18233's parked robot: the same 3 in as from Team M and the parked Coastside. */
    public static final double T18233_CLEARANCE_IN = 3.0;
    /** 18233's robot (assumed): 18 x 18 in, the most a robot may be (in). */
    public static final double T18233_ROBOT_IN = 18.0;
    /** M&Ms start: the B6 rear-wall start of the partner FLOWER route (front on the rear wall, left edge on the A6/B6 seam), far from 18233. */
    static final Pose2 MM_START = FlowerRoutes.B6_START;
    /** M&Ms shooting spot for both volleys: the spot beside the rear FLOWER, aimed at the rear cell. */
    static final Pose2 MM_SHOT = FlowerRoutes.REAR_FLOWER_SHOT;
    /** M&Ms: robot center x (in) down the side corridor after our tip: the wall-side edge 4 in from 18233's parked robot (18 in out). */
    static final double MM_CORRIDOR_X = 31.0;
    /**
     * M&Ms park: the HIVE (audience) end of the zone, facing the rear wall as at the shot (no turn on the way), 6.5 in into the zone like
     * every park, the left side 3.0 in off the red wall (LEAVE needs 1.5).
     */
    static final Pose2 MM_PARK = Pose2.ofDegrees(ParkPoses.LOW_FACING_FIELD.x,
            FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + ParkPoses.ZONE_OVERLAP_IN - FRONT, 90.0);
    /** Gap (in) between our parked robot and 18233's (asked of them): the 3 in clearance plus 1 in for our robot's stop error. */
    public static final double T18233_PARK_GAP_IN = T18233_CLEARANCE_IN + 1.0;
    /**
     * TEAM 18233 parked (asked of them, NEEDS 18233's OK): an 18 in robot against the red wall at the zone's corner end, its
     * audience-side edge {@link #T18233_PARK_GAP_IN} above our parked robot.
     */
    public static final Rect T18233_PARKED = new Rect(0.0, T18233_ROBOT_IN, Footprint.of(MM_PARK).bounds().maxY + T18233_PARK_GAP_IN,
            Footprint.of(MM_PARK).bounds().maxY + T18233_PARK_GAP_IN + T18233_ROBOT_IN);
    /** 18233's way to its park (asked of them): along the red wall, no more than 18 in out, from the audience wall up to its park. */
    public static final Rect T18233_WAY = new Rect(0.0, T18233_ROBOT_IN, 0.0, T18233_PARKED.maxY);

    private PartnerTeamRoutes() {
    }

    private static AllianceField redField() {
        return new AllianceField(new FieldModel(), Alliance.RED);
    }

    /** {@link #TEAM_M_SPOT}: an 18 in box centered on the rear FLOWER, its top edge on the FLOWER plate's field-side edge (RED frame, in). */
    private static Rect teamMSpot() {
        double x = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER][0];
        double front = redField().flowerPlate(REAR_WALL_FLOWER).minY;
        return new Rect(x - TEAM_M_ROBOT_IN / 2.0, x + TEAM_M_ROBOT_IN / 2.0, front - TEAM_M_ROBOT_IN, front);
    }

    /**
     * {@link #M2_SHOT}: from the start, turn the back onto the rear cell's aim point, then move only as far as the turned outline needs
     * (at the aim and up to {@link #M2_AIM_BAND_DEG} either side): left until it is 0.5 in from the center line, down until the front
     * corners are {@link #M2_SHOT_WALL_GAP_IN} off the wall. Repeated, because the ball exit moves a little with the robot.
     */
    static Pose2 m2ShotPose() {
        AllianceField f = redField();
        CellSpec rear = f.cell(f.initialUpSide().opposite());
        Point2 aim = RouteShotGeometry.aimPoint(rear);
        Pose2 p = M2_START;
        for (int i = 0; i < 30; i++) {
            Point2 l = RouteShotGeometry.launchPoint(p);
            Pose2 aimed = new Pose2(p.x, p.y, Math.atan2(l.y - aim.y, l.x - aim.x));      // back toward the aim point
            double maxX = Double.NEGATIVE_INFINITY;
            double maxY = Double.NEGATIVE_INFINITY;
            for (int k = -4; k <= 4; k++) {         // the band in 0.5 deg steps
                Rect b = Footprint.of(new Pose2(p.x, p.y, aimed.heading + Math.toRadians(M2_AIM_BAND_DEG * k / 4.0))).bounds();
                maxX = Math.max(maxX, b.maxX);
                maxY = Math.max(maxY, b.maxY);
            }
            p = new Pose2(p.x + (SEAM_3 - AutoPlanning.Checker.SIDE_LINE_MARGIN_IN - maxX),
                    p.y + (SIZE - M2_SHOT_WALL_GAP_IN - maxY), aimed.heading);
        }
        return p;
    }

    /** The team routes, written for RED (BLUE is the half turn), M^2 first. */
    public static List<AutoRoute> routes() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(m2());
        routes.add(waterBears());
        routes.add(mAndMs());
        return routes;
    }

    // ---- M&Ms (TEAM 18233) ----

    /**
     * Built in passes like the PARTNER TIP routes: a draft finds the switch time (the latest tip confirm that still lets the full plan park
     * by the end of AUTO with the runner's park margin), a second draft the latest give-up of the LATE branch, then the text quotes the
     * real numbers. 18233 tips first (2026-12-14, was: we tip); we shoot second, so the camera-gated wait adapts to their timing. The
     * plan assumes their tip early enough to keep the checker's slack ({@link PartnerTipRoutes#plannedPartnerTipSec}).
     */
    private static AutoRoute mAndMs() {
        // the steps after the wait do not depend on the tip time, so any draft tip finds the same switch time
        RouteAnalysis draft = mAndMs(GameRules.AUTO_DURATION_SEC, Double.NaN, FlowerRoutes.anchorTipDoneSec(), "").analyze();
        double switchSec = PartnerTipRoutes.switchSec(draft);
        double tipSec = PartnerTipRoutes.plannedPartnerTipSec(switchSec - draft.tipSettleSec(), draft);
        RouteAnalysis late = mAndMs(GameRules.AUTO_DURATION_SEC, switchSec, tipSec, "").analyze().latePlan();
        double giveUp = Math.max(floorTenth(PartnerTipRoutes.latestGiveUp(late)), switchSec + 0.1);
        RouteAnalysis a = mAndMs(giveUp, switchSec, tipSec, "").analyze();
        RouteAnalysis l = a.latePlan();
        RouteAnalysis g = a.giveUpPlan();
        RouteAnalysis.StepInfo first = shootStep(a);
        RouteAnalysis.StepInfo tip = lastShootStep(a);
        RouteAnalysis.StepInfo collect = firstStep(a, Step.Intake.class);
        String text = String.format(Locale.ROOT, "MADE FOR MERCY MECHS, who now tips our HIVE FIRST (2026-12-14). Their robot runs on timers only "
                        + "(no camera, no failsafes); ours shoots SECOND and waits for its camera, so it adapts to their timing. MERCY MECHS' autos are like ours, "
                        + "so it assumes MERCY MECHS' tip is COMPLETE at %.1f s (its tipping POLLEN out by about %.1f s; times for MERCY MECHS are when the tip is "
                        + "complete); the latest tip that still works is %.1f s (tell MERCY MECHS %.1f s at the latest); the robot gives up waiting at %.1f s. %s "
                        + "The robot starts on the rear wall, left of the rear-wall FLOWER (the same start as the partner FLOWER route), far from MERCY MECHS' "
                        + "shooting spot at the audience end. It drives below the FLOWER to the shooting spot beside it and waits until the camera has SEEN "
                        + "the rear cell come up and stay steady (MERCY MECHS' tip). Then it fires its 4 pre-loads into it (%.1f s to %.1f s; the cell holds no "
                        + "NECTAR, so 4 do not tip it), collects the rear-wall FLOWER with the shovel, now empty (%.1f s to %.1f s), drives "
                        + "back to the shooting spot and fires the 4 FLOWER POLLEN into the same cell (%.1f s to %.1f s): 8 tip it, OUR tip, the "
                        + "alliance's second. Then it drives off the rear wall, across above the HIVE (out of the spill zone of the cell that just tipped, "
                        + "G409) and down the side corridor, never closer than %.1f in to MERCY MECHS' parked robot, and slides into the zone's HIVE end. "
                        + "The route ends at %.1f s, holding nothing. POINTS (ours): LEAVE 3 + PARK 5 + our tip 20 if all 8 land = %d. %s A tip seen after "
                        + "%.1f s takes the LATE branch: the first volley and the collect, then on to the park holding the FLOWER's 4 (%d points), ending "
                        + "%.1f s after the tip is seen. If the tip is not "
                        + "seen by %.1f s the robot skips both volleys and the FLOWER (it still holds 4, G407) and parks; it ends at %.1f s. "
                        + "TELL MERCY MECHS (NEEDS MERCY MECHS' OK, all new): tip our HIVE, complete by %.1f s (%.1f s at the latest), shooting from the audience end; keep out "
                        + "of the rear part of our half (above the HIVE) more than %.0f in out from our alliance wall: our robot is there from the start until it parks. Park at the zone's CORNER end "
                        + "(the rear end), against our alliance wall: your robot no more than %.0f in out from the wall, its audience-side edge %.1f in or "
                        + "more above the zone's HIVE-end line. Come in along our alliance wall (no more than %.0f in out) and be PARKED by %.1f s: our robot "
                        + "comes down the side corridor beside your park from about %.1f s and slides into the zone's HIVE end below your park, across your "
                        + "way in, never before %.1f s. The GARDEN and the side-wall FLOWER are yours. WHAT TO WATCH: the wait ends when MERCY MECHS' tip is seen "
                        + "(not by a timer), all 8 into the rear cell, the FLOWER collected empty, the gap to MERCY MECHS' parked robot.",
                a.partnerTipSec(), a.partnerTipSec() - BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC, a.latestPartnerTipSec(), quotedLatestTip(a), giveUp,
                PartnerTipRoutes.anchorPartnerText(a.latestPartnerTipSec(), "makes the robot give up and park holding 4 (8 points)"),
                first.startSec, first.endSec(), collect.startSec,
                collect.endSec(), tip.startSec, tip.endSec(), floorTenth(t18233Gap(a)), a.totalSeconds(), a.points(), FlowerRoutes.headRefText(a),
                switchSec, l.points(), l.totalSeconds() - firstStep(l, Step.WaitForTip.class).endSec(), giveUp, g.totalSeconds(), a.partnerTipSec(), quotedLatestTip(a), T18233_WAY.maxX, T18233_PARKED.maxX,
                T18233_PARKED.minY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN, T18233_ROBOT_IN, T18233_PARKED_BY_SEC,
                floorTenth(a.step(firstStep(a, Step.Wait.class).index - 1).startSec), MM_HOLD_UNTIL_SEC);
        return mAndMs(giveUp, switchSec, tipSec, text);
    }

    private static AutoRoute mAndMs(double giveUpSec, double switchSec, double tipSec, String description) {
        double[] rear = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 s = MM_START;
        Pose2 shot = MM_SHOT;
        Pose2 lineUp = FlowerRoutes.REAR_FLOWER_LINE_UP;
        double bendY = FlowerRoutes.REAR_SHOT_BEND_Y;
        // the title quotes the latest tip that still gets the full plan (the drafts have no switch yet)
        double byTip = (Double.isNaN(switchSec) ? giveUpSec : switchSec) - AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
        AutoRoute.Builder b = AutoRoute.builder(M_AND_MS)
                .partnerTipsFirst(tipSec)
                .title("M&Ms: MERCY MECHS tip complete by " + PartnerTipRoutes.seconds(byTip)
                        + ", shoot 4, collect the FLOWER behind the cell, "
                        + "shoot its 4 (our tip), park at the HIVE end of the zone")
                .description(description)
                .startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees())
                    .note("Front edge ON the rear wall, facing it, the robot's left edge on the A6/B6 seam, left of the rear-wall FLOWER, far from MERCY MECHS "
                            + "at the audience end.")
                .driveConstant(s.x, lineUp.y, s.headingDegrees()).label("off the wall")
                    .note("Straight away from the wall, keeping the heading, so the front leaves the FLOWER's side before the robot goes east.")
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, bendY).label("below the FLOWER")
                    .note("East below the FLOWER plate to the shooting spot beside the FLOWER. The ball leaves "
                            + PartnerTipRoutes.standoffText(shot.x, shot.y, shot.headingDegrees()) + " in from the rear cell's aim point, inside the "
                            + "range band, so both volleys shoot from here.")
                .waitForTip(giveUpSec).giveUpByAutoEnd()
                    .note("Waits for the CAMERA to see the rear cell up and steady (MERCY MECHS' tip), never for a time. " + PartnerTipRoutes.seconds(giveUpSec)
                            + " on the route clock is the give-up time, the latest the rest of the route allows (rounded down to a tenth): a later "
                            + "tip gets no volley from us, the robot skips both volleys and the FLOWER (it still holds 4, G407) and parks."
                            + (Double.isNaN(switchSec) ? "" : " A tip seen after " + PartnerTipRoutes.seconds(switchSec)
                            + " takes the LATE branch: the first volley and the collect, then on to the park (the second volley would not finish in time)."));
        if (!Double.isNaN(switchSec)) {
            b.lateAfter(switchSec);
        }
        return b.shootUp(shot.x, shot.y, shot.headingDegrees(), GameRules.PRELOAD_POLLEN)
                    .note("The 4 pre-loads into the empty cell that came up: they do not tip it (it needs 8).")
                .driveConstant(lineUp.x, lineUp.y, 90.0).via(shot.x, bendY).label("to the FLOWER")
                    .note("Down and left from the shooting spot to the collect spot centered in front of the rear-wall FLOWER; the leg bends low, "
                            + "so the front stays below the plate until the robot is in front of the FLOWER.")
                .intakeFlower(rear[0], rear[1], GameRules.FLOWER_POLLEN)
                    .note("The rear-wall FLOWER, now empty: the robot " + FlowerRoutes.collectText() + ".")
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, bendY).label("back to the shot").fullPlanOnly()
                    .note("FULL PLAN ONLY. Back to the shooting spot beside the FLOWER, bending low below the plate, holding the 4 FLOWER POLLEN.")
                .shootUp(shot.x, shot.y, shot.headingDegrees(), GameRules.FLOWER_POLLEN).fullPlanOnly()
                    .note("FULL PLAN ONLY. The 4 FLOWER POLLEN into the same cell: with the first 4 it holds 8 and tips (+20, OUR tip, the alliance's second). "
                            + "Skipped, like the first volley, if MERCY MECHS' tip was never seen.")
                .driveConstant(MM_CORRIDOR_X, PartnerTipRoutes.EXIT_Y, shot.headingDegrees()).via(shot.x, PartnerTipRoutes.EXIT_Y)
                    .label("above the HIVE")
                    .note("One curve, still facing the rear wall: first away from the rear wall, then west below the FLOWER plate and above the "
                            + "spill zone of the cell that just tipped (G409), to the side corridor.")
                .driveConstant(MM_CORRIDOR_X, MM_PARK.y, MM_PARK.headingDegrees()).label("down the side corridor")
                    .note("Straight down the side corridor, still facing the rear wall (no turn, so no corner swings toward MERCY MECHS), past MERCY MECHS' "
                            + "parked robot, to just below the zone's HIVE-end line, still clear of MERCY MECHS' way in along the red wall.")
                .waitUntil(MM_HOLD_UNTIL_SEC)
                    .note("Holds until " + PartnerTipRoutes.seconds(MM_HOLD_UNTIL_SEC) + " on the route clock (a clock time: on plan the robot "
                            + "is later and does not stop; after a give-up it waits): MERCY MECHS must be parked by " + PartnerTipRoutes.seconds(T18233_PARKED_BY_SEC)
                            + ", plus " + PartnerTipRoutes.seconds(T18233_SAFETY_MARGIN_SEC) + " to spare. The slide into the zone crosses its way in.")
                .driveConstant(MM_PARK.x, MM_PARK.y, MM_PARK.headingDegrees()).label("into the zone")
                    .note("Sideways toward the red wall into the zone's HIVE end, below MERCY MECHS' parked robot.")
                .park(MM_PARK.x, MM_PARK.y, MM_PARK.headingDegrees())
                    .note(String.format(Locale.ROOT, "Parks at the HIVE (audience) end of the LOADING ZONE, facing the rear wall, %.1f in into it (PARK "
                                    + "needs %.0f), %.1f in off the red wall so the LEAVE is kept (QA21), %.1f in below MERCY MECHS' parked robot at the corner end.",
                            parkOverlap(MM_PARK), AutoPlanning.Checker.PARK_MIN_OVERLAP_IN, Footprint.of(MM_PARK).bounds().minX,
                            T18233_PARKED.minY - Footprint.of(MM_PARK).bounds().maxY))
                .build();
    }

    /** The closest our outline comes to 18233's parked robot (in) on this plan, every 0.05 s to the end of the route (a parked box). */
    public static double t18233Gap(RouteAnalysis a) {
        Rect box = inFrame(a, T18233_PARKED);
        double best = Double.POSITIVE_INFINITY;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (double t = info.startSec; t <= info.endSec() + 1e-9; t += 0.05) {
                for (Pose2 p : a.posesDuring(info, t, t)) {
                    best = Math.min(best, Footprint.of(p).signedGap(box));
                }
            }
        }
        return Math.min(best, Footprint.of(a.endPose()).signedGap(box));
    }

    /** The route's last volley. */
    private static RouteAnalysis.StepInfo lastShootStep(RouteAnalysis a) {
        RouteAnalysis.StepInfo last = null;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.Shoot) {
                last = info;
            }
        }
        return last;
    }

    // ---- M^2 (TEAM M) ----

    /**
     * Built in passes: a draft finds the give-up time (the latest tip confirm that still has the robot 3 in clear of Team M's spot by
     * {@link #M2_SPOT_CLEAR_BY_SEC}, and inside the time budget), then the text quotes the real numbers.
     */
    private static AutoRoute m2() {
        RouteAnalysis draft = m2(GameRules.AUTO_DURATION_SEC, "", M2_VOLLEY, Double.NaN).analyze();
        double giveUp = m2GiveUp(draft);
        RouteAnalysis plain = m2(giveUp, "", M2_VOLLEY, Double.NaN).analyze();
        double endBy = m2VolleyEndBy(plain);
        RouteAnalysis a = m2(giveUp, "", M2_VOLLEY, endBy).analyze();
        RouteAnalysis g = a.giveUpPlan();
        RouteAnalysis.StepInfo shot = shootStep(a);
        double rearOut = m2OutBy(a);
        RouteAnalysis more = m2WithVolley(M2_VOLLEY + 1).analyze();
        double[] approach = m2ApproachQuoted(a);
        TeamMGap onPlan = teamMGap(a);
        String text = String.format(Locale.ROOT, "MADE FOR TEAM M, who tips our HIVE first (match video: fully flipped up by 2:22 on the match clock, "
                        + "8 s into AUTO). It needs Team M's tip COMPLETE by %.1f s; the latest tip that still works is %.1f s (tell Team M %.1f s at the latest: "
                        + "a little sooner, for the camera's frame timing); the robot gives up waiting at %.1f s, the latest that still has it %.0f in "
                        + "clear of Team M's spot in front of the rear FLOWER by %.1f s. "
                        + "The robot starts on the end-wall FLOWER's inside (rear wall for RED, audience wall for BLUE): front on that wall, between the FLOWER "
                        + "and the center line, its right edge on the center line (C6/D6 seam), never over it (G304.A). From its first move on it stays "
                        + "fully on our half (columns A-C for RED), %.1f in or more from the line: in "
                        + "AUTO the other half belongs to the other alliance (MAJOR FOUL). It shoots by the rear wall where it starts: one tiny settle move "
                        + "(%.1f in) takes it just off the wall and off the line, the least that lets its back turn onto the cell behind the HIVE "
                        + "(%s in from the aim point): even if the camera stops its turn %.0f deg off the aim, no corner comes closer than %.2f in to "
                        + "the wall or %.1f in to the line. The flywheel spins up while it waits for the camera to SEE "
                        + "that cell come up and stay steady. "
                        + "Then it fires %d of its 4 pre-loads into it (%.1f s to %.1f s); it stops at %.1f s at the latest, even with POLLEN left (a slow "
                        + "flywheel), so it is %.0f in clear of Team M's spot by %.1f s. WHY %d: the shooting spot is inside the spot Team M takes at 14 s; %s "
                        + "Our POLLEN and Team M's 4 go into the same empty cell, and 8 tip it: with %d, Team M's 4 make %d (no tip) and their next %d "
                        + "tip it (about 20 s) when our robot is far away. The other %d pre-loads stay in the robot for TELEOP. "
                        + "It creeps slowly (%s of full speed) down to a hold above the HIVE (between the HIVE and Team M's spot), stops gently and waits "
                        + "there until %.1f s on the route clock: "
                        + "Team M is in its spot by %.1f s, plus %.1f s to spare. It passes Team M (an 18 in robot facing the rear FLOWER, its front at the "
                        + "FLOWER plate) with %.1f in or more to spare on plan, never less than %.0f in (also with the latest tip), also while Team M "
                        + "drives in. It does NOT drive under "
                        + "the HIVE: on our half the lane between the HIVE's legs is only %.1f in wide where the legs lean in (leg to center line), "
                        + "too narrow for our %.1f in robot plus %.1f in from the leg and %.1f in from the line. Then, in one curve with no stop, it crosses above the HIVE, right below Team M's spot, "
                        + "still square to the rear wall, and rounds the corner down the side corridor to just below the LOADING ZONE. It does not use the "
                        + "side-wall FLOWER: it still holds 2 POLLEN, and a FLOWER collect needs an empty robot. "
                        + "Last it slides slowly (%s of full speed) sideways along the side wall into the LOADING ZONE and parks only %.1f in into the zone's HIVE end (the end nearer the "
                        + "HIVE), so %.1f in of the zone stay free for Team M, who slides in at the corner end. The route ends at %.1f s. POINTS: LEAVE 3 + "
                        + "PARK 5 = %d (the partner's tip is 20 more for the alliance, not counted; the second tip with Team M's next volley, about 20 s, too). "
                        + "If the tip is not seen by %.1f s the robot skips the volley (it still holds 4), drives to the hold and goes on the same way at "
                        + "%.1f s; it ends at %.1f s. A late tip is no danger to it: it never enters the spill zone of the cell Team M tips. "
                        + "TELL TEAM M: tip, COMPLETE by %.1f s (%.1f s at the latest). Your first rear volley of 4 is fine (with our %d it makes %d), but put no 8th "
                        + "POLLEN into that cell before about %.1f s: our robot is in its spill zone until then (on plan). Our robot is between the top of "
                        + "your corridor and your spot (x up to %.0f in, y %.0f to %.0f in, RED frame) from about %.1f s (from %.1f s if it gave up waiting "
                        + "for the tip) until %.1f s: it holds between the HIVE and your spot until %.1f s, then crosses right below your spot toward "
                        + "our alliance wall and goes down the side corridor (between the HIVE and our alliance wall). Our robot starts and shoots "
                        + "from the right edge of your spot (the edge nearer the center line) and is %.0f in clear of it by %.1f s: do not come into your spot "
                        + "before %.1f s. Be fully in your spot by %.1f s, and come into it from our alliance wall's side, not straight up past the "
                        + "HIVE's corner. "
                        + "WHAT TO WATCH: set the robot's right edge ON the center line, never over it (G304.A); its left edge is then %.1f in from the "
                        + "FLOWER bracket, and the first move takes it %.1f in or more off the line; the hold and the crossing next to Team M's way "
                        + "into its spot.",
                a.partnerTipSec(), a.latestPartnerTipSec(), quotedLatestTip(a), giveUp, TEAM_M_CLEARANCE_IN, M2_SPOT_CLEAR_BY_SEC,
                AutoPlanning.Checker.SIDE_LINE_MARGIN_IN,
                M2_START.distanceTo(M2_SHOT), PartnerTipRoutes.standoffText(M2_SHOT.x, M2_SHOT.y, M2_SHOT.headingDegrees()),
                M2_AIM_BAND_DEG, M2_SHOT_WALL_GAP_IN, AutoPlanning.Checker.SIDE_LINE_MARGIN_IN,
                M2_VOLLEY, shot.startSec, shot.endSec(), endBy, TEAM_M_CLEARANCE_IN, M2_SPOT_CLEAR_BY_SEC, M2_VOLLEY, m2MoreText(more),
                M2_VOLLEY, M2_VOLLEY + 4, GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD - M2_VOLLEY - 4,
                GameRules.PRELOAD_POLLEN - M2_VOLLEY, percent(BioBuzzConstants.Auto.M2_CREEP_SPEED_FRACTION),
                M2_HOLD_UNTIL_SEC, TEAM_M_AT_REAR_FLOWER_SEC, M2_SAFETY_MARGIN_SEC, floorTenth(onPlan.gapIn), TEAM_M_CLEARANCE_IN,
                ownLaneWidth(a), robotWidth(),
                AutoPlanning.Checker.HIVE_LANE_MARGIN_IN,
                AutoPlanning.Checker.SIDE_LINE_MARGIN_IN, percent(BioBuzzConstants.Auto.M2_SLIDE_SPEED_FRACTION), parkOverlap(M2_PARK),
                zoneFreeAbove(M2_PARK), a.totalSeconds(), a.points(),
                giveUp, M2_HOLD_UNTIL_SEC, g.totalSeconds(),
                a.partnerTipSec(), quotedLatestTip(a), M2_VOLLEY, M2_VOLLEY + 4, ceilTenth(rearOut),
                TEAM_M_APPROACH.maxX, TEAM_M_APPROACH.minY, TEAM_M_APPROACH.maxY, approach[0], approach[1],
                approach[2], M2_HOLD_UNTIL_SEC, TEAM_M_CLEARANCE_IN, ceilTenth(m2SpotClearSec(a)), M2_SPOT_CLEAR_BY_SEC, TEAM_M_AT_REAR_FLOWER_SEC,
                m2StartRoom(), AutoPlanning.Checker.SIDE_LINE_MARGIN_IN);
        return m2(giveUp, text, M2_VOLLEY, endBy);
    }

    /** M^2: what one more shot would do (the text after "WHY 2: ..."), from the plan with that volley. */
    static String m2MoreText(RouteAnalysis more) {
        double clear = m2SpotClearSec(more);
        if (clear > M2_SPOT_CLEAR_BY_SEC) {
            return String.format(Locale.ROOT, "with %d the volley would end at %.1f s and the robot would be %.0f in clear of Team M's spot only at "
                    + "%.1f s, after the %.1f s it must be.", M2_VOLLEY + 1, shootStep(more).endSec(), TEAM_M_CLEARANCE_IN, clear, M2_SPOT_CLEAR_BY_SEC);
        }
        // 2026-12-16: the faster feeder (0.75 s a shot) lets 3 fit, with little room; 2 is kept until 3 is tried
        return String.format(Locale.ROOT, "with %d the volley would end at %.1f s and the robot would be %.0f in clear of Team M's spot at "
                + "%.1f s, only %.1f s before the %.1f s it must be; 2 keeps more room (3 is not tried yet).", M2_VOLLEY + 1,
                shootStep(more).endSec(), TEAM_M_CLEARANCE_IN, clear, floorTenth(M2_SPOT_CLEAR_BY_SEC - clear), M2_SPOT_CLEAR_BY_SEC);
    }

    /**
     * M^2: the latest end (s, rounded down to a tenth) of the volley that still has the robot 3 in clear of Team M's spot by
     * {@link #M2_SPOT_CLEAR_BY_SEC}. The runner stops the volley then, even with POLLEN left (a slow flywheel).
     */
    static double m2VolleyEndBy(RouteAnalysis plan) {
        return floorTenth(shootStep(plan).endSec() + (M2_SPOT_CLEAR_BY_SEC - m2SpotClearSec(plan)));
    }

    /**
     * The M^2 give-up time (s, a tenth): the latest tip confirm that still has the robot 3 in clear of Team M's spot by
     * {@link #M2_SPOT_CLEAR_BY_SEC} (everything up to the hold moves later with it), and never later than the time budget allows.
     * Never before the assumed tip is confirmed plus {@link #TIP_TEXT_MARGIN_SEC} (the camera's frame timing): slow timing values
     * (Kinetic) would otherwise plan the volley at the cell that is up before Team M's tip, or give up just before an on-time tip is
     * seen. The volley's end-by time then keeps the robot out of the spot in time (it may fire fewer).
     */
    /** Spare time (s) in M^2's give-up: the simulated volley and creep ran up to about 0.2 s slower than the plan (2026-12-16). */
    static final double M2_VOLLEY_CUSHION_SEC = 0.3;

    static double m2GiveUp(RouteAnalysis draft) {
        double confirmed = waitStep(draft).endSec();
        // minus M2_VOLLEY_CUSHION_SEC: the real volley and creep can run a little slower than the field-timed plan
        double safe = confirmed + (M2_SPOT_CLEAR_BY_SEC - m2SpotClearSec(draft)) - M2_VOLLEY_CUSHION_SEC;
        double giveUp = floorTenth(Math.min(safe, PartnerTipRoutes.latestGiveUp(draft)));
        return Math.max(giveUp, ceilTenth(draft.partnerTipConfirmedSec() + TIP_TEXT_MARGIN_SEC));
    }

    /**
     * First and last route time (s) the M^2 robot is in Team M's way into its spot ({@link #TEAM_M_APPROACH}) after the volley and before
     * the slide into the zone: the drive to the hold, the hold, the crossing and the start of the way down.
     */
    static double[] m2ApproachWindow(RouteAnalysis a) {
        return timesIn(a, inFrame(a, TEAM_M_APPROACH), shootStep(a).endSec() + 1e-6, lastDriveStart(a));
    }

    /** Route time (s) when the last DRIVE starts (M^2: the slow slide into the zone). */
    static double lastDriveStart(RouteAnalysis a) {
        double start = Double.NaN;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.Drive) {
                start = info.startSec;
            }
        }
        return start;
    }

    /**
     * The approach window Team M is told (s, a tenth): {from (on plan, rounded down), from after a give-up (rounded down), until (the
     * later of the two ends, rounded up)}.
     */
    static double[] m2ApproachQuoted(RouteAnalysis a) {
        double[] plan = m2ApproachWindow(a);
        double[] giveUp = m2ApproachWindow(a.giveUpPlan());
        return new double[] {floorTenth(plan[0]), floorTenth(giveUp[0]), ceilTenth(Math.max(plan[1], giveUp[1]))};
    }

    /** Route time (s) when the robot is last closer than {@link #TEAM_M_CLEARANCE_IN} (3 in) to Team M's spot in front of the rear FLOWER. */
    static double m2SpotClearSec(RouteAnalysis a) {
        return leaveTime(a, inFrame(a, TEAM_M_SPOT.inflate(TEAM_M_CLEARANCE_IN)));
    }

    /**
     * Route time (s) when the robot is out of the rectangle for good: after the last 0.05 s sample inside it, checked again every
     * 0.001 s, so a robot that leaves just after a sample is not counted as out too soon. NaN if it is never inside.
     */
    static double leaveTime(RouteAnalysis a, Rect zone) {
        double last = timesIn(a, zone)[1];
        if (Double.isNaN(last)) {
            return last;
        }
        double inside = last;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (double t = Math.max(info.startSec, last); t <= Math.min(info.endSec(), last + 0.05) + 1e-9; t += 0.001) {
                for (Pose2 p : a.posesDuring(info, t, t)) {
                    if (Footprint.of(p).overlaps(zone)) {
                        inside = Math.max(inside, t);
                    }
                }
            }
        }
        return Math.min(inside + 0.001, last + 0.05);
    }

    /** The closest our outline comes to TEAM M's robot (in), with when and where. */
    public static final class TeamMGap {
        /** Gap (in) between our outline and Team M's box; below 0 = overlap. */
        public final double gapIn;
        /** Route time (s) and our pose then. */
        public final double sec;
        public final Pose2 pose;
        /** "spot" (Team M in front of the rear FLOWER) or "way in" (Team M driving up to it). */
        public final String where;

        public TeamMGap(double gapIn, double sec, Pose2 pose, String where) {
            this.gapIn = gapIn;
            this.sec = sec;
            this.pose = pose;
            this.where = where;
        }

        /** The smaller of two gaps. */
        public TeamMGap min(TeamMGap o) {
            return o != null && o.gapIn < gapIn ? o : this;
        }

        @Override
        public String toString() {
            return String.format(Locale.ROOT, "%.2f in from Team M's %s at %.2f s, our robot at %s", gapIn, where, sec, pose);
        }
    }

    /**
     * Gap (in) between our outline at {@code p} and Team M at route time {@code t} (s): its spot from {@link #M2_SPOT_CLEAR_BY_SEC} to
     * the end of AUTO, its way in from {@link #TEAM_M_WAY_FROM_SEC} to {@link #TEAM_M_WAY_TO_SEC}. Null when Team M is in neither.
     * {@code blue}: the BLUE frame (the half turn).
     */
    public static TeamMGap teamMGapAt(double t, Pose2 p, boolean blue) {
        Footprint fp = Footprint.of(p);
        TeamMGap best = null;
        if (t >= M2_SPOT_CLEAR_BY_SEC - 1e-9) {
            Rect spot = blue ? TEAM_M_SPOT.rotated180(CENTER, CENTER) : TEAM_M_SPOT;
            best = new TeamMGap(fp.signedGap(spot), t, p, "spot");
        }
        if (t >= TEAM_M_WAY_FROM_SEC - 1e-9 && t <= TEAM_M_WAY_TO_SEC + 1e-9) {
            Rect way = blue ? TEAM_M_WAY.rotated180(CENTER, CENTER) : TEAM_M_WAY;
            TeamMGap g = new TeamMGap(fp.signedGap(way), t, p, "way in");
            best = best == null ? g : best.min(g);
        }
        return best;
    }

    /** The closest our robot comes to TEAM M on this plan (every 0.05 s, to the end of AUTO). */
    public static TeamMGap teamMGap(RouteAnalysis a) {
        boolean blue = a.field().alliance() == Alliance.BLUE;
        TeamMGap best = null;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (double t = info.startSec; t <= info.endSec() + 1e-9; t += 0.05) {
                for (Pose2 p : a.posesDuring(info, t, t)) {
                    TeamMGap g = teamMGapAt(t, p, blue);
                    best = best == null ? g : best.min(g);
                }
            }
        }
        for (double t = a.totalSeconds(); t <= GameRules.AUTO_DURATION_SEC + 1e-9; t += 0.05) {
            TeamMGap g = teamMGapAt(t, a.endPose(), blue);       // parked until the end of AUTO
            best = best == null ? g : best.min(g);
        }
        return best;
    }

    /** The smallest Team M gap of the M^2 plans: on plan, after a give-up, with the latest tip the text promises and the real latest. */
    public static TeamMGap teamMGapOfAllPlans(AutoRoute r) {
        RouteAnalysis a = r.analyze();
        TeamMGap g = teamMGap(a).min(teamMGap(a.giveUpPlan()));
        g = g.min(teamMGap(RouteAnalysis.ofWithPartnerTipAt(r, quotedLatestTip(a))));
        return g.min(teamMGap(RouteAnalysis.ofWithPartnerTipAt(r, a.latestPartnerTipSec())));
    }

    /** Route time (s) when the robot is last in the spill zone of the rear cell (the cell Team M's 4th shot tips). */
    static double m2OutBy(RouteAnalysis a) {
        Rect rearSpill = a.field().spillZone(a.field().alliance(), a.field().initialUpSide().opposite());
        return timesIn(a, rearSpill)[1];
    }

    /** M^2 as a draft with another volley size and no give-up limit (for the volley-size comparison). */
    static AutoRoute m2WithVolley(int volley) {
        return m2(GameRules.AUTO_DURATION_SEC, "", volley, Double.NaN);
    }

    /** {@code endBy}: route time (s) the volley must end by; NaN = none. */
    private static AutoRoute m2(double giveUpSec, String description, int volley, double endBy) {
        Pose2 s = M2_START;
        Pose2 shot = M2_SHOT;
        Pose2 hold = M2_HOLD;
        Pose2 down = M2_SLIDE_FROM;
        AutoRoute.Builder b = AutoRoute.builder(M2)
                .partnerTipsFirst(M2_TIP_SEC)
                .title("M^2: Team M tip complete by " + PartnerTipRoutes.seconds(M2_TIP_SEC) + ", shoot " + volley + " by the end wall, "
                        + "round the HIVE on our half, park at the HIVE end of the LOADING ZONE")
                .description(description)
                .startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees())
                    .note("Front edge ON the rear wall (the end wall: rear for RED, audience for BLUE), facing it, right edge on the center "
                            + "line (C6/D6 seam), never over it. The left edge is then " + PartnerTipRoutes.oneDecimal(m2StartRoom())
                            + " in right of the rear-wall FLOWER's bracket. The other half is the other alliance's in AUTO.")
                .driveLinear(shot.x, shot.y, shot.headingDegrees()).label("to the shot")
                    .note("A tiny settle move (" + PartnerTipRoutes.oneDecimal(s.distanceTo(shot)) + " in), turning "
                            + PartnerTipRoutes.oneDecimal(s.headingDegrees() - shot.headingDegrees()) + " deg clockwise so the back points at the "
                            + "rear cell: just enough that the robot keeps its front corners " + twoDecimals(M2_SHOT_WALL_GAP_IN)
                            + " in or more off the wall and stays " + PartnerTipRoutes.oneDecimal(AutoPlanning.Checker.SIDE_LINE_MARGIN_IN)
                            + " in or more on our half, even if the camera stops its turn " + PartnerTipRoutes.oneDecimal(M2_AIM_BAND_DEG)
                            + " deg off the aim. It shoots here, by the rear wall where it starts.")
                .waitForTip(giveUpSec).note(m2WaitNote(giveUpSec))
                .shootUp(shot.x, shot.y, shot.headingDegrees(), volley)
                    .note(volley + " POLLEN into the empty cell that came up, at once. The ball leaves "
                            + PartnerTipRoutes.standoffText(shot.x, shot.y, shot.headingDegrees()) + " in from the aim point. With Team M's 4 they "
                            + "make " + (volley + 4) + " (8 tip it)." + (Double.isNaN(endBy) ? "" : " It stops at " + PartnerTipRoutes.seconds(endBy)
                            + " at the latest, even with POLLEN left (a slow flywheel), so the robot is " + PartnerTipRoutes.oneDecimal(TEAM_M_CLEARANCE_IN)
                            + " in clear of Team M's spot by " + PartnerTipRoutes.seconds(M2_SPOT_CLEAR_BY_SEC) + "."));
        if (!Double.isNaN(endBy)) {
            b.endBy(endBy);
        }
        return b.driveLinear(hold.x, hold.y, hold.headingDegrees()).speed(BioBuzzConstants.Auto.M2_CREEP_SPEED_FRACTION).gentleStop()
                    .label("above the HIVE")
                    .note("Creeps slowly (" + percent(BioBuzzConstants.Auto.M2_CREEP_SPEED_FRACTION) + " of full speed) straight down toward "
                            + "the HIVE, square to the rear wall again, and stops gently (it keeps " + (GameRules.PRELOAD_POLLEN - volley)
                            + " POLLEN for TELEOP) at a hold between the HIVE and Team M's spot (1 in above the HIVE keep-out, 7 in below Team "
                            + "M's robot in its spot). It is still " + PartnerTipRoutes.oneDecimal(TEAM_M_CLEARANCE_IN) + " in clear of Team M's "
                            + "spot by " + PartnerTipRoutes.seconds(M2_SPOT_CLEAR_BY_SEC) + ", also after the latest tip.")
                .waitUntil(M2_HOLD_UNTIL_SEC)
                    .note("Holds until " + PartnerTipRoutes.seconds(M2_HOLD_UNTIL_SEC) + " on the route clock (a clock time: an early robot "
                            + "still waits): Team M stands in its spot in front of the rear FLOWER by " + PartnerTipRoutes.seconds(TEAM_M_AT_REAR_FLOWER_SEC)
                            + ", plus " + PartnerTipRoutes.seconds(M2_SAFETY_MARGIN_SEC) + " to spare. Until then Team M drives up our side "
                            + "corridor and into its spot.")
                .driveLinear(down.x, down.y, down.headingDegrees()).via(M2_BEND1_X, M2_BEND1_Y).via(M2_BEND2_X, M2_BEND2_Y)
                    .rotationTarget(M2_SQUARE_UNTIL, hold.headingDegrees()).label("across and down the side")
                    .note("One curve, no stop at the corner: sideways toward the side wall above the HIVE, still facing the rear wall, right "
                            + "below Team M's robot in its spot (Team M must be fully in it by then), then a round corner down the side corridor "
                            + "(between the HIVE and the side wall) to a spot just below the LOADING ZONE. It only starts its quarter turn once "
                            + "it is past the HIVE (rotation target), so it ends facing the red wall without a corner swinging into the HIVE. "
                            + "No FLOWER: the robot still holds " + (GameRules.PRELOAD_POLLEN - volley) + " POLLEN, and a collect needs an empty robot.")
                .driveConstant(M2_PARK.x, M2_PARK.y, M2_PARK.headingDegrees()).speed(BioBuzzConstants.Auto.M2_SLIDE_SPEED_FRACTION)
                    .label("slide into the zone")
                    .note("Slides slowly (" + percent(BioBuzzConstants.Auto.M2_SLIDE_SPEED_FRACTION) + " of full speed) " + PartnerTipRoutes.oneDecimal(M2_SLIDE_IN)
                            + " in sideways up along the red wall, still facing it, into the HIVE end of the LOADING "
                            + "ZONE (the end nearer the HIVE). Team M slides in at the other end.")
                .park(M2_PARK.x, M2_PARK.y, M2_PARK.headingDegrees())
                    .note(PartnerTipRoutes.parkNote(M2_PARK))
                .build();
    }

    private static String m2WaitNote(double giveUp) {
        return "Waits for the CAMERA to see the rear cell up and steady (0.5 s), never for a time; the flywheel spins up meanwhile. "
                + PartnerTipRoutes.seconds(giveUp) + " on the route clock is the give-up time: the latest tip confirm that still has the robot "
                + PartnerTipRoutes.oneDecimal(TEAM_M_CLEARANCE_IN) + " in clear of Team M's spot by " + PartnerTipRoutes.seconds(M2_SPOT_CLEAR_BY_SEC)
                + " (rounded down to a tenth). A later tip gets no volley "
                + "from us: the robot skips it and goes on to the hold and PARK.";
    }

    /** Width (in) of the HIVE lane on our half where the legs lean in most: from the leg to the center line. */
    static double ownLaneWidth(RouteAnalysis a) {
        double[] lane = a.field().model().hiveSolid().narrowestLane();
        return CENTER - lane[0];
    }

    /** Lane width (in) the robot needs on our half: lane margin at the leg + robot width + margin at the center line. */
    static double ownLaneNeedIn() {
        return AutoPlanning.Checker.HIVE_LANE_MARGIN_IN + robotWidth() + AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
    }

    /** A length (in) with 2 decimals, for example "0.25". */
    static String twoDecimals(double in) {
        return String.format(Locale.ROOT, "%.2f", in);
    }

    /** A share (0-1) as a whole percent, for example "40%". */
    static String percent(double share) {
        return String.format(Locale.ROOT, "%.0f%%", share * 100.0);
    }

    /** The robot's width (in), side to side. */
    static double robotWidth() {
        return BioBuzzConstants.Robot.LEFT_EXTENT_IN + BioBuzzConstants.Robot.RIGHT_EXTENT_IN;
    }

    // ---- WATER BEARS (COASTSIDE CIRCUITS) ----

    /**
     * Built in passes: a draft finds the give-up time (the latest that still parks by the end of AUTO), then the text quotes the real
     * numbers. 2026-12-16 (was: hold below Coastside's path, shoot 4, carry the FLOWER's 4): it goes to the rear early, before Coastside
     * crosses, shoots 4, collects the rear FLOWER and shoots its 4 too: our own tip, 28 points instead of 8. Every Coastside term is kept.
     */
    private static AutoRoute waterBears() {
        AutoRoute draft = waterBears(GameRules.AUTO_DURATION_SEC, "");
        // at least 0.1 s: with very slow timing values (Kinetic) nothing fits, and the wait gives up at once instead of failing to build
        double giveUp = Math.max(0.1, floorTenth(PartnerTipRoutes.latestGiveUp(draft.analyze())));
        RouteAnalysis a = waterBears(giveUp, "").analyze();
        RouteAnalysis g = a.giveUpPlan();
        RouteAnalysis.StepInfo first = shootStep(a);
        RouteAnalysis.StepInfo tip = lastShootStep(a);
        RouteAnalysis pathA = waterBearsUnderHive().analyze();
        double fallEnd = a.partnerTipSec() + GameRules.TIP_FALL_WINDOW_SEC;
        double[] early = timesIn(a, inFrame(a, COASTSIDE_CROSSING), 0.0, COASTSIDE_CROSSING_FROM_SEC);
        double backIn = coastsideCrossingAfterParkedSec(a);
        String text = String.format(Locale.ROOT, "MADE FOR COASTSIDE CIRCUITS, who shoot their pre-loads into our HIVE (by 2:25 on the match clock), tip it "
                        + "by 2:22 (8 s into AUTO), drive straight up the HIVE's middle lane, turn left and park in the LOADING ZONE across from the lane exit "
                        + "by 2:19 (11 s). It needs the partner to be done tipping by %.1f s and PARKED by %.1f s; the robot gives up waiting at %.1f s "
                        + "(for the tip). It shoots 8: its 4 pre-loads and the rear FLOWER's 4, our own tip. "
                        + "The robot starts on the side wall just inside its FLOWER (front on the wall, above the FLOWER). It goes OUTSIDE the HIVE, up the "
                        + "side corridor (between the HIVE and the side wall) and east below the end-wall FLOWER (rear wall for RED, audience wall for BLUE) "
                        + "EARLY: it crosses the strip above the HIVE where Coastside will cross from %.1f to %.1f s, long before Coastside comes (%.0f s), and "
                        + "stops right of that FLOWER with its front 1.5 in off the wall, its back edge above Coastside's crossing. It is ready at %.1f s, "
                        + "waits until the camera has SEEN the cell behind the HIVE up and steady and fires its 4 pre-loads into it (%.1f s to %.1f s; the "
                        + "cell holds no NECTAR, so 4 do not tip it). The give-up time counts to the end of AUTO, not to the %.0f s budget: a robot that "
                        + "reaches the shooting pose late, or a camera that needs longer, still gets the volley, and then it skips the FLOWER collect if that "
                        + "no longer fits, so the robot still parks. It leaves the wall no sooner than %.1f s on the route clock (Coastside must be parked by then), "
                        + "drives down and over in front of that FLOWER and " + FlowerRoutes.collectText() + " (empty, G407), goes back to the shooting pose "
                        + "beside it and fires those 4 too (%.1f s to %.1f s): the cell holds 8 and TIPS (our tip, +20). Then one curve west above the spill "
                        + "of that cell (G409) and on sideways into the zone's corner end: it parks %.1f in into the zone, %.1f in above the parked Coastside. "
                        + "It is back in Coastside's crossing only from %.1f s, after Coastside is parked. The route ends at %.1f s. POINTS: LEAVE 3 + PARK 5 "
                        + "+ our tip 20 = %d (the partner's tip is 20 more for the alliance, not counted). If the tip is not seen by %.1f s the robot skips "
                        + "the volley (it still holds 4), so it skips the FLOWER collect and the second volley too and parks (%d points, ending at %.1f s). "
                        + "If the FLOWER gives fewer than 4, the cell does not tip: 8 points. "
                        + "WHY OUTSIDE THE HIVE (user, 2026-12-05; checked again with the falling-POLLEN rule): the other way, under the HIVE on our "
                        + "half (up the lane in column C) with the same 8 shots, would end at %.1f s, %.1f s %s than this way, and it does not fit: on our half the lane between the HIVE's legs is only "
                        + "%.1f in wide where the legs lean in (leg to center line), and our %.1f in robot needs %.1f in from the leg and %.1f in from the "
                        + "line. This way has no drive under the HIVE at all. The POLLEN of the cell Coastside tips fall beside the HIVE until about "
                        + "%.1f s (G409): our robot is far from there. "
                        + "TELL COASTSIDE: tip, COMPLETE by %.1f s, and be PARKED by %.1f s (2:19), as in your video. That time is firm: our robot drives past "
                        + "your parking spot after it. Park at the zone's HIVE end, against our alliance wall, with your robot's HIVE-side edge on the "
                        + "zone's HIVE-end line, reaching no more than %.1f in into the zone: our robot parks just above you. The latest tip that still "
                        + "gets our volleys is %.1f s (tell them %.1f s), but only if Coastside is still parked by %.1f s: it only says how long our camera "
                        + "may take. WHAT TO WATCH: the early drive above the HIVE, the gap to the parked Coastside at "
                        + "the corner end, how many of the 8 land.",
                a.partnerTipSec(), COASTSIDE_PARKED_SEC, giveUp, early[0], early[1], COASTSIDE_CROSSING_FROM_SEC, waitStart(a),
                first.startSec, first.endSec(), RouteAnalysis.timeBudgetSec(), COASTSIDE_PARKED_SEC, tip.startSec, tip.endSec(),
                parkOverlap(WATER_BEARS_PARK), parkGapToCoastside(), backIn, a.totalSeconds(), a.points(), giveUp, g.points(), g.totalSeconds(),
                pathA.totalSeconds(), Math.abs(a.totalSeconds() - pathA.totalSeconds()), pathA.totalSeconds() < a.totalSeconds() ? "faster" : "slower",
                ownLaneWidth(a), robotWidth(), AutoPlanning.Checker.HIVE_LANE_MARGIN_IN, AutoPlanning.Checker.SIDE_LINE_MARGIN_IN,
                fallEnd, a.partnerTipSec(), COASTSIDE_PARKED_SEC, coastsideZoneDepth(), a.latestPartnerTipSec(), quotedLatestTip(a),
                COASTSIDE_PARKED_SEC);
        return waterBears(giveUp, text);
    }

    /** Route time (s) the WATER BEARS robot is first in Coastside's crossing once Coastside must be parked; NaN if never. */
    public static double coastsideCrossingAfterParkedSec(RouteAnalysis a) {
        return timesIn(a, inFrame(a, COASTSIDE_CROSSING), COASTSIDE_PARKED_SEC, Double.POSITIVE_INFINITY)[0];
    }

    private static String waterBearsWaitNote(double giveUp) {
        return "Waits for the CAMERA to see the rear cell up and steady (0.5 s), never for a time; the flywheel spins up meanwhile. "
                + PartnerTipRoutes.seconds(giveUp) + " on the route clock is the give-up time: the latest that still finishes by the end of AUTO "
                + "(after a late tip the FLOWER collect is skipped if it no longer fits, so the robot still parks). A later tip gets no volley: the robot skips it, "
                + "and the FLOWER collect (it still holds 4), and goes on to PARK.";
    }

    private static AutoRoute waterBears(double giveUpSec, String description) {
        double[] rear = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 s = WATER_BEARS_START;
        Pose2 first = WB_SHOT;
        Pose2 shot = FlowerRoutes.REAR_FLOWER_SHOT;
        double bendY = FlowerRoutes.REAR_SHOT_BEND_Y;
        return AutoRoute.builder(WATER_BEARS)
                .partnerTipsFirst(WATER_BEARS_TIP_SEC)
                .title("WATER BEARS: up the side outside the HIVE early, Coastside tip complete by "
                        + PartnerTipRoutes.seconds(WATER_BEARS_TIP_SEC) + ", shoot 4, collect the end-wall FLOWER, shoot its 4 (our tip), park at the corner end")
                .description(description)
                .startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees())
                    .note("Front edge ON the red wall, facing it, right edge ON the A3/A4 seam, just above the red-wall FLOWER (clear of its plate). "
                            + "That FLOWER is not used: the robot holds its 4 pre-loads, and a collect needs an empty robot.")
                .driveLinear(WB_SIDE_X, WB_SIDE_Y, 90.0).label("up the side")
                    .note("Off the wall and up the side corridor, outside the HIVE, turning a quarter turn while it drives so it ends facing the rear wall.")
                .driveConstant(first.x, WB_ACROSS_Y, 90.0).label("below the FLOWER")
                    .note("East below the rear FLOWER plate, long before Coastside crosses (from " + PartnerTipRoutes.seconds(COASTSIDE_CROSSING_FROM_SEC) + ").")
                .driveConstant(first.x, first.y, first.headingDegrees()).label("up to the wall")
                    .note("Straight up to the shooting spot right of the FLOWER, the front 1.5 in off the rear wall, so the back edge is above "
                            + "Coastside's crossing. The ball leaves " + PartnerTipRoutes.standoffText(first.x, first.y, first.headingDegrees())
                            + " in from the rear cell's aim point.")
                .waitForTip(giveUpSec).giveUpByAutoEnd().note(waterBearsWaitNote(giveUpSec))
                .shootUp(first.x, first.y, first.headingDegrees(), WATER_BEARS_VOLLEY)
                    .note("All 4 POLLEN into the empty cell that came up: they do not tip it (it needs 8). The FLOWER's 4 come next.")
                .waitUntil(COASTSIDE_PARKED_SEC)
                    .note("Holds until " + PartnerTipRoutes.seconds(COASTSIDE_PARKED_SEC) + " on the route clock (a clock time: on plan the robot is later "
                            + "and does not stop; after an early tip it waits): the next leg dips into Coastside's crossing, so Coastside must be parked first.")
                .driveConstant(FlowerRoutes.REAR_FLOWER_LINE_UP.x, FlowerRoutes.REAR_FLOWER_LINE_UP.y, 90.0).via(first.x, WB_FLOWER_BEND_Y)
                    .label("to the FLOWER")
                    .note("Down off the wall and left to the collect spot centered in front of the rear-wall FLOWER, squaring up to the rear wall; the "
                            + "leg bends low, so the front stays below the plate until the robot is in front of the FLOWER.")
                .intakeFlower(rear[0], rear[1], GameRules.FLOWER_POLLEN)
                    .note("The rear-wall FLOWER, straight ahead: the robot " + FlowerRoutes.collectText() + ".")
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, bendY).label("back to the shot")
                    .note("Back to the shooting pose right of the FLOWER, bending low below the plate, aimed at the cell. The flywheel spins up on the way.")
                .shootUp(shot.x, shot.y, shot.headingDegrees(), GameRules.FLOWER_POLLEN)
                    .note("The FLOWER's 4 POLLEN into the same cell: with the first 4 it holds 8, so it TIPS (our tip, +20). Skipped, like the first "
                            + "volley, if the tip was never seen.")
                .driveConstant(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees()).via(shot.x, PartnerTipRoutes.EXIT_Y)
                    .via(SelfTipRoutes.CORRIDOR_X, PartnerTipRoutes.EXIT_Y).label("into the zone")
                    .note("One curved leg, facing the rear wall: down off the wall, west above the spill zone of the cell that just tipped (G409), "
                            + "then sideways toward the red wall, below the rear FLOWER and above the parked Coastside, into the corner end of the "
                            + "LOADING ZONE.")
                .park(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees())
                    .note(String.format(Locale.ROOT, "Parks at the corner (rear) end of the LOADING ZONE, %.1f in into it (PARK needs %.0f), "
                                    + "%.1f in off the red wall so the LEAVE is kept (QA21), %.1f in above the parked Coastside (assumed 18 in, "
                                    + "at the zone's HIVE end, reaching %.1f in into the zone).",
                            parkOverlap(WATER_BEARS_PARK), AutoPlanning.Checker.PARK_MIN_OVERLAP_IN, Footprint.of(WATER_BEARS_PARK).bounds().minX,
                            parkGapToCoastside(), coastsideZoneDepth()))
                .build();
    }

    /**
     * PATH A for WATER BEARS, timed for the comparison but NOT in the menu: under the HIVE on our half (it waits at the start so it is below
     * the HIVE just when Coastside must be parked, like PATH B's hold; straight up the lane in column C, to the shooting pose by the rear
     * FLOWER, wait, shoot 4, rear FLOWER, back to the shot, shoot its 4, park: the same work as WATER BEARS). It breaks the HIVE lane
     * margin: on our half the lane is too narrow where the legs lean in.
     */
    static AutoRoute waterBearsUnderHive() {
        double toTheLane = waterBearsUnderHive(0.0).analyze().step(1).endSec();
        return waterBearsUnderHive(Math.max(0.0, COASTSIDE_PARKED_SEC - toTheLane));
    }

    /** PATH A, leaving the start at {@code leaveSec} on the route clock (0 = at once). */
    private static AutoRoute waterBearsUnderHive(double leaveSec) {
        double[] rear = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 s = WATER_BEARS_START;
        Pose2 shot = FlowerRoutes.REAR_FLOWER_SHOT;
        AutoRoute.Builder b = AutoRoute.builder(WATER_BEARS + "_under_hive")
                .partnerTipsFirst(WATER_BEARS_TIP_SEC)
                .title("PATH A (not in the menu)")
                .description("")
                .startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees());
        if (leaveSec > 0.0) {
            b.waitUntil(leaveSec);
        }
        return b.driveLinear(PATH_A_LANE_X, PATH_A_BELOW_Y, 90.0)
                .driveConstant(PATH_A_LANE_X, PATH_A_ABOVE_Y, 90.0).allowUnderHive()
                .driveLinear(shot.x, shot.y, shot.headingDegrees())
                .waitForTip(GameRules.AUTO_DURATION_SEC)
                .shootUp(shot.x, shot.y, shot.headingDegrees(), WATER_BEARS_VOLLEY)
                .driveConstant(FlowerRoutes.REAR_FLOWER_LINE_UP.x, FlowerRoutes.REAR_FLOWER_LINE_UP.y, 90.0).via(shot.x, FlowerRoutes.REAR_SHOT_BEND_Y)
                .intakeFlower(rear[0], rear[1], GameRules.FLOWER_POLLEN)
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, FlowerRoutes.REAR_SHOT_BEND_Y)
                .shootUp(shot.x, shot.y, shot.headingDegrees(), GameRules.FLOWER_POLLEN)
                .driveConstant(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees()).via(shot.x, PartnerTipRoutes.EXIT_Y)
                    .via(SelfTipRoutes.CORRIDOR_X, PartnerTipRoutes.EXIT_Y)
                .park(WATER_BEARS_PARK.x, WATER_BEARS_PARK.y, WATER_BEARS_PARK.headingDegrees())
                .build();
    }

    // ---- words and numbers ----

    private static double floorTenth(double sec) {
        return Math.floor(sec * 10.0 + 1e-9) / 10.0;
    }

    private static double ceilTenth(double sec) {
        return Math.ceil(sec * 10.0 - 1e-9) / 10.0;
    }

    /**
     * The numbers a printed partner page quotes (s of AUTO, in), measured on the route as built, rounded as the route's own text rounds
     * them. NaN where a number does not apply to that route (M^2 has no partner park, WATER BEARS no Team M times).
     */
    public static final class Facts {
        /** The partner's tip the route assumes (s). */
        public final double tipSec;
        /** The latest tip to tell the partner (s), as on the Driver Station. */
        public final double latestTipToTellSec;
        /** The robot stops waiting for the tip then (s) and skips its volley. */
        public final double giveUpSec;
        /** Our volley: shots, start and end (s). */
        public final int shots;
        public final double volleyStartSec;
        public final double volleyEndSec;
        /** How deep (in) our robot parks in the LOADING ZONE, and the zone length (in) left free beside it. */
        public final double parkDepthIn;
        public final double zoneFreeIn;
        /** M^2: our robot is out of the rear cell's spill zone (where its POLLEN land when it tips) by then (s, rounded up). */
        public final double outOfRearSpillSec;
        /**
         * M^2: after a missed tip (no tip by the latest time) the partner must not tip until then (s); NaN if a late tip is no danger
         * (the robot never goes where that cell's POLLEN land after it gave up).
         */
        public final double noLateTipUntilSec;
        /** M^2: Team M must be fully in its spot in front of the rear FLOWER by then (s). */
        public final double partnerInSpotBySec;
        /**
         * M^2: our robot starts and shoots from the right edge of Team M's spot; it is out of the spot by then (s, on plan, rounded up),
         * and Team M must not come into its spot before {@link #spotClearBySec} (s).
         */
        public final double spotClearSec;
        public final double spotClearBySec;
        /** M^2: our robot holds above the HIVE until then (s), then crosses right below Team M's spot. */
        public final double holdUntilSec;
        /**
         * M^2: our robot is in Team M's way into its spot from then (s, on plan), from then after a give-up (s), until then (s):
         * as the route's TELL TEAM M text says.
         */
        public final double approachFromSec;
        public final double approachFromAfterGiveUpSec;
        public final double approachUntilSec;
        /** WATER BEARS: the partner must be parked by then (s), reaching at most this far (in) into the zone. */
        public final double partnerParkedBySec;
        public final double partnerZoneDepthIn;
        /** WATER BEARS: gap (in) between our parked robot and the parked partner. */
        public final double parkGapIn;
        /** WATER BEARS: our robot enters the partner's crossing then (s), once the partner must be parked. */
        public final double inPartnerCrossingSec;
        /** M^2: our robot enters TEAM M's side corridor then (s). */
        public final double inTeamMCorridorSec;
        /** M&Ms: our robot comes down the side corridor beside 18233's park from then (s, on plan). */
        public final double besidePartnerParkSec;
        /** M&Ms: our robot slides into the zone across 18233's way in from then (s, on plan): the step after the hold. */
        public final double intoZoneSec;

        private Facts(RouteAnalysis a, String id) {
            boolean m2 = id.equals(M2);
            boolean mm = id.equals(M_AND_MS);
            RouteAnalysis.StepInfo shot = shootStep(a);
            tipSec = a.partnerTipSec();
            latestTipToTellSec = quotedLatestTip(a);
            giveUpSec = ((Step.WaitForTip) waitStep(a).step).giveUpSec();
            shots = ((Step.Shoot) shot.step).count();
            volleyStartSec = shot.startSec;
            volleyEndSec = shot.endSec();
            Pose2 park = m2 ? M2_PARK : mm ? MM_PARK : WATER_BEARS_PARK;
            parkDepthIn = parkOverlap(park);
            zoneFreeIn = zoneFreeAbove(park);
            outOfRearSpillSec = m2 ? ceilTenth(m2OutBy(a)) : Double.NaN;
            noLateTipUntilSec = m2 ? ceilTenth(unsafeTipWindow(a.giveUpPlan(), a.field().initialUpSide())[1]) : Double.NaN;
            partnerParkedBySec = m2 ? Double.NaN : mm ? T18233_PARKED_BY_SEC : COASTSIDE_PARKED_SEC;
            partnerZoneDepthIn = m2 ? Double.NaN : mm ? T18233_PARKED.maxY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN : coastsideZoneDepth();
            parkGapIn = m2 ? Double.NaN : mm ? gap(Footprint.of(MM_PARK).bounds(), T18233_PARKED) : parkGapToCoastside();
            inPartnerCrossingSec = m2 ? Double.NaN : mm ? MM_HOLD_UNTIL_SEC : coastsideCrossingAfterParkedSec(a);
            besidePartnerParkSec = mm ? floorTenth(a.step(firstStep(a, Step.Wait.class).index - 1).startSec) : Double.NaN;
            intoZoneSec = mm ? a.step(firstStep(a, Step.Wait.class).index + 1).startSec : Double.NaN;
            inTeamMCorridorSec = m2 ? firstTimeIn(a, TEAM_M_CORRIDOR) : Double.NaN;
            partnerInSpotBySec = m2 ? TEAM_M_AT_REAR_FLOWER_SEC : Double.NaN;
            spotClearSec = m2 ? ceilTenth(m2SpotClearSec(a)) : Double.NaN;
            spotClearBySec = m2 ? M2_SPOT_CLEAR_BY_SEC : Double.NaN;
            holdUntilSec = m2 ? M2_HOLD_UNTIL_SEC : Double.NaN;
            double[] approach = m2 ? m2ApproachQuoted(a) : new double[] {Double.NaN, Double.NaN, Double.NaN};
            approachFromSec = approach[0];
            approachFromAfterGiveUpSec = approach[1];
            approachUntilSec = approach[2];
        }
    }

    /** The {@link Facts} of route {@link #M2} or {@link #WATER_BEARS} (the catalog route, default timing). */
    public static Facts facts(String id) {
        if (!id.equals(M2) && !id.equals(WATER_BEARS) && !id.equals(M_AND_MS)) {
            throw new IllegalArgumentException("not a partner team route: " + id);
        }
        return new Facts(RouteCatalog.byId(id).analyze(), id);
    }

    /** The latest partner tip (s) the text promises: the real limit less {@link #TIP_TEXT_MARGIN_SEC}, rounded down to a tenth. */
    public static double quotedLatestTip(RouteAnalysis a) {
        return floorTenth(a.latestPartnerTipSec() - TIP_TEXT_MARGIN_SEC);
    }

    /** How deep (in) the robot parked at this pose reaches into the LOADING ZONE (the smaller of the two overlaps). */
    static double parkOverlap(Pose2 park) {
        return RouteCatalog.parkDepth(park.x, park.y, park.headingDegrees());
    }

    /** Zone length (in) left free above (rear side of) a robot parked at this pose. */
    static double zoneFreeAbove(Pose2 park) {
        return FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - Footprint.of(park).bounds().maxY;
    }

    /** How far (in) the parked Coastside reaches into the LOADING ZONE from its HIVE end (RED frame). */
    static double coastsideZoneDepth() {
        return COASTSIDE_PARKED.maxY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
    }

    /** Gap (in) between the WATER BEARS park and the parked Coastside below it (RED frame). */
    static double parkGapToCoastside() {
        return gap(Footprint.of(WATER_BEARS_PARK).bounds(), COASTSIDE_PARKED);
    }

    /** Room (in) at the M^2 start between the robot's left edge and the rear FLOWER's wall bracket. */
    static double m2StartRoom() {
        Rect bracket = redField().flowerBracket(REAR_WALL_FLOWER);
        return Footprint.of(M2_START).bounds().minX - bracket.maxX;
    }


    /** A RED-frame rectangle in the route's own alliance frame (BLUE: the half turn). */
    public static Rect inFrame(RouteAnalysis a, Rect red) {
        return a.field().alliance() == Alliance.BLUE ? red.rotated180(CENTER, CENTER) : red;
    }

    /** Distance (in) between two rectangles; 0 if they touch or overlap. */
    static double gap(Rect a, Rect b) {
        double dx = Math.max(0.0, Math.max(b.minX - a.maxX, a.minX - b.maxX));
        double dy = Math.max(0.0, Math.max(b.minY - a.maxY, a.minY - b.maxY));
        return Math.hypot(dx, dy);
    }

    /** Smallest gap (in) between the robot's bounding box and the RED-frame rectangle from {@code fromSec} to {@code toSec}. */
    static double gapBetween(RouteAnalysis a, Rect red, double fromSec, double toSec) {
        Rect zone = inFrame(a, red);
        double best = Double.POSITIVE_INFINITY;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (Pose2 p : a.posesDuring(info, fromSec, toSec)) {
                best = Math.min(best, gap(Footprint.of(p).bounds(), zone));
            }
        }
        return best;
    }

    /** Smallest gap (in) between the robot's bounding box and the HIVE frame over the whole route. */
    static double hiveFrameGap(RouteAnalysis a) {
        double best = Double.POSITIVE_INFINITY;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (Pose2 p : a.posesDuring(info, 0.0, Double.POSITIVE_INFINITY)) {
                best = Math.min(best, gap(Footprint.of(p).bounds(), a.field().hiveFrame()));
            }
        }
        return best;
    }

    /** True if the robot touches the RED-frame rectangle at any time from {@code fromSec} to {@code toSec}. */
    static boolean inBetween(RouteAnalysis a, Rect red, double fromSec, double toSec) {
        Rect zone = inFrame(a, red);
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (Pose2 p : a.posesDuring(info, fromSec, toSec)) {
                if (Footprint.of(p).overlaps(zone)) {
                    return true;
                }
            }
        }
        return toSec > a.totalSeconds() && Footprint.of(a.endPose()).overlaps(zone);
    }

    /** First route time (s) the robot touches the RED-frame rectangle; NaN if never. */
    static double firstTimeIn(RouteAnalysis a, Rect red) {
        return timesIn(a, inFrame(a, red))[0];
    }

    /** First and last route time (s) at which the robot's outline overlaps our own LOADING ZONE; NaN if never. */
    public static double[] timesInOwnLoadingZone(RouteAnalysis a) {
        Rect red = new Rect(FieldGeometry.RED_LOADING_ZONE_X_MIN_IN, FieldGeometry.RED_LOADING_ZONE_X_MAX_IN,
                FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN, FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN);
        return timesIn(a, inFrame(a, red));
    }

    /** First and last route time (s) at which the robot's footprint overlaps the rectangle (already in the route's frame); NaN if never. */
    static double[] timesIn(RouteAnalysis a, Rect zone) {
        return timesIn(a, zone, 0.0, Double.POSITIVE_INFINITY);
    }

    /** Like {@link #timesIn(RouteAnalysis, Rect)}, but only from {@code fromSec} to {@code toSec} (route time, s). */
    static double[] timesIn(RouteAnalysis a, Rect zone, double fromSec, double toSec) {
        double first = Double.NaN;
        double last = Double.NaN;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (double t = Math.max(info.startSec, fromSec); t <= Math.min(info.endSec(), toSec) + 1e-9; t += 0.05) {
                for (Pose2 p : a.posesDuring(info, t, t)) {
                    if (Footprint.of(p).overlaps(zone)) {
                        first = Double.isNaN(first) ? t : first;
                        last = t;
                    }
                }
            }
        }
        return new double[] {first, last};
    }

    /** First and last route time (s) at which the robot is under the HIVE frame; NaN if never. */
    static double[] underHiveWindow(RouteAnalysis a) {
        return timesIn(a, a.field().hiveFrame());
    }

    /** Start and end time (s) of the DRIVE that goes under the HIVE (allowUnderHive); NaN if none. */
    static double[] laneDriveWindow(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.Drive && ((Step.Drive) info.step).allowsUnderHive()) {
                return new double[] {info.startSec, info.endSec()};
            }
        }
        return new double[] {Double.NaN, Double.NaN};
    }

    /**
     * Tip times (s), {from, to}, at which a tip of the cell that goes DOWN on {@code downSide} would drop POLLEN on the robot: it is in
     * that cell's spill zone while they fall (a partner's tip: {@code TIP_FALL_WINDOW_SEC} before and after its "done tipping" time,
     * G409). Being under the HIVE is no danger by itself. NaN if the robot is never in that zone.
     */
    static double[] unsafeTipWindow(RouteAnalysis a, Side downSide) {
        double[] spill = timesIn(a, a.field().spillZone(a.field().alliance(), downSide));
        return new double[] {spill[0] - GameRules.TIP_FALL_WINDOW_SEC, spill[1] + GameRules.TIP_FALL_WINDOW_SEC};
    }

    /** The first step of this kind; NaN times if none. */
    private static RouteAnalysis.StepInfo firstStep(RouteAnalysis a, Class<? extends Step> kind) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (kind.isInstance(info.step)) {
                return info;
            }
        }
        return null;
    }

    /** Route time (s) when the first step of this kind starts; NaN if none. */
    static double stepStart(RouteAnalysis a, Class<? extends Step> kind) {
        RouteAnalysis.StepInfo info = firstStep(a, kind);
        return info == null ? Double.NaN : info.startSec;
    }

    /** Route time (s) when the first step of this kind ends; NaN if none. */
    static double stepEnd(RouteAnalysis a, Class<? extends Step> kind) {
        RouteAnalysis.StepInfo info = firstStep(a, kind);
        return info == null ? Double.NaN : info.endSec();
    }

    /** The route's WAIT_FOR_TIP. */
    private static RouteAnalysis.StepInfo waitStep(RouteAnalysis a) {
        return firstStep(a, Step.WaitForTip.class);
    }

    /** The route's volley. */
    static RouteAnalysis.StepInfo shootStep(RouteAnalysis a) {
        return firstStep(a, Step.Shoot.class);
    }

    /** Route time (s) when the robot reaches its WAIT_FOR_TIP. */
    public static double waitStart(RouteAnalysis a) {
        return stepStart(a, Step.WaitForTip.class);
    }

    /** True if the robot is ever inside the spill zone of the cell the partner tips while its POLLEN fall (G409). */
    static boolean inPartnerSpill(RouteAnalysis a) {
        Rect zone = a.field().spillZone(a.field().alliance(), a.field().initialUpSide());
        double from = a.partnerTipSec() - GameRules.TIP_FALL_WINDOW_SEC;    // POLLEN may fall while the HIVE swings
        double to = a.partnerTipSec() + GameRules.TIP_FALL_WINDOW_SEC;
        for (RouteAnalysis.StepInfo info : a.steps()) {
            for (Pose2 p : a.posesDuring(info, from, to)) {
                if (Footprint.of(p).overlaps(zone)) {
                    return true;
                }
            }
        }
        return false;
    }
}
