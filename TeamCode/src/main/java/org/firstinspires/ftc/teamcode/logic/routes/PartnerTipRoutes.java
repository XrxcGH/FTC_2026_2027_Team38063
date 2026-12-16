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
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Routes where the alliance PARTNER shoots the first HIVE tip ({@link FirstTip#PARTNER}, menu group TIP 2); we shoot the OTHER cell, then
 * LEAVE and PARK, or HIDE in the corner above the LOADING ZONE (every route comes as a PARK route and its HIDE twin).
 * That cell holds no NECTAR, so our tip needs 8 POLLEN ({@link TipModel}). Agree the tip time with the partner. Route ids must be unique.
 */
public final class PartnerTipRoutes {
    /** Ids of the route that steps from the rear wall and turns toward the cell, waits, shoots 4, then parks (or hides). */
    public static final String B6_TURN_SHOT_PARK = "partner_b6_turn_shot_park";
    public static final String B6_TURN_SHOT_HIDE = "partner_b6_turn_shot_hide";
    // ids of the routes from other starts (start tile in the id, RED frame)
    public static final String A6_SHOOT_PARK = "partner_a6_shoot_park";
    public static final String A6_SHOOT_HIDE = "partner_a6_shoot_hide";
    public static final String A4_SHOOT_PARK = "partner_a4_shoot_park";
    public static final String A4_SHOOT_HIDE = "partner_a4_shoot_hide";
    public static final String A2_SHOOT_PARK = "partner_a2_shoot_park";
    public static final String A2_SHOOT_HIDE = "partner_a2_shoot_hide";
    public static final String C1_SHOOT_PARK = "partner_c1_shoot_park";
    public static final String C1_SHOOT_HIDE = "partner_c1_shoot_hide";
    public static final String B1_SHOOT_PARK = "partner_b1_shoot_park";
    public static final String B1_SHOOT_HIDE = "partner_b1_shoot_hide";

    /** Y (in) of a robot whose front edge is on the rear wall. */
    static final double REAR_WALL_FRONT_ON_Y = FieldGeometry.SIZE_IN - BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    /**
     * The rear-wall start (x in): front on the rear wall, the robot's left edge on the A6/B6 seam, left of the rear FLOWER.
     * The straight start nearest the FLOWER that a hand 1 in and 3 degrees off still places clear of it.
     */
    static final double REAR_WALL_START_X = TileGrid.seamIn(1) + BioBuzzConstants.Robot.LEFT_EXTENT_IN;

    /** Heading of the turned-shot route at the shot (deg): turned 35 degrees left of the cell's axis. */
    private static final double SHOOT_HEADING_DEG = 125.0;
    /**
     * How far the ball exit sits beside the cell's axis, seen from the aim point (deg). The solver allows 30.
     * 25.7 puts the ball exit 39.0 in from the aim point and keeps the turn off the rear wall inside the field.
     */
    private static final double SHOT_OFF_AXIS_DEG = 25.7;
    /** Ball exit at the shot (x, y in): the anchor range (39.0 in) from the rear cell's aim point, {@link #SHOT_OFF_AXIS_DEG} beside its axis. */
    private static final double BALL_EXIT_X_IN = rearAimX() - AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN * Math.sin(Math.toRadians(SHOT_OFF_AXIS_DEG));
    private static final double BALL_EXIT_Y_IN = rearAimY() + AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN * Math.cos(Math.toRadians(SHOT_OFF_AXIS_DEG));
    /**
     * Shooting pose of the turned-shot route (x, y in): the robot center that puts the ball exit at ({@link #BALL_EXIT_X_IN}, {@link #BALL_EXIT_Y_IN}).
     * It follows LAUNCH_POINT_FORWARD_IN and LAUNCH_POINT_LEFT_IN, so a new launch point moves the robot, not the shot.
     */
    private static final double SHOOT_X_IN = BALL_EXIT_X_IN - launchOffsetX(SHOOT_HEADING_DEG);
    private static final double SHOOT_Y_IN = BALL_EXIT_Y_IN - launchOffsetY(SHOOT_HEADING_DEG);

    /**
     * Give-up time (s, route clock) of the wait for the partner's tip: the latest the route allows ({@code RouteAnalysis.latestGiveUpSec}).
     * A later tip gets no volley.
     */
    static final double GIVE_UP_SEC = 19.5;

    /**
     * Where every HIDE twin ends: the rear corner above the LOADING ZONE, facing the rear wall like at the shot (little or no turn).
     * Extra wall gap: odometry drifts over the drive and the volley before it.
     */
    static final Pose2 HIDE = HidePoses.longLegRearCorner(90.0);
    /** Step 4 of a HIDE twin, in the "WE DO" words. */
    private static final String HIDE_STEP = "4) drive down off the wall and west, below the FLOWER and above the LOADING ZONE, into the corner above the zone, and stop there, out of the partner's way.";

    private PartnerTipRoutes() {
    }

    /**
     * Every route of this family, written for RED (BLUE is the half turn), each PARK route followed by its HIDE twin. To add one: start with
     * {@code partnerTipsFirst()}, call {@code waitForTip(giveUpSec)} before the first shot (the camera must SEE the cell UP, never a timer) and avoid the spill zone (G409).
     */
    public static List<AutoRoute> routes() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        pair(routes, B6_TURN_SHOT_PARK, B6_TURN_SHOT_HIDE, "TIP 2: start on the wall behind the cell, turn toward it, wait, shoot 4 from the anchor range, ",
                "WHY THIS START: the straight rear-wall start left of the rear FLOWER (front on the wall, left edge on the A6/B6 seam). The robot only steps a few "
                        + "inches toward the cell, turning 35 degrees so its back (the shooter) points at it, to a spot exactly at the anchor range, where the team saw a shot work.",
                "WE DO: 1) a short step toward the cell, turning on the way, while the partner shoots; 2) wait there until the camera has seen the rear cell up and steady; "
                        + "3) shoot 4; ",
                "4) one straight drive to the LOADING ZONE and park facing the red wall.",
                "WHAT COULD GO WRONG: the shot comes from " + String.format(Locale.ROOT, "%.0f", SHOT_OFF_AXIS_DEG)
                        + " degrees beside the cell's axis (the solver allows 30), so the cell opening looks narrower; "
                        + "the camera must see the cell tags from there.",
                new Plan() {
                    @Override
                    public AutoRoute.Builder steps(AutoRoute.Builder b, double g, boolean hide) {
                        double[] shot = {SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG};
                        return finish(b.start(REAR_WALL_START_X, REAR_WALL_FRONT_ON_Y, 90.0)
                                    .note("Front edge ON the rear wall, facing it, the robot's left edge on the A6/B6 seam.")
                                .driveLinear(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG).label("step toward the cell")
                                    .note(String.format(Locale.ROOT, "Steps about %.0f in toward the cell, turning 35 degrees on the way, so the launch point is %s in "
                                            + "from the aim point: the range of the anchor spot, where the team saw a shot work (%.1f in).",
                                            Math.hypot(SHOOT_X_IN - REAR_WALL_START_X, SHOOT_Y_IN - REAR_WALL_FRONT_ON_Y),
                                            standoffText(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG), AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN))
                                .waitForTip(g).note(waitNote(g))
                                .shootUp(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG, 4).note(shootNote()), shot, false, false, PARK_2, hide);
                    }
                });

        addRoutesFromEveryStart(routes);
        return routes;
    }

    // ---- routes from other starts: drive to a shooting pose at the rear cell, wait for the camera, shoot 4, leave and park ----

    private static final double SIDE_ON_WALL_X = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
    /** Y (in) of the long drive east along the rear side: the front edge stays about 4.7 in below the FLOWER plate. */
    static final double ACROSS_Y = 123.0;
    /** X (in) of the drive up the left corridor: the side toward the HIVE 8 in short of its keep-out, the wall side 17 in off the wall. */
    private static final double CORRIDOR_X = 26.0;
    /** Y (in) where the drive away from the rear wall ends: low enough that the straight leg to the zone or the corner passes clear of the rear FLOWER. */
    static final double EXIT_Y = 120.0;

    /** Gap (in) from the front edge to the rear wall at shooting pose 1, room for the camera's aim turn. */
    private static final double SHOOT_1_WALL_GAP_IN = 1.5;
    /**
     * Shooting pose 1 (x in, y in, heading deg): rear wall right of the FLOWER, 38.7 in from the aim point (band 33 to 43 in).
     * Left edge 0.75 in past the FLOWER keep-out, right edge 1.18 in short of the center line (bumpers). Front edge 1.5 in off the wall
     * (2026-12-09, was 0.6): the camera turns the robot a few degrees onto the cell, and at 0.6 in a front corner touched the wall
     * (realistic-drive sim); 1.5 in leaves room for an 8 degree turn.
     */
    private static final double[] SHOOT_1 = {60.5, REAR_WALL_FRONT_ON_Y - SHOOT_1_WALL_GAP_IN, 90.0};
    /** Back edge on a row seam (in): y of a robot facing the rear wall whose back edge is on seam {@code k}. */
    private static double backOnSeamY(int k) {
        return TileGrid.seamIn(k) + BioBuzzConstants.Robot.REAR_EXTENT_IN;
    }
    /** Park facing +x and park facing the red wall, both at the audience end of the zone ({@link ParkPoses}). */
    static final Pose2 PARK_1 = ParkPoses.LOW_FACING_FIELD;
    private static final Pose2 PARK_2 = ParkPoses.LOW_FACING_WALL;
    /** Park facing the red wall, 2 in farther off it: for the long drives from the audience wall (odometry drifts more). */
    private static final Pose2 PARK_2_LONG = ParkPoses.LOW_FACING_WALL_LONG_DRIVE;
    /** Routes from A2: the corner before the shooting pose, 0.5 in past its x and 6 in lower, so a robot that stops short still comes up clear of the FLOWER. */
    static final double A2_CORNER_X = 61.0;
    static final double A2_CORNER_Y = ACROSS_Y - 6.0;

    /** The steps of a route after the start; the give-up time is only known after a first build (see {@link #make}). {@code hide} picks the ending. */
    private interface Plan {
        AutoRoute.Builder steps(AutoRoute.Builder shell, double giveUpSec, boolean hide);
    }

    private static void addRoutesFromEveryStart(List<AutoRoute> routes) {
        pair(routes, A6_SHOOT_PARK, A6_SHOOT_HIDE, "TIP 2: start in the corner behind the cell, roll to the cell, wait, shoot 4, ",
                "WHY THIS START: it keeps the robot out of the middle of the rear side. It stands in the A6 corner, behind the LOADING ZONE: its LEFT side on the red wall "
                        + "and its front on the rear wall, so two walls square it and nothing needs measuring, and a partner that sets up near the rear cell is not in its way.",
                "WE DO: 1) drive out of the corner and east along the rear side, below the FLOWER, into the shooting pose on the rear wall just right of it, while the partner shoots; "
                        + "2) wait there until the camera has seen the cell up and steady; 3) shoot 4; ",
                "4) drive off the wall and straight to the LOADING ZONE, and park facing the red wall (front first).",
                "WHAT COULD GO WRONG: the shooting pose is " + oneDecimal(keepOutGap1()) + " in from the FLOWER keep-out and " + oneDecimal(centerGap1())
                        + " in from the center line, and the PARK route parks front first, so its wedge tips end " + oneDecimal(PARK_2.x - BioBuzzConstants.Robot.FRONT_EXTENT_IN) + " in from the red wall.",
                new Plan() {
                    @Override
                    public AutoRoute.Builder steps(AutoRoute.Builder b, double g, boolean hide) {
                        return toShoot1(b.start(SIDE_ON_WALL_X, REAR_WALL_FRONT_ON_Y, 90.0)
                                    .note("In the A6 corner: left side ON the red wall, front ON the rear wall. It is not in the LOADING ZONE and clear of the rear FLOWER.")
                                .driveConstant(CORRIDOR_X + 4.0, ACROSS_Y, 90.0).label("out of the corner")
                                    .note("Diagonally away from the corner, keeping the heading."), g, PARK_2, hide);
                    }
                });

        pair(routes, A4_SHOOT_PARK, A4_SHOOT_HIDE, "TIP 2: start on the side wall just below the LOADING ZONE, go up the corridor, wait, shoot 4, ",
                "WHY THIS START: the robot sets up on the red wall in tile A4, just below the LOADING ZONE, with its left side on the wall, facing the rear wall and its back "
                        + "edge on the A3/A4 seam. It is a short, straight run up the left corridor to the rear side, and it leaves the audience wall free for the partner's shooting position.",
                "WE DO: 1) drive straight up the left corridor, then east along the rear side to a shooting pose on the rear wall right of the FLOWER, while the partner shoots; "
                        + "2) wait there until the camera has seen the rear cell up and steady; 3) shoot 4; ",
                "4) drive off the wall and straight to the LOADING ZONE, and park facing the red wall.",
                "WHAT COULD GO WRONG: the run up the corridor passes the LOADING ZONE and the HIVE's keep-out on the way; the shooting pose is " + oneDecimal(keepOutGap1()) + " in from the FLOWER keep-out "
                        + "and " + oneDecimal(centerGap1()) + " in from the center line, as in the other routes that shoot from it.",
                new Plan() {
                    @Override
                    public AutoRoute.Builder steps(AutoRoute.Builder b, double g, boolean hide) {
                        return toShoot1(b.start(SIDE_ON_WALL_X, backOnSeamY(3), 90.0)
                                    .note("Left side ON the red wall, facing the rear wall, the back edge on the A3/A4 seam, below the LOADING ZONE (a start inside the zone is not allowed, G304.E).")
                                .driveConstant(CORRIDOR_X, ACROSS_Y, 90.0).label("up the corridor")
                                    .note("Front first up the corridor, keeping the heading, clear of the HIVE keep-out and the red wall."), g, PARK_2, hide);
                    }
                });

        pair(routes, A2_SHOOT_PARK, A2_SHOOT_HIDE, "TIP 2: start on the side wall below its FLOWER, go up the corridor, wait, shoot 4, ",
                "WHY THIS START: the robot sets up on the red wall in tile A2, below the red-wall FLOWER, with its left side on the wall and its back edge on the A1/A2 seam, "
                        + "so the drive team squares it against the wall and a tile seam, and it is as far as it can be from the rear side where a partner might also be. The drive up the corridor is the longest of "
                        + "the red-wall starts, and the wait hides all of it.",
                "WE DO: 1) drive straight up the left corridor, past the HIVE, and east along the rear side until it is past the FLOWER (6 in lower and 0.5 in farther "
                        + "east than the other routes, so a robot that stops a little short still comes up clear of the FLOWER), then up to the shooting pose on the rear wall right of it, while the partner shoots; "
                        + "2) wait there until the camera has seen the rear cell up and steady; 3) shoot 4; ",
                "4) drive off the wall and straight to the LOADING ZONE, and park.",
                "WHAT COULD GO WRONG: it is the farthest start from the cell, so a partner that tips much earlier than the robot arrives gets nothing from us until we are there; "
                        + "and the run goes along the HIVE keep-out for 45 in, so a robot that drifts 8 in toward the HIVE is in trouble.",
                new Plan() {
                    @Override
                    public AutoRoute.Builder steps(AutoRoute.Builder b, double g, boolean hide) {
                        return toShoot1(b.start(SIDE_ON_WALL_X, backOnSeamY(1), 90.0)
                                    .note("Left side ON the red wall, facing the rear wall, the back edge on the A1/A2 seam, below the red-wall FLOWER.")
                                .driveConstant(CORRIDOR_X, backOnSeamY(1), 90.0).label("away from the wall")
                                    .note("Straight sideways first (its front is only a few inches below the red-wall FLOWER), so the robot is well clear of that FLOWER (its plate is 5 in deep and at y 44 to 50) when it goes up.")
                                .driveConstant(CORRIDOR_X, A2_CORNER_Y, 90.0).label("up the corridor")
                                    .note("Front first up the corridor past the red-wall FLOWER and the HIVE, keeping the heading."),
                                g, PARK_1, hide, A2_CORNER_X, A2_CORNER_Y);
                    }
                });

        pair(routes, B1_SHOOT_PARK, B1_SHOOT_HIDE, "TIP 2: start in the usual tile but with the BACK on the start wall, drive straight up the side corridor, wait, shoot 4, ",
                "WHY THIS START: the usual tile B1, with the robot's BACK on the audience wall: it faces the rear wall already, so it "
                        + "drives forward up the corridor and arrives with the heading it needs. No turn is needed anywhere. Placement is also easy (centered on B1).",
                "WE DO: 1) drive forward up the left corridor and east along the rear side to the shooting pose, while the partner shoots; 2) wait there until the camera has seen "
                        + "the rear cell up and steady; 3) shoot 4; ",
                "4) drive off the wall and straight to the LOADING ZONE, and park front first.",
                "WHAT COULD GO WRONG: the robot starts with its shooter end on the audience wall, so the 4 pre-loads must be seated as rule G304 says (the robot touches exactly "
                        + "4 pre-load POLLEN), and the camera must still see the cell tags from the shooting pose (the same pose as the other routes that use it).",
                new Plan() {
                    @Override
                    public AutoRoute.Builder steps(AutoRoute.Builder b, double g, boolean hide) {
                        return toShoot1(b.start(TileGrid.centerX(1), BioBuzzConstants.Robot.REAR_EXTENT_IN, 90.0)
                                    .note("BACK edge ON the audience wall, facing up the field, centered on tile B1.")
                                .driveConstant(CORRIDOR_X + 1.0, 118.0, 90.0).label("up the left corridor")
                                    .note("Forward and a little left, keeping the heading, clear of the HIVE keep-out."), g, PARK_2_LONG, hide);
                    }
                });

        pair(routes, C1_SHOOT_PARK, C1_SHOOT_HIDE, "TIP 2: start in line with the HIVE, back on the start wall, slide over, go up the side corridor, wait, shoot 4, ",
                "WHY THIS START: the usual tile C1, but with the BACK on the audience wall, so the robot already faces the rear wall and never turns round. "
                        + "It first slides left, because the straight line up the field is the HIVE, then goes up the left corridor. Use it when B1 is taken by the partner.",
                "WE DO: 1) slide left to the corridor and drive forward up it, then east along the rear side to the shooting pose on the rear wall right of the FLOWER, while the partner shoots; "
                        + "2) wait there until the camera has seen the rear cell up and steady; 3) shoot 4; ",
                "4) drive off the wall and straight to the LOADING ZONE, and park front first.",
                "WHAT COULD GO WRONG: a partner that shoots from the C1 spot (in line with the HIVE, the usual place) is where this robot starts: set up first, or use B1. The slide "
                        + "left must clear the partner robot too. It shoots from the same pose as the other routes from the red wall and B1 (2026-12-16: the "
                        + "in-line pose was 32.8 in from the aim point, too close for the shot table; in line and farther back the front meets the FLOWER plate).",
                new Plan() {
                    @Override
                    public AutoRoute.Builder steps(AutoRoute.Builder b, double g, boolean hide) {
                        return toShoot1(b.start(TileGrid.centerX(2), BioBuzzConstants.Robot.REAR_EXTENT_IN, 90.0)
                                    .note("BACK edge ON the audience wall, facing up the field, centered on tile C1.")
                                .driveConstant(CORRIDOR_X, 36.0, 90.0).label("slide left")
                                    .note("Sideways and away from the wall to the corridor, still facing the rear wall, well below the HIVE keep-out.")
                                .driveConstant(CORRIDOR_X, ACROSS_Y, 90.0).label("up the left corridor"), g, PARK_2_LONG, hide);
                    }
                });

    }

    /** From the bottom of the rear side: east below the FLOWER, up to shooting pose 1, wait, shoot 4, then park or hide. */
    private static AutoRoute.Builder toShoot1(AutoRoute.Builder b, double g, Pose2 park, boolean hide) {
        return toShoot1(b, g, park, hide, SHOOT_1[0], ACROSS_Y);
    }

    /** Like {@link #toShoot1(AutoRoute.Builder, double, Pose2, boolean)}, but the leg east ends at ({@code cornerX}, {@code cornerY}) (in). */
    private static AutoRoute.Builder toShoot1(AutoRoute.Builder b, double g, Pose2 park, boolean hide, double cornerX, double cornerY) {
        String past = cornerY == ACROSS_Y ? "East along the rear side, below the FLOWER plate."
                : "East along the rear side, " + oneDecimal(SHOOT_1[1] - cornerY) + " in below the shooting pose and "
                        + oneDecimal(cornerX - SHOOT_1[0]) + " in past it, so the leg up comes from below and not from the FLOWER side.";
        return finish(b.driveConstant(cornerX, cornerY, 90.0).label("past the FLOWER")
                    .note(past)
                .driveConstant(SHOOT_1[0], SHOOT_1[1], 90.0).label("to the shooting pose")
                    .note("Up beside the FLOWER to " + oneDecimal(SHOOT_1_WALL_GAP_IN) + " in off the wall (room for the camera to turn it a few degrees onto the cell): the robot's left edge is " + oneDecimal(keepOutGap1()) + " in clear of the FLOWER keep-out and its right edge "
                            + oneDecimal(centerGap1()) + " in short of the center line. The ball leaves " + standoffText(SHOOT_1[0], SHOOT_1[1], SHOOT_1[2])
                            + " in from the aim point, close to the anchor range.")
                .waitForTip(g).note(waitNote(g))
                .shootUp(SHOOT_1[0], SHOOT_1[1], SHOOT_1[2], 4).note(shootNote()), SHOOT_1, true, true, park, hide);
    }

    /**
     * The end of a route after its volley at {@code shot} (x, y, heading): straight off the rear wall first if asked, then park in the
     * LOADING ZONE, or (the HIDE twin) one straight leg to the corner above the zone.
     */
    private static AutoRoute.Builder finish(AutoRoute.Builder b, double[] shot, boolean exitBeforePark, boolean exitBeforeHide, Pose2 park, boolean hide) {
        if (hide ? exitBeforeHide : exitBeforePark) {
            b.driveConstant(shot[0], EXIT_Y, shot[2]).label("off the wall").note(exitNote());
        }
        if (hide) {
            return b.driveLinear(HIDE.x, HIDE.y, HIDE.headingDegrees()).gentleStop().label("to the corner").note(cornerLegNote(HIDE));
        }
        return b.driveLinear(park.x, park.y, park.headingDegrees()).label("to zone").note(zoneNote())
                .park(park.x, park.y, park.headingDegrees()).note(parkNote(park));
    }

    // ---- machinery: build a route in passes so the numbers in its text are right ----

    private static AutoRoute.Builder shell(String id, String title) {
        return AutoRoute.builder(id).partnerTipsFirst().title(title);
    }

    /**
     * Adds a PARK route and right after it its HIDE twin: the same plan, ending in the LOADING ZONE or in the corner above it.
     * {@code titleStart} ends with ", "; {@code does} holds steps 1-3; {@code parkStep} is step 4 of the PARK route.
     */
    private static void pair(List<AutoRoute> routes, String parkId, String hideId, String titleStart, String why, String does, String parkStep, String wrong, Plan plan) {
        routes.add(make(parkId, titleStart + "park", why, does + parkStep, wrong, plan, false));
        routes.add(make(hideId, titleStart + "hide in the corner above the LOADING ZONE",
                "THE HIDE TWIN of " + parkId + ": the same start, drive, wait and volley, but it ends in the corner above the LOADING ZONE instead of parking, so the partner "
                        + "has the whole zone. " + why, does + HIDE_STEP, wrong, plan, true));
    }

    /** Builds a route in three passes: a draft (finds the latest give-up time), the route with it, then the route with its description. */
    private static AutoRoute make(String id, String title, String why, String does, String wrong, Plan plan, boolean hide) {
        AutoRoute draft = plan.steps(shell(id, title), GameRules.AUTO_DURATION_SEC, hide).build();
        double giveUp = Math.floor(latestGiveUp(draft.analyze()) * 10.0) / 10.0;
        AutoRoute timed = plan.steps(shell(id, title), giveUp, hide).build();
        RouteAnalysis a = timed.analyze();
        String text = why + " " + readyText(a) + " " + partnerText(a, giveUp, hide) + " " + does + " " + pointsText(a, hide) + " " + secondTipText() + " " + wrong;
        String tile = TileGrid.nameAt(timed.startPose().x, timed.startPose().y);
        return plan.steps(shell(id, title).description(text).startTile(tile), giveUp, hide).build();
    }

    /** The route's WAIT_FOR_TIP step. */
    private static RouteAnalysis.StepInfo waitStep(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.WaitForTip) {
                return info;
            }
        }
        throw new IllegalStateException("a partner route needs a WAIT_FOR_TIP");
    }

    static double latestGiveUp(RouteAnalysis a) {
        return a.latestGiveUpSec(waitStep(a));
    }

    /** Route time (s) when the robot reaches its shooting pose and starts waiting. */
    private static double readySec(RouteAnalysis a) {
        return waitStep(a).startSec;
    }

    private static String readyText(RouteAnalysis a) {
        return String.format(Locale.ROOT, "READY: the robot is at its shooting pose %.1f s after AUTO starts, long before the partner's assumed tip (%.0f s), so the wait hides the drive: "
                + "where the robot starts does not change when the route ends, it changes how early we are ready (a partner that tips before %.1f s makes the robot shoot when it arrives, not sooner) and "
                + "how easy the robot is to place. The route ends at %.1f s.", readySec(a), a.partnerTipSec(), readySec(a), a.totalSeconds());
    }

    private static String partnerText(RouteAnalysis a, double giveUp, boolean hide) {
        return String.format(Locale.ROOT, "THE PARTNER MUST shoot into the audience cell of our HIVE until it tips (the cell holds our 3 staged NECTAR, so 3 POLLEN can tip it and 4 make it reliable), "
                + "done by about %.0f s: agree that time with the partner team before the match. A partner that tips as late as %.1f s still works, which is %.1f s of slack "
                + "over %.0f s. If the tip comes later than that, never comes, or the camera is not working, the robot gives up waiting at %.1f s, skips the volley and still leaves "
                + "and " + (hide ? "hides" : "parks") + ".", a.partnerTipSec(), a.latestPartnerTipSec(), a.partnerTipSlackSec(), a.partnerTipSec(), giveUp);
    }

    private static String pointsText(RouteAnalysis a, boolean hide) {
        String ours = hide ? String.format(Locale.ROOT, "OUR POINTS: LEAVE %d = %d (no PARK, on purpose: the robot hides out of the partner's way)", GameRules.LEAVE_POINTS, a.points())
                : String.format(Locale.ROOT, "OUR POINTS: LEAVE %d + PARK %d = %d", GameRules.LEAVE_POINTS, GameRules.PARK_POINTS, a.points());
        return ours + String.format(Locale.ROOT, " (the partner's tip is 20 points for the alliance, never counted as ours). Our 4 POLLEN are not wasted: "
                + "the cell that comes up is empty and needs 8, so they are 4 of the 8 and TELEOP starts with the second tip half done.");
    }

    private static String secondTipText() {
        return String.format(Locale.ROOT, "WHY NO SECOND TIP: our own tip needs 8 POLLEN landed in that cell, our 4 and 4 more. The 4 more need a FLOWER collect "
                + "and a second volley, and after a partner that tips at %.0f s that does not fit inside the %.0f s of AUTO. Real robots also land only about 60 percent "
                + "of their shots, so 8 landed out of 8 shot is unlikely. The safe alternative, which this route takes: bank 4, and take the sure 8 points. "
                + "The route " + FlowerRoutes.PARTNER_FLOWER_PARK + " does try it with a partner that tips by " + seconds(FlowerRoutes.PARTNER_FLOWER_TIP_SEC)
                + ": it banks 4, collects the rear FLOWER's 4 and fires them into the same cell.",
                BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC, GameRules.AUTO_DURATION_SEC);
    }

    static String waitNote(double giveUp) {
        return "Waits for the CAMERA to see the rear cell up and steady (0.5 s), never for a time. " + seconds(giveUp) + " on the route clock is the give-up time, the latest the rest "
                + "of the route allows rounded down to a tenth: a partner that tips later gets no volley from us, the robot skips it and goes on to LEAVE and PARK.";
    }

    private static String shootNote() {
        return "4 POLLEN into the empty cell do not tip it (it needs 8): they are banked for the second tip in TELEOP, so there is no spill here (G409).";
    }

    static String exitNote() {
        return "Straight away from the rear wall toward the open floor, keeping the heading, so the robot does not turn next to the FLOWER.";
    }

    /** The park note: how far the pose reaches into the zone (the smaller of the two overlaps) and how far off the wall it stands (QA21: touching any wall at the end of AUTO loses LEAVE; we keep LEAVE_WALL_MARGIN_IN, 1.5 in, as a safety gap). */
    static String parkNote(Pose2 park) {
        Rect bounds = Footprint.of(park).bounds();
        return String.format(Locale.ROOT, "Parks at the audience end of the LOADING ZONE, overlapping it by %.1f in (PARK needs %.0f), standing %.1f in off the wall "
                        + "so the LEAVE is kept too (QA21). %.1f in of the zone's length stays free at the rear end for the partner.",
                RouteCatalog.parkDepth(park.x, park.y, park.headingDegrees()), AutoPlanning.Checker.PARK_MIN_OVERLAP_IN, bounds.minX,
                FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - bounds.maxY);
    }

    /** The note of the leg into the hide corner. */
    static String cornerLegNote(Pose2 corner) {
        return "One straight leg west, below the rear FLOWER plate and above the LOADING ZONE (never in it, so a robot parked there is not touched), facing the rear wall at the end. "
                + "It brakes gently at the end, so it stops on the spot and not against the wall. " + HidePoses.rearCornerNote(corner);
    }

    static String zoneNote() {
        return "One straight leg over the open floor above the HIVE keep-out into the own LOADING ZONE, turning to face the park heading while it drives.";
    }

    static String seconds(double v) {
        return String.format(Locale.ROOT, "%.1f s", v);
    }

    static String oneDecimal(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }

    private static AllianceField redField() {
        return new AllianceField(new FieldModel(), Alliance.RED);
    }

    /** Distance in inches (one decimal) from the ball exit of a robot at this pose to the aim point of the RED REAR cell. */
    static String standoffText(double x, double y, double headingDeg) {
        CellSpec rear = redField().cell(Side.REAR);
        return oneDecimal(RouteShotGeometry.standoff(Pose2.ofDegrees(x, y, headingDeg), rear));
    }

    /** Aim point of the RED REAR cell, x and y (in). */
    private static double rearAimX() {
        return RouteShotGeometry.aimPoint(redField().cell(Side.REAR)).x;
    }

    private static double rearAimY() {
        return RouteShotGeometry.aimPoint(redField().cell(Side.REAR)).y;
    }

    /** Where the ball exit sits from the robot center at this heading, field x and y (in). */
    private static double launchOffsetX(double headingDeg) {
        return Pose2.ofDegrees(0.0, 0.0, headingDeg).fieldX(BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN);
    }

    private static double launchOffsetY(double headingDeg) {
        return Pose2.ofDegrees(0.0, 0.0, headingDeg).fieldY(BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN, BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN);
    }

    /** Gap (in) between the left edge of shooting pose 1 and the keep-out of the rear-wall FLOWER. */
    static double keepOutGap1() {
        Rect plate = redField().flowerPlate(1);
        return (SHOOT_1[0] - BioBuzzConstants.Robot.LEFT_EXTENT_IN) - (plate.maxX + AutoPlanning.Checker.FLOWER_KEEPOUT_MARGIN_IN);
    }

    /** Gap in inches between the right edge of shooting pose 1 and the center line. */
    static double centerGap1() {
        return FieldGeometry.CENTER_IN - (SHOOT_1[0] + BioBuzzConstants.Robot.RIGHT_EXTENT_IN);
    }

    /** Gap in inches between the front edge on the long drive east ({@link #ACROSS_Y}) and the plate of the rear-wall FLOWER. */
    private static double plateGapAcross() {
        Rect plate = redField().flowerPlate(1);
        return plate.minY - (ACROSS_Y + BioBuzzConstants.Robot.FRONT_EXTENT_IN);
    }
}
