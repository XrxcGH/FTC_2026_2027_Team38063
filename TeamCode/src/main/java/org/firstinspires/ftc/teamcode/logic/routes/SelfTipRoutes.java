package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;

/**
 * Routes where OUR robot shoots the first tip of the HIVE ({@link FirstTip#SELF}); partner-first routes are in {@link PartnerTipRoutes}.
 * To add one: write an entry in {@link #routes()} and run {@code tools/render-autos.sh}. Route ids must be unique.
 */
public final class SelfTipRoutes {
    public static final String ANCHOR_SHOOT_PARK = "self_anchor_shoot_park";
    public static final String ANCHOR_SHOOT_HIDE = "self_anchor_shoot_hide";
    public static final String SHOOT_SLIDE_OFF = "self_shoot_slide_off";
    public static final String SHOOT_ONLY = "self_shoot_only";
    public static final String LEAVE_PARK = "self_leave_park";
    public static final String LEAVE_HIDE = "self_leave_hide";
    public static final String GARDEN_CARRY_PARK = "self_garden_carry_park";
    public static final String GARDEN_CARRY_HIDE = "self_garden_carry_hide";
    public static final String GARDEN_REFILL_READY = "self_garden_refill_ready";
    public static final String REAR_BANK = "self_rear_bank_park";
    public static final String REAR_BANK_HIDE = "self_rear_bank_hide";

    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    // ---- starts and poses the routes share ----
    // Anchor start: front on the audience wall, centered on tile C1, 1 in beside the HIVE's line.
    // Keep every volley within 30 degrees of the cell direction: the validator does not check AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG.

    /** Front edge (wedge tips) on the audience wall, centered on tile C1. A shooting pose (40.1 in from the aim point): no drive before the volley. */
    static final Pose2 ANCHOR_START = Pose2.ofDegrees(TileGrid.centerX(2), FRONT, -90.0);
    /** Park at the audience end of the LOADING ZONE, facing +x (see {@link ParkPoses}). */
    static final Pose2 PARK_LOW = ParkPoses.LOW_FACING_FIELD;
    /**
     * Shooting pose at the rear cell: back toward it, 35.5 in from the aim point, a few degrees off its axis, clear of the rear FLOWER.
     * x 60.2: the whole robot stays 0.5 in or more left of the center line, also while it turns to aim and drives away (AUTO sides),
     * and while its heading still lags at the end of the half turn on the way here.
     * No route shoots at the rear cell from the LOADING ZONE: its opening is seen edge-on there.
     */
    static final Pose2 REAR_SHOT = Pose2.ofDegrees(60.2, 128.0, 90.0);

    /**
     * Robot x (in) at the GARDEN (CAD plan 2026-12-16): the side bumper 0.3 in off the red wall, so the wall-side wedge tip is outboard
     * of the corner POLLEN and funnels it in.
     */
    static final double GARDEN_ROBOT_X = 9.3;
    /** Robot y (in) at the GARDEN: the wedge tips Auto.GARDEN_FRONT_GAP_IN off the audience wall. */
    private static final double GARDEN_ROBOT_Y = FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN;
    /** Y (in) of the line-up pose in front of the GARDEN: the pick-up pose backed off Auto.INTAKE_LINEUP_STANDOFF_IN. */
    private static final double GARDEN_LINEUP_Y = GARDEN_ROBOT_Y + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
    /** The middle of the 4 GARDEN POLLEN (they lie along the audience wall). */
    static final double GARDEN_TARGET_X = (FieldGeometry.RED_GARDEN_POLLEN_X_IN[0]
            + FieldGeometry.RED_GARDEN_POLLEN_X_IN[FieldGeometry.RED_GARDEN_POLLEN_X_IN.length - 1]) / 2.0;
    /** Left corridor: robot center x (in); facing the audience, its left edge is 3.9 in clear of the HIVE keep-out (x 42.94). */
    static final double CORRIDOR_X = 30.0;
    /** Y (in) at which the robot slides along the audience wall: front edge 6.2 in off the wall, so a turn there stays inside the field. */
    static final double SLIDE_Y = 14.8;
    /**
     * Bezier control point (in) of the leg to the rear shot, 1 in below the straight line, so the path dips about 0.5 in (2026-12-09,
     * bumpers): the front-left corner turns just clear of the rear FLOWER plate's keep-out, and the right corner stays 0.5 in or more
     * off the center line on the simulated drive too.
     */
    private static final double REAR_SHOT_VIA_X = 47.0;
    private static final double REAR_SHOT_VIA_Y = 120.0;
    /** Y (in) the robot drops to below the rear shot before it curves to the LOADING ZONE (clear of the rear FLOWER). */
    private static final double REAR_EXIT_Y = 112.0;
    /**
     * Y (in) of the bend below the rear shot on the one curved leg to the hide corner: the front edge passes well below the
     * rear FLOWER plate's keep-out.
     */
    private static final double HIDE_EXIT_Y = 116.0;
    /** Hide pose after the anchor routes: the rear corner, still facing the audience wall, so no turn is needed (extra wall gap after the long leg). */
    static final Pose2 HIDE_FACING_AUDIENCE = HidePoses.longLegRearCorner(-90.0);
    /** Hide pose after the rear shot: the rear corner, still facing the rear wall, so no turn is needed (extra wall gap after the long route). */
    private static final Pose2 HIDE_FACING_REAR = HidePoses.longLegRearCorner(90.0);

    private SelfTipRoutes() {
    }

    // ---- numbers the texts quote, computed from the constants ----

    /** Distance in inches (one decimal) from the ball exit of a RED robot at this pose to the aim point of the AUDIENCE cell. */
    private static String audienceStandoff(double x, double y, double headingDeg) {
        return standoffText(Pose2.ofDegrees(x, y, headingDeg), Side.AUDIENCE);
    }

    /** Distance in inches (one decimal) from the ball exit of the robot at this pose to the aim point of the REAR cell. */
    private static String rearStandoff(Pose2 p) {
        return standoffText(p, Side.REAR);
    }

    private static String standoffText(Pose2 p, Side side) {
        CellSpec cell = new AllianceField(new FieldModel(), Alliance.RED).cell(side);
        return String.format(Locale.ROOT, "%.1f", RouteShotGeometry.standoff(p, cell));
    }

    /** The validator's standoff band in words, e.g. "33 to 43.0 in". */
    private static String bandText() {
        return String.format(Locale.ROOT, "%.0f to %.1f in", AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN, AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
    }

    /** Gap in inches (one decimal) between the front edge of the robot at {@link #REAR_SHOT} and the rear wall. */
    private static String rearWallGapText() {
        return oneDecimal(FieldGeometry.SIZE_IN - (REAR_SHOT.y + FRONT));
    }

    /** Gap (in) between the HIVE keep-out and the robot's left edge in the left corridor ({@link #CORRIDOR_X}), facing the audience. */
    private static double corridorGap() {
        return new AllianceField(new FieldModel(), Alliance.RED).hiveKeepOut().minX - (CORRIDOR_X + BioBuzzConstants.Robot.LEFT_EXTENT_IN);
    }

    /** A distance in inches with one decimal. */
    private static String oneDecimal(double inches) {
        return String.format(Locale.ROOT, "%.1f", inches);
    }

    /** Gap in inches (one decimal) between the left edge of the robot at {@link #REAR_SHOT} and the rear-wall FLOWER plate. */
    static String rearPlateGapText() {
        double plateRight = FieldGeometry.FLOWER_CENTERS_IN[1][0] + FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN / 2.0;
        return String.format(Locale.ROOT, "%.1f", (REAR_SHOT.x - BioBuzzConstants.Robot.LEFT_EXTENT_IN) - plateRight);
    }

    /**
     * Every route of this family, for RED (BLUE is the half turn). {@link #LEAVE_PARK} and {@link #LEAVE_HIDE} never shoot (broken-shooter
     * fallback, menu group NO SHOT). Every route that parks has a HIDE twin that ends in a free corner instead.
     * The FLOWER collects are in {@link FlowerRoutes}. A second tip of our own (8 more POLLEN) does not fit in 30 s.
     */
    public static List<AutoRoute> routes() {
        // Title groups: "TIP 1:" (we shoot the first tip) and "NO SHOT:". The menu order is set in RouteCatalog.MENU_ORDER.
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(anchorShootPark());
        routes.add(anchorShootHide());
        routes.add(shootSlideOff());
        routes.add(shootOnly());
        routes.add(leavePark());
        routes.add(leaveHide());
        routes.add(gardenCarryPark());
        routes.add(gardenCarryHide());
        routes.add(gardenRefillReady());
        routes.add(rearBank(false));
        routes.add(rearBank(true));
        return routes;
    }

    // ---- the pieces of a route ----

    static AutoRoute.Builder opening(String id, Pose2 s, String title, String description, String startNote) {
        return AutoRoute.builder(id).title(title).description(description).startTile(TileGrid.nameAt(s.x, s.y))
                .start(s.x, s.y, s.headingDegrees()).note(startNote);
    }

    /** The first volley, fired from the start itself (no drive first). */
    static AutoRoute.Builder firstVolley(AutoRoute.Builder b, Pose2 s) {
        return b.shootUp(s.x, s.y, s.headingDegrees(), 4)
                .note("The first tip. The UP cell holds 3 NECTAR, so 3 POLLEN can tip the HIVE (+20) and 4 make it reliable (3 tip only if the NECTAR sit right). "
                        + "If the 3rd already tips it, the camera stops the feeder only about 0.85 s later, so the 4th is probably launched too and spent: that is the WARN "
                        + "on this step, and it is fine. The robot fires from where it was put, with no drive first. Real teams land only about 6 shots in 10, so "
                        + "plan on this volley tipping the HIVE less than half of the time.");
    }

    /** Slides along the audience wall, then one straight leg up beside the HIVE into the LOADING ZONE, and parks at its audience end. */
    private static AutoRoute.Builder toTheZoneAndPark(AutoRoute.Builder b) {
        return b.driveConstant(CORRIDOR_X, SLIDE_Y, -90.0).label("along the wall")
                .note("Slides sideways along the audience wall with the front still toward it, " + oneDecimal(SLIDE_Y - FRONT)
                        + " in off the wall, until it is beside the left corridor (low, out of the spill zone of the cell that tipped).")
                .driveLinear(PARK_LOW.x, PARK_LOW.y, PARK_LOW.headingDegrees()).label("to the zone")
                .note("One straight leg up the left side of the field into the LOADING ZONE, turning to face +x while it drives (no stop to turn), "
                        + "well clear of the HIVE keep-out and of the red-wall FLOWER.")
                .park(PARK_LOW.x, PARK_LOW.y, PARK_LOW.headingDegrees())
                .note(parkLowNote());
    }

    /**
     * The HIDE ending of the anchor routes: slides along the audience wall like the park, backs straight up the left side
     * (still facing the audience wall, no turn) past the LOADING ZONE, then slides into the rear corner above the zone.
     */
    private static AutoRoute.Builder toTheCornerAndHide(AutoRoute.Builder b) {
        Pose2 hide = HIDE_FACING_AUDIENCE;
        return b.driveConstant(CORRIDOR_X, SLIDE_Y, -90.0).label("along the wall")
                .note("Slides sideways along the audience wall with the front still toward it, " + oneDecimal(SLIDE_Y - FRONT)
                        + " in off the wall, until it is beside the left corridor (low, out of the spill zone of the cell that tipped).")
                .driveConstant(CORRIDOR_X, hide.y, hide.headingDegrees()).label("up the side")
                .note("Backs straight up the left side of the field, still facing the audience wall (no turn): its HIVE-side edge stays " + oneDecimal(corridorGap())
                        + " in clear of the HIVE keep-out, and its wall-side edge passes " + oneDecimal(CORRIDOR_X - BioBuzzConstants.Robot.RIGHT_EXTENT_IN - FieldGeometry.RED_LOADING_ZONE_X_MAX_IN)
                        + " in beside the LOADING ZONE, so a robot parked there is not touched. It stops "
                        + oneDecimal(HidePoses.LONG_LEG_REAR_WALL_GAP_IN) + " in off the rear wall (" + oneDecimal(HidePoses.LONG_LEG_REAR_WALL_GAP_IN - HidePoses.WALL_GAP_IN) + " in more than after a short route: odometry drifts on this long leg).")
                .driveConstant(hide.x, hide.y, hide.headingDegrees()).speed(HidePoses.CORNER_SPEED).gentleStop().label("into the corner")
                .note("A short slow slide (half speed) into the corner, braking gently, so the robot stops on the spot and not against the wall. " + HidePoses.rearCornerNote(hide));
    }

    /** The note of a park at {@link #PARK_LOW}. */
    private static String parkLowNote() {
        return "Parks at the audience end of the LOADING ZONE, overlapping it by " + oneDecimal(ParkPoses.ZONE_OVERLAP_IN) + " in (PARK needs 3), the whole robot "
                + oneDecimal(PARK_LOW.x - BioBuzzConstants.Robot.REAR_EXTENT_IN) + " in off the red wall so the LEAVE is kept too "
                + "(touching ANY wall at the end of AUTO loses it, QA21). The rest of the zone stays free for the partner.";
    }

    /**
     * The words for the GARDEN wiggle, from Auto.GARDEN_WIGGLE_COUNT and GARDEN_WIGGLE_BACK_IN (so the text follows Kinetic); "" with no
     * wiggle.
     */
    static String gardenWiggleWords() {
        int n = BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT;
        double back = Math.min(BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN, BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN);
        String wait = oneDecimal(BioBuzzConstants.Auto.GARDEN_WALL_PAUSE_SEC);
        if (n <= 0 || back <= 0.0) {
            return " At the wall it waits " + wait + " s with the intake on.";
        }
        return " At the wall it waits " + wait + " s, then WIGGLES " + (n == 1 ? "once" : n + " times") + ", intake on: backs up " + oneDecimal(back)
                + " in and drives in again until it hits the wall (never past the pick-up spot), and waits " + wait + " s again, to knock the POLLEN off the wall into the intake.";
    }

    /** Lines up in front of the GARDEN, drives straight in and takes its 4 POLLEN (the wedges funnel the corner ones into the intake). */
    static AutoRoute.Builder takeTheGarden(AutoRoute.Builder b) {
        return b.driveConstant(GARDEN_ROBOT_X, GARDEN_LINEUP_Y, -90.0).label("line up in front of the GARDEN")
                .note("Drives to the spot IN FRONT of the GARDEN, facing the wall with the intake toward it: the front edge stops " + oneDecimal(GARDEN_LINEUP_Y - FRONT)
                        + " in off the wall, well above the 2.8 in POLLEN, so nothing touches them yet.")
                .intakeGarden(GARDEN_TARGET_X, FieldGeometry.RED_GARDEN_POLLEN_Y_IN, GARDEN_ROBOT_X, GARDEN_ROBOT_Y, -90.0,
                        BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN)
                .note("The 4 GARDEN POLLEN lie in a row along the wall. The robot drives STRAIGHT in, slowly, with the intake already on, until the wedge tips are "
                        + oneDecimal(BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN) + " in from the wall (the POLLEN then reach the intake)." + gardenWiggleWords()
                        + " Then it backs straight out to the spot in front (never sideways across the row: that knocks the POLLEN away). It takes "
                        + BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN + ": the side bumper is " + oneDecimal(GARDEN_ROBOT_X - BioBuzzConstants.Robot.RIGHT_EXTENT_IN)
                        + " in off the red wall, so the wall-side wedge pushes the corner POLLEN in too. Holding any POLLEN already, the intake stops early, so it never holds more than 4 (G407) and may take fewer.");
    }

    // ---- the HIDE twins: built twice, so the time in the text is the planned one ----

    /** The steps of a HIDE twin; the description is only known after a first build (it quotes the planned end time). */
    private interface Twin {
        AutoRoute.Builder steps(String description);
    }

    /** Builds a HIDE twin in two passes: once to plan its time, then with the description {@code intro} + the time + {@code rest}. */
    private static AutoRoute twin(Twin t, String intro, String rest) {
        double sec = t.steps("").build().analyze().totalSeconds();
        return t.steps(intro + " It ends at about " + String.format(Locale.ROOT, "%.0f", sec) + " s on the plan. " + rest).build();
    }

    /** The words every HIDE twin of the anchor routes uses for where it ends. */
    private static String rearCornerWords() {
        return "the corner above the LOADING ZONE (between the zone and the rear wall, against the red wall), " + HidePoses.wallGapsText(HIDE_FACING_AUDIENCE)
                + " and " + oneDecimal(HidePoses.zoneGap(HIDE_FACING_AUDIENCE)) + " in above the zone";
    }

    // ---- 1. TIP 1: anchor start, shoot 4, park ----

    private static AutoRoute anchorShootPark() {
        return toTheZoneAndPark(firstVolley(opening(ANCHOR_SHOOT_PARK, ANCHOR_START,
                "TIP 1: shoot 4 from the start, drive up the side corridor and park in the LOADING ZONE",
                "THE BASIC ROUTE. Put the robot with its front edge on the audience wall, centered on tile C1 (the placement words above). It already stands where it shoots "
                        + "from, so it fires the 4 pre-loads at once with no drive first, at the range where the team saw the shot work; that start saves about "
                        + "1.5 s against tile B1, which must drive to a shooting pose first. Then it slides along the wall, goes up the left corridor and parks in the LOWER half of the "
                        + "LOADING ZONE. POINTS: LEAVE 3 + PARK 5 + the HIVE tip 20 if the 4 shots land (3 can be enough) = 28 (8 if the tip does not happen). SPARE POLLEN: 1 in the volley "
                        + "(it makes the tip reliable and is probably spent, see the WARN). It needs no camera and no pick-up and is over in about 10 s. WHAT CAN GO WRONG: a shot misses (real teams land about "
                        + "6 in 10, so the tip fails about half of the time or more): the tip is missed and nothing tries again. THE PARTNER: "
                        + "it may park in the upper half of the zone; it must not shoot into our audience cell first.",
                anchorStartNote()), ANCHOR_START)).build();
    }

    /** The start note of the anchor routes that shoot from it. */
    private static String anchorStartNote() {
        return "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1 (1 in beside the HIVE's "
                + "line). Chosen because it is a shooting pose already (the ball leaves " + audienceStandoff(ANCHOR_START.x, ANCHOR_START.y, ANCHOR_START.headingDegrees()) + " in from the aim point, inside the "
                + bandText() + " band, almost straight at the cell) and easy to place by the tiles.";
    }

    // ---- 2. TIP 1: anchor start, shoot 4, hide in the rear corner (the HIDE twin of route 1) ----

    private static AutoRoute anchorShootHide() {
        return twin(new Twin() {
            @Override
            public AutoRoute.Builder steps(String description) {
                return toTheCornerAndHide(firstVolley(opening(ANCHOR_SHOOT_HIDE, ANCHOR_START,
                        "TIP 1: shoot 4 from the start, back up the side corridor and hide in the corner above the LOADING ZONE",
                        description, anchorStartNote()), ANCHOR_START));
            }
        }, "THE BASIC ROUTE THAT KEEPS OUT OF THE WAY (the HIDE twin of the basic route). The same start and volley: the 4 pre-loads at once from the anchor start. "
                        + "Then, instead of parking, it slides along the wall, backs straight up the left corridor (it never turns) and stops in " + rearCornerWords()
                        + ", so the partner has the whole LOADING ZONE.",
                "POINTS: LEAVE 3 + the HIVE tip 20 if the 4 shots land (3 can be enough) = 23; no PARK. SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). "
                        + "It needs no camera and no pick-up. WHAT CAN GO WRONG: the tip is missed and nothing tries again. THE PARTNER: it may use the whole LOADING ZONE.");
    }

    // ---- 3. TIP 1: anchor start, shoot 4, slide off the wall (no park) ----

    private static AutoRoute shootSlideOff() {
        return firstVolley(opening(SHOOT_SLIDE_OFF, ANCHOR_START,
                "TIP 1: shoot 4 from the start and slide off the wall (no park, stays out of the LOADING ZONE)",
                "THE SHORTEST ROUTE. The same start and the same first volley as the basic route (front on the audience wall centered on tile C1, 4 pre-loads fired at once), then "
                        + "it slides sideways along the wall to the left corridor, ending " + oneDecimal(SLIDE_Y - FRONT) + " in off the wall, and stops there: LEAVE only. Use it when you do not trust a long drive. "
                        + "It is over in about 7.5 s, so the robot is free for TELEOP at once. POINTS: LEAVE 3 + the HIVE tip 20 if the 4 "
                        + "shots land (3 can be enough) = 23 (3 if the tip does not happen). SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). WHAT CAN GO WRONG: the tip is missed and nothing tries "
                        + "again; no PARK (5 points). THE PARTNER: it may take the whole LOADING ZONE.",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1. The same start as the basic route: "
                        + "a shooting pose, so no drive comes before the volley."), ANCHOR_START)
                .driveConstant(CORRIDOR_X, SLIDE_Y, -90.0).label("off the wall")
                .note("Slides sideways along the audience wall, ending " + oneDecimal(SLIDE_Y - FRONT) + " in off it: the whole robot is more than 1.5 in off every wall, so the LEAVE is claimed. The robot is "
                        + "far below the cell that tipped by then, outside its spill zone (the rear edge is " + oneDecimal(SLIDE_Y + BioBuzzConstants.Robot.REAR_EXTENT_IN) + " in out, the zone starts 30.7 in out).")
                .build();
    }

    // ---- 4. TIP 1: anchor start, shoot 4, stay put ----

    private static AutoRoute shootOnly() {
        return firstVolley(opening(SHOOT_ONLY, ANCHOR_START,
                "TIP 1: shoot 4 from the start and do not move (the drive or the odometry cannot be trusted)",
                "THE NO-DRIVE FALLBACK. Use it only when the drive base or the odometry (the Pinpoint) is broken or not trusted, so you do not want the robot to move at all. The robot "
                        + "stands where it is put (front on the audience wall, centered on tile C1), fires the 4 pre-loads and stops: nothing in the route depends on where it thinks it is "
                        + "after the start, so only the placement matters. It is over in about 6 s. POINTS: the HIVE tip 20 if the 4 shots land (3 can be enough; 0 if not). No LEAVE: the robot ends "
                        + "touching the audience wall (QA21 takes the LEAVE away from a robot that touches any wall at the end), and no PARK. SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). "
                        + "WHAT CAN GO WRONG: the tip is missed and nothing tries again; it gives up 8 points that a working robot would take (see the basic route). THE PARTNER: it may take "
                        + "the whole LOADING ZONE; keep clear of the audience cell's spill (it falls in front of the HIVE) while the POLLEN fall, about "
                        + oneDecimal(GameRules.TIP_FALL_WINDOW_SEC) + " s after the tip.",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1: a shooting pose, so the robot fires "
                        + "where it stands, with nothing to drive."), ANCHOR_START)
                .build();
    }

    // ---- 5. NO SHOT: anchor start, leave and park ----

    /** The start note of the routes that never shoot from the anchor start. */
    private static String leaveStartNote() {
        return "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1: the same start as the basic route. It is not used for a shot here; it is kept because this start is "
                + "already checked and easy to place.";
    }

    private static AutoRoute leavePark() {
        return toTheZoneAndPark(opening(LEAVE_PARK, ANCHOR_START,
                "NO SHOT: drive up the side corridor and park in the LOADING ZONE (the shooter is broken)",
                "THE BROKEN-SHOOTER FALLBACK. Use it when the shooter or the flywheel cannot be trusted: the robot never shoots, never uses the camera and picks nothing up. It stands "
                        + "where the basic route starts (front on the audience wall, centered on tile C1), slides along the wall, goes up the left corridor and parks in the LOWER half "
                        + "of the LOADING ZONE, the same drive as the basic route. It is over in about 4 s. POINTS: LEAVE 3 + PARK 5 = 8; no HIVE tip. SPARE POLLEN: none, nothing is "
                        + "fired, so the robot keeps its 4 pre-loads (never more than 4 held, G407). WHAT CAN GO WRONG: it gives up the 20 points of the tip; it needs a working drive base and "
                        + "odometry (the Pinpoint). THE PARTNER: it may park in the upper half of the zone, and it may shoot the first tip itself.",
                leaveStartNote())).build();
    }

    // ---- 6. NO SHOT: anchor start, hide in the rear corner (the HIDE twin of route 5) ----

    private static AutoRoute leaveHide() {
        return twin(new Twin() {
            @Override
            public AutoRoute.Builder steps(String description) {
                return toTheCornerAndHide(opening(LEAVE_HIDE, ANCHOR_START,
                        "NO SHOT: back up the side corridor and hide in the corner above the LOADING ZONE (the shooter is broken)",
                        description, leaveStartNote()));
            }
        }, "THE BROKEN-SHOOTER FALLBACK THAT KEEPS OUT OF THE WAY (the HIDE twin of the no-shooting park route). The robot never shoots, never uses the camera and picks "
                        + "nothing up. From the basic route's start it slides along the wall, backs straight up the left corridor (it never turns) and stops in " + rearCornerWords() + ".",
                "POINTS: LEAVE 3; no PARK, no HIVE tip. SPARE POLLEN: none, nothing is fired, so the robot keeps its 4 pre-loads (never more than 4 held, G407). WHAT CAN GO WRONG: it needs a working drive base "
                        + "and odometry (the Pinpoint). THE PARTNER: it may use the whole LOADING ZONE and shoot the first tip itself.");
    }

    // ---- 7. TIP 1: anchor start, shoot 4, take the GARDEN, park with 4 ----

    /** The start note of the anchor routes that are not the basic route. */
    private static String sameStartNote() {
        return "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1: the same start as the basic route, "
                + "a shooting pose, so the first volley needs no drive.";
    }

    private static AutoRoute gardenCarryPark() {
        return toTheZoneAndPark(takeTheGarden(firstVolley(opening(GARDEN_CARRY_PARK, ANCHOR_START,
                "TIP 1: shoot 4, take the 4 GARDEN POLLEN and park in the LOADING ZONE with them",
                "POLLEN FOR TELEOP. From the anchor start (front on the audience wall, centered on tile C1) the robot fires the 4 pre-loads at once, drives 49 in along the "
                        + "wall to a spot in front of the GARDEN, drives straight in and takes all 4 of its POLLEN, goes up the left corridor and parks in the lower half of the LOADING ZONE holding them, so TELEOP starts with "
                        + "4 POLLEN loaded. POINTS: LEAVE 3 + PARK 5 + the tip 20 if the 4 shots land (3 can be enough) = 28; the GARDEN POLLEN score nothing in AUTO. SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). "
                        + "It is over in about 18 s, so about 12 s are left: a slow GARDEN pick-up does not hurt. WHAT CAN GO WRONG: it "
                        + "does not shoot again, so a missed tip stays missed; if the feeder did stop in time the robot still holds 1 POLLEN and the intake must stop at 3 (never more "
                        + "than 4 held, G407). THE PARTNER: the GARDEN is ours alone; the partner may park in the upper half of the zone.",
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1: a shooting pose already."), ANCHOR_START))).build();
    }

    // ---- 8. TIP 1: anchor start, shoot 4, take the GARDEN, hide in the GARDEN corner (the HIDE twin of route 7) ----

    private static AutoRoute gardenCarryHide() {
        final Pose2 hide = HidePoses.AUDIENCE_CORNER;
        return twin(new Twin() {
            @Override
            public AutoRoute.Builder steps(String description) {
                return takeTheGarden(firstVolley(opening(GARDEN_CARRY_HIDE, ANCHOR_START,
                        "TIP 1: shoot 4, take the 4 GARDEN POLLEN, then hide in the GARDEN corner",
                        description, sameStartNote()), ANCHOR_START))
                        .driveConstant(hide.x, hide.y, hide.headingDegrees()).gentleStop().label("hide in the corner")
                        .note("A short slide into the corner the GARDEN POLLEN came from, braking gently, still facing the audience wall: the whole robot ends " + oneDecimal(HidePoses.WALL_GAP_IN)
                                + " in off the red wall and " + oneDecimal(HidePoses.AUDIENCE_GAP_IN) + " in off the audience wall (above any POLLEN left in the row), so the LEAVE "
                                + "is kept (QA21), and it is far from the LOADING ZONE and the HIVE. No PARK (5 points less), on purpose.");
            }
        }, "THE GARDEN ROUTE THAT KEEPS OUT OF THE WAY (the HIDE twin of the GARDEN-and-park route). The same start, volley and GARDEN pick-up: the anchor start fires the 4 "
                        + "pre-loads at once, the robot lines up in front of the GARDEN, drives straight in and takes its 4 POLLEN. Then, instead of driving to the LOADING ZONE, it "
                        + "slides into the empty GARDEN corner (the nearest free corner) and stops there, " + oneDecimal(HidePoses.WALL_GAP_IN) + " in off the red wall and "
                        + oneDecimal(HidePoses.AUDIENCE_GAP_IN) + " in off the audience wall, holding the 4 POLLEN for TELEOP.",
                "Use it when the partner needs the whole LOADING ZONE or the corridor. POINTS: LEAVE 3 + the tip 20 if the 4 shots land (3 can be enough) = 23; "
                        + "no PARK. SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). WHAT CAN GO WRONG: it does not shoot again, so a missed tip "
                        + "stays missed; if the feeder did stop in time the robot still holds 1 POLLEN and the intake must stop at 3 (never more than 4 held, G407). "
                        + "THE PARTNER: it may use the whole LOADING ZONE.");
    }

    // ---- 9. TIP 1: anchor start, shoot 4, take the GARDEN, wait loaded at the shooting spot ----

    private static AutoRoute gardenRefillReady() {
        return takeTheGarden(firstVolley(opening(GARDEN_REFILL_READY, ANCHOR_START,
                "TIP 1: shoot 4, take the 4 GARDEN POLLEN, then wait loaded 6 in off the wall at the shooting spot (no park)",
                "A LOADED ROBOT AT THE SHOOTING SPOT. The anchor start fires the 4 pre-loads, the robot takes the 4 GARDEN POLLEN and comes back to the spot it shot from, " + oneDecimal(SLIDE_Y - FRONT) + " in off the wall "
                        + "(still " + audienceStandoff(ANCHOR_START.x, SLIDE_Y, -90.0) + " in from the audience cell: still a shooting pose) and stops there: LEAVE, no PARK, no second volley in AUTO. At the start of TELEOP the robot is loaded "
                        + "and aimed: if the first volley did not tip the HIVE (the audience cell is still UP) the drivers can fire at once; if it did, the REAR cell is the UP one and they "
                        + "drive round. It needs no camera in AUTO. POINTS: LEAVE 3 + the tip 20 if the 4 shots land "
                        + "(3 can be enough) = 23. SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). WHAT CAN GO WRONG: it gives up the PARK (5) and the second chance in AUTO; the volley is not "
                        + "taken until TELEOP starts, after the 8 s pause in which no robot may move (G403). THE PARTNER: it may use the whole LOADING ZONE.",
                sameStartNote()), ANCHOR_START))
                .driveLinear(ANCHOR_START.x, SLIDE_Y, -90.0).label("back to the shot")
                .note("Back to the spot of the first volley but " + oneDecimal(SLIDE_Y - FRONT) + " in off the wall: the whole robot is more than 1.5 in off every wall (LEAVE), and the ball would leave " + audienceStandoff(ANCHOR_START.x, SLIDE_Y, -90.0) + " in from the "
                        + "audience cell's aim point, inside the " + bandText() + " band, straight at it.")
                .build();
    }

    // ---- 10 and 11. TIP 1: anchor start, shoot 4, GARDEN, drive round to the rear cell and bank, then park (or hide: its HIDE twin) ----

    /** Spare time (s) a bank volley must leave inside the time budget; a bigger volley that leaves less is not planned. */
    static final double BANK_SPARE_SEC = 0.2;

    /** A route with a bank volley of {@code shots} POLLEN at the rear cell (the rest stay in the robot). */
    interface Bank {
        AutoRoute build(int shots);
    }

    /**
     * POLLEN the bank volley fires: the first of {@code tries} whose route still ends {@link #BANK_SPARE_SEC} or more inside the time
     * budget; the last one if none does (the validator then says why).
     */
    static int bankShots(Bank bank, int... tries) {
        for (int n : tries) {
            if (bank.build(n).analyze().totalSeconds() <= RouteAnalysis.timeBudgetSec() - BANK_SPARE_SEC + 1e-9) {
                return n;
            }
        }
        return tries[tries.length - 1];
    }

    /** "fires all 4" or "fires 3 and keeps 1 for TELEOP": the bank volley in words. */
    static String bankWords(int shots, int held) {
        return shots >= held ? "fires all " + held : "fires " + shots + " and keeps " + (held - shots) + " for TELEOP (all " + held + " do not fit in the time)";
    }

    /**
     * From low in the left corridor ({@link #CORRIDOR_X}): backwards up the corridor past the HIVE, across above it to {@link #REAR_SHOT}
     * and the bank volley of {@code shots} ({@link #rearBankVolley}).
     */
    static AutoRoute.Builder upToTheRearBank(AutoRoute.Builder b, int shots, int held) {
        b.driveReverseTangent(CORRIDOR_X, 112.0).label("up the left corridor")
                .note("Backwards up the left corridor, past the HIVE (the left edge " + oneDecimal(corridorGap()) + " in clear of its keep-out) and above it, out of the spill zone of the cell that tipped (it has been clear for a long time).")
                .driveLinear(REAR_SHOT.x, REAR_SHOT.y, REAR_SHOT.headingDegrees()).via(REAR_SHOT_VIA_X, REAR_SHOT_VIA_Y).label("to the rear shot")
                .note("Across above the HIVE to the rear cell's shooting pose, turning to face the rear wall with the back toward the HIVE; the leg bends a little low, so the front corner "
                        + "turns just clear of the plate's keep-out. At the end the robot's left edge is " + rearPlateGapText() + " in clear of the rear-wall FLOWER's plate (x 44 to 50.3).");
        return rearBankVolley(b, shots, held);
    }

    /** The bank volley of {@code shots} at {@link #REAR_SHOT} while holding {@code held} (camera-gated: only after the camera has seen the rear cell UP and steady). */
    static AutoRoute.Builder rearBankVolley(AutoRoute.Builder b, int shots, int held) {
        return b.shootUp(REAR_SHOT.x, REAR_SHOT.y, REAR_SHOT.headingDegrees(), shots)
                .note("THE BANK. After our own tip the REAR cell is the one that is UP, and it is empty, so these " + shots + " POLLEN do not tip it (it needs 8): they wait in it for TELEOP. "
                        + "The robot holds " + held + " and " + bankWords(shots, held) + ". It fires ONLY after its camera has seen the rear cell UP and steady (0.5 s). With no camera, or if our first volley did not tip the HIVE (then the audience cell is "
                        + "still the UP one), the volley is skipped and the robot just stays here with the " + held + " POLLEN. From this pose the ball leaves " + rearStandoff(REAR_SHOT) + " in from the cell's aim point, a few degrees off "
                        + "its axis.");
    }

    /** After the bank: one curved drive down and round the top of the HIVE keep-out to {@code park}, then park. */
    static AutoRoute.Builder parkAfterTheRearBank(AutoRoute.Builder b, Pose2 park, String parkNote) {
        return b.driveLinear(park.x, park.y, park.headingDegrees()).via(REAR_SHOT.x, REAR_EXIT_Y).label("to the zone")
                .note("One curved leg: first straight down, away from the rear FLOWER, then round the top of the HIVE keep-out into the LOADING ZONE, turning to the park heading on the way.")
                .park(park.x, park.y, park.headingDegrees())
                .note(parkNote);
    }

    /**
     * After a volley at {@link #REAR_SHOT}: one curved leg down off the rear wall and west into the corner above the LOADING ZONE
     * ({@link #HIDE_FACING_REAR}), no stop between. Its lowest point stays above the rear cell's spill zone, so it also works right after a tip there.
     */
    static AutoRoute.Builder hideAfterTheRearBank(AutoRoute.Builder b) {
        Pose2 corner = HIDE_FACING_REAR;
        return b.driveConstant(corner.x, corner.y, corner.headingDegrees()).via(REAR_SHOT.x, HIDE_EXIT_Y).gentleStop().label("to the corner")
                .note("One curved leg, facing the rear wall: first down, away from the rear wall, then west below the rear FLOWER plate "
                        + "and above the LOADING ZONE. It brakes gently at the end, so it stops on the spot and not against the wall, with extra room "
                        + "(odometry drifts over this long route). " + HidePoses.rearCornerNote(corner));
    }

    /** The bank route up to its second volley at the rear cell; {@code hide} only changes the id, title and description. */
    private static AutoRoute.Builder rearBankToSecondVolley(boolean hide, String description, int shots) {
        int held = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
        return upToTheRearBank(fromTheGardenToTheCorridor(takeTheGarden(firstVolley(opening(hide ? REAR_BANK_HIDE : REAR_BANK, ANCHOR_START,
                hide ? "TIP 1: shoot 4, take the GARDEN, drive round the HIVE, shoot " + shots + " into the cell that came up, hide in the corner above the LOADING ZONE"
                        : "TIP 1: shoot 4, take the GARDEN, drive round the HIVE, shoot " + shots + " into the cell that came up, park",
                description,
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1: the same start as the basic route, "
                        + "a shooting pose. A start nearer the GARDEN saves only 0.3 s on this route, so the easy start is used."), ANCHOR_START))), shots, held);
    }

    /** From the spot in front of the GARDEN along the audience wall to the bottom of the left corridor, still facing the wall. */
    static AutoRoute.Builder fromTheGardenToTheCorridor(AutoRoute.Builder b) {
        return b.driveConstant(CORRIDOR_X, 22.0, -90.0).label("along the wall")
                .note("From the spot in front of the GARDEN along the audience wall to the left corridor.");
    }

    /** The whole bank route with a bank volley of {@code shots}. */
    private static AutoRoute.Builder rearBankSteps(boolean hide, String description, int shots) {
        AutoRoute.Builder b = rearBankToSecondVolley(hide, description, shots);
        return hide ? hideAfterTheRearBank(b) : parkAfterTheRearBank(b, PARK_LOW, parkLowNote());
    }

    private static AutoRoute rearBank(final boolean hide) {
        int held = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
        final int shots = bankShots(new Bank() {
            @Override
            public AutoRoute build(int n) {
                return rearBankSteps(hide, "", n).build();
            }
        }, held, held - 1);
        String kept = shots < held ? " It keeps " + (held - shots) + " for TELEOP: a bank of all " + held + " would end less than "
                + oneDecimal(BANK_SPARE_SEC) + " s inside the time budget." : "";
        if (!hide) {
            return rearBankSteps(false, "BANK FOR THE SECOND TIP. After our own tip the OTHER (rear) cell comes up and holds no NECTAR, so it needs 8 POLLEN (two volleys of 4); there is no time for both in "
                            + "AUTO, but the GARDEN's " + held + " can be put in, so TELEOP needs only " + (8 - shots) + " more (POLLEN left in a cell are worth 2 each at the end of the match if nothing tips them). The robot "
                            + "fires the 4 pre-loads from the anchor start (the tip), takes the " + held + " GARDEN POLLEN, drives up the left corridor and across above the HIVE to the REAR cell's "
                            + "shooting pose (" + rearStandoff(REAR_SHOT) + " in from it, a few degrees off its axis, " + rearWallGapText() + " in off the rear wall) and " + bankWords(shots, held) + " there ONLY after "
                            + "its camera has seen that cell UP and steady." + kept + " Then one curved drive takes it to the audience end of the LOADING ZONE, where it parks. "
                            + "POINTS: LEAVE 3 + PARK 5 + the tip 20 if the 4 first shots land (3 can be enough) = 28; the " + shots + " banked POLLEN score "
                            + "nothing in AUTO. SPARE POLLEN: 1 in the volley (it makes the tip reliable and is probably spent). WHAT CAN GO WRONG: it works only if the first volley tipped the HIVE (about half of the time): "
                            + "otherwise the rear cell never comes up, the camera never sees it, and the robot just stands there with " + held + " POLLEN (the robot still parks); "
                            + "it ends at about " + String.format(Locale.ROOT, "%.0f", rearBankSteps(false, "", shots).build().analyze().totalSeconds())
                            + " s on the plan, little time to spare: a slow robot may lose the PARK. THE PARTNER: if the partner ALSO shoots into "
                            + "the rear cell, our POLLEN only help; keep out of its way in the corridor; it parks at the audience end of the zone, so 16 in of the zone stay free.", shots)
                    .build();
        }
        final Pose2 corner = HIDE_FACING_REAR;
        return twin(new Twin() {
            @Override
            public AutoRoute.Builder steps(String description) {
                return rearBankSteps(true, description, shots);
            }
        }, "BANK FOR THE SECOND TIP, THEN KEEP OUT OF THE WAY (the HIDE twin of the bank route). The same start, first volley, GARDEN pick-up of " + held + " and bank volley at the REAR cell "
                        + "(" + rearStandoff(REAR_SHOT) + " in from it, fired ONLY after the camera has seen that cell UP and steady; it " + bankWords(shots, held) + ")." + kept
                        + " Then, instead of parking, it drives in one curve down "
                        + "off the rear wall and west to the corner above the LOADING ZONE, still facing the rear wall, brakes gently and stops there " + HidePoses.wallGapsText(corner)
                        + ", so the partner has the whole LOADING ZONE.",
                "POINTS: LEAVE 3 + the tip 20 if the 4 first shots land (3 can be enough) = 23; no PARK; the " + shots + " banked POLLEN score nothing in AUTO. SPARE POLLEN: 1 in the first volley. "
                        + "WHAT CAN GO WRONG: it works only if the first volley tipped the HIVE (about half of the time): otherwise the camera never sees the rear cell come up, the volley "
                        + "is skipped and the robot still hides. THE PARTNER: it may use the whole LOADING ZONE.");
    }
}
