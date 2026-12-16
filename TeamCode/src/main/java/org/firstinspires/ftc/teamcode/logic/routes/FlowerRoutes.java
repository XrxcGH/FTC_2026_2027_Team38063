package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The FLOWER routes: a FLOWER collect after our first tip (menu group TIP 1) and one after the partner's tip (TIP 2), each with a
 * PARK ending and a HIDE twin. The robot comes EMPTY and COLLECTS the FLOWER's 4 POLLEN with the shovel ({@link FlowerCollectPlan}),
 * then fires them at the rear cell when that fits in the time. The route ids still say "release" (the old wheel release), so saved
 * picks keep working. Route ids must be unique. Run {@code tools/render-autos.sh} after a change.
 */
public final class FlowerRoutes {
    public static final String FLOWER_RELEASE_PARK = "self_flower_release_park";
    public static final String FLOWER_RELEASE_HIDE = "self_flower_release_hide";
    public static final String PARTNER_FLOWER_PARK = "partner_shoot_flower_park";
    public static final String PARTNER_FLOWER_HIDE = "partner_shoot_flower_hide";
    /** Partner tip time (s) the partner FLOWER routes assume: early, so the volley, the FLOWER collect, the second volley and the end fit in 30 s (the other routes assume 12 s). */
    public static final double PARTNER_FLOWER_TIP_SEC = 5.0;

    /** FLOWER indexes in {@code FieldGeometry.FLOWER_CENTERS_IN}: the red-wall one and the rear-wall one (both ours). */
    private static final int RED_WALL_FLOWER = 0;
    private static final int REAR_WALL_FLOWER = 1;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    /** Park after the red-wall FLOWER: front toward the red wall. */
    private static final Pose2 PARK_FACING_WALL = ParkPoses.LOW_FACING_WALL;
    /** Start of the partner FLOWER routes: front edge on the rear wall, left edge on the A6/B6 seam: the straight start nearest the rear FLOWER. */
    private static final Pose2 B6_START = Pose2.ofDegrees(PartnerTipRoutes.REAR_WALL_START_X, PartnerTipRoutes.REAR_WALL_FRONT_ON_Y, 90.0);
    /** The collect spot at the rear FLOWER: centered on it, facing the rear wall, the shovel goes out here. */
    static final Pose2 REAR_FLOWER_LINE_UP = collect(REAR_WALL_FLOWER).spot;
    /**
     * Shooting pose next to the rear FLOWER for the routes that wait for a tip there: the rear bank spot of the TIP 1 routes, right of the
     * FLOWER, inside the range band, turned to aim straight at the rear cell (about 86.5 deg), so the camera need not turn after the wait
     * and the gate may open while the robot waits still. The FLOWER's own centerline is too close to the cell and too far off its
     * axis, so the robot drives down and over between the volley and the collect ({@link #REAR_SHOT_BEND_Y}).
     */
    static final Pose2 REAR_FLOWER_SHOT = aimedAtTheRearCell(SelfTipRoutes.REAR_SHOT);
    /** Where the robot is after the red-wall FLOWER collect (it backs straight out to here). */
    private static final Pose2 RED_FLOWER_RETREAT = collect(RED_WALL_FLOWER).clear;
    /** Hide pose after the red-wall FLOWER when there is no second volley: the rear corner, still facing the red wall. */
    private static final Pose2 HIDE_FACING_WALL = HidePoses.longLegRearCorner(180.0);
    /** Hide pose after the rear shot: the rear corner, facing the rear wall (extra wall gap after the long route). */
    private static final Pose2 HIDE_FACING_REAR = HidePoses.longLegRearCorner(90.0);
    /** Y (in) the TIP 1 FLOWER routes drive up the left corridor to before they go across to the rear shot. */
    private static final double CORRIDOR_TOP_Y = 112.0;
    /**
     * Y (in) of the bend below {@link #REAR_FLOWER_SHOT} on every leg to or from it: the front stays below the rear FLOWER plate's
     * keep-out until the robot's left edge is past the plate, then rises straight into the shot.
     */
    static final double REAR_SHOT_BEND_Y = 120.0;

    private FlowerRoutes() {
    }

    /** {@code p} turned on the spot until the shooter points at the rear cell's aim point (RED frame). */
    private static Pose2 aimedAtTheRearCell(Pose2 p) {
        AllianceField f = new AllianceField(new FieldModel(), Alliance.RED);
        Point2 aim = RouteShotGeometry.aimPoint(f.cell(f.initialUpSide().opposite()));
        Pose2 aimed = p;
        for (int i = 0; i < 30; i++) {      // the launch point moves a little with the heading
            Point2 l = RouteShotGeometry.launchPoint(aimed);
            aimed = new Pose2(p.x, p.y, Math.atan2(l.y - aim.y, l.x - aim.x));      // back toward the aim point
        }
        return aimed;
    }

    /** The collect plan at one of our FLOWERs (RED frame). */
    private static FlowerCollectPlan collect(int flower) {
        return FlowerCollectPlan.plan(new AllianceField(new FieldModel(), Alliance.RED), flower);
    }

    /** Every FLOWER route, written for RED (BLUE is the half turn). */
    public static List<AutoRoute> routes() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(flowerRelease(false));
        routes.add(flowerRelease(true));
        routes.add(partnerFlower(false));
        routes.add(partnerFlower(true));
        return routes;
    }

    // ---- 1 and 2. TIP 1: anchor start, shoot 4 (first tip), collect the red-wall FLOWER, bank its 4 at the rear cell, park (or hide) ----

    private static AutoRoute flowerRelease(final boolean hide) {
        final int held = GameRules.FLOWER_POLLEN;
        // the bank volley only if the whole route still ends inside the time budget with spare; else it parks (hides) holding 4
        int shots = SelfTipRoutes.bankShots(new SelfTipRoutes.Bank() {
            @Override
            public AutoRoute build(int n) {
                return flowerRelease(hide, n, "");
            }
        }, held, 0);
        double sec = flowerRelease(hide, shots, "").analyze().totalSeconds();
        String plan = shots > 0
                ? "Then it backs straight out, drives up the left corridor beside the HIVE and across above it to the REAR cell's shooting pose ("
                        + PartnerTipRoutes.standoffText(SelfTipRoutes.REAR_SHOT.x, SelfTipRoutes.REAR_SHOT.y, SelfTipRoutes.REAR_SHOT.headingDegrees()) + " in from it) and fires the "
                        + shots + " FLOWER POLLEN there ONLY after its camera has seen that cell UP and steady (our tip brought it up; it is empty, so they do not tip it: "
                        + "a bank for the second tip in TELEOP). With no camera, or if our first volley did not tip the HIVE, the volley is skipped and the robot keeps the 4. "
                : "Then it keeps the 4 POLLEN for TELEOP: a second volley at the rear cell does not fit in the time budget. ";
        String ending = hide
                ? (shots > 0 ? "Last it drives straight down off the rear wall and west into the corner above the LOADING ZONE, still facing the rear wall, and stops there "
                        + HidePoses.wallGapsText(HIDE_FACING_REAR) : "Then it backs straight out, drives off the red wall, up wide of the FLOWER and the LOADING ZONE and into "
                        + "the corner above the zone, still facing the red wall, and stops there " + HidePoses.wallGapsText(HIDE_FACING_WALL))
                        + ", out of the partner's way. POINTS: LEAVE 3 + the tip 20 if the volley tips the HIVE = 23 (no PARK, on purpose); "
                : (shots > 0 ? "Last one curved drive takes it down to the lower half of the LOADING ZONE, where it parks front toward the red wall. "
                        : "Then it backs straight out, drives up wide of the FLOWER and parks in the lower half of the LOADING ZONE, front toward the red wall. ")
                        + "POINTS: LEAVE 3 + PARK 5 + the tip 20 if the volley tips the HIVE = 28; ";
        String description = (hide ? "THE FLOWER COLLECT THAT KEEPS OUT OF THE WAY (the HIDE twin of the FLOWER-and-park route). " : "THE FLOWER COLLECT. ")
                + "From the anchor start the robot fires the 4 pre-loads (the first tip; the camera stops the feeder when it sees "
                + "the tip), slides along the audience wall and goes up beside the red wall to the red-wall FLOWER. It stands centered in front of it, facing the wall, and "
                + collectText() + ". " + plan + ending
                + (shots > 0 ? "the banked POLLEN score nothing in AUTO. " : "the collected POLLEN score nothing in AUTO. ")
                + "It ends at about " + String.format(Locale.ROOT, "%.0f", sec) + " s on the plan. WHAT TO WATCH: does the shovel bring all 4 in, does the front stay off the FLOWER plate, "
                + "how long the collect really takes.";
        return flowerRelease(hide, shots, description);
    }

    private static AutoRoute flowerRelease(boolean hide, int shots, String description) {
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[RED_WALL_FLOWER];
        Pose2 s = SelfTipRoutes.ANCHOR_START;
        String collectWhat = shots > 0 ? ", bank them in the cell that came up" : "";
        AutoRoute.Builder b = SelfTipRoutes.firstVolley(SelfTipRoutes.opening(hide ? FLOWER_RELEASE_HIDE : FLOWER_RELEASE_PARK, s,
                hide ? "TIP 1: shoot 4 (first tip), collect the 4 POLLEN of our side-wall FLOWER" + collectWhat + ", hide in the corner above the LOADING ZONE"
                        : "TIP 1: shoot 4 (first tip), collect the 4 POLLEN of our side-wall FLOWER" + collectWhat + ", park",
                description,
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1: the same start as "
                        + "the basic route, a shooting pose, so the first volley needs no drive."), s)
                .driveConstant(SelfTipRoutes.CORRIDOR_X, SelfTipRoutes.SLIDE_Y, -90.0).label("along the wall")
                .note("Slides sideways along the audience wall with the front still toward it, "
                        + PartnerTipRoutes.oneDecimal(SelfTipRoutes.SLIDE_Y - FRONT) + " in off the wall, until it is beside the left corridor.")
                .intakeFlower(flower[0], flower[1], GameRules.FLOWER_POLLEN)
                .note("The red-wall FLOWER: the robot lines up centered in front of it, facing the red wall, and " + collectText() + ".");
        if (shots > 0) {
            Pose2 shot = SelfTipRoutes.REAR_SHOT;
            b.driveLinear(SelfTipRoutes.CORRIDOR_X, CORRIDOR_TOP_Y, shot.headingDegrees()).label("up the left corridor")
                    .note("Up the left corridor beside the HIVE, turning a quarter turn on the way so it ends facing the rear wall (the back toward the HIVE). "
                            + "The flywheel spins up on the way.")
                    .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, REAR_SHOT_BEND_Y).label("to the rear shot")
                    .note("Across above the HIVE to the rear cell's shooting pose, no turn; the leg bends low, so the front passes below the rear FLOWER "
                            + "plate and rises into the shot only once the robot is past it.");
            SelfTipRoutes.rearBankVolley(b, shots, GameRules.FLOWER_POLLEN);
            return (hide ? SelfTipRoutes.hideAfterTheRearBank(b) : SelfTipRoutes.parkAfterTheRearBank(b, PARK_FACING_WALL, parkNote())).build();
        }
        if (!hide) {
            double lane = HidePoses.laneX(PARK_FACING_WALL.headingDegrees());
            return b.driveConstant(lane, PARK_FACING_WALL.y, PARK_FACING_WALL.headingDegrees()).label("up, wide of the POLLEN")
                    .note("Up the field and a little away from the red wall, still facing it, so the robot passes wide of the FLOWER. "
                            + "It stops beside the LOADING ZONE, not in it.")
                    .driveConstant(PARK_FACING_WALL.x, PARK_FACING_WALL.y, PARK_FACING_WALL.headingDegrees()).label("into the zone")
                    .note("Straight toward the red wall into the lower half of the LOADING ZONE.")
                    .park(PARK_FACING_WALL.x, PARK_FACING_WALL.y, PARK_FACING_WALL.headingDegrees())
                    .note(parkNote())
                    .build();
        }
        Pose2 corner = HIDE_FACING_WALL;
        double lane = HidePoses.laneX(corner.headingDegrees());
        return b.driveConstant(lane, RED_FLOWER_RETREAT.y, corner.headingDegrees()).label("off the wall")
                .note("Straight away from the red wall, still facing it, until the robot's front edge is " + PartnerTipRoutes.oneDecimal(HidePoses.ZONE_GAP_IN)
                        + " in past the LOADING ZONE's field edge.")
                .driveConstant(lane, corner.y, corner.headingDegrees()).label("up past the zone")
                .note("Straight up the field, wide of the FLOWER, and beside the LOADING ZONE (never in it, so a robot "
                        + "parked there is not touched), still facing the red wall.")
                .driveConstant(corner.x, corner.y, corner.headingDegrees()).gentleStop().label("into the corner")
                .note("Toward the red wall into the corner, above the zone, braking gently at the end. " + HidePoses.rearCornerNote(corner))
                .build();
    }

    /** The note of the park facing the red wall in the lower half of the LOADING ZONE. */
    private static String parkNote() {
        return "Parks in the LOWER half of the LOADING ZONE, front toward the red wall, " + PartnerTipRoutes.oneDecimal(PARK_FACING_WALL.x - FRONT)
                + " in off it so the LEAVE is kept (QA21). The upper half of the zone stays free for the partner.";
    }

    // ---- 3 and 4. TIP 2: partner tips first, shoot 4 at the rear cell, collect the rear FLOWER, shoot its 4 (our tip), park (or hide) ----

    /** Built in passes like the partner routes: a draft finds the latest give-up time, then the text quotes the real numbers. */
    private static AutoRoute partnerFlower(boolean hide) {
        RouteAnalysis draft = partnerFlower(GameRules.AUTO_DURATION_SEC, "", hide).analyze();
        // never before the assumed tip is seen: with slow timing values (Kinetic) the two volleys may not fit at all, and the checker says so
        double giveUp = Math.max(Math.floor(PartnerTipRoutes.latestGiveUp(draft) * 10.0) / 10.0,
                Math.ceil(draft.partnerTipConfirmedSec() * 10.0) / 10.0);
        RouteAnalysis a = partnerFlower(giveUp, "", hide).analyze();
        Pose2 shot = REAR_FLOWER_SHOT;
        String text = String.format(Locale.ROOT, (hide ? "THE SECOND TIP WITH A FLOWER THAT KEEPS OUT OF THE WAY (the HIDE twin of the partner FLOWER-and-park route). " : "THE SECOND TIP WITH A FLOWER. ")
                        + "It needs a partner (or a person) that tips our HIVE EARLY: the plan assumes the "
                        + "audience cell is tipped by %.1f s (the other partner routes assume %.0f s), and a tip as late as %.1f s still works. The robot starts on the rear "
                        + "wall left of the rear-wall FLOWER, drives below the FLOWER to the shooting pose right of it (%s in from the rear cell's aim point) and waits until the "
                        + "camera has SEEN the rear cell come up and stay steady. Then it fires its 4 pre-loads into it (the cell holds no NECTAR, so 4 do not tip it). Then, empty, it "
                        + "drives down and over in front of the rear-wall FLOWER and " + collectText() + ", goes back to the same shooting pose and fires those 4 too: "
                        + "the cell then holds 8 and TIPS (our tip, +20). "
                        + (hide ? "Then it drives down off the rear wall and west to the corner above the LOADING ZONE, still facing the rear wall, and stops there, out of the partner's way. "
                                + "The route ends at %.1f s. POINTS: LEAVE 3 + the tip 20 = %d (no PARK, on purpose; the partner's first tip is 20 more for the alliance, not counted). "
                                : "Then it parks in the LOADING ZONE. The route ends at %.1f s. POINTS: LEAVE 3 + PARK 5 + the tip 20 = %d (the partner's first tip is 20 more for the alliance, not "
                                + "counted). ")
                        + "If the tip is not seen by %.1f s the robot skips the volley (it still holds 4), so it skips the FLOWER collect and the second volley too and "
                        + (hide ? "hides" : "parks") + ". WHAT TO WATCH: the FLOWER collect, the time of each part, how many of the 4 come in, and whether the 8 tip the cell.",
                a.partnerTipSec(), BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC, PartnerTeamRoutes.quotedLatestTip(a),
                PartnerTipRoutes.standoffText(shot.x, shot.y, shot.headingDegrees()), a.totalSeconds(), a.points(), giveUp);
        return partnerFlower(giveUp, text, hide);
    }

    /** Where the front edge ends next to the plate's edge line: {@code belowIn} (in) below it, or past it (beside the plate) if negative. */
    private static String plateEdgeText(double belowIn) {
        return belowIn >= 0.0 ? PartnerTipRoutes.oneDecimal(belowIn) + " in below the plate's edge"
                : PartnerTipRoutes.oneDecimal(-belowIn) + " in past the plate's edge, beside the plate";
    }

    private static AutoRoute partnerFlower(double giveUpSec, String description, boolean hide) {
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 shot = REAR_FLOWER_SHOT;
        AutoRoute.Builder b = AutoRoute.builder(hide ? PARTNER_FLOWER_HIDE : PARTNER_FLOWER_PARK)
                .partnerTipsFirst(PARTNER_FLOWER_TIP_SEC)
                .title("TIP 2: partner tips by " + PartnerTipRoutes.seconds(PARTNER_FLOWER_TIP_SEC)
                        + ", shoot 4, collect the FLOWER behind the cell, shoot its 4 (our tip), " + (hide ? "hide in the corner above the LOADING ZONE" : "park"))
                .description(description)
                .startTile(TileGrid.nameAt(B6_START.x, B6_START.y))
                .start(B6_START.x, B6_START.y, B6_START.headingDegrees())
                    .note("Front edge ON the rear wall, facing it, the robot's left edge on the A6/B6 seam, left of the rear-wall FLOWER: the same start as the B6 partner route.")
                .driveConstant(B6_START.x, REAR_FLOWER_LINE_UP.y, 90.0).label("off the wall")
                    .note("Straight away from the wall, keeping the heading, so the front leaves the FLOWER's side before the robot goes east.")
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, REAR_SHOT_BEND_Y).label("below the FLOWER")
                    .note("East below the FLOWER plate, bending low and rising into the shooting pose right of the FLOWER only once it is past the plate (the front edge ends "
                            + plateEdgeText(FieldGeometry.SIZE_IN - FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN - (shot.y + FRONT))
                            + ", the left edge " + SelfTipRoutes.rearPlateGapText() + " in right of the plate). The ball leaves "
                            + PartnerTipRoutes.standoffText(shot.x, shot.y, shot.headingDegrees()) + " in from the rear cell's aim point, inside the range band; "
                            + "it turns a few degrees on the way so it ends aimed at the cell).")
                .waitForTip(giveUpSec).note(PartnerTipRoutes.waitNote(giveUpSec))
                .shootUp(shot.x, shot.y, shot.headingDegrees(), 4)
                    .note("4 POLLEN into the empty cell that came up: they do not tip it (it needs 8). The FLOWER's 4 come next.")
                .driveConstant(REAR_FLOWER_LINE_UP.x, REAR_FLOWER_LINE_UP.y, 90.0).via(shot.x, REAR_SHOT_BEND_Y).label("to the FLOWER")
                    .note("Down and left from the shooting pose to the collect spot centered in front of the rear-wall FLOWER, squaring up to the rear "
                            + "wall; the leg bends low, so the front stays below the plate until the robot is in front of the FLOWER.")
                .intakeFlower(flower[0], flower[1], GameRules.FLOWER_POLLEN)
                    .note("The rear-wall FLOWER, straight ahead: the robot " + collectText() + ".")
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, REAR_SHOT_BEND_Y).label("back to the shot")
                    .note("Back to the same shooting pose, bending low below the FLOWER plate, aimed at the cell again. The flywheel spins up on the way.")
                .shootUp(shot.x, shot.y, shot.headingDegrees(), 4)
                    .note("The FLOWER's 4 POLLEN into the same cell: with the first 4 it holds 8, so it TIPS (our tip, +20). If the first volley was skipped "
                            + "(no tip seen) the robot never collected, so this volley is skipped too.");
        if (!hide) {
            Pose2 park = PartnerTipRoutes.PARK_1;
            return b.driveConstant(SelfTipRoutes.CORRIDOR_X, PartnerTipRoutes.EXIT_Y, 90.0).via(shot.x, PartnerTipRoutes.EXIT_Y).label("above the spill")
                        .note("One curved leg, facing the rear wall: down off the wall, then west above the spill zone of the cell that just tipped "
                                + "(its POLLEN fall between the robot and the HIVE, G409), until the robot is beside the HIVE.")
                    .driveLinear(park.x, park.y, park.headingDegrees()).label("to zone").note(PartnerTipRoutes.zoneNote())
                    .park(park.x, park.y, park.headingDegrees()).note(PartnerTipRoutes.parkNote(park))
                    .build();
        }
        return SelfTipRoutes.hideAfterTheRearBank(b).build();
    }

    /** The FLOWER collect in words, for the route texts. */
    static String collectText() {
        return "collects the POLLEN with the shovel: shovel out standing still, straight in slowly until the shovel stops, a short wait with "
                + "the intake on, straight back out";
    }
}
