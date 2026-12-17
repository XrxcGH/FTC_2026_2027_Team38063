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
 * Routes where the alliance PARTNER shoots the first HIVE tip ({@link FirstTip#PARTNER}, menu group PARTNER TIP) and we shoot the OTHER cell,
 * then LEAVE and PARK. That cell holds no NECTAR, so our tip needs 8 POLLEN ({@link TipModel}). Agree the tip time with the partner.
 * The rear-FLOWER route is in {@link FlowerRoutes}; this one is for a partner that takes the rear FLOWER itself. Route ids must be unique.
 */
public final class PartnerTipRoutes {
    /** Id of the route that turns toward the cell from the rear wall, shoots 4, collects the side-wall FLOWER, shoots its 4 (our tip), parks. */
    public static final String B6_RED_FLOWER_TIP_PARK = "partner_b6_red_flower_tip_park";
    /** The same with the GARDEN instead of the side-wall FLOWER: for a partner that takes both FLOWERs. */
    public static final String B6_GARDEN_TIP_PARK = "partner_b6_garden_tip_park";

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

    /** Y (in) where the drive away from the rear wall ends: low enough that the straight leg to the zone passes clear of the rear FLOWER. */
    static final double EXIT_Y = 120.0;
    /** Park after the volleys at the rear FLOWER: the HIVE end of the zone, facing +x ({@link ParkPoses}; {@link ParkPoses#at} moves it to the chosen end). */
    static final Pose2 PARK_1 = ParkPoses.LOW_FACING_FIELD;
    /** Park of the side-wall FLOWER route: the HIVE end of the zone, front toward the red wall ({@link ParkPoses#at} moves it to the chosen end). */
    private static final Pose2 PARK_FACING_WALL = ParkPoses.LOW_FACING_WALL;
    /** Robot center x (in) of the leg down and up the left corridor to the side-wall FLOWER: wide of the HIVE keep-out and the LOADING ZONE. */
    private static final double RED_FLOWER_CORRIDOR_X = 26.0;
    /** Y (in) of the two bends of that leg: below the rear band, and above the side-wall FLOWER. */
    private static final double RED_FLOWER_TOP_Y = 110.0;
    private static final double RED_FLOWER_LOW_Y = 60.0;
    /** Gap (in) between the front and the audience wall at the no-tip shot: the drive there never pushes on the wall. */
    private static final double NO_TIP_WALL_GAP_IN = 1.0;
    /**
     * GARDEN route, no tip seen: the shot at our start UP cell (x, y in, heading deg). Tile C1 like the anchor start, facing the
     * audience wall, {@link #NO_TIP_WALL_GAP_IN} off it.
     */
    static final Pose2 NO_TIP_SHOT = Pose2.ofDegrees(SelfTipRoutes.ANCHOR_START.x, SelfTipRoutes.ANCHOR_START.y + NO_TIP_WALL_GAP_IN, -90.0);

    private PartnerTipRoutes() {
    }

    /** The same, parking at the planned end of the zone ({@code RouteCatalog.PLANNED_PARK_SIDE}). */
    public static List<AutoRoute> routes() {
        return routes(RouteCatalog.PLANNED_PARK_SIDE);
    }

    /** Every route of this family, written for RED (BLUE is the half turn), parking at the {@code side} end of the LOADING ZONE. */
    public static List<AutoRoute> routes(ParkSide side) {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(redFlowerTip(side, false));
        routes.add(redFlowerTip(side, true));
        return routes;
    }

    // ---- the partner tips first and takes the rear FLOWER: turned shot, shoot 4, side-wall FLOWER, shoot its 4 (our tip), park ----
    // A tip seen too late for the second volley takes the LATE branch: shoot 4, collect, park holding 4. No tip: park holding 4.

    /**
     * Built in passes like the merged FLOWER route: a draft finds the switch time (the latest tip confirm that still lets the full plan
     * park by the end of AUTO), a second draft the latest give-up of the late branch, then the text quotes the real numbers. The plan
     * assumes a partner early enough to keep the checker's slack ({@link #plannedPartnerTipSec}).
     */
    private static AutoRoute redFlowerTip(ParkSide side, boolean garden) {
        // the steps after the wait do not depend on the tip time, so any draft tip finds the same switch time
        RouteAnalysis draft = redFlowerTip(side, BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC, GameRules.AUTO_DURATION_SEC, Double.NaN, "", garden).analyze();
        double settle = draft.tipSettleSec();
        double switchSec = switchSec(draft);
        double latestTip = switchSec - settle;
        double tipSec = plannedPartnerTipSec(latestTip, draft);
        RouteAnalysis lateDraft = redFlowerTip(side, tipSec, GameRules.AUTO_DURATION_SEC, switchSec, "", garden).analyze();
        // the give-up must let the late branch and the no-tip branch (GARDEN route) both end in time
        double latest = Math.min(latestGiveUp(lateDraft.latePlan()), lateDraft.giveUpBranchLatestSec(waitStep(lateDraft)));
        double giveUp = Math.max(Math.floor(latest * 10.0) / 10.0, switchSec + 0.1);
        RouteAnalysis a = redFlowerTip(side, tipSec, giveUp, switchSec, "", garden).analyze();
        RouteAnalysis l = a.latePlan();
        RouteAnalysis g = a.giveUpPlan();
        String pickUp = garden ? "takes the " + BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN + " GARDEN POLLEN (drive in, wait, wiggle, back out)"
                : FlowerRoutes.collectText();
        String text = String.format(Locale.ROOT, (garden ? "THE SECOND TIP WITH THE GARDEN, WHEN THE PARTNER TAKES BOTH FLOWERS, DECIDED IN THE MATCH. It needs a partner that tips our "
                        + "HIVE first and takes the rear FLOWER (and the side-wall FLOWER if it likes) itself."
                        : "THE SECOND TIP WHEN THE PARTNER TAKES THE REAR FLOWER, DECIDED IN THE MATCH. It needs a partner that tips our "
                        + "HIVE first and takes the rear FLOWER itself.") + " Partner times here are when the tip is COMPLETE: the tipping POLLEN leave the shooter "
                        + "about %.1f s before (Auto.TIP_SETTLE_PLAN_SEC). The robot starts on the rear wall left of the rear-wall FLOWER, steps toward the rear "
                        + "cell turning %.0f degrees so its back points at it (%s in from the aim point, the anchor range) and waits until the camera has SEEN "
                        + "the rear cell come up and stay steady. Then it fires its 4 pre-loads into it (the cell holds no NECTAR, so 4 do not tip it), drives "
                        + "down the left corridor to the " + (garden ? "GARDEN" : "side-wall FLOWER") + " and " + pickUp + ". WHAT IT DOES NEXT DEPENDS ON WHEN THE TIP WAS "
                        + "SEEN. SEEN BY %.1f s (the partner's tip COMPLETE by %.1f s, its tipping POLLEN out by about %.1f s): the FULL plan: back up the same "
                        + "corridor to the same shooting pose, fire those 4 too: the cell then holds 8 and TIPS (our tip, +20), then one straight leg to the "
                        + side.zoneEnd + " of the LOADING ZONE. %s With a tip complete at %.1f s it ends at %.1f s. POINTS: LEAVE 3 + PARK 5 + the tip 20 = %d "
                        + "(the partner's first tip is 20 more for the alliance, not counted). %s SEEN LATER, up to %.1f s: the LATE branch: after the collect "
                        + "it drives straight to the LOADING ZONE and parks holding the " + (garden ? "GARDEN's" : "FLOWER's") + " 4 for TELEOP (a second volley would not finish before the end "
                        + "of AUTO). It ends %.1f s after the tip is seen. POINTS: LEAVE 3 + PARK 5 = %d, 4 banked and 4 held. %s The robot never gives up the PARK for a tip that cannot "
                        + "finish. THE PARTNER: tip our audience cell, complete by %.1f s for our second tip, never shoot the rear cell, take the rear FLOWER "
                        + "(our robot stays left of it and below the rear band from %.1f s), park at the zone's " + side.other().zoneEnd + ".%s WHAT TO WATCH: "
                        + "the shot from the turned pose, the FLOWER collect, the time of each part, and which branch the Driver Station shows.",
                BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC, SHOOT_HEADING_DEG - 90.0, standoffText(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG),
                switchSec, a.latestPartnerTipSec(), a.latestPartnerTipSec() - BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC, anchorPartnerText(a.latestPartnerTipSec(), "gets only the LATE branch"),
                a.partnerTipSec(), a.totalSeconds(), a.points(), FlowerRoutes.headRefText(a), giveUp, l.totalSeconds() - waitStep(l).endSec(), l.points(),
                garden ? noTipGardenText(giveUp, g) : String.format(Locale.ROOT, "NOT SEEN by %.1f s: no volley, no collect (it still holds 4, G407), it "
                        + "parks: %d points, ending at %.1f s.", giveUp, g.points(), g.totalSeconds()),
                a.latestPartnerTipSec(), firstShootEnd(a), garden ? noTipPartnerText(giveUp) : "");
        return redFlowerTip(side, tipSec, giveUp, switchSec, text, garden);
    }

    private static AutoRoute redFlowerTip(ParkSide side, double tipSec, double giveUpSec, double switchSec, String description, boolean garden) {
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[FlowerRoutes.RED_WALL_FLOWER];
        Pose2 lineUp = FlowerRoutes.RED_FLOWER_LINE_UP;
        Pose2 park = ParkPoses.at(side, PARK_FACING_WALL);
        // the title quotes the latest tip that still gets the full plan (the drafts have no switch yet)
        double byTip = Double.isNaN(switchSec) ? tipSec : switchSec - AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
        AutoRoute.Builder b = AutoRoute.builder(garden ? B6_GARDEN_TIP_PARK : B6_RED_FLOWER_TIP_PARK)
                .partnerTipsFirst(tipSec)
                .title(garden
                        ? "PARTNER TIP: partner tip complete by " + seconds(byTip) + ", partner takes the FLOWERs, turn, shoot 4, take the GARDEN POLLEN, "
                                + "shoot them (our tip), park; a later tip: GARDEN and park holding them; no tip: shoot 4 into the cell UP from the start, park"
                        : "PARTNER TIP: partner tip complete by " + seconds(byTip) + ", partner takes the FLOWER behind the cell, turn, shoot 4, collect our side-wall "
                        + "FLOWER, shoot its 4 (our tip), park; a later tip: collect and park holding 4")
                .description(description)
                .startTile(TileGrid.nameAt(REAR_WALL_START_X, REAR_WALL_FRONT_ON_Y))
                .start(REAR_WALL_START_X, REAR_WALL_FRONT_ON_Y, 90.0)
                    .note("Front edge ON the rear wall, facing it, the robot's left edge on the A6/B6 seam, left of the rear-wall FLOWER.")
                .driveLinear(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG).label("step toward the cell")
                    .note(String.format(Locale.ROOT, "Steps about %.0f in toward the cell, turning %.0f degrees on the way, so the launch point is %s in "
                                    + "from the aim point: the range of the anchor spot, where the team saw a shot work (%.1f in).",
                            Math.hypot(SHOOT_X_IN - REAR_WALL_START_X, SHOOT_Y_IN - REAR_WALL_FRONT_ON_Y), SHOOT_HEADING_DEG - 90.0,
                            standoffText(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG), AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN))
                .waitForTip(giveUpSec).giveUpByAutoEnd()
                    .note(waitNote(giveUpSec) + (Double.isNaN(switchSec) ? "" : " A tip seen after " + seconds(switchSec)
                            + " takes the LATE branch: the volley and the collect, then straight to the zone (the second volley would not finish in time).")
                            + (garden ? " With no tip seen it skips the GARDEN and shoots its 4 at the cell UP from the start instead, only if its camera sees "
                            + "that cell still UP." : ""));
        if (!Double.isNaN(switchSec)) {
            b.lateAfter(switchSec);
        }
        if (garden) {
            return gardenAfterTheTip(b, park);
        }
        return b.shootUp(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG, 4)
                    .note("4 POLLEN into the empty cell that came up: they do not tip it (it needs 8). The side-wall FLOWER's 4 come next.")
                .driveLinear(lineUp.x, lineUp.y, lineUp.headingDegrees()).via(RED_FLOWER_CORRIDOR_X, RED_FLOWER_TOP_Y).via(RED_FLOWER_CORRIDOR_X, RED_FLOWER_LOW_Y)
                        .label("down the corridor")
                    .note("Down the left corridor beside the HIVE, wide of its keep-out and of the LOADING ZONE, turning on the way so it arrives at the collect spot "
                            + "centered in front of the side-wall FLOWER, facing the red wall.")
                .intakeFlower(flower[0], flower[1], GameRules.FLOWER_POLLEN)
                    .note("The side-wall FLOWER, straight ahead: the robot " + FlowerRoutes.collectText() + ".")
                .driveLinear(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG).via(RED_FLOWER_CORRIDOR_X, RED_FLOWER_LOW_Y).via(RED_FLOWER_CORRIDOR_X, RED_FLOWER_TOP_Y + 2.0)
                        .label("back up the corridor").fullPlanOnly()
                    .note("FULL PLAN ONLY. Back up the same corridor to the same turned shooting pose, aimed at the cell again. The flywheel spins up on the way.")
                .shootUp(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG, 4).fullPlanOnly()
                    .note("FULL PLAN ONLY. The FLOWER's 4 POLLEN into the same cell: with the first 4 it holds 8, so it TIPS (our tip, +20). If the first volley "
                            + "was skipped (no tip seen) the robot never collected, so this volley is skipped too.")
                .driveLinear(park.x, park.y, park.headingDegrees()).label("to zone")
                    .note(zoneNote() + " In the LATE branch (and with no tip) this leg starts at the side-wall FLOWER, just below the zone.")
                .park(park.x, park.y, park.headingDegrees()).note(parkNote(park))
                .build();
    }

    /** The GARDEN variant after the wait: shoot 4, down the corridor to the GARDEN, take its POLLEN, back up, shoot them, park. */
    private static AutoRoute gardenAfterTheTip(AutoRoute.Builder b, Pose2 park) {
        int garden = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
        b.shootUp(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG, 4)
                    .note("4 POLLEN into the empty cell that came up: they do not tip it (it needs 8). The GARDEN's " + garden + " come next.")
                .driveLinear(RED_FLOWER_CORRIDOR_X, SelfTipRoutes.GARDEN_EXIT_Y, -90.0).via(RED_FLOWER_CORRIDOR_X, RED_FLOWER_TOP_Y)
                        .label("down the corridor")
                    .note("Down the left corridor beside the HIVE, wide of its keep-out, the LOADING ZONE and the side-wall FLOWER, turning on the way to face "
                            + "the audience wall.");
        // no tip seen: the GARDEN is skipped (no drive, no time) and the 4 pre-loads go into the start UP cell instead
        SelfTipRoutes.takeTheGarden(b, true);
        Pose2 s = NO_TIP_SHOT;
        b.driveConstant(s.x, s.y, s.headingDegrees()).label("to the anchor shot").giveUpOnly()
                    .note("ONLY IF NO TIP IS SEEN (the full plan and the LATE branch skip it). Sideways along the audience wall to tile C1, the anchor "
                            + "start moved " + oneDecimal(NO_TIP_WALL_GAP_IN) + " in off the wall, still facing it, so the back points at the cell that was UP "
                            + "at the start. The flywheel spins up on the way.")
                .shootSide(Side.AUDIENCE, s.x, s.y, s.headingDegrees(), 4).giveUpOnly()
                    .note("ONLY IF NO TIP IS SEEN. The 4 pre-loads into the cell that was UP at the start, " + audienceStandoffText(s) + " in from its aim "
                            + "point. It holds 3 NECTAR, so they tip it (our tip, +20); if the 3rd already tips it, the 4th is probably launched too and spent: "
                            + "that is the WARN on this step, and it is fine. The robot fires ONLY after its camera has seen this cell UP and steady (0.5 s): the "
                            + "partner may have tipped it while our camera missed it, and a DOWN cell must not be shot (G417). With no camera, or the cell "
                            + "seen DOWN, it does not fire and goes on to PARK.");
        return b.driveConstant(RED_FLOWER_CORRIDOR_X, SelfTipRoutes.GARDEN_EXIT_Y, -90.0).label("off the GARDEN")
                    .note("Sideways along the audience wall back to the bottom of the corridor, still facing the wall, clear of the side-wall FLOWER. "
                            + "With no tip seen it starts at the anchor shot spot instead of the GARDEN.")
                .driveLinear(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG).via(RED_FLOWER_CORRIDOR_X, RED_FLOWER_TOP_Y + 2.0)
                        .label("back up the corridor").fullPlanOnly()
                    .note("FULL PLAN ONLY. Back up the same corridor to the same turned shooting pose, aimed at the cell again. The flywheel spins up on the way.")
                .shootUp(SHOOT_X_IN, SHOOT_Y_IN, SHOOT_HEADING_DEG, garden).fullPlanOnly()
                    .note("FULL PLAN ONLY. The GARDEN's " + garden + " POLLEN into the same cell: with the first 4 it holds " + (4 + garden) + ", so it TIPS (our tip, +20) "
                            + "if that is 8 or more. If the first volley was skipped (no tip seen) the robot never took the GARDEN (it held 4), so this volley is skipped too.")
                .driveLinear(park.x, park.y, park.headingDegrees()).label("to zone")
                    .note(zoneNote() + " In the LATE branch (and with no tip) this leg starts at the bottom of the corridor, below the zone.")
                .park(park.x, park.y, park.headingDegrees()).note(parkNote(park))
                .build();
    }

    /** For the partner of the GARDEN route: with no tip seen by the give-up (s, route clock) our robot shoots from tile C1. */
    private static String noTipPartnerText(double giveUp) {
        return String.format(Locale.ROOT, " If no tip is seen by %.1f s, our robot drives along the audience wall to tile C1 and shoots from "
                + "there: be clear of C1 and of the audience wall on our side by then.", giveUp);
    }

    /** The NOT SEEN sentence of the GARDEN route: what the give-up plan {@code g} does, with its real numbers. */
    private static String noTipGardenText(double giveUp, RouteAnalysis g) {
        RouteAnalysis.StepInfo shot = null;
        for (RouteAnalysis.StepInfo info : g.steps()) {
            if (info.step instanceof Step.Shoot && g.route().giveUpOnly(info.index)) {
                shot = info;
            }
        }
        if (shot == null) {
            throw new IllegalStateException("the GARDEN route needs its no-tip volley");
        }
        int withoutShot = g.points() - (shot.tipped ? GameRules.TIP_POINTS : 0);
        return String.format(Locale.ROOT, "NOT SEEN by %.1f s (the partner never tipped, or our camera is dead): no volley at the rear cell and NO GARDEN "
                        + "(no drive there, no time). Down the same corridor, then along the audience wall to tile C1 (the anchor start, %.1f in off the wall) "
                        + "and the 4 pre-loads go into the cell that was UP at the start (%s in from its aim point, from %.1f s), but ONLY after the camera has "
                        + "seen that cell still UP and steady (a partner may have tipped it unseen, G417). It holds 3 NECTAR, so they tip it (our tip, +20). "
                        + "Then back along the wall to the bottom of the corridor and to the zone: %d points (%d if the camera is dead or sees that cell DOWN: "
                        + "no shot), ending at %.1f s.",
                giveUp, NO_TIP_WALL_GAP_IN, audienceStandoffText(NO_TIP_SHOT), shot.launchSec, g.points(), withoutShot, g.totalSeconds());
    }

    /** Route time (s) the first volley ends (the robot then leaves the rear band). */
    private static double firstShootEnd(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.Shoot) {
                return info.endSec();
            }
        }
        return Double.NaN;
    }

    // ---- shared pieces ----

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

    /**
     * Route time (s) the partner's tip is planned COMPLETE: as fast as our own anchor tip at most, and early enough that the full plan
     * keeps the checker's partner slack (Checker.PARTNER_TIP_MIN_SLACK_SEC, 3 s) both before {@code latestTipSec} and before the 28 s
     * budget. {@code draft}: the full plan with any tip (its steps after the wait do not depend on the tip time). At least 0.1 s: with
     * very slow timing values (Kinetic) nothing fits, and the checker says so.
     */
    static double plannedPartnerTipSec(double latestTipSec, RouteAnalysis draft) {
        double slack = AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC;
        // time (s) from the tip to the end of the full plan
        double afterTip = draft.totalSeconds() - draft.partnerTipSec();
        double byBudget = RouteAnalysis.timeBudgetSec() - slack - afterTip;
        return Math.max(0.1, Math.min(FlowerRoutes.anchorTipDoneSec(), Math.min(latestTipSec - slack, byBudget)));
    }

    /**
     * Switch time (s) of a wait with a LATE branch: a tip confirmed by then still lets the full plan park by the end of AUTO with the
     * runner's park margin, rounded down to a tenth. At least just after the camera's settle (with very slow timing values nothing fits).
     */
    static double switchSec(RouteAnalysis draft) {
        double s = Math.floor((latestGiveUp(draft) - AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC) * 10.0) / 10.0;
        return Math.max(s, Math.ceil((draft.tipSettleSec() + 0.1) * 10.0) / 10.0);
    }

    /**
     * One sentence: does a partner as fast as our own anchor tip get the full plan of a route whose latest full-plan tip is
     * {@code latestTipSec}? {@code otherwise} says what a slower one gets ("gets only the LATE branch").
     */
    static String anchorPartnerText(double latestTipSec, String otherwise) {
        double anchor = FlowerRoutes.anchorTipDoneSec();
        return anchor <= latestTipSec + 1e-9
                ? String.format(Locale.ROOT, "A PARTNER AS FAST AS OUR OWN ANCHOR TIP (complete at %.1f s) gets the full plan, with %.1f s to spare.",
                        anchor, latestTipSec - anchor)
                : String.format(Locale.ROOT, "A PARTNER AS FAST AS OUR OWN ANCHOR TIP (complete at %.1f s) %s: the full plan needs a partner %.1f s "
                        + "faster than our own robot.", anchor, otherwise, anchor - latestTipSec);
    }

    static String waitNote(double giveUp) {
        return "Waits for the CAMERA to see the rear cell up and steady (0.5 s), never for a time. " + seconds(giveUp) + " on the route clock is the give-up time, the latest the rest "
                + "of the route allows rounded down to a tenth: a partner that tips later gets no volley from us, the robot skips it and goes on to LEAVE and PARK.";
    }

    /** The park note: how far the pose reaches into the zone (the smaller of the two overlaps) and how far off the wall it stands (QA21: touching any wall at the end of AUTO loses LEAVE; we keep LEAVE_WALL_MARGIN_IN, 1.5 in, as a safety gap). */
    static String parkNote(Pose2 park) {
        Rect bounds = Footprint.of(park).bounds();
        ParkSide side = ParkSide.of(park);
        // the zone length (in) past our robot, at the other end
        double free = side == ParkSide.RIGHT ? FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - bounds.maxY : bounds.minY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
        return String.format(Locale.ROOT, "Parks at the %s of the LOADING ZONE (%s for the drive team), overlapping it by %.1f in (PARK needs %.0f), standing %.1f in "
                        + "off the wall so the LEAVE is kept too (QA21). %.1f in of the zone's length stays free at the %s for the partner.",
                side.zoneEnd, side.label, RouteCatalog.parkDepth(park.x, park.y, park.headingDegrees()), AutoPlanning.Checker.PARK_MIN_OVERLAP_IN, bounds.minX,
                free, side.other().zoneEnd);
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

    /** Distance in inches (one decimal) from the ball exit of a robot at this pose to the aim point of the RED AUDIENCE cell. */
    static String audienceStandoffText(Pose2 p) {
        return oneDecimal(RouteShotGeometry.standoff(p, redField().cell(Side.AUDIENCE)));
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

}
