package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * The FLOWER routes: a FLOWER collect after our first tip (menu set SELF TIP) and one after the partner's tip (PARTNER TIP). The robot
 * comes EMPTY and COLLECTS the FLOWER's 4 POLLEN with the shovel ({@link FlowerCollectPlan}), then fires them at the rear cell. The
 * partner route decides in the match: a tip seen too late for its second volley takes the LATE branch (collect, then park holding 4).
 * Route ids must be unique. Run {@code tools/render-autos.sh} after a change.
 */
public final class FlowerRoutes {
    public static final String FLOWER_COLLECT_PARK = "self_flower_collect_park";
    public static final String PARTNER_FLOWER_PARK = "partner_shoot_flower_park";

    /** FLOWER indexes in {@code FieldGeometry.FLOWER_CENTERS_IN}: the red-wall one and the rear-wall one (both ours). */
    static final int RED_WALL_FLOWER = 0;
    static final int REAR_WALL_FLOWER = 1;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    /** Park after the red-wall FLOWER: front toward the red wall (the HIVE end; {@link ParkPoses#at} moves it to the chosen end). */
    private static final Pose2 PARK_FACING_WALL = ParkPoses.LOW_FACING_WALL;
    /** Start of the partner FLOWER route: front edge on the rear wall, left edge on the A6/B6 seam: the straight start nearest the rear FLOWER. */
    static final Pose2 B6_START = Pose2.ofDegrees(PartnerTipRoutes.REAR_WALL_START_X, PartnerTipRoutes.REAR_WALL_FRONT_ON_Y, 90.0);
    /** The collect spot at the rear FLOWER: centered on it, facing the rear wall, the shovel goes out here. */
    static final Pose2 REAR_FLOWER_LINE_UP = collect(REAR_WALL_FLOWER).spot;
    /** The collect spot at the red-wall FLOWER: centered on it, facing the red wall. */
    static final Pose2 RED_FLOWER_LINE_UP = collect(RED_WALL_FLOWER).spot;
    /**
     * Shooting pose next to the rear FLOWER for the routes that wait for a tip there: the rear bank spot of the SELF TIP routes, right of the
     * FLOWER, inside the range band, turned to aim straight at the rear cell (about 86.5 deg), so the camera need not turn after the wait
     * and the gate may open while the robot waits still. The FLOWER's own centerline is too close to the cell and too far off its
     * axis, so the robot drives down and over between the volley and the collect ({@link #REAR_SHOT_BEND_Y}).
     */
    static final Pose2 REAR_FLOWER_SHOT = aimedAtTheRearCell(SelfTipRoutes.REAR_SHOT);
    /** Bezier control points (in) of route 1's one curve from the red-wall FLOWER to the rear shot: wide of the HIVE, then up into the shot. */
    private static final double CORRIDOR_BEND_X = 24.0;
    private static final double CORRIDOR_BEND_Y = 120.0;
    private static final double REAR_SHOT_RISE_Y = 116.0;
    /**
     * Y (in) of the bend below {@link #REAR_FLOWER_SHOT} on every leg to or from it: the front stays below the rear FLOWER plate's
     * keep-out until the robot's left edge is past the plate, then rises straight into the shot.
     */
    static final double REAR_SHOT_BEND_Y = 120.0;
    /** The bend (in) of the leg from the anchor to the red-wall FLOWER: beside the left corridor, still low by the audience wall. */
    private static final double RED_FLOWER_BEND_X = SelfTipRoutes.CORRIDOR_X;
    private static final double RED_FLOWER_BEND_Y = 14.0;
    /** Fraction (0-1) of that leg after which the robot starts its quarter turn toward the red wall (it first leaves the wall straight). */
    private static final double RED_FLOWER_TURN_AT = 0.15;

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
    static FlowerCollectPlan collect(int flower) {
        return FlowerCollectPlan.plan(new AllianceField(new FieldModel(), Alliance.RED), flower);
    }

    /** The same, parking at the planned end of the zone ({@code RouteCatalog.PLANNED_PARK_SIDE}). */
    public static List<AutoRoute> routes() {
        return routes(RouteCatalog.PLANNED_PARK_SIDE);
    }

    /** Every FLOWER route, written for RED (BLUE is the half turn), parking at the {@code side} end of the LOADING ZONE. */
    public static List<AutoRoute> routes(ParkSide side) {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(flowerRelease(side));
        routes.add(partnerFlower(side));
        return routes;
    }

    // ---- 1. SELF TIP: anchor start, shoot 4 (first tip), collect the red-wall FLOWER, shoot its 4 at the rear cell, park ----

    private static AutoRoute flowerRelease(final ParkSide side) {
        final int held = GameRules.FLOWER_POLLEN;
        // the rear volley only if the whole route still ends inside the time budget with spare; else it parks holding 4
        int shots = SelfTipRoutes.bankShots(new SelfTipRoutes.Bank() {
            @Override
            public AutoRoute build(int n) {
                return flowerRelease(side, n, false, "");
            }
        }, held, 0);
        // then the rear FLOWER too (4 more POLLEN for TELEOP) if it still fits the time budget with spare
        boolean rear = shots > 0 && SelfTipRoutes.fits(flowerRelease(side, shots, true, ""));
        double sec = flowerRelease(side, shots, rear, "").analyze().totalSeconds();
        String plan = shots > 0
                ? "Then it backs straight out, drives up the left corridor beside the HIVE and across above it to the REAR cell's shooting pose ("
                        + PartnerTipRoutes.standoffText(SelfTipRoutes.REAR_SHOT.x, SelfTipRoutes.REAR_SHOT.y, SelfTipRoutes.REAR_SHOT.headingDegrees()) + " in from it, right of "
                        + (rear ? "the rear FLOWER, which it collects next: tell the partner NOT to take that FLOWER"
                                : "the rear FLOWER and off its collect spot, so a partner may take that FLOWER") + ") and fires the "
                        + shots + " FLOWER POLLEN there ONLY after its camera has seen that cell UP and steady (our tip brought it up; it is empty, so they do not tip it: "
                        + "a bank for the second tip, 8 with a partner's 4). With no camera, or if our first volley did not tip the HIVE, the volley is skipped and the robot keeps the 4. "
                : "Then it keeps the 4 POLLEN for TELEOP: a second volley at the rear cell does not fit in the time budget. ";
        String ending = (rear ? "Then it collects the rear-wall FLOWER right beside it (4 more POLLEN, kept for TELEOP) and drives round the top of the HIVE to the "
                        + side.zoneEnd + " of the LOADING ZONE, where it parks front toward the red wall, holding 4. "
                        : shots > 0 ? "Last one curved drive takes it to the " + side.zoneEnd + " of the LOADING ZONE, where it parks front toward the red wall. "
                        : "Then it backs straight out and parks at the " + side.zoneEnd + " of the LOADING ZONE, front toward the red wall. ")
                        + "POINTS: LEAVE 3 + PARK 5 + the tip 20 if the volley tips the HIVE = 28; ";
        String description = "THE FLOWER COLLECT. "
                + "From the anchor start the robot fires the 4 pre-loads (the first tip; the camera stops the feeder when it sees "
                + "the tip), leaves the audience wall and turns on the way to the red-wall FLOWER. It stands centered in front of it, facing the wall, and "
                + collectText() + ". " + plan + ending
                + (shots > 0 ? "the banked POLLEN score nothing in AUTO. " : "the collected POLLEN score nothing in AUTO. ")
                + "It ends at about " + String.format(Locale.ROOT, "%.0f", sec) + " s on the plan. WHAT TO WATCH: does the shovel bring all 4 in, does the front stay off the FLOWER plate, "
                + "how long the collect really takes.";
        return flowerRelease(side, shots, rear, description);
    }

    private static AutoRoute flowerRelease(ParkSide side, int shots, boolean rearCollect, String description) {
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[RED_WALL_FLOWER];
        Pose2 s = SelfTipRoutes.ANCHOR_START;
        Pose2 lineUp = RED_FLOWER_LINE_UP;
        Pose2 park = ParkPoses.at(side, PARK_FACING_WALL);
        String collectWhat = shots > 0 ? ", shoot them into the cell that came up" : "";
        AutoRoute.Builder b = SelfTipRoutes.firstVolley(SelfTipRoutes.opening(FLOWER_COLLECT_PARK, s,
                "SELF TIP: shoot 4 (first tip), collect the 4 POLLEN of our side-wall FLOWER" + collectWhat + ", park",
                description,
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1: the anchor start, "
                        + "a shooting pose, so the first volley needs no drive."), s)
                .driveLinear(lineUp.x, lineUp.y, lineUp.headingDegrees()).via(RED_FLOWER_BEND_X, RED_FLOWER_BEND_Y)
                        .rotationTarget(RED_FLOWER_TURN_AT, s.headingDegrees()).label("to the FLOWER")
                .note("Off the audience wall and up beside the red wall to the collect spot centered in front of the red-wall FLOWER, turning a quarter turn "
                        + "on the way (it first leaves the wall straight), so it arrives facing the red wall with no stop to turn.")
                .intakeFlower(flower[0], flower[1], GameRules.FLOWER_POLLEN)
                .note("The red-wall FLOWER, straight ahead: the robot " + collectText() + ".");
        if (shots > 0) {
            Pose2 shot = SelfTipRoutes.REAR_SHOT;
            // one curve, one stop (2026-12-16: was two legs with a stop at the corridor top, 0.9 s slower)
            b.driveLinear(shot.x, shot.y, shot.headingDegrees()).via(CORRIDOR_BEND_X, CORRIDOR_BEND_Y).via(shot.x, REAR_SHOT_RISE_Y)
                    .label("up the corridor to the rear shot")
                    .note("One curve with no stop: up the left corridor beside the HIVE, across above it and up into the rear cell's shooting pose, turning "
                            + "a quarter turn on the way so it ends facing the rear wall (the back toward the HIVE). It rises into the shot only once the robot "
                            + "is past the rear FLOWER plate. The flywheel spins up on the way.");
            SelfTipRoutes.rearBankVolley(b, shots, GameRules.FLOWER_POLLEN);
            if (rearCollect) {
                double[] rear = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
                b.driveConstant(REAR_FLOWER_LINE_UP.x, REAR_FLOWER_LINE_UP.y, 90.0).via(shot.x, REAR_SHOT_BEND_Y).label("to the rear FLOWER")
                        .note("Down and left from the shooting pose to the collect spot centered in front of the rear-wall FLOWER.")
                        .intakeFlower(rear[0], rear[1], GameRules.FLOWER_POLLEN)
                        .note("The rear-wall FLOWER: the robot " + collectText() + ". It keeps these 4 for TELEOP.")
                        .driveLinear(park.x, park.y, park.headingDegrees()).label("to the zone")
                        .note("Down and west round the top of the HIVE into the LOADING ZONE.")
                        .park(park.x, park.y, park.headingDegrees()).note(parkNote(park));
                return b.build();
            }
            return SelfTipRoutes.parkAfterTheRearBank(b, park, parkNote(park)).build();
        }
        Pose2 retreat = collect(RED_WALL_FLOWER).clear;
        return b.driveConstant(retreat.x + 6.0, park.y, park.headingDegrees()).label("up, wide of the POLLEN")
                .note("Up the field and a little away from the red wall, still facing it, so the robot passes wide of the FLOWER. "
                        + "It stops beside the LOADING ZONE, not in it.")
                .driveConstant(park.x, park.y, park.headingDegrees()).label("into the zone")
                .note("Straight toward the red wall into the " + side.zoneEnd + " of the LOADING ZONE.")
                .park(park.x, park.y, park.headingDegrees())
                .note(parkNote(park))
                .build();
    }

    /** The note of the park facing the red wall at one end of the LOADING ZONE (the other end stays free for the partner). */
    private static String parkNote(Pose2 park) {
        ParkSide side = ParkSide.of(park);
        return "Parks at the " + side.zoneEnd + " of the LOADING ZONE (" + side.label + " for the drive team), front toward the red wall, "
                + PartnerTipRoutes.oneDecimal(park.x - FRONT) + " in off it so the LEAVE is kept (QA21). The " + side.other().zoneEnd
                + " of the zone stays free for the partner.";
    }

    // ---- 2. PARTNER TIP: partner tips first, shoot 4 at the rear cell, collect the rear FLOWER, shoot its 4 (our tip), park ----
    // A tip seen too late for the second volley takes the LATE branch: shoot 4, collect, park holding 4. No tip: park holding 4.

    /**
     * Built in passes like the partner routes: a draft finds the latest switch time of the full plan (with the runner's park margin),
     * a second draft the latest give-up of the late branch, then the text quotes the real numbers. The plan assumes a partner early
     * enough to keep the checker's slack ({@link PartnerTipRoutes#plannedPartnerTipSec}).
     */
    private static AutoRoute partnerFlower(ParkSide side) {
        // the steps after the wait do not depend on the tip time, so any draft tip finds the same switch time
        RouteAnalysis draft = partnerFlower(side, BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC, GameRules.AUTO_DURATION_SEC, Double.NaN, "").analyze();
        double settle = draft.tipSettleSec();
        // the full plan: the tip confirmed by this time still leaves the runner's park margin at the end of AUTO
        double switchSec = PartnerTipRoutes.switchSec(draft);
        double tipSec = PartnerTipRoutes.plannedPartnerTipSec(switchSec - settle, draft);
        RouteAnalysis late = partnerFlower(side, tipSec, GameRules.AUTO_DURATION_SEC, switchSec, "").analyze().latePlan();
        double lateLatest = PartnerTipRoutes.latestGiveUp(late);
        double giveUp = Math.max(Math.floor(lateLatest * 10.0) / 10.0, switchSec + 0.1);
        RouteAnalysis a = partnerFlower(side, tipSec, giveUp, switchSec, "").analyze();
        RouteAnalysis l = a.latePlan();
        RouteAnalysis g = a.giveUpPlan();
        Pose2 shot = REAR_FLOWER_SHOT;
        String text = String.format(Locale.ROOT, "THE SECOND TIP WITH A FLOWER, DECIDED IN THE MATCH. It needs a partner (or a person) that tips our HIVE. "
                        + "Partner times here are when the tip is COMPLETE: the tipping POLLEN leave the shooter about %.1f s before (Auto.TIP_SETTLE_PLAN_SEC). "
                        + "The robot starts on the rear wall left of the rear-wall FLOWER, drives below the FLOWER to the shooting pose right of it (%s in from the rear "
                        + "cell's aim point) and waits until the camera has SEEN the rear cell come up and stay steady. Then it fires its 4 pre-loads into it (the cell holds "
                        + "no NECTAR, so 4 do not tip it). Then, empty, it drives down and over in front of the rear-wall FLOWER and " + collectText() + ". WHAT IT DOES "
                        + "NEXT DEPENDS ON WHEN THE TIP WAS SEEN. SEEN BY %.1f s (the partner's tip COMPLETE by %.1f s, its tipping POLLEN out by about %.1f s): the FULL "
                        + "plan: back to the same shooting pose, fire those 4 too: the cell then holds 8 and TIPS (our tip, +20), then it parks at the " + side.zoneEnd
                        + " of the LOADING ZONE. %s With a tip complete at %.1f s it ends at %.1f s. POINTS: LEAVE 3 + PARK 5 + the tip 20 = %d (the partner's first tip is "
                        + "20 more for the alliance, not counted). %s SEEN LATER, up to %.1f s: the LATE branch: after the collect it drives straight to the LOADING ZONE "
                        + "and parks holding the FLOWER's 4 for TELEOP (a second volley would not finish before the end of AUTO). It ends %.1f s after the tip is seen. "
                        + "POINTS: LEAVE 3 + PARK 5 = %d, 4 banked and 4 held. NOT SEEN by %.1f s: no volley, no "
                        + "collect (it still holds 4, G407), it parks: %d points, ending at %.1f s. The robot never gives up the PARK for a tip that cannot finish. "
                        + "WHAT TO WATCH: the FLOWER collect, the time of each part, how many of the 4 come in, whether the 8 tip the cell, and which branch the "
                        + "Driver Station shows.",
                BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC,
                PartnerTipRoutes.standoffText(shot.x, shot.y, shot.headingDegrees()), switchSec, a.latestPartnerTipSec(),
                a.latestPartnerTipSec() - BioBuzzConstants.Auto.TIP_SETTLE_PLAN_SEC, PartnerTipRoutes.anchorPartnerText(a.latestPartnerTipSec(), "gets only the LATE branch"),
                a.partnerTipSec(), a.totalSeconds(), a.points(), headRefText(a), giveUp, l.totalSeconds() - waitIn(l).endSec(), l.points(),
                giveUp, g.points(), g.totalSeconds());
        return partnerFlower(side, tipSec, giveUp, switchSec, text);
    }

    /**
     * Route time (s) our own anchor tip is complete: route 1 fires its 4 pre-loads from the anchor start at once (its second volley banks,
     * so this is its only tip). A partner that tips like our robot is done then.
     */
    public static double anchorTipDoneSec() {
        return flowerRelease(RouteCatalog.PLANNED_PARK_SIDE).analyze().lastTipCompleteSec();
    }

    /** One sentence if our own tip is complete after the 30 s buzzer (it then needs a head-referee ruling), else "". */
    static String headRefText(RouteAnalysis a) {
        double done = a.lastTipCompleteSec();
        if (Double.isNaN(done) || done <= GameRules.AUTO_DURATION_SEC) {
            return "";
        }
        return String.format(Locale.ROOT, "Our tip is then complete at %.1f s, AFTER the %.0f s buzzer: the 20 needs a head-referee ruling (FIRST does not say how "
                + "a tip still swinging at the buzzer counts), else the route scores %d.", done, GameRules.AUTO_DURATION_SEC, a.points() - GameRules.TIP_POINTS);
    }

    /** Where the front edge ends next to the plate's edge line: {@code belowIn} (in) below it, or past it (beside the plate) if negative. */
    private static String plateEdgeText(double belowIn) {
        return belowIn >= 0.0 ? PartnerTipRoutes.oneDecimal(belowIn) + " in below the plate's edge"
                : PartnerTipRoutes.oneDecimal(-belowIn) + " in past the plate's edge, beside the plate";
    }

    private static AutoRoute partnerFlower(ParkSide side, double tipSec, double giveUpSec, double switchSec, String description) {
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[REAR_WALL_FLOWER];
        Pose2 shot = REAR_FLOWER_SHOT;
        Pose2 park = ParkPoses.at(side, PartnerTipRoutes.PARK_1);
        // the title quotes the latest tip that still gets the full plan (the drafts have no switch yet)
        double byTip = Double.isNaN(switchSec) ? tipSec : switchSec - AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
        AutoRoute.Builder b = AutoRoute.builder(PARTNER_FLOWER_PARK)
                .partnerTipsFirst(tipSec)
                .title("PARTNER TIP: partner tip complete by " + PartnerTipRoutes.seconds(byTip)
                        + ", shoot 4, collect the FLOWER behind the cell, shoot its 4 (our tip), park; a later tip: collect and park holding 4")
                .description(description)
                .startTile(TileGrid.nameAt(B6_START.x, B6_START.y))
                .start(B6_START.x, B6_START.y, B6_START.headingDegrees())
                    .note("Front edge ON the rear wall, facing it, the robot's left edge on the A6/B6 seam, left of the rear-wall FLOWER.")
                .driveConstant(B6_START.x, REAR_FLOWER_LINE_UP.y, 90.0).label("off the wall")
                    .note("Straight away from the wall, keeping the heading, so the front leaves the FLOWER's side before the robot goes east.")
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, REAR_SHOT_BEND_Y).label("below the FLOWER")
                    .note("East below the FLOWER plate, bending low and rising into the shooting pose right of the FLOWER only once it is past the plate (the front edge ends "
                            + plateEdgeText(FieldGeometry.SIZE_IN - FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN - (shot.y + FRONT))
                            + ", the left edge " + SelfTipRoutes.rearPlateGapText() + " in right of the plate). The ball leaves "
                            + PartnerTipRoutes.standoffText(shot.x, shot.y, shot.headingDegrees()) + " in from the rear cell's aim point, inside the range band; "
                            + "it turns a few degrees on the way so it ends aimed at the cell).")
                .waitForTip(giveUpSec).giveUpByAutoEnd()
                    .note(PartnerTipRoutes.waitNote(giveUpSec) + (Double.isNaN(switchSec) ? "" : " A tip seen after " + PartnerTipRoutes.seconds(switchSec)
                            + " takes the LATE branch: the volley and the collect, then straight to the zone (the second volley would not finish in time)."));
        if (!Double.isNaN(switchSec)) {
            b.lateAfter(switchSec);
        }
        return b.shootUp(shot.x, shot.y, shot.headingDegrees(), 4)
                    .note("4 POLLEN into the empty cell that came up: they do not tip it (it needs 8). The FLOWER's 4 come next.")
                .driveConstant(REAR_FLOWER_LINE_UP.x, REAR_FLOWER_LINE_UP.y, 90.0).via(shot.x, REAR_SHOT_BEND_Y).label("to the FLOWER")
                    .note("Down and left from the shooting pose to the collect spot centered in front of the rear-wall FLOWER, squaring up to the rear "
                            + "wall; the leg bends low, so the front stays below the plate until the robot is in front of the FLOWER.")
                .intakeFlower(flower[0], flower[1], GameRules.FLOWER_POLLEN)
                    .note("The rear-wall FLOWER, straight ahead: the robot " + collectText() + ".")
                .driveConstant(shot.x, shot.y, shot.headingDegrees()).via(shot.x, REAR_SHOT_BEND_Y).label("back to the shot").fullPlanOnly()
                    .note("FULL PLAN ONLY. Back to the same shooting pose, bending low below the FLOWER plate, aimed at the cell again. The flywheel spins up on the way.")
                .shootUp(shot.x, shot.y, shot.headingDegrees(), 4).fullPlanOnly()
                    .note("FULL PLAN ONLY. The FLOWER's 4 POLLEN into the same cell: with the first 4 it holds 8, so it TIPS (our tip, +20). If the first volley was skipped "
                            + "(no tip seen) the robot never collected, so this volley is skipped too.")
                .driveConstant(SelfTipRoutes.CORRIDOR_X, PartnerTipRoutes.EXIT_Y, 90.0).via(shot.x, PartnerTipRoutes.EXIT_Y).label("above the spill").fullPlanOnly()
                    .note("FULL PLAN ONLY. One curved leg, facing the rear wall: down off the wall, then west above the spill zone of the cell that just tipped "
                            + "(its POLLEN fall between the robot and the HIVE, G409), until the robot is beside the HIVE.")
                .driveLinear(park.x, park.y, park.headingDegrees()).label("to zone")
                    .note(PartnerTipRoutes.zoneNote() + " In the LATE branch (and with no tip) this leg starts at the rear FLOWER.")
                .park(park.x, park.y, park.headingDegrees()).note(PartnerTipRoutes.parkNote(park))
                .build();
    }

    /** The route's first WAIT_FOR_TIP. */
    private static RouteAnalysis.StepInfo waitIn(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.WaitForTip) {
                return info;
            }
        }
        throw new IllegalStateException("a partner route needs a WAIT_FOR_TIP");
    }

    /** The FLOWER collect in words, for the route texts. */
    static String collectText() {
        return "collects the POLLEN with the shovel: shovel out standing still, straight in slowly until the shovel stops, a short wait with "
                + "the intake on, straight back out";
    }
}
