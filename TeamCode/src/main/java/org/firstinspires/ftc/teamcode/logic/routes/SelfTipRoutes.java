package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;

/**
 * The pieces of the routes where OUR robot shoots the first tip ({@link FirstTip#SELF}): the anchor start, the first volley and the
 * bank volley at the rear cell. The SELF TIP routes themselves are in {@link FlowerRoutes} (2026-12-16: every route shoots 4 or more,
 * so the shoot-and-park, GARDEN and HIDE routes were dropped). Partner-first routes are in {@link PartnerTipRoutes}.
 */
public final class SelfTipRoutes {
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    /** SELF TIP with the GARDEN instead of the side-wall FLOWER: shoot 4, GARDEN 4, bank them at the rear cell, park. */
    public static final String GARDEN_BANK_PARK = "self_garden_bank_park";

    // ---- starts and poses the routes share ----
    // Anchor start: front on the audience wall, centered on tile C1, 1 in beside the HIVE's line.
    // Keep every volley inside AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG of the cell direction: the validator does not check it.

    /** Front edge (wedge tips) on the audience wall, centered on tile C1. A shooting pose (40.1 in from the aim point): no drive before the volley. */
    static final Pose2 ANCHOR_START = Pose2.ofDegrees(TileGrid.centerX(2), FRONT, -90.0);
    /**
     * Shooting pose at the rear cell: back toward it, 35.5 in from the aim point, a few degrees off its axis, clear of the rear FLOWER.
     * x 60.2: the whole robot stays 0.5 in or more left of the center line, also while it turns to aim and drives away (AUTO sides),
     * and while its heading still lags at the end of the half turn on the way here.
     * No route shoots at the rear cell from the LOADING ZONE: its opening is seen edge-on there.
     */
    static final Pose2 REAR_SHOT = Pose2.ofDegrees(60.2, 128.0, 90.0);

    /**
     * Robot x (in) at the GARDEN (CAD plan 2026-12-16): the side bumper 0.3 in off the red wall, so the wall-side wedge tip is outboard
     * of the corner POLLEN and funnels it in. Used by the start shortcuts.
     */
    static final double GARDEN_ROBOT_X = 9.3;
    /** Robot y (in) at the GARDEN pick-up: the wedge tips GARDEN_FRONT_GAP_IN off the audience wall. */
    private static final double GARDEN_ROBOT_Y = FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN;
    /** Robot y (in) of the line-up in front of the GARDEN: the pick-up backed off INTAKE_LINEUP_STANDOFF_IN. */
    private static final double GARDEN_LINEUP_Y = GARDEN_ROBOT_Y + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
    /** Y (in) of the leg along the audience wall from the GARDEN to the corridor. */
    static final double GARDEN_EXIT_Y = 22.0;
    /** Bend (in) of the leg from the corridor to the rear shot: the front corner turns clear of the rear FLOWER plate. */
    private static final double REAR_SHOT_VIA_X = 47.0;
    private static final double REAR_SHOT_VIA_Y = 120.0;
    /** Top of the left corridor (in). */
    private static final double CORRIDOR_TOP_Y = 112.0;
    /** The middle of the 4 GARDEN POLLEN (they lie along the audience wall). */
    static final double GARDEN_TARGET_X = (FieldGeometry.RED_GARDEN_POLLEN_X_IN[0]
            + FieldGeometry.RED_GARDEN_POLLEN_X_IN[FieldGeometry.RED_GARDEN_POLLEN_X_IN.length - 1]) / 2.0;
    /** Left corridor: robot center x (in); facing the audience, its left edge is 3.9 in clear of the HIVE keep-out (x 42.94). */
    static final double CORRIDOR_X = 30.0;
    /** Y (in) the robot drops to below the rear shot before it curves to the LOADING ZONE (clear of the rear FLOWER). */
    private static final double REAR_EXIT_Y = 112.0;

    private SelfTipRoutes() {
    }

    // ---- numbers the texts quote, computed from the constants ----

    /** Distance in inches (one decimal) from the ball exit of the robot at this pose to the aim point of the REAR cell. */
    private static String rearStandoff(Pose2 p) {
        CellSpec cell = new AllianceField(new FieldModel(), Alliance.RED).cell(Side.REAR);
        return String.format(Locale.ROOT, "%.1f", RouteShotGeometry.standoff(p, cell));
    }

    /** Gap in inches (one decimal) between the left edge of the robot at {@link #REAR_SHOT} and the rear-wall FLOWER plate. */
    static String rearPlateGapText() {
        double plateRight = FieldGeometry.FLOWER_CENTERS_IN[1][0] + FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN / 2.0;
        return String.format(Locale.ROOT, "%.1f", (REAR_SHOT.x - BioBuzzConstants.Robot.LEFT_EXTENT_IN) - plateRight);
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
                        + "on this step, and it is fine. The robot fires from where it was put, with no drive first. Our AUTO shots all "
                        + "landed when measured (2026-12-15), so the plan counts on this tip; a miss costs it.");
    }

    /** Spare time (s) a bank volley must leave inside the time budget; a bigger volley that leaves less is not planned. */
    static final double BANK_SPARE_SEC = 0.0;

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

    /** True if the route ends inside the time budget with BANK_SPARE_SEC to spare. */
    static boolean fits(AutoRoute route) {
        return route.analyze().totalSeconds() <= RouteAnalysis.timeBudgetSec() - BANK_SPARE_SEC + 1e-9;
    }

    /** "fires all 4" or "fires 3 and keeps 1 for TELEOP": the bank volley in words. */
    static String bankWords(int shots, int held) {
        return shots >= held ? "fires all " + held : "fires " + shots + " and keeps " + (held - shots) + " for TELEOP (all " + held + " do not fit in the time)";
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

    // ---- SELF TIP with the GARDEN: shoot 4 (first tip), take the 4 GARDEN POLLEN, bank them at the rear cell, park ----

    /** The SELF TIP GARDEN routes, written for RED (BLUE is the half turn), parking at the {@code side} end of the LOADING ZONE. */
    public static List<AutoRoute> routes(ParkSide side) {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(gardenBank(side));
        return routes;
    }

    /** "WIGGLES once ..." for the GARDEN pick-up, from Auto.GARDEN_WIGGLE_COUNT and GARDEN_WIGGLE_BACK_IN. */
    static String gardenWiggleWords() {
        int n = BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT;
        double back = Math.min(BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN, BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN);
        String wait = oneDecimal(BioBuzzConstants.Auto.GARDEN_WALL_PAUSE_SEC);
        if (n <= 0 || back <= 0.0) {
            return " At the wall it waits " + wait + " s with the intake on.";
        }
        return " At the wall it waits " + wait + " s, then WIGGLES " + (n == 1 ? "once" : n + " times") + ", intake on: backs up " + oneDecimal(back)
                + " in and drives in again until it hits the wall, and waits " + wait + " s again, to knock the POLLEN off the wall into the intake.";
    }

    /** Lines up in front of the GARDEN, drives straight in and takes its POLLEN (the wedges funnel the corner one in). */
    static AutoRoute.Builder takeTheGarden(AutoRoute.Builder b) {
        return takeTheGarden(b, false);
    }

    /** As {@link #takeTheGarden(AutoRoute.Builder)}; {@code skipIfNoTip}: both steps are skipped when no tip is seen ({@link AutoRoute.Builder#skippedOnGiveUp()}). */
    static AutoRoute.Builder takeTheGarden(AutoRoute.Builder b, boolean skipIfNoTip) {
        b.driveConstant(GARDEN_ROBOT_X, GARDEN_LINEUP_Y, -90.0).label("line up in front of the GARDEN")
                .note("Drives to the spot IN FRONT of the GARDEN, facing the audience wall with the intake toward it: the front edge stops "
                        + oneDecimal(GARDEN_LINEUP_Y - FRONT) + " in off the wall, above the POLLEN, so nothing touches them yet.");
        if (skipIfNoTip) {
            b.skippedOnGiveUp();
        }
        b.intakeGarden(GARDEN_TARGET_X, FieldGeometry.RED_GARDEN_POLLEN_Y_IN, GARDEN_ROBOT_X, GARDEN_ROBOT_Y, -90.0,
                        BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN)
                .note("The 4 GARDEN POLLEN lie in a row along the wall. The robot drives STRAIGHT in, slowly, intake on, until the wedge tips are "
                        + oneDecimal(BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN) + " in from the wall." + gardenWiggleWords()
                        + " Then it backs straight out to the spot in front (never sideways across the row). The side bumper is "
                        + oneDecimal(GARDEN_ROBOT_X - BioBuzzConstants.Robot.RIGHT_EXTENT_IN) + " in off the red wall, so the wall-side wedge pushes the corner POLLEN in too "
                        + "(VERIFY on the field). It never holds more than 4 (G407).");
        if (skipIfNoTip) {
            b.skippedOnGiveUp();
        }
        return b;
    }

    private static AutoRoute gardenBank(final ParkSide side) {
        final int held = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
        // the rear volley only if the whole route still ends inside the time budget with spare; else it parks holding them
        int shots = bankShots(new Bank() {
            @Override
            public AutoRoute build(int n) {
                return gardenBank(side, n, "");
            }
        }, held, 0);
        double sec = gardenBank(side, shots, "").analyze().totalSeconds();
        String description = "THE GARDEN BANK: route 1 with the GARDEN instead of our side-wall FLOWER (use it when the partner wants that FLOWER). "
                + "From the anchor start the robot fires the 4 pre-loads (the first tip), drives along the audience wall to the GARDEN, takes its "
                + held + " POLLEN, goes up the left corridor and across above the HIVE to the REAR cell's shooting pose ("
                + rearStandoff(REAR_SHOT) + " in from it) and "
                + (shots > 0 ? bankWords(shots, held) + " there ONLY after its camera has seen that cell UP and steady (our tip brought it up; it is empty, so they do not tip it: "
                        + "a bank for the second tip, 8 with a partner's 4). With no camera, or if our first volley did not tip the HIVE, the volley is skipped and the robot keeps them. "
                        : "keeps them for TELEOP: a volley there does not fit in the time budget. ")
                + "Then one curved drive takes it to the " + side.zoneEnd + " of the LOADING ZONE, where it parks. "
                + "POINTS: LEAVE 3 + PARK 5 + the tip 20 if the volley tips the HIVE = 28; the banked POLLEN score nothing in AUTO. "
                + "It ends at about " + String.format(Locale.ROOT, "%.0f", sec) + " s on the plan. THE PARTNER: it uses the GARDEN, the left corridor and the rear cell; "
                + "both FLOWERs stay free. WHAT TO WATCH: all 4 GARDEN POLLEN come in (the corner one too).";
        return gardenBank(side, shots, description);
    }

    private static AutoRoute gardenBank(ParkSide side, int shots, String description) {
        Pose2 s = ANCHOR_START;
        Pose2 park = ParkPoses.at(side, ParkPoses.LOW_FACING_WALL);
        int held = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
        AutoRoute.Builder b = takeTheGarden(firstVolley(opening(GARDEN_BANK_PARK, s,
                "SELF TIP: shoot 4 (first tip), take the 4 GARDEN POLLEN" + (shots > 0 ? ", shoot them into the cell that came up" : "") + ", park",
                description,
                "Front edge ON the audience wall (the center of rotation is " + FRONT + " in out), facing the wall, centered on tile C1: the anchor start, "
                        + "a shooting pose, so the first volley needs no drive."), s));
        Pose2 shot = REAR_SHOT;
        b.driveConstant(CORRIDOR_X, GARDEN_EXIT_Y, -90.0).label("along the wall")
                .note("From the spot in front of the GARDEN along the audience wall to the bottom of the left corridor, still facing the wall.")
                .driveReverseTangent(CORRIDOR_X, CORRIDOR_TOP_Y).label("up the left corridor")
                .note("Backwards up the left corridor beside the HIVE and above it, wide of the side-wall FLOWER. The flywheel spins up on the way.")
                .driveLinear(shot.x, shot.y, shot.headingDegrees()).via(REAR_SHOT_VIA_X, REAR_SHOT_VIA_Y).label("to the rear shot")
                .note("Across above the HIVE to the rear cell's shooting pose, turning to face the rear wall with the back toward the HIVE; the leg bends "
                        + "a little low, so the front corner turns clear of the rear FLOWER plate.");
        if (shots > 0) {
            rearBankVolley(b, shots, held);
        }
        return parkAfterTheRearBank(b, park, "Parks at the " + side.zoneEnd + " of the LOADING ZONE (" + side.label + " for the drive team), front toward the red wall, "
                + oneDecimal(park.x - FRONT) + " in off it so the LEAVE is kept (QA21). The " + side.other().zoneEnd + " of the zone stays free for the partner.").build();
    }

    private static String oneDecimal(double v) {
        return String.format(Locale.ROOT, "%.1f", v);
    }
}
