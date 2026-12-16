package org.firstinspires.ftc.teamcode.logic.routes;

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

    // ---- starts and poses the routes share ----
    // Anchor start: front on the audience wall, centered on tile C1, 1 in beside the HIVE's line.
    // Keep every volley within 30 degrees of the cell direction: the validator does not check AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG.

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
}
