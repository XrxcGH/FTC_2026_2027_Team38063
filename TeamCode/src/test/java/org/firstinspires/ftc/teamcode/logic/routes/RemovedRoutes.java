package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;

/**
 * Routes that left the catalog on 2026-12-04, kept here so the tests that need them still run: two refused routes (a timed volley
 * that turns through the wall, and one that drives through the HIVE), two routes whose volley pose the solver picks, and a camera-gated
 * top-up. Not in the menu. Route 5 (GARDEN 3, no park) left the menu on 2026-12-05 (the GARDEN 4 routes do the same with one more POLLEN);
 * it is kept as the plain example route of the drawing tests. Route 7 (shoot 4, GARDEN 4, park) left the menu on 2026-12-16 (no GARDEN
 * routes any more); it is kept for the tests of the GARDEN pick-up, which the planner and the runner still have. Route 10 (the rear bank) left
 * then too; it is kept for the test of the half turn while driving.
 */
public final class RemovedRoutes {
    public static final String RED_B1 = "red_b1";
    public static final String RED_C1 = "red_c1";
    public static final String WALL_SHOOT_PARK = "wall_shoot_park";
    public static final String GARDEN_TOPUP_PARK = "self_garden_topup_park";
    /** Route 5 as it was before 2026-12-04: from tile B1, the solver picks the volley pose (a nominal pose in the plan). */
    public static final String GARDEN_THREE_B1 = "self_garden3_b1";
    /** Route 5 until 2026-12-05: anchor start, shoot 4, take 3 GARDEN POLLEN, stop off the wall (no park). */
    public static final String GARDEN_THREE = "self_garden3_no_park";
    /** Route 7 until 2026-12-16: anchor start, shoot 4, take the 4 GARDEN POLLEN, park low in the LOADING ZONE holding them. */
    public static final String GARDEN_CARRY_PARK = "self_garden_carry_park";
    /** Route 10 until 2026-12-16: shoot 4, GARDEN 4, backwards up the left corridor, a half turn to the rear shot, bank 4, park. */
    public static final String REAR_BANK = "self_rear_bank_park";

    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    private RemovedRoutes() {
    }

    /** Every removed route kept here, in the order of the ids above. */
    public static java.util.List<AutoRoute> all() {
        return java.util.Arrays.asList(redB1(), redC1(), wallShootPark(), gardenTopUpPark(), gardenThreeFromB1(), gardenThree(),
                gardenCarryPark(), rearBank());
    }

    /** A removed route by its old id, or else the catalog route with that id. */
    public static AutoRoute byId(String id) {
        if (RED_B1.equals(id)) {
            return redB1();
        }
        if (RED_C1.equals(id)) {
            return redC1();
        }
        if (WALL_SHOOT_PARK.equals(id)) {
            return wallShootPark();
        }
        if (GARDEN_TOPUP_PARK.equals(id)) {
            return gardenTopUpPark();
        }
        if (GARDEN_THREE_B1.equals(id)) {
            return gardenThreeFromB1();
        }
        if (GARDEN_THREE.equals(id)) {
            return gardenThree();
        }
        if (GARDEN_CARRY_PARK.equals(id)) {
            return gardenCarryPark();
        }
        if (REAR_BANK.equals(id)) {
            return rearBank();
        }
        return RouteCatalog.byId(id);
    }

    /** Refused: a fixed-time volley whose turn swings through the audience wall, and a corridor leg that clips the HIVE keep-out (4 ERROR, 2 WARN). */
    public static AutoRoute redB1() {
        return AutoRoute.builder(RED_B1)
                .title("Shoot 4 for a fixed time, then along the side wall to the LOADING ZONE (do not run)")
                .description("A refused example: a timed volley that turns through the wall.")
                .startTile("B1")
                .start(35.0, 9.2, -90)
                .shootUp(35.0, 9.2, -115, 4).launchSeconds(5.0)
                .waitSeconds(4.5)
                .driveReverseTangent(35.8, 90, -90).label("path1")
                .driveReverseTangent(12, 90, 0).label("path2")
                .park(12, 90, 0)
                .build();
    }

    /** Refused: a fixed-time volley, then a straight leg through the HIVE footprint (2 ERROR, 1 WARN). */
    public static AutoRoute redC1() {
        return AutoRoute.builder(RED_C1)
                .title("Shoot 4 for a fixed time, then through the HIVE to the LOADING ZONE (do not run)")
                .description("A refused example: it drives through the HIVE.")
                .startTile("C1")
                .start(58.0, 9.2, -90)
                .shootUp(58.0, 9.2, -90, 4).launchSeconds(5.0)
                .waitSeconds(4.5)
                .driveReverseTangent(62.0, 118.1, -90).label("path1")
                .driveReverseTangent(58.0, 118.1, -90).label("path2")
                .driveReverseTangent(12.0, 118.1, -90).label("path3")
                .park(12.0, 118.1, 0)
                .build();
    }

    /** Valid: shoots 4 from the pose the solver picks (a nominal pose in the plan), corridor, park. */
    public static AutoRoute wallShootPark() {
        return AutoRoute.builder(WALL_SHOOT_PARK)
                .title("Shoot 4 from the start wall (tips the HIVE), side corridor to the LOADING ZONE, park")
                .description("Starts in tile C1, fires the 4 pre-loads from the pose the solver picks, side corridor, park. It parks standing about "
                        + String.format(Locale.ROOT, "%.1f", 12.0 - BioBuzzConstants.Robot.REAR_EXTENT_IN) + " in off the red wall, because a robot that touches ANY wall at the end of AUTO loses its LEAVE (QA21).")
                .startTile("C1")
                .start(58.0, FRONT, -90)
                .shootUp(4)
                .driveConstant(30.0, 14.8, -90.0).label("along the wall")
                .driveReverseTangent(30.0, 100.0).label("corridor")
                .driveLinear(12.0, 108.0, 0.0).label("to zone")
                .park(12.0, 108.0, 0.0)
                .build();
    }

    /** Valid: shoot 4, the GARDEN, back to the start and a camera-gated top-up volley at the same cell, then park. */
    public static AutoRoute gardenTopUpPark() {
        double x = SelfTipRoutes.ANCHOR_START.x;
        double gardenY = FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN;
        return AutoRoute.builder(GARDEN_TOPUP_PARK)
                .title("Shoot 4, refill at the GARDEN, shoot again only if the HIVE did not tip, then park")
                .description("A top-up example: the second volley fires only if the camera still shows the audience cell UP.")
                .startTile("C1")
                .start(x, FRONT, -90)
                .shootUp(x, FRONT, -90, 4)
                .driveConstant(9.5, gardenY + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, -90.0).label("line up in front of the GARDEN")
                .intakeGarden(5.735, 1.4, 9.5, gardenY, -90.0, BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN)
                .driveLinear(x, FRONT, -90.0).label("back to the shot")
                .shootSide(Side.AUDIENCE, x, FRONT, -90.0, BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN)
                .driveConstant(30.0, 14.8, -90.0).label("along the wall")
                .driveLinear(ParkPoses.LOW_FACING_FIELD.x, ParkPoses.LOW_FACING_FIELD.y, 0.0).label("to the zone")
                .park(ParkPoses.LOW_FACING_FIELD.x, ParkPoses.LOW_FACING_FIELD.y, 0.0)
                .build();
    }

    /** Valid: from tile B1, shoots 4 from the pose the solver picks (about 25 degrees off the cell's line), takes 3 GARDEN POLLEN, steps off the wall. */
    public static AutoRoute gardenThreeFromB1() {
        double x = TileGrid.centerX(1);
        double gardenY = FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN;
        return AutoRoute.builder(GARDEN_THREE_B1)
                .title("TIP 1: shoot 4 from a spot the planner picks, take 3 GARDEN POLLEN, stop off the wall")
                .description("A planner-picked volley example: starts in tile B1, the solver drives to the nearest shooting spot it allows.")
                .startTile("B1")
                .start(x, FRONT, -90)
                .note("Front edge ON the audience wall, the robot centered on tile B1.")
                .shootUp(4)
                .note("AUTO pose: the solver drives from B1 to the nearest spot it allows; the diagram shows the nominal pose in front of the cell.")
                .driveConstant(9.0, gardenY + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, -90).label("line up in front of the GARDEN")
                .intakeGarden(5.7, 1.4, 9.0, gardenY, -90, 3)
                .driveConstant(20.0, 24.0, -90).label("off the wall")
                .build();
    }

    /** Route 5 as it was until 2026-12-05 (built exactly as the catalog built it, shorter notes). */
    public static AutoRoute gardenThree() {
        double gardenRobotY = FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN;
        double gardenLineUpY = gardenRobotY + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
        Pose2 anchor = SelfTipRoutes.ANCHOR_START;
        return SelfTipRoutes.firstVolley(SelfTipRoutes.opening(GARDEN_THREE, anchor,
                "TIP 1: shoot 4 (tips the HIVE), take 3 GARDEN POLLEN, stop off the wall (no park)",
                "Fires the 4 pre-loads at the UP cell from the anchor start, takes 3 of the 4 GARDEN POLLEN and stops off the wall. LEAVE 3 + our TIP 20.",
                "Front edge ON the audience wall, facing the wall, centered on tile C1."), anchor)
                .driveConstant(9.0, gardenLineUpY, -90).label("line up in front of the GARDEN")
                    .note("Drives to the spot in front of the GARDEN with the intake facing the wall.")
                .intakeGarden(5.7, 1.4, 9.0, gardenRobotY, -90, 3)
                    .note("Drives straight in with the intake on, takes 3, backs straight out.")
                .driveConstant(20.0, 24.0, -90).label("off the wall")
                    .note("Ends with the whole footprint more than 1.5 in off every wall: LEAVE.")
                .build();
    }

    /** Route 7 as it was until 2026-12-16 (built exactly as the catalog built it, shorter texts). */
    public static AutoRoute gardenCarryPark() {
        double robotX = SelfTipRoutes.GARDEN_ROBOT_X;
        double robotY = FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN;
        double lineUpY = robotY + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
        Pose2 anchor = SelfTipRoutes.ANCHOR_START;
        Pose2 park = ParkPoses.LOW_FACING_FIELD;
        return SelfTipRoutes.firstVolley(SelfTipRoutes.opening(GARDEN_CARRY_PARK, anchor,
                "TIP 1: shoot 4, take the 4 GARDEN POLLEN and park in the LOADING ZONE with them",
                "Fires the 4 pre-loads from the anchor start, takes all 4 GARDEN POLLEN and parks low in the zone holding them. LEAVE 3 + PARK 5 + our TIP 20.",
                "Front edge ON the audience wall, facing the wall, centered on tile C1: a shooting pose already."), anchor)
                .driveConstant(robotX, lineUpY, -90.0).label("line up in front of the GARDEN")
                    .note("Drives to the spot in front of the GARDEN with the intake facing the wall.")
                .intakeGarden(SelfTipRoutes.GARDEN_TARGET_X, FieldGeometry.RED_GARDEN_POLLEN_Y_IN, robotX, robotY, -90.0,
                        BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN)
                    .note("Drives straight in with the intake on, waits at the wall, wiggles, backs straight out.")
                .driveConstant(SelfTipRoutes.CORRIDOR_X, 14.8, -90.0).label("along the wall")
                    .note("Slides along the audience wall to the left corridor.")
                .driveLinear(park.x, park.y, park.headingDegrees()).label("to the zone")
                    .note("Up the left side into the LOADING ZONE, turning on the way.")
                .park(park.x, park.y, park.headingDegrees())
                    .note("Parks low in the LOADING ZONE, off the red wall (QA21).")
                .build();
    }

    /** Route 10 as it was until 2026-12-16 with a bank of 4 (built as the catalog built it, shorter texts): the one route with a half turn while it drives. */
    public static AutoRoute rearBank() {
        double robotX = SelfTipRoutes.GARDEN_ROBOT_X;
        double robotY = FRONT + BioBuzzConstants.Auto.GARDEN_FRONT_GAP_IN;
        double lineUpY = robotY + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN;
        Pose2 anchor = SelfTipRoutes.ANCHOR_START;
        Pose2 rear = SelfTipRoutes.REAR_SHOT;
        int held = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
        AutoRoute.Builder b = SelfTipRoutes.firstVolley(SelfTipRoutes.opening(REAR_BANK, anchor,
                "TIP 1: shoot 4, take the 4 GARDEN POLLEN, bank them in the rear cell, park",
                "Fires the 4 pre-loads from the anchor start, takes the 4 GARDEN POLLEN, banks them in the rear cell that came up and parks. LEAVE 3 + PARK 5 + our TIP 20.",
                "Front edge ON the audience wall, facing the wall, centered on tile C1: a shooting pose already."), anchor)
                .driveConstant(robotX, lineUpY, -90.0).label("line up in front of the GARDEN")
                    .note("Drives to the spot in front of the GARDEN with the intake facing the wall.")
                .intakeGarden(SelfTipRoutes.GARDEN_TARGET_X, FieldGeometry.RED_GARDEN_POLLEN_Y_IN, robotX, robotY, -90.0, held)
                    .note("Drives straight in with the intake on, waits at the wall, wiggles, backs straight out.")
                .driveConstant(SelfTipRoutes.CORRIDOR_X, 22.0, -90.0).label("along the wall")
                    .note("Along the audience wall to the left corridor.")
                .driveReverseTangent(SelfTipRoutes.CORRIDOR_X, 112.0).label("up the left corridor")
                    .note("Backwards up the left corridor, past the HIVE and above it.")
                // the half turn (180 deg) while it drives; the leg bends a little low so the front corner clears the plate
                .driveLinear(rear.x, rear.y, rear.headingDegrees()).via(47.0, 120.0).label("to the rear shot")
                    .note("Across above the HIVE to the rear shot, turning to face the rear wall on the way.");
        SelfTipRoutes.rearBankVolley(b, held, held);
        return SelfTipRoutes.parkAfterTheRearBank(b, ParkPoses.LOW_FACING_FIELD, "Parks low in the LOADING ZONE, off the red wall (QA21).").build();
    }
}
