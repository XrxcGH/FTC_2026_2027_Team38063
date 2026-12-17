package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;

/**
 * A FLOWER COLLECT in AUTO, the same as the TeleOp assist: the robot stands CENTERED on the FLOWER, front (the intake) toward it,
 * {@code Shovel.COLLECT_STANDOFF_IN} from the plate ({@link #spot}); the shovel goes out there, standing still; it drives straight in
 * slowly until it stalls or {@code COLLECT_DRIVE_IN_MAX_IN} ({@link #collected}); waits {@code COLLECT_SEC} with the intake on; wiggles
 * once ({@code COLLECT_WIGGLE_IN} back and in again, {@link #wiggleBack}); backs straight out until the front is {@code CLEAR_BEFORE_STOW_IN} from the plate ({@link #clear}); then the shovel stows. The robot must
 * come EMPTY (G407: a FLOWER holds 4). Used by {@link RouteAnalysis}, the validator and the runner.
 */
public final class FlowerCollectPlan {
    /** Index of the FLOWER (position in {@code FieldGeometry.FLOWER_CENTERS_IN}). */
    public final int flower;
    /** Where the robot stands while the shovel goes out (and where the move to the FLOWER ends). */
    public final Pose2 spot;
    /** The planned end of the drive in: the spot moved {@link #driveInIn} toward the FLOWER. The robot waits here with the intake on. */
    public final Pose2 collected;
    /** The end of the back-out: the shovel stows here. The INTAKE step ends here. */
    public final Pose2 clear;
    /** Front edge to plate edge at the spot, the longest drive in, and front edge to plate edge where the shovel may stow (in). */
    public final double standoffIn;
    public final double driveInIn;
    public final double clearIn;
    /** The wiggle after the wait: back this far (in) and in again. 0 = none. */
    public final double wiggleIn;
    /** The straight drive in (spot to collected) and the straight back-out (collected to clear), shovel out on both. */
    public final DrivePath driveIn;
    public final DrivePath backOut;
    /** One half of the wiggle (collected to {@link #wiggleIn} further out); the robot drives it out and back in. Null if no wiggle. */
    public final DrivePath wiggleBack;

    private FlowerCollectPlan(AllianceField field, int flower, double frontExtentIn, double standoffIn, double driveInIn, double clearIn,
                              double wiggleIn) {
        double plateEdge = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN;
        this.flower = flower;
        this.standoffIn = standoffIn;
        this.driveInIn = driveInIn;
        this.clearIn = clearIn;
        this.wiggleIn = wiggleIn;
        this.spot = FlowerCollect.spot(field, flower, frontExtentIn, plateEdge, standoffIn);
        this.collected = FlowerCollect.spot(field, flower, frontExtentIn, plateEdge, standoffIn - driveInIn);
        this.clear = FlowerCollect.spot(field, flower, frontExtentIn, plateEdge, clearIn);
        this.driveIn = DrivePath.straight(spot, collected);
        this.backOut = DrivePath.straight(collected, clear);
        this.wiggleBack = wiggleIn > 0.0
                ? DrivePath.straight(collected, FlowerCollect.spot(field, flower, frontExtentIn, plateEdge, standoffIn - driveInIn + wiggleIn))
                : null;
    }

    /** The collect at FLOWER {@code flower} with the real robot's numbers (Robot.FRONT_EXTENT_IN, Shovel.*). */
    public static FlowerCollectPlan plan(AllianceField field, int flower) {
        return plan(field, flower, BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN, BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_MAX_IN,
                BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN);
    }

    /** As {@link #plan(AllianceField, int)} with other distances (in): tests use it for a collect that is NOT the real one. */
    public static FlowerCollectPlan plan(AllianceField field, int flower, double standoffIn, double driveInIn, double clearIn) {
        return new FlowerCollectPlan(field, flower, BioBuzzConstants.Robot.FRONT_EXTENT_IN, standoffIn, driveInIn, clearIn,
                BioBuzzConstants.Shovel.COLLECT_WIGGLE_IN);
    }

    /** The collect an INTAKE step makes, or null if it is not from a FLOWER or no FLOWER is near its target (the validator warns). */
    public static FlowerCollectPlan of(Step.Intake step, AllianceField field) {
        if (step.source() != IntakeSource.FLOWER) {
            return null;
        }
        int f = field.nearestFlower(step.target());
        return f < 0 ? null : plan(field, f);
    }

    /** One short line for lists, e.g. "FLOWER 2: shovel out 6.0 in from the plate, in 6.0 in, out until 6.0 in". */
    public String describe() {
        return String.format(Locale.ROOT, "FLOWER %d: shovel out %.1f in from the plate, in %.1f in, out until %.1f in", flower + 1, standoffIn,
                driveInIn, clearIn);
    }
}
