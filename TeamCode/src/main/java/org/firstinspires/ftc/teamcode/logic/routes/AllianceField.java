package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * The field as one alliance sees it: its own half, LOADING ZONE, GARDEN, keep-outs and the other alliance's zones.
 * Numbers in {@link BioBuzzConstants} are for RED; BLUE is turned half a turn.
 */
public final class AllianceField {
    private final FieldModel model;
    private final Alliance alliance;
    private final double size;
    private final double center;
    private final List<Rect> plates;

    public AllianceField(FieldModel model, Alliance alliance) {
        this.model = model;
        this.alliance = alliance;
        this.size = model.size();
        this.center = model.center();
        List<Rect> built = new ArrayList<Rect>();
        for (int i = 0; i < FieldGeometry.FLOWER_CENTERS_IN.length; i++) {
            built.add(alongWallBox(flowerWallPoint(i), flowerInward(i), FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN / 2.0,
                    FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN));
        }
        this.plates = Collections.unmodifiableList(built);
    }

    public Alliance alliance() {
        return alliance;
    }

    public FieldModel model() {
        return model;
    }

    public Rect fieldRect() {
        return model.fieldRect();
    }

    public Rect hiveFrame() {
        return model.hiveFrame();
    }

    /**
     * The HIVE frame grown by {@link AutoPlanning.Checker#HIVE_KEEPOUT_MARGIN_IN} on every side: no robot part may be there.
     * The gap under the frame counts as solid.
     */
    public Rect hiveKeepOut() {
        return model.hiveFrame().inflate(AutoPlanning.Checker.HIVE_KEEPOUT_MARGIN_IN);
    }

    /**
     * The four FLOWER plates (no margin) as boxes, in the order of {@code FieldGeometry.FLOWER_CENTERS_IN}: from the wall out to
     * {@code FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN}, {@code FLOWER_PLATE_ALONG_WALL_IN} long, centered on the FLOWER.
     */
    public List<Rect> flowerPlates() {
        return plates;
    }

    /** One FLOWER plate. */
    public Rect flowerPlate(int index) {
        return plates.get(index);
    }

    /** A FLOWER plate grown by {@link AutoPlanning.Checker#FLOWER_KEEPOUT_MARGIN_IN}: where the robot may not be. */
    public Rect flowerKeepOut(int index) {
        return plates.get(index).inflate(AutoPlanning.Checker.FLOWER_KEEPOUT_MARGIN_IN);
    }

    /**
     * The wall bracket of FLOWER {@code index}: from the wall out to {@code FieldGeometry.FLOWER_BRACKET_PROTRUSION_IN}, centered on it.
     * It sits 11.44 to 11.84 in above the tile, so only a robot part taller than that can touch it.
     */
    public Rect flowerBracket(int index) {
        return alongWallBox(flowerWallPoint(index), flowerInward(index), FieldGeometry.FLOWER_BRACKET_ALONG_WALL_IN / 2.0,
                FieldGeometry.FLOWER_BRACKET_PROTRUSION_IN);
    }

    /** The center of FLOWER {@code index} (inches). */
    public Point2 flowerCenter(int index) {
        double[] c = FieldGeometry.FLOWER_CENTERS_IN[index];
        return new Point2(c[0], c[1]);
    }

    /** Unit vector into the field from FLOWER {@code index}'s wall: (1, 0) left, (-1, 0) right, (0, 1) audience, (0, -1) rear wall. */
    public Point2 flowerInward(int index) {
        Point2 c = flowerCenter(index);
        double toLeft = c.x;
        double toRight = size - c.x;
        double toAudience = c.y;
        double toRear = size - c.y;
        double nearest = Math.min(Math.min(toLeft, toRight), Math.min(toAudience, toRear));
        if (nearest == toLeft) {
            return new Point2(1.0, 0.0);
        }
        if (nearest == toRight) {
            return new Point2(-1.0, 0.0);
        }
        if (nearest == toAudience) {
            return new Point2(0.0, 1.0);
        }
        return new Point2(0.0, -1.0);
    }

    /** The wall point straight behind the FLOWER's center line (where its POLLEN stack stands). */
    public Point2 flowerWallPoint(int index) {
        Point2 c = flowerCenter(index);
        Point2 n = flowerInward(index);
        double out = FieldGeometry.FLOWER_POLLEN_CENTER_FROM_WALL_IN;
        return new Point2(c.x - n.x * out, c.y - n.y * out);
    }

    /** Distance of a point from the FLOWER's wall, in inches (positive = field side). */
    public double flowerWallDistance(int index, Point2 p) {
        Point2 w = flowerWallPoint(index);
        Point2 n = flowerInward(index);
        return (p.x - w.x) * n.x + (p.y - w.y) * n.y;
    }

    /** Distance along the wall from the FLOWER's center line, in inches (sign = direction along the wall; near 0 = lined up). */
    public double flowerLateral(int index, Point2 p) {
        Point2 c = flowerCenter(index);
        Point2 n = flowerInward(index);
        return (p.x - c.x) * -n.y + (p.y - c.y) * n.x;
    }

    /** Heading (radians) of a robot facing FLOWER {@code index}'s wall squarely, front toward the wall. */
    public double flowerFacingHeading(int index) {
        Point2 n = flowerInward(index);
        return Math.atan2(-n.y, -n.x);
    }

    /**
     * Turns a wall-frame pose of FLOWER {@code index} into a field pose. {@code depthIn}: inches out from the wall; {@code alongIn}:
     * inches along it (+ = 90 deg counter-clockwise from inward); {@code wallHeadingRad}: rad from inward (180 deg = facing the wall).
     */
    public Pose2 flowerPose(int index, double depthIn, double alongIn, double wallHeadingRad) {
        Point2 n = flowerInward(index);
        Point2 w = flowerWallPoint(index);
        double x = w.x + n.x * depthIn - n.y * alongIn;
        double y = w.y + n.y * depthIn + n.x * alongIn;
        return new Pose2(x, y, Math.atan2(n.y, n.x) + wallHeadingRad);
    }

    /** The box from the wall out to {@code depth} inches, {@code half} inches either side of the wall point. */
    private static Rect alongWallBox(Point2 wall, Point2 n, double half, double depth) {
        // n points into the field; (-n.y, n.x) runs along the wall
        double ax = wall.x - n.y * half;
        double ay = wall.y + n.x * half;
        double bx = wall.x + n.x * depth + n.y * half;
        double by = wall.y + n.y * depth - n.x * half;
        return new Rect(ax, bx, ay, by);
    }

    /** True if the FLOWER is on this alliance's half (the other half is off limits in AUTO, rule G402). */
    public boolean isOwnFlower(int index) {
        return isOwnSide(flowerCenter(index).x);
    }

    /** This alliance's half of the field. */
    public Rect ownHalf() {
        return alliance == Alliance.RED ? new Rect(0, center, 0, size) : new Rect(center, size, 0, size);
    }

    /** This alliance's half, cut back {@code lineMarginIn} inches from the center line (where AUTO keeps the whole robot). */
    public Rect ownHalf(double lineMarginIn) {
        return alliance == Alliance.RED ? new Rect(0, center - lineMarginIn, 0, size) : new Rect(center + lineMarginIn, size, 0, size);
    }

    /** True if x is on this alliance's side of the center line (the line itself counts as own). */
    public boolean isOwnSide(double x) {
        return alliance == Alliance.RED ? x <= center + 1e-9 : x >= center - 1e-9;
    }

    /** Inches a point is past the center line into the opponent half (zero or negative on the own side). */
    public double pastCenterLine(double x) {
        return alliance == Alliance.RED ? x - center : center - x;
    }

    /** Inches the robot outline reaches past the center line into the opponent half (zero or negative = whole robot on our side). */
    public double bodyPastCenterLine(Footprint fp) {
        Rect b = fp.bounds();
        return alliance == Alliance.RED ? b.maxX - center : center - b.minX;
    }

    /** The LOADING ZONE of the given alliance. */
    public Rect loadingZone(Alliance a) {
        Rect red = new Rect(FieldGeometry.RED_LOADING_ZONE_X_MIN_IN, FieldGeometry.RED_LOADING_ZONE_X_MAX_IN,
                FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN, FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN);
        return a == Alliance.RED ? red : red.rotated180(center, center);
    }

    /** The GARDEN zone of the given alliance. */
    public Rect garden(Alliance a) {
        Rect red = new Rect(FieldGeometry.RED_GARDEN_X_MIN_IN, FieldGeometry.RED_GARDEN_X_MAX_IN,
                FieldGeometry.RED_GARDEN_Y_MIN_IN, FieldGeometry.RED_GARDEN_Y_MAX_IN);
        return a == Alliance.RED ? red : red.rotated180(center, center);
    }

    /** Centers of the 4 POLLEN in the GARDEN of the given alliance at match start. */
    public List<Point2> gardenPollen(Alliance a) {
        List<Point2> out = new ArrayList<Point2>();
        for (double x : FieldGeometry.RED_GARDEN_POLLEN_X_IN) {
            Point2 red = new Point2(x, FieldGeometry.RED_GARDEN_POLLEN_Y_IN);
            out.add(a == Alliance.RED ? red : new Point2(size - red.x, size - red.y));
        }
        return Collections.unmodifiableList(out);
    }

    public Rect ownLoadingZone() {
        return loadingZone(alliance);
    }

    public Rect ownGarden() {
        return garden(alliance);
    }

    /** The middle of the own GARDEN POLLEN line: the target point of a GARDEN intake. */
    public Point2 ownGardenPollenCenter() {
        List<Point2> p = gardenPollen(alliance);
        double sx = 0;
        double sy = 0;
        for (Point2 q : p) {
            sx += q.x;
            sy += q.y;
        }
        return new Point2(sx / p.size(), sy / p.size());
    }

    public CellSpec cell(Side side) {
        return model.cell(alliance, side);
    }

    /** The cell of this alliance's HIVE that is UP at match start. */
    public Side initialUpSide() {
        return model.initialUpSide(alliance);
    }

    /**
     * Plan view footprint of a cell: 21.06 in wide ({@code FieldGeometry.CELL_PLAN_WIDTH_X_IN}) on its HIVE axis, out from the pivot line.
     * An UP cell is the long box out of the frame; a DOWN cell overhangs the frame the other way.
     */
    public Rect cellPlan(Alliance a, Side side, boolean up) {
        if (a == Alliance.BLUE) {
            // the blue cell on a side is the half-turn image of the red cell on the opposite side
            return cellPlan(Alliance.RED, side.opposite(), up).rotated180(center, center);
        }
        double near = up ? FieldGeometry.UP_CELL_PLAN_OUT_NEAR_IN : FieldGeometry.DOWN_CELL_PLAN_OUT_NEAR_IN;
        double far = up ? FieldGeometry.UP_CELL_PLAN_OUT_FAR_IN : FieldGeometry.DOWN_CELL_PLAN_OUT_FAR_IN;
        double axis = FieldGeometry.RED_HIVE_AXIS_X_IN;
        double half = FieldGeometry.CELL_PLAN_WIDTH_X_IN / 2.0;
        double y0 = center + side.ySign() * near;
        double y1 = center + side.ySign() * far;
        return new Rect(axis - half, axis + half, y0, y1);
    }

    /**
     * G409 SPILL ZONE of the cell of {@code a}'s HIVE that tips down on {@code side}: where POLLEN lands (31 to 35 in from the pivot line).
     * Across: cell width plus {@code GameRules.TIP_SPILL_MARGIN_IN} each side. Along: out to {@code GameRules.TIP_SPILL_REACH_IN} (40 in).
     */
    public Rect spillZone(Alliance a, Side side) {
        if (a == Alliance.BLUE) {
            return spillZone(Alliance.RED, side.opposite()).rotated180(center, center);
        }
        double margin = GameRules.TIP_SPILL_MARGIN_IN;
        double axis = FieldGeometry.RED_HIVE_AXIS_X_IN;
        double half = FieldGeometry.CELL_PLAN_WIDTH_X_IN / 2.0;
        double nearOut = FieldGeometry.UP_CELL_PLAN_OUT_NEAR_IN - margin;
        double farOut = GameRules.TIP_SPILL_REACH_IN;
        return new Rect(axis - half - margin, axis + half + margin, center + side.ySign() * nearOut, center + side.ySign() * farOut);
    }

    /** The nearest FLOWER within the matching radius of the point, or -1. */
    public int nearestFlower(Point2 p) {
        int best = -1;
        double bestDist = AutoPlanning.Checker.INTAKE_TARGET_MATCH_RADIUS_IN;
        for (int i = 0; i < FieldGeometry.FLOWER_CENTERS_IN.length; i++) {
            double d = flowerCenter(i).distanceTo(p);
            if (d <= bestDist) {
                bestDist = d;
                best = i;
            }
        }
        return best;
    }

    /** The alliance whose GARDEN zone is within the matching radius of the point, or null. */
    public Alliance nearestGarden(Point2 p) {
        Alliance best = null;
        double bestDist = AutoPlanning.Checker.INTAKE_TARGET_MATCH_RADIUS_IN;
        for (Alliance a : Alliance.values()) {
            Rect g = garden(a);
            double dx = Math.max(Math.max(g.minX - p.x, 0.0), p.x - g.maxX);
            double dy = Math.max(Math.max(g.minY - p.y, 0.0), p.y - g.maxY);
            double d = Math.hypot(dx, dy);
            if (d <= bestDist) {
                bestDist = d;
                best = a;
            }
        }
        return best;
    }

    /** The nominal shooting pose in front of the given cell of this alliance's HIVE. */
    public Pose2 nominalShootPose(Side side) {
        return RouteShotGeometry.nominalPose(cell(side));
    }
}
