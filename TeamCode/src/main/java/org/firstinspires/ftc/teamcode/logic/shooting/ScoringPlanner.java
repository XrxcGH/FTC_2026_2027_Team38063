package org.firstinspires.ftc.teamcode.logic.shooting;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.driving.PathPlanner;
import org.firstinspires.ftc.teamcode.logic.driving.RouteSweep;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;

/**
 * Finds the closest feasible pose to shoot into a given UP cell: shooter (robot back) aimed at the opening, in a cone, in table range.
 * It must fit the field, clear the HIVE and FLOWERS, and be drivable. Cheapest (inches driven) wins, else {@link Status#NO_FEASIBLE_POSE}.
 */
public final class ScoringPlanner {
    /** Passes of the aim in {@link #standAt}: each one cuts the aim error about 5 times (the ball exit moves as the robot turns). */
    private static final int AIM_PASSES = 10;

    /**
     * Planner settings that are not field geometry; public so tests can change them. Lengths are inches, angles degrees
     * unless the name says otherwise.
     */
    public static final class Config {
        /** Ball exit position forward of the rotation center, in inches (negative = toward the back). */
        public double launchForwardIn;
        /** Ball exit position sideways of the rotation center, in inches (positive = robot's left). */
        public double launchLeftIn;
        /** Where the robot's edges lie around its center of rotation (see {@link RobotShape}). Never use half the length or width. */
        public RobotShape robot;
        /** Extra clearance kept around the HIVE frame and FLOWERS beyond the robot's own size. */
        public double keepOutMarginIn;
        /** How close the robot's edge may come to a perimeter wall (0 = touching). */
        public double wallClearanceIn;
        /** Shortest range the search tries (the shortest shot-table row plus a safety margin). */
        public double rangeMinIn;
        /** Longest range the search tries (the longest shot-table row minus a safety margin). */
        public double rangeMaxIn;
        /** The range preferred when several poses are about equally good. */
        public double preferredRangeIn;
        /** Half-angle of the shooting cone around the opening's center line, in degrees. */
        public double coneHalfAngleDeg;
        /** Search step across the cone, in degrees. */
        public double coneStepDeg;
        /** Search step across the range band, in inches. */
        public double rangeStepIn;
        /** Cost of turning the robot, in inches of driving per degree turned. */
        public double rotationCostPerDeg;
        /** Cost of a range away from {@link #preferredRangeIn}, in inches of driving per inch of difference. */
        public double rangeCostPerIn;
        /** Cost of standing off the opening's center line, in inches of driving per degree of azimuth. */
        public double azimuthCostPerDeg;
        /** The route check samples at least every this many inches of driving (see {@link RouteSweep}). */
        public double sweepStepIn;
        /** The route check also samples at least every this many degrees of turning. */
        public double sweepStepDeg;
        /**
         * True if the planner may drive UNDER the HIVE, between its foot bars ({@code AutoShoot.ALLOW_UNDER_HIVE}, default false).
         * If the lane route is not safe, it goes around the whole frame.
         */
        public boolean allowUnderHive;
        /** The route check forgives this many inches of squeeze, for rounding. */
        public double sweepToleranceIn;
        /** The route check never looks finer than this many inches. */
        public double sweepMinStepIn;
        /** The most degrees per inch of driving a squeezed-in turn may ask of the robot. */
        public double maxTurnDegPerIn;
        /** A squeezed-in turn is finished this many inches before the stretch with room to turn ends. */
        public double turnSettleIn;
        /** The drive drops route points closer together than this many inches (see {@link HeadingProfile}). */
        public double minLegIn;
        /** A detour looks for its bend at points around a ring, one every this many degrees. */
        public double detourAngleStepDeg;
        /**
         * Where the whole robot must stay (field frame, in); null = the whole field (TeleOp). AUTO: our half, short of the center
         * line by its margin (rule G402), so a volley's step never crosses the line.
         */
        public Rect area;

        /**
         * The configuration the robot runs with. The range band is the shot table's range shrunk by
         * {@code RANGE_MARGIN_IN} at each end.
         */
        public static Config fromConstants(ShotTable table) {
            Config c = new Config();
            c.launchForwardIn = BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN;
            c.launchLeftIn = BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN;
            c.robot = RobotShape.fromConstants();
            c.keepOutMarginIn = AutoAimSettings.AutoShoot.KEEPOUT_MARGIN_IN;
            c.allowUnderHive = AutoAimSettings.AutoShoot.ALLOW_UNDER_HIVE;
            c.wallClearanceIn = AutoAimSettings.AutoShoot.WALL_CLEARANCE_IN;
            c.rangeMinIn = table.minRange() + BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
            c.rangeMaxIn = table.maxRange() - BioBuzzConstants.Shooter.RANGE_MARGIN_IN;
            c.preferredRangeIn = AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN;
            c.coneHalfAngleDeg = AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG;
            c.coneStepDeg = AutoAimSettings.AutoShoot.SHOOT_CONE_STEP_DEG;
            c.rangeStepIn = AutoAimSettings.AutoShoot.SHOOT_RANGE_STEP_IN;
            c.rotationCostPerDeg = AutoAimSettings.AutoShoot.PLAN_ROTATION_COST_IN_PER_DEG;
            c.rangeCostPerIn = AutoAimSettings.AutoShoot.PLAN_RANGE_COST_IN_PER_IN;
            c.azimuthCostPerDeg = AutoAimSettings.AutoShoot.PLAN_AZIMUTH_COST_IN_PER_DEG;
            c.sweepStepIn = AutoAimSettings.AutoShoot.PATH_SWEEP_STEP_IN;
            c.sweepStepDeg = AutoAimSettings.AutoShoot.PATH_SWEEP_STEP_DEG;
            c.sweepToleranceIn = AutoAimSettings.AutoShoot.PATH_SWEEP_TOLERANCE_IN;
            c.sweepMinStepIn = AutoAimSettings.AutoShoot.PATH_SWEEP_MIN_STEP_IN;
            c.maxTurnDegPerIn = AutoAimSettings.AutoShoot.PATH_MAX_TURN_DEG_PER_IN;
            c.turnSettleIn = AutoAimSettings.AutoShoot.PATH_TURN_SETTLE_IN;
            c.minLegIn = AutoAimSettings.AutoShoot.PATH_MIN_LEG_IN;
            c.detourAngleStepDeg = AutoAimSettings.AutoShoot.PATH_DETOUR_ANGLE_STEP_DEG;
            return c;
        }

        /**
         * TeleOp auto-aim (BioBuzzRobot): only the scoring arc. AutoShoot.PREFERRED_RANGE_IN (kept inside the band above), or up to
         * Positioning.ARC_RANGE_BAND_IN closer or farther (inside the shot table) at a small cost per inch, within
         * Positioning.ARC_HALF_ANGLE_DEG of the opening's center line, no cost for standing off it: the closest safe point on the arc.
         */
        public static Config scoringArc(ShotTable table) {
            Config c = fromConstants(table);
            double arc = Math.max(c.rangeMinIn, Math.min(c.rangeMaxIn, AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN));
            double step = AutoAimSettings.Positioning.ARC_RANGE_STEP_IN;
            double band = AutoAimSettings.Positioning.ARC_RANGE_BAND_IN;
            // whole steps from the anchor, so the anchor itself is one of the ranges tried
            int below = (int) Math.floor(Math.min(band, arc - c.rangeMinIn) / step + 1e-9);
            int above = (int) Math.floor(Math.min(band, c.rangeMaxIn - arc) / step + 1e-9);
            c.rangeMinIn = arc - below * step;
            c.rangeMaxIn = arc + above * step;
            c.rangeStepIn = step;
            c.rangeCostPerIn = AutoAimSettings.Positioning.ARC_RANGE_COST_IN_PER_IN;
            c.preferredRangeIn = arc;
            c.coneHalfAngleDeg = AutoAimSettings.Positioning.ARC_HALF_ANGLE_DEG;
            c.azimuthCostPerDeg = 0.0;
            return c;
        }
    }

    /** Whether the search found a usable pose. */
    public enum Status {
        /** A feasible pose was found. */
        OK,
        /** Every candidate was blocked (wall, HIVE frame, FLOWER) or unreachable. The controller faults. */
        NO_FEASIBLE_POSE
    }

    /** The planner's answer. {@code pose}, {@code waypoints} etc. are only meaningful when status is OK. */
    public static final class Solution {
        /** OK or NO_FEASIBLE_POSE. */
        public final Status status;
        /** The cell this answer is for. */
        public final CellSpec cell;
        /** Where to put the robot's rotation center and which way to face (field inches, radians). Null if not OK. */
        public final Pose2 pose;
        /** Distance from the ball exit to the aim point at that pose, in inches. */
        public final double rangeIn;
        /** Angle around the aim point from the opening's center line, in degrees (counter-clockwise positive). */
        public final double azimuthDeg;
        /** Length of the driving route from the robot's pose when asked, in inches. */
        public final double travelIn;
        /** The score the search minimized (lower is better), in "inches of driving". */
        public final double cost;
        /** Points to drive through, ending at pose.x, pose.y (the start is not included). Each is {x, y} in inches. */
        public final List<double[]> waypoints;
        /**
         * Keep the heading it has now for this many inches of the route before turning (0 = turn at once). The route was checked
         * with exactly this turn, so the drive has to use it.
         */
        public final double turnHoldIn;
        /** Be finished turning to the final heading this many inches before the route ends (0 = turn right up to the end). */
        public final double turnSettleIn;

        Solution(Status status, CellSpec cell, Pose2 pose, double rangeIn, double azimuthDeg,
                 double travelIn, double cost, List<double[]> waypoints, double turnHoldIn, double turnSettleIn) {
            this.status = status;
            this.cell = cell;
            this.pose = pose;
            this.rangeIn = rangeIn;
            this.azimuthDeg = azimuthDeg;
            this.travelIn = travelIn;
            this.cost = cost;
            this.waypoints = waypoints;
            this.turnHoldIn = turnHoldIn;
            this.turnSettleIn = turnSettleIn;
        }

        /** True if a feasible pose was found (status OK). */
        public boolean ok() {
            return status == Status.OK;
        }

        @Override
        public String toString() {
            return ok() ? String.format("%s -> %s range %.1f in, azimuth %.1f deg, travel %.1f in",
                    cell, pose, rangeIn, azimuthDeg, travelIn) : status + " for " + cell;
        }
    }

    private final FieldModel field;
    private final Config cfg;
    // Route finder for DRIVING (the robot is a point, so keep-outs are grown by its size).
    private final PathPlanner travel;
    // Same, with the whole HIVE footprint as one obstacle; used when a trip through the lane cannot be driven safely.
    // Null when the lane is not allowed.
    private final PathPlanner travelAround;
    // Keep-outs for STANDING (the real footprint box is tested, so only the margin is added).
    private final List<Rect> standingObstacles;
    // Where the footprint may be when standing: the field shrunk by the wall clearance.
    private final Rect standingBounds;
    // Wall-safety check of a whole route with the real rotated footprint.
    private final RouteSweep sweep;
    // Route finder for detours: the center may only be where the robot can turn freely (field shrunk by its full reach).
    private final PathPlanner safeTravel;
    private final Rect turnSafeBounds;

    /** Builds the planner once. */
    public ScoringPlanner(FieldModel field, Config cfg) {
        this.field = field;
        this.cfg = cfg;
        // The room the robot may use: the field, cut to cfg.area if set (its edge works like a wall).
        Rect room = cfg.area == null ? field.fieldRect() : new Rect(Math.max(field.fieldRect().minX, cfg.area.minX),
                Math.min(field.fieldRect().maxX, cfg.area.maxX), Math.max(field.fieldRect().minY, cfg.area.minY),
                Math.min(field.fieldRect().maxY, cfg.area.maxY));

        // The route check comes first because it knows the robot's REACH (radius of the smallest circle around it, in).
        RouteSweep.Settings settings = new RouteSweep.Settings();
        settings.stepIn = cfg.sweepStepIn;
        settings.stepDeg = cfg.sweepStepDeg;
        settings.toleranceIn = cfg.sweepToleranceIn;
        settings.minStepIn = cfg.sweepMinStepIn;
        // With the lane allowed the HIVE is the exact solid (polygons); the planners below only take boxes, so they get
        // the boxes around the pieces (a bit bigger: safe).
        List<Rect> hardBoxes = field.hardObstacles(cfg.allowUnderHive);
        sweep = cfg.allowUnderHive
                ? new RouteSweep(room, cfg.wallClearanceIn, field.flowerKeepOuts(), field.hardPolygons(), cfg.keepOutMarginIn,
                        cfg.robot, settings)
                : new RouteSweep(room, cfg.wallClearanceIn, field.hardObstacles(), cfg.keepOutMarginIn, cfg.robot, settings);
        double reach = sweep.reachIn();
        // Smallest distance from the center of rotation to any edge (in).
        double nearestEdge = cfg.robot.smallestExtentIn();

        // Driving: the robot is a point. Obstacles grow by its reach (it may turn while driving); the field shrinks by its
        // smallest edge distance so every pose flush against a wall stays reachable. The route check and repairs below
        // catch squeezes; standing poses use the real rectangle.
        Rect driveBounds = room.inflate(-(nearestEdge + cfg.wallClearanceIn));
        travel = new PathPlanner(driveBounds, grown(hardBoxes, reach + cfg.keepOutMarginIn));
        travelAround = cfg.allowUnderHive
                ? new PathPlanner(driveBounds, grown(field.hardObstacles(), reach + cfg.keepOutMarginIn))
                : null;

        // Standing: the exact footprint box is tested, so obstacles only grow by the margin.
        standingObstacles = grown(hardBoxes, cfg.keepOutMarginIn);
        standingBounds = room.inflate(-cfg.wallClearanceIn);

        // The detour planner only uses places where the robot may face any way.
        turnSafeBounds = room.inflate(-(reach + cfg.wallClearanceIn));
        safeTravel = new PathPlanner(turnSafeBounds, grown(hardBoxes, reach + cfg.keepOutMarginIn));
    }

    /** A copy of {@code boxes}, each grown by {@code byIn} inches on every side. */
    private static List<Rect> grown(List<Rect> boxes, double byIn) {
        List<Rect> out = new ArrayList<Rect>();
        for (Rect o : boxes) {
            out.add(o.inflate(byIn));
        }
        return out;
    }

    /**
     * True if HOLD may take the robot from {@code from} to {@code to} and keep the wall clearance and margins: turning on the spot
     * first (a drive may turn faster than it moves), and moving and turning at once. A robot with its front on a wall cannot.
     */
    public boolean holdIsSafe(Pose2 from, Pose2 to) {
        HeadingProfile spinFirst = HeadingProfile.build(from, Collections.<double[]>emptyList(), to.heading);
        // No leg is long enough, so this profile is a HOLD: RouteSweep checks it as a spin plus a move.
        List<double[]> target = Collections.singletonList(new double[] {to.x, to.y});
        HeadingProfile together = HeadingProfile.buildWithMinLeg(from, target, to.heading, 0.0, 0.0, Double.POSITIVE_INFINITY);
        return sweep.isSafe(spinFirst) && sweep.isSafe(together);
    }

    /**
     * True if a straight DRIVE leg from {@code from} to {@code to} keeps the wall clearance and margins. LINEAR ({@code constant}
     * false): turning evenly the short way as it drives. CONSTANT: it may first turn on the spot to the heading of {@code to}, then
     * drives at that heading (also checked turning as it drives: a small turn the runner does not stop for). A leg too short to count
     * as one is checked as a HOLD (moving and turning at once).
     */
    public boolean legIsSafe(Pose2 from, Pose2 to, boolean constant) {
        List<double[]> target = Collections.singletonList(new double[] {to.x, to.y});
        if (!sweep.isSafe(HeadingProfile.build(from, target, to.heading))) {
            return false;
        }
        return !constant || (sweep.isSafe(HeadingProfile.build(from, Collections.<double[]>emptyList(), to.heading))
                && sweep.isSafe(HeadingProfile.build(new Pose2(from.x, from.y, to.heading), target, to.heading)));
    }

    /**
     * True if the robot, standing at this pose, is inside the field and clear of the fixed obstacles. Also used before
     * the controller accepts a camera nudge.
     */
    public boolean standingPoseFree(Pose2 pose) {
        // The real perimeter at this pose, as the box that just holds it.
        Rect box = ShotGeometry.footprint(pose, cfg.robot);
        // Inside the field (shrunk by the wall clearance)?
        if (box.minX < standingBounds.minX || box.maxX > standingBounds.maxX
                || box.minY < standingBounds.minY || box.maxY > standingBounds.maxY) {
            return false;
        }
        // Not on top of the HIVE frame or a FLOWER (each grown by the margin)?
        for (Rect o : standingObstacles) {
            if (box.overlaps(o)) {
                return false;
            }
        }
        return true;
    }

    /**
     * The cheapest feasible shooting pose for the cell, or a Solution with status NO_FEASIBLE_POSE.
     *
     * @param robot where the robot is now (field frame); the route and the cost start from here
     * @param cell  the UP cell to shoot into
     */
    public Solution solve(Pose2 robot, CellSpec cell) {
        Solution best = null;
        // Cone steps on each side of the center line (1e-9 forgives rounding).
        int coneSteps = (int) Math.floor(cfg.coneHalfAngleDeg / cfg.coneStepDeg + 1e-9);
        for (double r = cfg.rangeMinIn; r <= cfg.rangeMaxIn + 1e-9; r += cfg.rangeStepIn) {
            // Azimuth order 0, -step, +step, -2 step ...: a strict "cheaper" test keeps the earliest candidate on ties (deterministic).
            best = better(best, evaluate(robot, cell, r, 0.0, best));
            for (int k = 1; k <= coneSteps; k++) {
                double az = Math.toRadians(cfg.coneStepDeg * k);
                best = better(best, evaluate(robot, cell, r, -az, best));
                best = better(best, evaluate(robot, cell, r, az, best));
            }
        }
        if (best == null) {
            return new Solution(Status.NO_FEASIBLE_POSE, cell, null, 0, 0, 0, Double.POSITIVE_INFINITY,
                    new ArrayList<double[]>(), 0.0, 0.0);
        }
        return best;
    }

    /**
     * AUTO: the answer for a route's own shooting pose (the route checked it). Same spot; the back turned onto the aim point if HOLD
     * can turn it there without a wall clip, else the route's heading. Never NO_FEASIBLE_POSE.
     *
     * @param robot where the robot is now
     * @param cell  the UP cell to shoot into
     * @param stand the route's shooting pose
     */
    public Solution standAt(Pose2 robot, CellSpec cell, Pose2 stand) {
        Pose2 aimed = stand;
        // The ball exit moves a little as the robot turns, so aim a few times.
        for (int i = 0; i < AIM_PASSES; i++) {
            double h = ShotGeometry.aimHeading(aimed, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
            aimed = new Pose2(stand.x, stand.y, h);
        }
        Pose2 pose = holdIsSafe(stand, aimed) ? aimed : stand;
        double rangeIn = ShotGeometry.rangeTo(pose, cfg.launchForwardIn, cfg.launchLeftIn, cell.originX, cell.originY);
        double azimuthDeg = Math.toDegrees(ShotGeometry.azimuthOffAxis(pose, cfg.launchForwardIn, cfg.launchLeftIn, cell));
        double travelIn = Math.hypot(pose.x - robot.x, pose.y - robot.y);
        List<double[]> waypoints = new ArrayList<double[]>();
        waypoints.add(new double[]{pose.x, pose.y});
        return new Solution(Status.OK, cell, pose, rangeIn, azimuthDeg, travelIn, travelIn, waypoints, 0.0, 0.0);
    }

    /** True if this range (in) is inside the planner's band: the shot table less RANGE_MARGIN_IN at each end. */
    public boolean inBand(double rangeIn) {
        return rangeIn >= cfg.rangeMinIn - 1e-6 && rangeIn <= cfg.rangeMaxIn + 1e-6;
    }

    /** Keeps the cheaper of the two; a candidate must win by more than 1e-9 to replace the best. */
    private static Solution better(Solution best, Solution candidate) {
        if (candidate != null && (best == null || candidate.cost < best.cost - 1e-9)) {
            return candidate;
        }
        return best;
    }

    /**
     * Builds and scores one candidate; null if it is not feasible.
     *
     * @param rangeIn    horizontal distance from the ball exit to the aim point, in inches
     * @param azimuthRad angle around the aim point from the opening's center line, radians, counter-clockwise positive
     * @param best       cheapest feasible answer so far (or null); a candidate that cannot beat it is dropped before the
     *                   slower wall check
     */
    private Solution evaluate(Pose2 robot, CellSpec cell, double rangeIn, double azimuthRad, Solution best) {
        // Ball exit: start at the aim point and step "range" out along the opening direction, swung sideways by the azimuth.
        double dir = cell.facingHeading + azimuthRad;
        double lx = cell.originX + rangeIn * Math.cos(dir);
        double ly = cell.originY + rangeIn * Math.sin(dir);
        // Robot pose that puts the exit there with the back pointing at the aim point.
        Pose2 pose = ShotGeometry.poseForLaunchPoint(lx, ly, cell.originX, cell.originY,
                cfg.launchForwardIn, cfg.launchLeftIn);
        // Reject poses where the robot would not fit (walls, HIVE frame, FLOWERS) ...
        if (!standingPoseFree(pose)) {
            return null;
        }
        // ... or cannot drive to. If the lane under the HIVE cannot be driven safely, try the way around the whole frame.
        Solution viaLane = evaluateRoute(travel, robot, cell, pose, rangeIn, azimuthRad, best);
        if (viaLane != null || travelAround == null) {
            return viaLane;
        }
        return evaluateRoute(travelAround, robot, cell, pose, rangeIn, azimuthRad, best);
    }

    /** Plans and scores the way to one candidate pose; null if there is none or it is not safe. */
    private Solution evaluateRoute(PathPlanner planner, Pose2 robot, CellSpec cell, Pose2 pose, double rangeIn, double azimuthRad,
                                   Solution best) {
        List<double[]> waypoints = planner.plan(robot.x, robot.y, pose.x, pose.y);
        if (waypoints == null) {
            return null;
        }
        // Score: driving distance plus small penalties (see the Config cost fields).
        double travelIn = PathPlanner.length(robot.x, robot.y, waypoints);
        double turnDeg = Math.toDegrees(Angles.distance(robot.heading, pose.heading));
        double azDeg = Math.toDegrees(Math.abs(azimuthRad));
        double extraCost = cfg.rotationCostPerDeg * turnDeg
                + cfg.rangeCostPerIn * Math.abs(rangeIn - cfg.preferredRangeIn)
                + cfg.azimuthCostPerDeg * azDeg;
        double cost = travelIn + extraCost;
        // Cannot beat the best answer so far: skip the wall check.
        if (best != null && cost >= best.cost - 1e-9) {
            return null;
        }
        // The route so far treats the robot as a dot: check the real turning rectangle along the route and repair it if needed.
        // If no repair is safe, drop the candidate.
        SafeRoute safe = makeSafe(robot, pose, waypoints);
        if (safe == null) {
            return null;
        }
        if (safe.waypoints != waypoints) {
            // A detour is longer: score the route that will really be driven.
            travelIn = PathPlanner.length(robot.x, robot.y, safe.waypoints);
            cost = travelIn + extraCost;
        }
        return new Solution(Status.OK, cell, pose, rangeIn, Math.toDegrees(azimuthRad), travelIn, cost,
                safe.waypoints, safe.holdIn, safe.settleIn);
    }

    /** A route that passed the wall-safety check, with the turn window it was checked with. */
    private static final class SafeRoute {
        final List<double[]> waypoints;
        final double holdIn;
        final double settleIn;

        SafeRoute(List<double[]> waypoints, double holdIn, double settleIn) {
            this.waypoints = waypoints;
            this.holdIn = holdIn;
            this.settleIn = settleIn;
        }
    }

    /**
     * Turns the dot route into one the real robot can drive without touching a wall or obstacle; null if none.
     * Tries: (1) the route as it is, (2) turn only where there is room, (3) a detour to where the robot can turn.
     */
    private SafeRoute makeSafe(Pose2 robot, Pose2 pose, List<double[]> route) {
        if (sweep.isSafe(HeadingProfile.build(robot, route, pose.heading))) {
            return new SafeRoute(route, 0.0, 0.0);
        }
        SafeRoute turnedWhereThereIsRoom = turnWhereThereIsRoom(robot, pose, route);
        if (turnedWhereThereIsRoom != null) {
            return turnedWhereThereIsRoom;
        }
        return detourToWhereTheRobotCanTurn(robot, pose);
    }

    /**
     * Repair 2: keep the route but do the turn inside a run of "free" steps (the robot could face any way there; see
     * {@link RouteSweep#anyHeadingIsSafeAt}), longest run first. A run too short for {@code maxTurnDegPerIn} is skipped.
     */
    private SafeRoute turnWhereThereIsRoom(Pose2 robot, Pose2 pose, List<double[]> route) {
        double turnDeg = Math.toDegrees(Angles.distance(robot.heading, pose.heading));
        HeadingProfile plain = HeadingProfile.build(robot, route, pose.heading);
        // No turn to hide (or no route): nothing to gain.
        if (turnDeg <= 1e-9 || plain.isEmpty()) {
            return null;
        }
        double length = plain.length();
        // Collect the runs of free steps as {from, to} distances.
        List<double[]> runs = new ArrayList<double[]>();
        double runFrom = Double.NaN;
        double lastFree = Double.NaN;
        int steps = (int) Math.ceil(length / cfg.sweepStepIn);
        for (int k = 0; k <= steps; k++) {
            double s = Math.min(length, k * cfg.sweepStepIn);
            Pose2 at = plain.poseAt(s);
            if (sweep.anyHeadingIsSafeAt(at.x, at.y)) {
                if (Double.isNaN(runFrom)) {
                    runFrom = s;
                }
                lastFree = s;
            } else if (!Double.isNaN(runFrom)) {
                runs.add(new double[]{runFrom, lastFree});
                runFrom = Double.NaN;
            }
        }
        if (!Double.isNaN(runFrom)) {
            runs.add(new double[]{runFrom, lastFree});
        }
        // Longest run first (it turns the robot most gently).
        while (!runs.isEmpty()) {
            int longest = 0;
            for (int i = 1; i < runs.size(); i++) {
                if (runs.get(i)[1] - runs.get(i)[0] > runs.get(longest)[1] - runs.get(longest)[0]) {
                    longest = i;
                }
            }
            double[] run = runs.remove(longest);
            SafeRoute tried = tryWindow(robot, pose, route, run[0], run[1], turnDeg);
            if (tried != null) {
                return tried;
            }
        }
        return null;
    }

    /**
     * Checks one turn window: keep the heading for {@code holdIn} inches, then turn, finishing {@code turnSettleIn} inches before
     * {@code freeEndIn}. Null if there is no room, the turn is faster than {@code maxTurnDegPerIn}, or the wall check fails.
     */
    private SafeRoute tryWindow(Pose2 robot, Pose2 pose, List<double[]> route, double holdIn, double freeEndIn,
                                double turnDeg) {
        HeadingProfile plain = HeadingProfile.build(robot, route, pose.heading);
        if (turnDeg <= 1e-9) {
            // Nothing to turn: only the route needs checking.
            return sweep.isSafe(plain) ? new SafeRoute(route, 0.0, 0.0) : null;
        }
        double turnEndIn = freeEndIn - cfg.turnSettleIn;
        if (turnEndIn <= holdIn) {
            return null;
        }
        double settleIn = plain.length() - turnEndIn;
        HeadingProfile windowed = HeadingProfile.build(robot, route, pose.heading, holdIn, settleIn);
        // A window that squeezes the turn faster than the robot can spin is no use.
        if (windowed.maxTurnRateDegPerIn() > cfg.maxTurnDegPerIn) {
            return null;
        }
        return sweep.isSafe(windowed) ? new SafeRoute(route, holdIn, settleIn) : null;
    }

    /**
     * Repair 3: a detour. Go straight to the nearest spot with room to turn, route to the matching spot near the pose (keep-outs
     * grown by the full reach), turn on the way, then move in. A short middle stretch gets a bend ({@link #lengthened}).
     */
    private SafeRoute detourToWhereTheRobotCanTurn(Pose2 robot, Pose2 pose) {
        double[] leaveAt = nearestTurnSafePoint(robot.x, robot.y);
        double[] arriveAt = nearestTurnSafePoint(pose.x, pose.y);
        List<double[]> middle = safeTravel.plan(leaveAt[0], leaveAt[1], arriveAt[0], arriveAt[1]);
        if (middle == null) {
            return null;
        }
        double turnDeg = Math.toDegrees(Angles.distance(robot.heading, pose.heading));
        // Room needed: the turn at the fastest allowed rate, plus the settle distance, plus one short-leg limit at each end
        // (HeadingProfile may move a turn edge onto a nearby corner).
        double needIn = turnDeg / cfg.maxTurnDegPerIn + cfg.turnSettleIn + 2.0 * cfg.minLegIn;
        double haveIn = PathPlanner.length(leaveAt[0], leaveAt[1], middle);
        if (haveIn < needIn) {
            middle = lengthened(leaveAt, middle, needIn - haveIn);
            if (middle == null) {
                return null;
            }
        }
        List<double[]> route = new ArrayList<double[]>();
        route.add(leaveAt);
        route.addAll(middle);
        double[] last = route.get(route.size() - 1);
        if (Math.hypot(pose.x - last[0], pose.y - last[1]) > 1e-9) {
            // Skipped when the route already ends on the pose.
            route.add(new double[]{pose.x, pose.y});
        }
        double holdIn = Math.hypot(leaveAt[0] - robot.x, leaveAt[1] - robot.y);
        double freeEndIn = HeadingProfile.build(robot, route, pose.heading).length()
                - Math.hypot(pose.x - arriveAt[0], pose.y - arriveAt[1]);
        return tryWindow(robot, pose, route, holdIn, freeEndIn, turnDeg);
    }

    /**
     * Makes the route {@code from -> middle} about {@code extraIn} inches longer with one bend in its longest leg (for a robot pressed
     * against a wall that must turn). The bend point is the allowed one closest to the field center (away from the wall).
     *
     * @param from   where the route starts (a place with room to turn)
     * @param middle the rest of the route after {@code from}
     * @return the new rest of the route (one more point), or null if no bend fits
     */
    private List<double[]> lengthened(double[] from, List<double[]> middle, double extraIn) {
        List<double[]> pts = new ArrayList<double[]>();
        pts.add(from);
        pts.addAll(middle);
        // The longest leg is the most likely to have room for a bend.
        int leg = 0;
        double longest = -1.0;
        for (int i = 0; i + 1 < pts.size(); i++) {
            double len = Math.hypot(pts.get(i + 1)[0] - pts.get(i)[0], pts.get(i + 1)[1] - pts.get(i)[1]);
            if (len > longest) {
                longest = len;
                leg = i;
            }
        }
        double[] a = pts.get(leg);
        double[] b = pts.get(leg + 1);
        double chord = Math.hypot(b[0] - a[0], b[1] - a[1]);
        // The ellipse: centered on the middle of the leg, long axis along the leg, half-length halfSide, "minor" across it.
        double ux = chord > 1e-9 ? (b[0] - a[0]) / chord : 1.0;
        double uy = chord > 1e-9 ? (b[1] - a[1]) / chord : 0.0;
        double midX = 0.5 * (a[0] + b[0]);
        double midY = 0.5 * (a[1] + b[1]);
        double halfSide = 0.5 * (chord + extraIn);
        double halfChord = 0.5 * chord;
        double minor = Math.sqrt(Math.max(0.0, halfSide * halfSide - halfChord * halfChord));
        double[] apex = null;
        double apexFromCenter = Double.POSITIVE_INFINITY;
        double step = Math.toRadians(cfg.detourAngleStepDeg);
        for (double phi = 0.0; phi < 2.0 * Math.PI - 1e-9; phi += step) {
            double along = halfSide * Math.cos(phi);
            double across = minor * Math.sin(phi);
            double[] p = {midX + ux * along - uy * across, midY + uy * along + ux * across};
            double fromCenter = Math.hypot(p[0] - field.center(), p[1] - field.center());
            if (fromCenter < apexFromCenter && turnSafeBounds.contains(p[0], p[1])
                    && safeTravel.segmentClear(a[0], a[1], p[0], p[1])
                    && safeTravel.segmentClear(p[0], p[1], b[0], b[1])) {
                apex = p;
                apexFromCenter = fromCenter;
            }
        }
        if (apex == null) {
            return null;
        }
        List<double[]> out = new ArrayList<double[]>();
        for (int i = 1; i <= leg; i++) {
            out.add(pts.get(i));
        }
        out.add(apex);
        for (int i = leg + 1; i < pts.size(); i++) {
            out.add(pts.get(i));
        }
        return out;
    }

    /** The closest point to (x, y) inside the area where the robot's center has room to turn (turnSafeBounds). */
    private double[] nearestTurnSafePoint(double x, double y) {
        return new double[]{Math.max(turnSafeBounds.minX, Math.min(turnSafeBounds.maxX, x)),
                Math.max(turnSafeBounds.minY, Math.min(turnSafeBounds.maxY, y))};
    }

    /**
     * A wall-checked road to any pose (used by the park assist): points to drive through plus the turn window it was
     * checked with.
     */
    public static final class Route {
        /** Points to drive through, ending at the target (the start is not included). Each is {x, y} in inches. */
        public final List<double[]> waypoints;
        /** Length of the road from where the robot was, in inches. */
        public final double travelIn;
        /** Keep the starting heading for this many inches of the road before turning (see {@link HeadingProfile}). */
        public final double turnHoldIn;
        /** Be finished turning this many inches before the road ends. */
        public final double turnSettleIn;

        Route(List<double[]> waypoints, double travelIn, double turnHoldIn, double turnSettleIn) {
            this.waypoints = waypoints;
            this.travelIn = travelIn;
            this.turnHoldIn = turnHoldIn;
            this.turnSettleIn = turnSettleIn;
        }
    }

    /**
     * The same safe road {@link #solve} uses, but to ANY pose (the park assist uses it, so it never checks less than shooting).
     *
     * @param robot  where the robot is now
     * @param target where it should end (position and heading)
     * @return the road, or null if the target does not fit there ({@link #standingPoseFree}) or no safe road exists
     */
    public Route routeTo(Pose2 robot, Pose2 target) {
        if (!standingPoseFree(target)) {
            return null;
        }
        Route viaLane = routeWith(travel, robot, target);
        if (viaLane != null || travelAround == null) {
            return viaLane;
        }
        return routeWith(travelAround, robot, target);
    }

    /** One road to the target with the given route finder, wall-checked and repaired; null if there is none. */
    private Route routeWith(PathPlanner finder, Pose2 robot, Pose2 target) {
        List<double[]> waypoints = finder.plan(robot.x, robot.y, target.x, target.y);
        if (waypoints == null) {
            return null;
        }
        SafeRoute safe = makeSafe(robot, target, waypoints);
        if (safe == null) {
            return null;
        }
        return new Route(safe.waypoints, PathPlanner.length(robot.x, robot.y, safe.waypoints), safe.holdIn, safe.settleIn);
    }

    /** The settings this planner was built with. */
    public Config config() {
        return cfg;
    }
}
