package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;

/**
 * Every auto route as data, written once for RED ({@link AutoRoute#forAlliance} gives BLUE): the one here, {@link FlowerRoutes}
 * (the FLOWER routes, WE tip or the partner tips first), {@link PartnerTipRoutes} and {@link PartnerTeamRoutes} (made for one partner team
 * each). The Driver Station menu shows them in {@link #MENU_ORDER}. Every route shoots 4 or more except the one leave-and-park route
 * (shooter broken) and M^2 (2, Team M's rule); every route ends in PARK (2026-12-16: no HIDE or slide-off routes).
 * The general routes park at the zone's HIVE end ({@link #PLANNED_PARK_SIDE}); {@link #withParkSide} builds them for the other end, which
 * the drive team may pick in the Auto Route Picker. The team routes keep the park agreed with their partner team.
 * To add one: write it, add its id to {@link #MENU_ORDER} (its menu name comes from its steps: {@link RouteMenuNames}), run {@code tools/render-autos.sh}.
 */
public final class RouteCatalog {
    /** Center of rotation to a wall the FRONT edge touches, in (robot facing the wall). */
    private static final double FRONT_ON_WALL_IN = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    /** Leave-and-park start: front on the red wall, centered on tile A4 (below the LOADING ZONE). */
    private static final Pose2 LEAVE_PARK_START = Pose2.ofDegrees(FRONT_ON_WALL_IN, TileGrid.centerY(3), 180.0);

    public static final String RED_LEAVE_PARK = "red_leave_park";

    /**
     * The Driver Station menu order (Route 1, 2, ...): SELF TIP routes (we tip first), then PARTNER TIP routes (the partner tips first),
     * then the NO TIP route, then the TEAM ROUTES. The diagrams are named by this number too. Each group is one Auto Route Picker set
     * ({@link RouteSet}): keep a group together.
     */
    static final String[] MENU_ORDER = {
            // SELF TIP (starts at the audience anchor, C1)
            FlowerRoutes.FLOWER_COLLECT_PARK,
            SelfTipRoutes.GARDEN_BANK_PARK,
            // PARTNER TIP (start behind the rear cell, B6)
            FlowerRoutes.PARTNER_FLOWER_PARK,
            PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK,
            PartnerTipRoutes.B6_GARDEN_TIP_PARK,
            // NO TIP (the shooter is not used)
            RED_LEAVE_PARK,
            // TEAM ROUTES (one route per partner team, named for it)
            PartnerTeamRoutes.WATER_BEARS, PartnerTeamRoutes.M_AND_MS, PartnerTeamRoutes.M2,
    };

    /**
     * The end of the LOADING ZONE every general route plans to park at: the HIVE end (RIGHT for the drive team), so the corner end stays
     * free for the partner. The drive team may pick the other end in the Auto Route Picker.
     */
    public static final ParkSide PLANNED_PARK_SIDE = ParkSide.RIGHT;

    private static final List<AutoRoute> ALL = Collections.unmodifiableList(build(PLANNED_PARK_SIDE));
    /** The general routes built for the other end of the zone: built the first time a picker asks (it takes a moment). */
    private static List<AutoRoute> otherSide;

    private RouteCatalog() {
    }

    /** All routes, in the menu order ({@link #MENU_ORDER}), authored in the RED frame. */
    public static List<AutoRoute> all() {
        return ALL;
    }

    /** The Driver Station menu number (1, 2, ...) of the route with this id, or 0 if no catalog route has it. */
    public static int menuNumber(String id) {
        for (int i = 0; i < ALL.size(); i++) {
            if (ALL.get(i).id().equals(id)) {
                return i + 1;
            }
        }
        return 0;
    }

    /** True if the route keeps its own park (a team route: the park is agreed with that partner team), so no park side is offered. */
    public static boolean hasFixedPark(AutoRoute route) {
        return PartnerTeamRoutes.isTeamRoute(route.id());
    }

    /**
     * The catalog route {@code planned} built to park at the {@code side} end of the LOADING ZONE (RED frame, all times worked out again).
     * The route itself for its own side; null for a route with a fixed park ({@link #hasFixedPark}) or one that is not this catalog's own.
     */
    public static AutoRoute withParkSide(AutoRoute planned, ParkSide side) {
        if (hasFixedPark(planned) || !isCatalogRoute(planned)) {
            return null;
        }
        if (side == PLANNED_PARK_SIDE) {
            return planned;
        }
        for (AutoRoute r : otherSide()) {
            if (r.id().equals(planned.id())) {
                return r;
            }
        }
        return null;
    }

    /** True if this is the very route object of the catalog (a changed copy with the same id is not). */
    private static boolean isCatalogRoute(AutoRoute route) {
        for (AutoRoute r : ALL) {
            if (r == route) {
                return true;
            }
        }
        return false;
    }

    private static synchronized List<AutoRoute> otherSide() {
        if (otherSide == null) {
            otherSide = Collections.unmodifiableList(build(PLANNED_PARK_SIDE.other()));
        }
        return otherSide;
    }

    /** The route with this id; throws IllegalArgumentException (naming the known ids) if there is none. */
    public static AutoRoute byId(String id) {
        for (AutoRoute r : ALL) {
            if (r.id().equals(id)) {
                return r;
            }
        }
        List<String> ids = new ArrayList<String>();
        for (AutoRoute r : ALL) {
            ids.add(r.id());
        }
        throw new IllegalArgumentException("no auto route with id '" + id + "'; known ids: " + ids);
    }

    /** Every route, the general ones parking at the {@code side} end of the zone (the team routes keep their own park). */
    private static List<AutoRoute> build(ParkSide side) {
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        Pose2 park = ParkPoses.at(side, ParkPoses.LOW_FACING_WALL);

        // Leave and park, no shooting: a short slide along the red wall into the LOADING ZONE
        routes.add(AutoRoute.builder(RED_LEAVE_PARK)
                .title("NO TIP: slide along the side wall into the LOADING ZONE and park")
                .description("Starts with the front on the red wall in tile A4, just below the LOADING ZONE, and slides along the wall into the "
                        + side.zoneEnd + " of the zone, still facing the wall: LEAVE 3 + PARK 5 = 8. The 4 pre-loads are never fired. "
                        + "The shortest drive of any route, for a robot whose shooter does not work.")
                .startTile(TileGrid.nameAt(LEAVE_PARK_START.x, LEAVE_PARK_START.y))
                .start(LEAVE_PARK_START.x, LEAVE_PARK_START.y, LEAVE_PARK_START.headingDegrees())
                    .note("Front edge ON the red wall (the center of rotation is " + FRONT_ON_WALL_IN + " in out), the robot centered on tile A4.")
                .driveConstant(park.x, park.y, park.headingDegrees()).label("into the zone")
                    .note("Up along the red wall, still facing it, and a little off it.")
                .park(park.x, park.y, park.headingDegrees())
                    .note(String.format(Locale.ROOT, "Parks at the %s of the LOADING ZONE (%s for the drive team), %.1f in deep, %.1f in off the red wall so the "
                                    + "LEAVE is kept (QA21).",
                            side.zoneEnd, side.label, parkDepth(park.x, park.y, park.headingDegrees()), park.x - FRONT_ON_WALL_IN))
                .build());

        // the partner route family, the FLOWER routes and the team routes, each in its own file
        routes.addAll(PartnerTipRoutes.routes(side));
        routes.addAll(FlowerRoutes.routes(side));
        routes.addAll(SelfTipRoutes.routes(side));
        routes.addAll(PartnerTeamRoutes.routes());

        return inMenuOrder(routes);
    }

    /** The routes sorted by {@link #MENU_ORDER}; throws if a route is missing from it or an id there has no route. */
    static List<AutoRoute> inMenuOrder(List<AutoRoute> routes) {
        Map<String, AutoRoute> byId = new LinkedHashMap<String, AutoRoute>();
        for (AutoRoute r : routes) {
            if (byId.put(r.id(), r) != null) {
                throw new IllegalStateException("two routes share the id '" + r.id() + "'");
            }
        }
        List<AutoRoute> ordered = new ArrayList<AutoRoute>();
        for (String id : MENU_ORDER) {
            AutoRoute r = byId.remove(id);
            if (r == null) {
                throw new IllegalStateException("RouteCatalog.MENU_ORDER names '" + id + "', but no route has that id");
            }
            ordered.add(r);
        }
        if (!byId.isEmpty()) {
            throw new IllegalStateException("add these routes to RouteCatalog.MENU_ORDER: " + byId.keySet());
        }
        return ordered;
    }

    // ---- numbers the notes quote, computed from the constants ----

    /** Depth in inches (the smaller of the two overlaps) that the robot parked at this pose reaches into the red LOADING ZONE. */
    static double parkDepth(double x, double y, double headingDeg) {
        Rect c = parkOverlap(x, y, headingDeg);
        return Math.min(c.maxX - c.minX, c.maxY - c.minY);
    }

    /** The part of the red LOADING ZONE the robot parked at this pose covers. */
    private static Rect parkOverlap(double x, double y, double headingDeg) {
        return Footprint.of(Pose2.ofDegrees(x, y, headingDeg)).clippedBounds(new AllianceField(new FieldModel(), Alliance.RED).ownLoadingZone());
    }

    /** Describes every route in a family file ({@link SelfTipRoutes} = SELF, {@link PartnerTipRoutes} = PARTNER, the PARTNER TIP menu group) with another first tip. */
    static List<String> familyProblems(String fileName, List<AutoRoute> routes, FirstTip expected) {
        List<String> problems = new ArrayList<String>();
        for (AutoRoute r : routes) {
            if (r.firstTip() != expected) {
                problems.add("route '" + r.id() + "' is in " + fileName + " but assumes " + r.firstTip() + "; every route in that file"
                        + " must assume " + expected + (expected == FirstTip.PARTNER ? " (start its entry with partnerTipsFirst())"
                        : " (remove partnerTipsFirst() or move the route to PartnerTipRoutes)"));
            }
        }
        return problems;
    }
}
