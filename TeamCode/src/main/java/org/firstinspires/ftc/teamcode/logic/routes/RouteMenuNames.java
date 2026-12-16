package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.HashMap;
import java.util.Map;

/**
 * Short route names for the Driver Station menu (the full title is in docs/autos and on the laptop). The set line above the name
 * (SELF TIP, PARTNER TIP, NO TIP, TEAM ROUTES: {@link RouteSet}) already says who tips, so the name does not repeat it.
 * SELF TIP routes all start at the audience anchor, so the name is just the plan. PARTNER TIP and NO TIP names start with where the
 * robot starts ("BEHIND CELL:", "NEXT TO ZONE:"), then the plan. TEAM ROUTES start with the route's own name ("M^2:", "WATER BEARS:").
 * The plan is UPPERCASE action words (they read like a plan: "SHOOT 4, PARK"; numbers stay digits).
 * "PARK" ends in the LOADING ZONE (every route parks).
 * "SHOOT #" is the second volley, whose size the plan picks from the time left ({@link SelfTipRoutes#bankShots}): {@link #of} puts in
 * the number, or drops it when the route has no second volley.
 * No tile names and no fixed walls (audience, rear, red, blue) here: BLUE turns the route half a turn, so these change with the
 * alliance. Say "BEHIND CELL" or "SIDE FLOWER" instead; the menu shows the start tile and walls on their own line.
 */
public final class RouteMenuNames {
    /** The longest name allowed (characters), so it fits on one Driver Station line with "Route 7/7: " (and room for more routes). */
    public static final int MAX_LENGTH = 40;

    private static final Map<String, String> NAMES = new HashMap<String, String>();

    static {
        // SELF TIP
        NAMES.put(FlowerRoutes.FLOWER_COLLECT_PARK, "SHOOT 4, FLOWER, SHOOT #, PARK");
        // PARTNER TIP
        NAMES.put(FlowerRoutes.PARTNER_FLOWER_PARK, "BEHIND CELL: SHOOT, FLOWER, SHOOT, PARK");
        // 40 characters: the PARK word does not fit (every route parks)
        NAMES.put(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK, "BEHIND CELL: SHOOT, SIDE FLOWER, SHOOT #");
        // NO TIP
        NAMES.put(RouteCatalog.RED_LEAVE_PARK, "NEXT TO ZONE: PARK");
        // TEAM ROUTES
        NAMES.put(PartnerTeamRoutes.M2, "M^2: WAIT, SHOOT 2, PARK");
        NAMES.put(PartnerTeamRoutes.WATER_BEARS, "WATER BEARS: SHOOT, FLOWER, SHOOT, PARK");
        NAMES.put(PartnerTeamRoutes.M_AND_MS, "M&Ms: WAIT, SHOOT, FLOWER, SHOOT, PARK");
    }

    private RouteMenuNames() {
    }

    /** The short menu name of a route; its full title if it has none yet (RouteMenuNamesTest makes sure every route has one). */
    public static String of(AutoRoute route) {
        String name = NAMES.get(route.id());
        if (name == null) {
            return route.title();
        }
        if (!name.contains("SHOOT #")) {
            return name;
        }
        // the second volley: its size, or no word at all if the route has none
        int volleys = 0;
        int last = 0;
        for (Step s : route.steps()) {
            if (s instanceof Step.Shoot) {
                volleys++;
                last = ((Step.Shoot) s).count();
            }
        }
        return volleys >= 2 ? name.replace("SHOOT #", "SHOOT " + last) : name.replace("SHOOT #, ", "");
    }

    /** True if this route id has a short name. */
    public static boolean has(String routeId) {
        return NAMES.containsKey(routeId);
    }
}
