package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.HashMap;
import java.util.Map;

/**
 * Short route names for the Driver Station menu (the full title is in docs/AUTOS.md and on the laptop). The set line above the name
 * (SELF TIP, PARTNER TIP, NO TIP, TEAM ROUTES: {@link RouteSet}) already says who tips, so the name does not repeat it.
 * SELF TIP routes all start at the audience anchor, so the name is just the plan. PARTNER TIP and NO TIP names start with where the
 * robot starts ("BEHIND CELL:", "NEXT TO ZONE:"), then the plan. TEAM ROUTES start with the route's own name ("M^2:", "WATER BEARS:").
 * The plan is UPPERCASE action words (they read like a plan: "SHOOT 4, PARK"; numbers stay digits).
 * "PARK" ends in the LOADING ZONE, "HIDE" ends in a free corner (the HIDE twin of the route above it).
 * "SHOOT #" is the second volley, whose size the plan picks from the time left ({@link SelfTipRoutes#bankShots}): {@link #of} puts in
 * the number, or drops it when the route has no second volley.
 * No tile names and no fixed walls (audience, rear, red, blue) here: BLUE turns the route half a turn, so these change with the
 * alliance. Say "BEHIND CELL" or "BY SIDE FLOWER" instead; the menu shows the start tile and walls on their own line.
 */
public final class RouteMenuNames {
    /** The longest name allowed (characters), so it fits on one Driver Station line with "Route 32/32: ". */
    public static final int MAX_LENGTH = 40;

    private static final Map<String, String> NAMES = new HashMap<String, String>();

    static {
        // SELF TIP
        NAMES.put(SelfTipRoutes.SHOOT_ONLY, "SHOOT 4, DO NOT MOVE");
        NAMES.put(SelfTipRoutes.SHOOT_SLIDE_OFF, "SHOOT 4, SLIDE OFF WALL");
        NAMES.put(SelfTipRoutes.ANCHOR_SHOOT_PARK, "SHOOT 4, PARK");
        NAMES.put(SelfTipRoutes.ANCHOR_SHOOT_HIDE, "SHOOT 4, HIDE");
        NAMES.put(SelfTipRoutes.GARDEN_CARRY_PARK, "SHOOT 4, GARDEN 4, PARK");
        NAMES.put(SelfTipRoutes.GARDEN_CARRY_HIDE, "SHOOT 4, GARDEN 4, HIDE");
        NAMES.put(SelfTipRoutes.GARDEN_REFILL_READY, "SHOOT 4, GARDEN 4, WAIT LOADED");
        NAMES.put(FlowerRoutes.FLOWER_RELEASE_PARK, "SHOOT 4, FLOWER, SHOOT #, PARK");
        NAMES.put(FlowerRoutes.FLOWER_RELEASE_HIDE, "SHOOT 4, FLOWER, SHOOT #, HIDE");
        NAMES.put(SelfTipRoutes.REAR_BANK, "SHOOT 4, GARDEN 4, SHOOT #, PARK");
        NAMES.put(SelfTipRoutes.REAR_BANK_HIDE, "SHOOT 4, GARDEN 4, SHOOT #, HIDE");
        // PARTNER TIP
        NAMES.put(PartnerTipRoutes.B6_TURN_SHOT_PARK, "BEHIND CELL: TURN, SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.B6_TURN_SHOT_HIDE, "BEHIND CELL: TURN, SHOOT 4, HIDE");
        NAMES.put(FlowerRoutes.PARTNER_FLOWER_PARK, "BEHIND CELL: SHOOT, FLOWER, SHOOT, PARK");
        NAMES.put(FlowerRoutes.PARTNER_FLOWER_HIDE, "BEHIND CELL: SHOOT, FLOWER, SHOOT, HIDE");
        NAMES.put(PartnerTipRoutes.A6_SHOOT_PARK, "CORNER BY CELL: SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.A6_SHOOT_HIDE, "CORNER BY CELL: SHOOT 4, HIDE");
        NAMES.put(PartnerTipRoutes.A4_SHOOT_PARK, "SIDE WALL MIDDLE: SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.A4_SHOOT_HIDE, "SIDE WALL MIDDLE: SHOOT 4, HIDE");
        NAMES.put(PartnerTipRoutes.A2_SHOOT_PARK, "BY SIDE FLOWER: SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.A2_SHOOT_HIDE, "BY SIDE FLOWER: SHOOT 4, HIDE");
        NAMES.put(PartnerTipRoutes.B1_SHOOT_PARK, "BACK ON WALL: SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.B1_SHOOT_HIDE, "BACK ON WALL: SHOOT 4, HIDE");
        NAMES.put(PartnerTipRoutes.C1_SHOOT_PARK, "IN LINE WITH HIVE: SHOOT 4, PARK");
        NAMES.put(PartnerTipRoutes.C1_SHOOT_HIDE, "IN LINE WITH HIVE: SHOOT 4, HIDE");
        // NO TIP
        NAMES.put(RouteCatalog.RED_LEAVE_PARK, "NEXT TO ZONE: PARK");
        NAMES.put(RouteCatalog.RED_LEAVE_HIDE, "NEXT TO ZONE: HIDE");
        NAMES.put(SelfTipRoutes.LEAVE_PARK, "FROM SHOT SPOT: PARK");
        NAMES.put(SelfTipRoutes.LEAVE_HIDE, "FROM SHOT SPOT: HIDE");
        // TEAM ROUTES
        NAMES.put(PartnerTeamRoutes.M2, "M^2: WAIT, SHOOT 2, PARK");
        NAMES.put(PartnerTeamRoutes.WATER_BEARS, "WATER BEARS: WAIT, SHOOT 4, FLOWER, PARK");
        NAMES.put(PartnerTeamRoutes.M_AND_MS, "M&Ms: SHOOT 4, GARDEN 4, SHOOT #, PARK");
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
