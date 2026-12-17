package org.firstinspires.ftc.teamcode.logic.routes;

import java.util.HashMap;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.FieldGeometry;

/**
 * Route names for the Driver Station menu (the full title is in docs/autos and on the laptop). The set line above the name
 * (SELF TIP, PARTNER TIP, NO TIP, TEAM ROUTES: {@link RouteSet}) already says who tips, so the name does not repeat it.
 * The name lists EVERY action step of the route, in order, made from the steps themselves so it can never miss one:
 * WAIT (for the partner's tip), SHOOT n, FLOWER or GARDEN (a collect), PARK. Drives and short holds are not named, nor the steps
 * only for "no tip seen" ({@link AutoRoute#giveUpOnly}).
 * TEAM ROUTES start with the route's own name ("M^2:", "WATER BEARS:").
 * No tile names and no fixed walls (audience, rear, red, blue) here: BLUE turns the route half a turn, so these change with the
 * alliance. A FLOWER on an alliance wall is the "SIDE FLOWER" (each collect is named by its own FLOWER); the menu shows the start
 * tile and walls on their own line.
 */
public final class RouteMenuNames {
    /** The longest name allowed (characters). Route 7 is 49; with "Route 7/9: " in front a narrow Driver Hub may wrap it to 2 lines. */
    public static final int MAX_LENGTH = 50;

    /** TEAM ROUTES: the route's own name, put in front. */
    private static final Map<String, String> PREFIX = new HashMap<String, String>();

    static {
        PREFIX.put(PartnerTeamRoutes.M2, "M^2: ");
        PREFIX.put(PartnerTeamRoutes.WATER_BEARS, "WATER BEARS: ");
        PREFIX.put(PartnerTeamRoutes.M_AND_MS, "M&Ms: ");
    }

    private RouteMenuNames() {
    }

    /** The menu name of a route: its team name (TEAM ROUTES only), then every action step in order. Not a menu route: its title. */
    public static String of(AutoRoute route) {
        if (!java.util.Arrays.asList(RouteCatalog.MENU_ORDER).contains(route.id())) {
            return route.title();
        }
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < route.size(); i++) {
            Step s = route.step(i);
            String word = null;
            if (route.giveUpOnly(i)) {
                continue;       // a step only for "no tip seen" is not part of the plan the name shows
            }
            if (s instanceof Step.WaitForTip) {
                word = "WAIT";
            } else if (s instanceof Step.Shoot) {
                word = "SHOOT " + ((Step.Shoot) s).count();
            } else if (s instanceof Step.Intake) {
                IntakeSource src = ((Step.Intake) s).source();
                word = src == IntakeSource.GARDEN ? "GARDEN" : src == IntakeSource.FLOWER ? flowerWord(((Step.Intake) s).target()) : "PICK UP";
            } else if (s instanceof Step.Park) {
                word = "PARK";
            }
            if (word != null) {
                sb.append(sb.length() == 0 ? "" : ", ").append(word);
            }
        }
        String prefix = PREFIX.get(route.id());
        return (prefix == null ? "" : prefix) + sb;
    }

    /**
     * "SIDE FLOWER" for a FLOWER on an alliance wall (x near 0 or the field size), else "FLOWER" (rear or audience wall).
     * The same for RED and BLUE: the half turn keeps a FLOWER on the same kind of wall.
     */
    public static String flowerWord(org.firstinspires.ftc.teamcode.logic.geometry.Point2 target) {
        double size = FieldGeometry.SIZE_IN;
        double toAllianceWall = Math.min(target.x, size - target.x);     // in
        double toEndWall = Math.min(target.y, size - target.y);          // in
        return toAllianceWall < toEndWall ? "SIDE FLOWER" : "FLOWER";
    }
}
