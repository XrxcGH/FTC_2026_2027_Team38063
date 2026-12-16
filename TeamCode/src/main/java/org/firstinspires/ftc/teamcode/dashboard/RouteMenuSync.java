package org.firstinspires.ftc.teamcode.dashboard;

import java.util.List;

import com.kinetic.Kinetic;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;

/**
 * Lets the Kinetic dashboard pick the Auto Route Picker's route and alliance (two dropdowns, "Auto/Route" and
 * "Auto/Alliance"), while the gamepad keeps working: whichever changed last wins. The route list is in menu order, so it is
 * grouped by set; a route picked here also picks its set. Also shows the set ("Auto/Set"), the park side ("Auto/Park"), the chosen route's start pose,
 * its plan ("Field/Auto") and its verdict text. Call {@link #sync} once per INIT loop, after {@code picker.buttons(...)}.
 */
public final class RouteMenuSync {
    private static final String ROUTE = "Auto/Route";
    private static final String ALLIANCE = "Auto/Alliance";
    private static final String[] ALLIANCES = {Alliance.RED.name(), Alliance.BLUE.name()};

    private final String[] ids;
    private String lastRoute;
    private String lastAlliance;
    /** Route id and alliance of the plan last sent to "Field/Auto". */
    private String lastPlanKey;

    /** @param routes the same list the picker was built from (RouteCatalog.all()) */
    public RouteMenuSync(List<AutoRoute> routes) {
        ids = new String[routes.size()];
        for (int i = 0; i < routes.size(); i++) {
            ids[i] = routes.get(i).id();
        }
    }

    public void sync(RoutePicker picker) {
        try {
            String robotRoute = ids[picker.routeIndex()];
            String robotAlliance = picker.alliance().name();
            String dashRoute = Kinetic.chooser(ROUTE, ids, robotRoute);
            String dashAlliance = Kinetic.chooser(ALLIANCE, ALLIANCES, robotAlliance);
            if (lastRoute != null && dashRoute != null && !dashRoute.equals(lastRoute)) {
                for (int i = 0; i < ids.length; i++) {
                    if (ids[i].equals(dashRoute)) {
                        picker.select(i);
                    }
                }
            }
            if (lastAlliance != null && dashAlliance != null && !dashAlliance.equals(lastAlliance)) {
                picker.setAlliance(Alliance.valueOf(dashAlliance));
            }
            lastRoute = ids[picker.routeIndex()];
            lastAlliance = picker.alliance().name();
            Kinetic.put(ROUTE, lastRoute);
            Kinetic.put(ALLIANCE, lastAlliance);
            RoutePicker.Choice c = picker.choice();
            Kinetic.put("Auto/Set", picker.routeSet().title);
            Kinetic.put("Auto/Title", c.route.title());
            Kinetic.put("Auto/Placement", c.placement);
            String park = picker.parkLine();
            Kinetic.put("Auto/Park", park == null ? "" : park);
            Kinetic.put("Auto/Errors", c.errors);
            Kinetic.put("Auto/Warnings", c.warnings);
            DashboardHooks.start(c.route.startPose());
            // The whole route plan: sent only when the route, alliance or park side changes.
            String planKey = lastRoute + "/" + lastAlliance + "/" + picker.parkSide();
            if (!planKey.equals(lastPlanKey)) {
                lastPlanKey = planKey;
                DashboardHooks.plan(c, picker.alliance());
            }
        } catch (Throwable t) {
            Kinetic.log("warn", "dashboard", "Route menu sync failed: " + t);
        }
    }
}
