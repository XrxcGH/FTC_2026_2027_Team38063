package org.firstinspires.ftc.teamcode.logic.routes;

/**
 * The sets of the Auto Route Picker, in menu order. LB / RB pick the set, the D-pad picks a route in it.
 * A route's set comes from what it does (who tips first, does it shoot, is it a partner team's route), so a new route lands in the
 * right set by itself. The code takes the set titles only from here; the docs are checked by RouteSetDocsTest.
 */
public enum RouteSet {
    /** We tip the HIVE ourselves with the 4 pre-loads. */
    SELF_TIP("SELF TIP"),
    /** The partner tips the HIVE first; we shoot the other cell. */
    PARTNER_TIP("PARTNER TIP"),
    /** The shooter is not used, so we never tip: LEAVE and PARK only. */
    NO_TIP("NO TIP"),
    /** Made for one partner team each (the menu name starts with the route's own name). */
    TEAM_ROUTES("TEAM ROUTES");

    /** The set's name on the Driver Station and in the docs, e.g. "PARTNER TIP". */
    public final String title;

    RouteSet(String title) {
        this.title = title;
    }

    /** The set's title for a route, e.g. "PARTNER TIP" (the docs and the booklet group routes by it). */
    public static String groupOf(AutoRoute route) {
        return of(route).title;
    }

    /** The set of a route: a partner team's route, else NO TIP if it never shoots, else who tips first. */
    public static RouteSet of(AutoRoute route) {
        if (PartnerTeamRoutes.isTeamRoute(route.id())) {
            return TEAM_ROUTES;
        }
        if (!route.shoots()) {
            return NO_TIP;
        }
        return route.firstTip() == FirstTip.PARTNER ? PARTNER_TIP : SELF_TIP;
    }
}
