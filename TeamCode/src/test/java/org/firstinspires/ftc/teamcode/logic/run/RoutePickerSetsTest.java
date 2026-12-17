package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteSet;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/** Tests the sets of the Auto Route Picker: LB / RB pick the set, the D-pad steps inside it, the route numbers stay 1-9. */
public class RoutePickerSetsTest {

    private static RoutePicker picker() {
        return new RoutePicker(RouteCatalog.all(), Alliance.RED);
    }

    /** Presses a set button once (down, then up). */
    private static void set(RoutePicker p, boolean previous, boolean next) {
        p.buttons(previous, next, false, false, false, false);
        p.buttons(false, false, false, false, false, false);
    }

    /** Presses a route button once. */
    private static void route(RoutePicker p, boolean previous, boolean next) {
        p.buttons(false, false, previous, next, false, false);
        p.buttons(false, false, false, false, false, false);
    }

    /** Situation: the catalog. Expected: 4 sets, opening on SELF TIP; the set buttons wrap both ways. */
    @Test
    public void theSetButtonsGoRoundTheFourSets() {
        RoutePicker p = picker();
        assertEquals(4, p.setCount());
        assertEquals(RouteSet.SELF_TIP, p.routeSet());
        RouteSet[] forward = {RouteSet.PARTNER_TIP, RouteSet.NO_TIP, RouteSet.TEAM_ROUTES, RouteSet.SELF_TIP};
        for (RouteSet s : forward) {
            set(p, false, true);
            assertEquals(s, p.routeSet());
        }
        set(p, true, false);
        assertEquals("back from the first set wraps to the last", RouteSet.TEAM_ROUTES, p.routeSet());
    }

    /**
     * Situation: RB, then LB, then (in TEAM ROUTES) D-pad down, each held for 3 INIT loops. Expected: one step each (only the press counts).
     * 3, not 5: with 4 sets, 5 steps would land on the same set as 1 step and hide the bug; in the 3-route set, 3 steps land back on
     * the first route, not on the second.
     */
    @Test
    public void aHeldButtonStepsOnlyOnce() {
        RoutePicker p = picker();
        for (int i = 0; i < 3; i++) {
            p.buttons(false, true, false, false, false, false);
        }
        assertEquals("RB held = one set on", 1, p.setIndex());
        p.buttons(false, false, false, false, false, false);
        for (int i = 0; i < 3; i++) {
            p.buttons(true, false, false, false, false, false);
        }
        assertEquals("LB held = one set back", 0, p.setIndex());
        p.buttons(false, false, false, false, false, false);
        set(p, true, false);                       // TEAM ROUTES: routes 7-9
        assertEquals(RouteSet.TEAM_ROUTES, p.routeSet());
        assertEquals(6, p.routeIndex());
        for (int i = 0; i < 3; i++) {
            p.buttons(false, false, false, true, false, false);
        }
        assertEquals("D-pad down held = one route on", 7, p.routeIndex());
    }

    /** Situation: a new set. Expected: it opens on its first route; the route buttons wrap inside the set only. */
    @Test
    public void theRouteButtonsWrapInsideTheSet() {
        RoutePicker p = picker();
        set(p, false, true);                       // PARTNER TIP: routes 3-5
        assertEquals("opens on its first route", 2, p.routeIndex());
        route(p, true, false);
        assertEquals("up from route 3 wraps to route 5, not 2", 4, p.routeIndex());
        route(p, false, true);
        assertEquals("down from route 5 wraps to route 3, not 6", 2, p.routeIndex());
        for (int i = 0; i < 3; i++) {
            assertEquals(RouteSet.PARTNER_TIP, p.routeSet());
            route(p, false, true);
        }
        assertEquals("3 presses = one lap of the set", 2, p.routeIndex());
    }

    /** Situation: route 3 chosen, then another set, then back. Expected: back on route 3 (each set keeps its last route). */
    @Test
    public void eachSetRemembersItsLastRoute() {
        RoutePicker p = picker();
        set(p, false, true);
        route(p, false, true);
        assertEquals(3, p.routeIndex());
        set(p, false, true);
        assertEquals("NO TIP opens on route 6", 5, p.routeIndex());
        set(p, true, false);
        assertEquals("back on route 4", 3, p.routeIndex());
        set(p, true, false);
        assertEquals("SELF TIP kept the opening route", 0, p.routeIndex());
    }

    /** Situation: the laptop picks route 8. Expected: the picker shows its set, and the D-pad then stays in that set. */
    @Test
    public void aRouteChosenOnTheLaptopAlsoChoosesItsSet() {
        RoutePicker p = picker();
        p.select(7);
        assertEquals(RouteSet.TEAM_ROUTES, p.routeSet());
        route(p, false, true);
        assertEquals(8, p.routeIndex());
        route(p, false, true);
        assertEquals("route 9 wraps to 7", 6, p.routeIndex());
        set(p, false, true);
        set(p, true, false);
        assertEquals("TEAM ROUTES remembers route 7", 6, p.routeIndex());
    }

    /** Situation: every set. Expected: each route is in exactly one set, and the sets' routes are 1-9 with no gap. */
    @Test
    public void everyRouteIsInExactlyOneSet() {
        RoutePicker p = picker();
        Set<Integer> seen = new HashSet<Integer>();
        int total = 0;
        for (int s = 0; s < p.setCount(); s++) {
            for (int n : p.routeNumbersInSet()) {
                assertTrue("route " + n + " twice", seen.add(n));
                assertEquals(RouteSet.of(RouteCatalog.all().get(n - 1)), p.routeSet());
                total++;
            }
            set(p, false, true);
        }
        assertEquals(p.routeCount(), total);
        assertEquals(RouteCatalog.all().size(), seen.size());
    }

    /** Situation: every route reached with the buttons. Expected: the screen still says its catalog number "Route N/9". */
    @Test
    public void theRouteNumberIsTheSameAsTheMenuNumber() {
        RoutePicker p = picker();
        for (int s = 0; s < p.setCount(); s++) {
            List<Integer> numbers = p.routeNumbersInSet();
            for (int i = 0; i < numbers.size(); i++) {
                AutoRoute shown = RouteCatalog.all().get(p.routeIndex());
                int n = RouteCatalog.menuNumber(shown.id());
                assertEquals(p.routeIndex() + 1, n);
                String routeLine = p.screen(VisionFrame.Status.OK).get(3);
                assertTrue(routeLine, routeLine.startsWith("Route " + n + "/" + p.routeCount() + ": "));
                route(p, false, true);
            }
            set(p, false, true);
        }
    }

    /** Situation: each set. Expected: the set line names the set, its routes and the set buttons. */
    @Test
    public void theSetLineSaysTheSetItsRoutesAndTheButtons() {
        RoutePicker p = picker();
        String buttons = Controls.MENU_PREVIOUS_SET_BUTTON.shortLabel() + "/" + Controls.MENU_NEXT_SET_BUTTON.shortLabel() + ": set";
        assertEquals("LB/RB: set", buttons);
        String[] lines = {"Set 1/4: SELF TIP (routes 1-2); " + buttons, "Set 2/4: PARTNER TIP (routes 3-5); " + buttons,
                "Set 3/4: NO TIP (route 6); " + buttons, "Set 4/4: TEAM ROUTES (routes 7-9); " + buttons};
        for (String line : lines) {
            assertEquals(line, p.setLine());
            assertEquals(line, p.screen(VisionFrame.Status.OK).get(2));
            assertTrue(line + " fits on the phone", line.length() <= 50);
            set(p, false, true);
        }
    }

    /** Situation: the help line. Expected: it names the real route and alliance buttons from Controls. */
    @Test
    public void theHelpLineNamesTheRealButtons() {
        String help = RoutePicker.buttonsLine();
        assertEquals("D-pad up/down: route   left: RED   right: BLUE", help);
        assertTrue(help, help.startsWith(Controls.MENU_PREVIOUS_ROUTE_BUTTON.label()));
        assertEquals("SELF TIP, PARTNER TIP, NO TIP, TEAM ROUTES", RoutePicker.setTitles());
    }

    /** Situation: the worst case. Expected: 2 presses (2 set presses, or 1 set press + 1 route press; both ways wrap). */
    @Test
    public void anyRouteIsAFewPressesAway() {
        int worst = 0;
        for (int target = 0; target < RouteCatalog.all().size(); target++) {
            RoutePicker p = picker();
            int setsAway = Math.floorMod(RouteSet.of(RouteCatalog.all().get(target)).ordinal() - p.routeSet().ordinal(), p.setCount());
            int setPresses = Math.min(setsAway, p.setCount() - setsAway);
            for (int i = 0; i < setsAway; i++) {
                set(p, false, true);
            }
            List<Integer> numbers = p.routeNumbersInSet();
            int ahead = Math.floorMod(numbers.indexOf(target + 1) - numbers.indexOf(p.routeIndex() + 1), numbers.size());
            int routePresses = Math.min(ahead, numbers.size() - ahead);
            for (int i = 0; i < ahead; i++) {
                route(p, false, true);
            }
            assertEquals(target, p.routeIndex());
            worst = Math.max(worst, setPresses + routePresses);
        }
        assertEquals("worst case: 2 set presses (NO TIP), or 1 set press + 1 route press", 2, worst);
    }
}
