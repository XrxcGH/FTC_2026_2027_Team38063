package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.ParkSide;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * The park side of the Auto Route Picker: X parks a general route at the other end of the LOADING ZONE, LEFT or RIGHT as the drive
 * team sees it. Every general route is built and checked for BOTH ends on BOTH alliances; a side with a route ERROR is not offered.
 * The team routes keep the park agreed with their partner team.
 */
public class RoutePickerParkSideTest {
    private static final VisionFrame.Status OK = VisionFrame.Status.OK;

    private static RoutePicker picker() {
        return new RoutePicker(RouteCatalog.all(), Alliance.RED);
    }

    /** Presses the park side button once: down, then up. */
    private static void pressParkSide(RoutePicker p) {
        p.buttons(false, false, false, false, false, false, true);
        p.buttons(false, false, false, false, false, false, false);
    }

    /** The general routes (not a team route): the ones with a park side to pick. */
    private static List<AutoRoute> generalRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute r : RouteCatalog.all()) {
            if (!RouteCatalog.hasFixedPark(r)) {
                out.add(r);
            }
        }
        return out;
    }

    /** The PARK pose of a route (its last step). */
    private static Pose2 parkPose(AutoRoute r) {
        return ((Step.Park) r.step(r.size() - 1)).pose();
    }

    /** Every plan of a route: as planned, with no tip seen (give-up), and the late branch if it has one. */
    private static List<RouteAnalysis> plans(AutoRoute r) {
        List<RouteAnalysis> out = new ArrayList<RouteAnalysis>();
        RouteAnalysis a = r.analyze();
        out.add(a);
        if (a.giveUpPlan() != null) {
            out.add(a.giveUpPlan());
        }
        if (a.latePlan() != null) {
            out.add(a.latePlan());
        }
        return out;
    }

    /**
     * Situation: where the drive team stands. It stands behind its own alliance wall and looks across the field (FieldGeometry: the
     * ALLIANCE AREA runs along the side wall; CONTROLS.md: "away from your alliance wall"): RED looks +x, BLUE looks -x.
     * Expected: on both alliances the LEFT park is on the drive team's left hand, and RIGHT is the HIVE end (nearer the field middle in y).
     */
    @Test
    public void leftAndRightAreAsTheDriveTeamSeesThemOnBothAlliances() {
        AutoRoute planned = RouteCatalog.byId(RouteCatalog.RED_LEAVE_PARK);
        for (Alliance a : Alliance.values()) {
            Pose2 left = parkPose(RouteCatalog.withParkSide(planned, ParkSide.LEFT).forAlliance(a));
            Pose2 right = parkPose(RouteCatalog.withParkSide(planned, ParkSide.RIGHT).forAlliance(a));
            double lookX = a == Alliance.RED ? 1.0 : -1.0;
            // the drive team's left hand: the look direction turned a quarter turn counter-clockwise
            double leftHandX = 0.0;
            double leftHandY = lookX;
            double towardLeft = (left.x - right.x) * leftHandX + (left.y - right.y) * leftHandY;
            assertTrue(a + ": LEFT " + left + " is left of RIGHT " + right + " for the drive team", towardLeft > 10.0);
            double middle = FieldGeometry.CENTER_IN;
            assertTrue(a + ": RIGHT is the HIVE end", Math.abs(right.y - middle) < Math.abs(left.y - middle));
        }
    }

    /**
     * Situation: every general route, both ends of the zone, RED and BLUE, in every plan (full, give-up, late branch).
     * Expected: the route built for a side parks at that end; the picker offers the side exactly when the route checker finds no ERROR on
     * RED and BLUE; an offered side parks and keeps LEAVE in every plan, inside AUTO. Every general route offers both sides today.
     */
    @Test
    public void everyGeneralRouteIsCheckedForBothSidesOnBothAlliances() {
        RoutePicker p = picker();
        assertFalse("there are general routes", generalRoutes().isEmpty());
        for (AutoRoute planned : generalRoutes()) {
            p.select(RouteCatalog.menuNumber(planned.id()) - 1);
            assertEquals(planned.id() + " plans the HIVE end", RouteCatalog.PLANNED_PARK_SIDE, p.parkSide());
            for (ParkSide side : ParkSide.values()) {
                AutoRoute built = RouteCatalog.withParkSide(planned, side);
                assertNotNull(planned.id() + " has a " + side + " route", built);
                assertEquals(planned.id() + " " + side + " parks at that end", side, ParkSide.of(parkPose(built)));
                int errors = 0;
                for (Alliance a : Alliance.values()) {
                    AutoRoute r = built.forAlliance(a);
                    List<Issue> issues = RouteValidator.check(r);
                    for (Issue i : issues) {
                        errors += i.isError() ? 1 : 0;
                    }
                    for (RouteAnalysis plan : plans(r)) {
                        String what = String.format(Locale.ROOT, "%s %s %s (%s plan, %.1f s)", planned.id(), side, a,
                                plan.isLatePlan() ? "late" : plan == plans(r).get(0) ? "full" : "give-up", plan.totalSeconds());
                        assertTrue(what + " PARKS", plan.park());
                        assertTrue(what + " keeps LEAVE", plan.leave());
                        assertTrue(what + " ends inside AUTO", plan.totalSeconds() <= GameRules.AUTO_DURATION_SEC);
                    }
                }
                String why = p.parkSideRefusal(side);
                assertEquals(planned.id() + " " + side + " is offered exactly when it has no ERROR: " + why, errors == 0, why == null);
                assertNull(planned.id() + " " + side + " is offered: " + why, why);
            }
        }
    }

    /** Situation: route 1, X pressed. Expected: LEFT (corner end), the choice is the LEFT route on both alliances; X again: back to RIGHT. */
    @Test
    public void theParkSideButtonSwitchesTheEndAndTheChoiceFollows() {
        RoutePicker p = picker();
        p.select(RouteCatalog.menuNumber(FlowerRoutes.FLOWER_COLLECT_PARK) - 1);
        assertEquals(ParkSide.RIGHT, p.parkSide());
        assertEquals(ParkSide.RIGHT, p.plannedParkSide());
        RoutePicker.Choice right = p.choice();
        pressParkSide(p);
        assertEquals(ParkSide.LEFT, p.parkSide());
        RoutePicker.Choice left = p.choice();
        assertFalse("another route", left == right);
        assertEquals(ParkSide.LEFT, ParkSide.of(left.route));
        assertEquals(0, left.errors);
        assertTrue(p.parkLine(), p.parkLine().startsWith("Park: LEFT (corner end), chosen; " + Controls.MENU_PARK_SIDE_BUTTON.shortLabel() + ": RIGHT"));
        assertTrue(p.screen(OK).toString(), p.screen(OK).contains(p.parkLine()));
        assertTrue("may start", p.readiness(OK).canStart());
        // BLUE: the same end of the zone, turned half a turn
        p.setAlliance(Alliance.BLUE);
        assertEquals(ParkSide.LEFT, p.parkSide());
        assertEquals(Alliance.BLUE, p.choice().route.alliance());
        assertEquals(ParkSide.LEFT, ParkSide.of(p.choice().route));
        p.setAlliance(Alliance.RED);
        pressParkSide(p);
        assertEquals(ParkSide.RIGHT, p.parkSide());
        assertTrue("back to the planned choice, kept", p.choice() == right);
    }

    /** Situation: LEFT picked on route 1, then another route, then back. Expected: each route keeps its own side; a new route starts on its planned side. */
    @Test
    public void eachRouteKeepsItsOwnSide() {
        RoutePicker p = picker();
        int one = RouteCatalog.menuNumber(FlowerRoutes.FLOWER_COLLECT_PARK) - 1;
        int two = RouteCatalog.menuNumber(FlowerRoutes.PARTNER_FLOWER_PARK) - 1;
        p.select(one);
        assertTrue(p.setParkSide(ParkSide.LEFT));
        p.select(two);
        assertEquals("a new route starts on its planned side", ParkSide.RIGHT, p.parkSide());
        p.select(one);
        assertEquals(ParkSide.LEFT, p.parkSide());
    }

    /** Situation: the team routes. Expected: no side to pick (the park agreed with the partner team), the screen says fixed, X does nothing. */
    @Test
    public void teamRoutesKeepTheirAgreedPark() {
        RoutePicker p = picker();
        for (String id : new String[] {PartnerTeamRoutes.WATER_BEARS, PartnerTeamRoutes.M_AND_MS, PartnerTeamRoutes.M2}) {
            p.select(RouteCatalog.menuNumber(id) - 1);
            assertTrue(id, p.fixedPark());
            assertNull(id, p.parkSide());
            assertNull(id, RouteCatalog.withParkSide(RouteCatalog.byId(id), ParkSide.LEFT));
            RoutePicker.Choice before = p.choice();
            pressParkSide(p);
            assertTrue(id + ": X changes nothing", p.choice() == before);
            ParkSide planned = p.plannedParkSide();
            assertEquals(id + ": " + p.parkLine(), "Park: " + planned.zoneEnd + ", fixed (partner plan)", p.parkLine());
            assertNotNull(p.parkSideRefusal(planned.other()));
            assertFalse(p.setParkSide(planned.other()));
        }
        p.select(RouteCatalog.menuNumber(PartnerTeamRoutes.WATER_BEARS) - 1);
        assertEquals("WATER BEARS parks at the corner end", ParkSide.LEFT, p.plannedParkSide());
        p.select(RouteCatalog.menuNumber(PartnerTeamRoutes.M_AND_MS) - 1);
        assertEquals("M&Ms parks at the HIVE end", ParkSide.RIGHT, p.plannedParkSide());
    }

    /**
     * Situation: a picker whose LEFT route has a route ERROR (a known broken route stands in for it). Expected: LEFT is not offered, X does
     * nothing, the screen says why in a few words and the full reason names the ERROR; the route still runs on its planned side.
     */
    @Test
    public void aSideWithAnErrorIsNotOfferedAndThePickerSaysWhy() {
        final AutoRoute broken = RemovedRoutes.redB1();
        RoutePicker.ParkSideRoutes sides = new RoutePicker.ParkSideRoutes() {
            @Override
            public AutoRoute build(AutoRoute planned, ParkSide side) {
                return side == ParkSide.of(planned) ? planned : broken;
            }
        };
        List<AutoRoute> routes = new ArrayList<AutoRoute>();
        routes.add(RouteCatalog.byId(RouteCatalog.RED_LEAVE_PARK));
        RoutePicker p = new RoutePicker(routes, Alliance.RED, sides);
        assertEquals(ParkSide.RIGHT, p.parkSide());
        String why = p.parkSideRefusal(ParkSide.LEFT);
        assertNotNull(why);
        assertTrue(why, why.contains("ERROR") && why.contains("LEFT"));
        pressParkSide(p);
        assertEquals("not offered, so X does nothing", ParkSide.RIGHT, p.parkSide());
        assertFalse(p.setParkSide(ParkSide.LEFT));
        String line = p.parkLine();
        assertTrue(line, line.startsWith("Park: RIGHT (HIVE end), planned; LEFT not offered: "));
        assertTrue(line, line.length() <= 110);
        assertTrue("the planned side still runs", p.readiness(OK).canStart());
    }

    /** Situation: a route that is not the catalog's own (a test route). Expected: its park is fixed, no side to pick. */
    @Test
    public void aRouteOutsideTheCatalogHasAFixedPark() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>(RouteCatalog.all());
        routes.add(RemovedRoutes.gardenCarryPark());
        RoutePicker p = new RoutePicker(routes, Alliance.RED);
        p.select(routes.size() - 1);
        assertTrue(p.fixedPark());
        assertNull(p.parkSide());
    }

    /** Situation: every general route parked LEFT. Expected: inside the zone by PARK's overlap, off the wall (LEAVE), and the other end free. */
    @Test
    public void theCornerEndParkIsTheHiveEndParkMirrored() {
        for (AutoRoute planned : generalRoutes()) {
            Pose2 right = parkPose(planned);
            Pose2 left = parkPose(RouteCatalog.withParkSide(planned, ParkSide.LEFT));
            assertEquals(planned.id(), right.x, left.x, 1e-9);
            double zoneMiddle = (FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN) / 2.0;
            assertEquals(planned.id() + ": mirrored in the zone's middle", zoneMiddle - right.y, left.y - zoneMiddle, 1e-9);
            Rect b = Footprint.of(left).bounds();
            assertTrue(planned.id() + " reaches into the zone", FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - b.minY >= AutoPlanning.Checker.PARK_MIN_OVERLAP_IN);
            assertTrue(planned.id() + " off the red wall", b.minX >= AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN);
        }
    }
}
