package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteMenuNames;
import org.firstinspires.ftc.teamcode.logic.routes.SelfTipRoutes;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/** Tests the Auto Route Picker INIT screen: buttons choose a route and alliance; a choice that cannot run is REFUSED with a reason. */
public class RoutePickerTest {
    private static final VisionFrame.Status OK = VisionFrame.Status.OK;

    private static RoutePicker picker() {
        return new RoutePicker(RouteCatalog.all(), Alliance.RED);
    }

    private static int indexOf(String id) {
        List<AutoRoute> all = RouteCatalog.all();
        for (int i = 0; i < all.size(); i++) {
            if (all.get(i).id().equals(id)) {
                return i;
            }
        }
        throw new AssertionError(id);
    }

    /** With the buttons only: each route of the set shown (next route), then the next set, until route {@code id} shows (one lap). */
    private static void goTo(RoutePicker p, String id) {
        for (int s = 0; s < p.setCount() && !p.choice().route.id().equals(id); s++) {
            int inSet = p.routeNumbersInSet().size();
            for (int i = 0; i < inSet && !p.choice().route.id().equals(id); i++) {
                press(p, false, true, false, false);
            }
            if (!p.choice().route.id().equals(id)) {
                pressSet(p, false, true);
            }
        }
        assertEquals(id, p.choice().route.id());
    }

    /** Presses a set button once: down, then up. */
    private static void pressSet(RoutePicker p, boolean previous, boolean next) {
        p.buttons(previous, next, false, false, false, false);
        p.buttons(false, false, false, false, false, false);
    }

    /** Presses a button once: down, then up. */
    private static void press(RoutePicker p, boolean previous, boolean next, boolean red, boolean blue) {
        p.buttons(previous, next, red, blue);
        p.buttons(false, false, false, false);
    }

    private static String joined(List<String> lines) {
        StringBuilder sb = new StringBuilder();
        for (String l : lines) {
            sb.append(l).append('\n');
        }
        return sb.toString();
    }

    @Test
    public void theButtonsGoThroughTheRoutesOfTheSetAndWrapRoundAndChooseTheAlliance() {
        RoutePicker p = picker();
        p.select(RouteCatalog.menuNumber(PartnerTeamRoutes.WATER_BEARS) - 1);    // TEAM ROUTES: a set with 3 routes
        int start = p.routeIndex();
        assertEquals(Alliance.RED, p.alliance());
        press(p, false, true, false, false);
        assertEquals(start + 1, p.routeIndex());
        press(p, true, false, false, false);
        assertEquals(start, p.routeIndex());
        // Up from the first route of the set wraps to its last; down from its last wraps to its first.
        List<Integer> set = p.routeNumbersInSet();
        int first = set.get(0) - 1;
        int last = set.get(set.size() - 1) - 1;
        while (p.routeIndex() != first) {
            press(p, true, false, false, false);
        }
        press(p, true, false, false, false);
        assertEquals("up from the first route of the set wraps to its last", last, p.routeIndex());
        press(p, false, true, false, false);
        assertEquals("down from the last wraps to the first of the set", first, p.routeIndex());
        press(p, false, false, false, true);
        assertEquals(Alliance.BLUE, p.alliance());
        press(p, false, false, true, false);
        assertEquals(Alliance.RED, p.alliance());
    }

    @Test
    public void aButtonThatIsHeldCountsOnceNotOnEveryLoop() {
        RoutePicker p = picker();
        p.select(RouteCatalog.menuNumber(PartnerTeamRoutes.WATER_BEARS) - 1);    // TEAM ROUTES: a set with 3 routes
        int start = p.routeIndex();
        for (int loop = 0; loop < 20; loop++) {
            p.buttons(false, true, false, false);
        }
        assertEquals(start + 1, p.routeIndex());
        p.buttons(false, false, false, false);
        p.buttons(false, true, false, false);
        assertEquals(start + 2, p.routeIndex());
    }

    @Test
    public void theBlueChoiceIsTheHalfTurnOfTheRedRoute() {
        RoutePicker p = picker();
        press(p, false, false, false, true);
        AutoRoute blue = p.choice().route;
        assertEquals(Alliance.BLUE, blue.alliance());
        assertEquals(RouteCatalog.all().get(p.routeIndex()).forAlliance(Alliance.BLUE).startPose().x, blue.startPose().x, 1e-9);
    }

    @Test
    public void theAnalysisIsWorkedOutOnceAndKept() {
        RoutePicker p = picker();
        assertTrue("the same object every time", p.choice() == p.choice());
        RoutePicker.Choice red = p.choice();
        press(p, false, false, false, true);
        press(p, false, false, true, false);
        assertTrue("back to RED: the kept choice, not a new one", red == p.choice());
    }

    /** Situation: a normal route. Expected: a short screen: verdict, alliance, short name, start, time and points, park side, buttons. */
    @Test
    public void theScreenIsShortAndShowsTheVerdictAllianceRouteStartTimeAndPoints() {
        RoutePicker p = picker();
        goTo(p, FlowerRoutes.FLOWER_COLLECT_PARK);
        List<String> lines = p.screen(OK);
        String screen = joined(lines);
        RoutePicker.Choice c = p.choice();
        assertTrue("the verdict is the first line", lines.get(0).startsWith(">>> READY"));
        assertEquals("RED alliance", lines.get(1));
        assertEquals(p.setLine(), lines.get(2));
        assertTrue(screen, lines.get(2).startsWith("Set 1/4: SELF TIP (routes 1-2)"));
        assertTrue(screen, lines.get(3).startsWith("Route ") && lines.get(3).endsWith(": " + RouteMenuNames.of(c.route)));
        assertTrue(screen, lines.get(4).startsWith("Start " + c.route.startTile() + ": ") && lines.get(4).contains(c.placementShort));
        assertTrue(screen, c.placementShort.toLowerCase().contains("front") && c.placementShort.contains("wall"));
        assertTrue(screen, screen.contains(c.analysis.points() + " points"));
        assertEquals(RoutePicker.buttonsLine(), lines.get(lines.size() - 1));
        assertTrue(screen, screen.contains(Controls.MENU_PREVIOUS_ROUTE_BUTTON.label()));
        assertTrue(screen, screen.contains(Controls.MENU_PREVIOUS_SET_BUTTON.shortLabel() + "/" + Controls.MENU_NEXT_SET_BUTTON.shortLabel() + ": set"));
        assertTrue(screen, screen.contains("RED") && screen.contains("BLUE"));
        assertFalse("no checker details on the menu", screen.contains("WARN"));
        assertEquals(p.parkLine(), lines.get(6));
        assertTrue(screen, lines.get(6).startsWith("Park: RIGHT (HIVE end), planned; " + Controls.MENU_PARK_SIDE_BUTTON.shortLabel() + ": LEFT"));
        assertTrue("at most 8 lines for a route that may start (7 before the park side line): " + screen, lines.size() <= 8);
    }

    /**
     * Situation (bug from the review): the Limelight cable is loose (NOT_CONNECTED) on a start-cell-only route and on a top-up route
     * (neither is in the catalog since 2026-12-16 / 2026-12-04, so the test adds them from RemovedRoutes).
     * Expected: both still show one camera line (the old screen showed none for these READY routes); the top-up route says its
     * top-up volley is skipped. With the camera OK there is no camera line.
     */
    @Test
    public void aDeadCameraShowsACameraLineOnEveryRoute() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>(RouteCatalog.all());
        routes.add(RemovedRoutes.gardenTopUpPark());
        routes.add(RemovedRoutes.byId(RemovedRoutes.GARDEN_THREE));
        RoutePicker p = new RoutePicker(routes, Alliance.RED);
        for (String id : new String[] {RemovedRoutes.GARDEN_THREE, RemovedRoutes.GARDEN_TOPUP_PARK}) {
            goTo(p, id);
            List<String> dead = p.screen(VisionFrame.Status.NOT_CONNECTED);
            assertTrue(id + " may still start: " + dead, dead.get(0).startsWith(">>> READY"));
            assertTrue(id + " shows the camera: " + dead, joined(dead).contains("Camera NOT_CONNECTED"));
            assertFalse(id + " no camera line when OK", joined(p.screen(OK)).contains("Camera"));
        }
        assertTrue(joined(p.screen(VisionFrame.Status.NOT_CONNECTED)), joined(p.screen(VisionFrame.Status.NOT_CONNECTED)).contains("top-up volley is skipped"));
        goTo(p, RemovedRoutes.GARDEN_THREE);
        assertFalse(joined(p.screen(VisionFrame.Status.NOT_CONNECTED)).contains("top-up"));
    }

    /** Situation: every route and both alliances. Expected: no menu line is long (the phone screen is narrow). */
    @Test
    public void everyMenuLineIsShort() {
        RoutePicker p = picker();
        for (int i = 0; i < p.routeCount(); i++) {
            p.select(i);
            for (Alliance a : Alliance.values()) {
                if (p.alliance() != a) {
                    press(p, false, false, a == Alliance.RED, a == Alliance.BLUE);
                }
                for (VisionFrame.Status cam : VisionFrame.Status.values()) {
                    List<String> lines = p.screen(cam);
                    for (int k = 1; k < lines.size(); k++) {
                        assertTrue(p.choice().route.id() + "/" + a + " line too long: " + lines.get(k), lines.get(k).length() <= 110);
                    }
                }
                List<String> lines = p.screen(OK);
                assertTrue(p.choice().route.id() + ": " + lines.get(0), lines.get(0).length() <= 70);
            }
        }
    }

    @Test
    public void aPartnerRouteSaysWhenTheLatestUsefulPartnerTipIs() {
        RoutePicker p = picker();
        goTo(p, PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK);
        String screen = joined(p.screen(OK));
        // the time to tell the partner: the latest tip less a little for the camera's frame timing, with one decimal
        assertTrue(screen, screen.contains(String.format(java.util.Locale.ROOT, "partner's tip COMPLETE by %.1f s",
                org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.quotedLatestTip(p.choice().analysis))));
        assertTrue("sooner than the real limit", org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes.quotedLatestTip(p.choice().analysis)
                < p.choice().analysis.latestPartnerTipSec());
    }

    @Test
    public void aRouteWithAnErrorRefusesToStartAndSaysWhy() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>(RouteCatalog.all());
        routes.add(RemovedRoutes.redB1());
        RoutePicker p = new RoutePicker(routes, Alliance.RED);
        p.buttons(false, false, false, false);
        goTo(p, RemovedRoutes.RED_B1);
        assertTrue("RED_B1 has ERRORs", p.choice().errors > 0);
        RoutePicker.Readiness r = p.readiness(OK);
        assertFalse(r.canStart());
        assertNotNull(r.refusal);
        assertTrue(r.refusal, r.refusal.contains("ERROR") && r.refusal.contains("step"));
        String screen = joined(p.screen(OK));
        assertTrue(screen, screen.contains("REFUSED"));
        assertTrue("the verdict is the first line", p.screen(OK).get(0).startsWith(">>> REFUSED"));
        press(p, false, false, false, true);
        assertFalse(p.readiness(OK).canStart());
    }

    @Test
    public void everyRouteWithoutAnErrorMayStartWithAWorkingCamera() {
        RoutePicker p = picker();
        for (int i = 0; i < p.routeCount(); i++) {
            p.select(i);
            for (Alliance a : Alliance.values()) {
                press(p, false, false, a == Alliance.RED, a == Alliance.BLUE);
                RoutePicker.Readiness r = p.readiness(OK);
                assertEquals(p.choice().route.id() + "/" + a + ": " + r.refusal, p.choice().errors == 0, r.canStart());
            }
        }
    }

    @Test
    public void aRouteThatWaitsForTheTipIsRefusedWhenTheLimelightIsNotWorkingWhateverTheStatus() {
        RoutePicker p = picker();
        goTo(p, PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK);
        assertEquals("the partner route has no ERROR in the catalog", 0, p.choice().errors);
        assertTrue(p.choice().waitsForTip);
        assertTrue(p.readiness(OK).canStart());
        for (VisionFrame.Status status : VisionFrame.Status.values()) {
            if (status == OK) {
                continue;
            }
            RoutePicker.Readiness r = p.readiness(status);
            assertFalse(status + " must refuse", r.canStart());
            assertTrue(status + ": " + r.refusal, r.refusal.toLowerCase().contains("limelight") || r.refusal.toLowerCase().contains("camera"));
            assertTrue("the screen says so too", joined(p.screen(status)).contains("REFUSED"));
        }
        // Not connected: the words mention the cable and the name in the configuration.
        assertTrue(p.readiness(VisionFrame.Status.NOT_CONNECTED).refusal.contains("cable"));
        press(p, false, false, false, true);
        assertFalse(p.readiness(VisionFrame.Status.NOT_CONNECTED).canStart());
        assertTrue(p.readiness(OK).canStart());
    }

    @Test
    public void aRouteThatNeedsNoCameraIsNotRefusedWithoutIt() {
        RoutePicker p = picker();
        goTo(p, FlowerRoutes.FLOWER_COLLECT_PARK);
        assertFalse(p.choice().waitsForTip);
        for (VisionFrame.Status status : VisionFrame.Status.values()) {
            assertTrue(status + ": " + p.readiness(status).refusal, p.readiness(status).canStart());
        }
    }

    @Test
    public void aRouteThatHasAnErrorAndNeedsTheCameraGivesBothReasons() {
        // The start is 5 in from the wall, so the front edge (8.639 in) would be through it: an ERROR; and the route waits for the tip.
        RoutePicker p = new RoutePicker(Arrays.asList(AutoRoute.builder("bad_partner").partnerTipsFirst()
                .start(35, 5.0, -90).waitForTip(20.0).shootUp(4).build()), Alliance.RED);
        assertTrue(p.choice().errors > 0);
        RoutePicker.Readiness r = p.readiness(VisionFrame.Status.NOT_CONNECTED);
        assertFalse(r.canStart());
        assertTrue(r.refusal, r.refusal.contains("ERROR") && r.refusal.contains("ALSO") && r.refusal.toLowerCase().contains("limelight"));
        RoutePicker.Readiness withCamera = p.readiness(OK);
        assertFalse(withCamera.canStart());
        assertFalse(withCamera.refusal, withCamera.refusal.contains("ALSO"));
    }

    /** Situation: INIT. Expected: it opens on the safest runnable route (docs/AUTOS.md). */
    @Test
    public void thePickerOpensOnTheFirstRunWhichIsRunnableNotOnARefusedRoute() {
        RoutePicker p = picker();
        assertEquals("route 1 (no camera wait) is the first run", FlowerRoutes.FLOWER_COLLECT_PARK, p.choice().route.id());
        assertEquals(indexOf(FlowerRoutes.FLOWER_COLLECT_PARK), p.routeIndex());
        assertEquals(0, p.choice().errors);
        assertTrue("it needs no camera", p.readiness(VisionFrame.Status.NOT_CONNECTED).canStart());
        assertTrue(p.screen(OK).get(0).startsWith(">>> READY"));
        assertEquals("it is route 1 of the menu", 0, p.routeIndex());
    }

    /** Situation: either alliance at the start. Expected: the same route opens, and it is runnable for both. */
    @Test
    public void theOpeningRouteIsTheSameForBothAlliancesAndRunnableForBoth() {
        RoutePicker red = new RoutePicker(RouteCatalog.all(), Alliance.RED);
        RoutePicker blue = new RoutePicker(RouteCatalog.all(), Alliance.BLUE);
        assertEquals(red.routeIndex(), blue.routeIndex());
        assertEquals(0, blue.choice().errors);
        assertTrue(blue.readiness(OK).canStart());
        press(red, false, false, false, true);
        assertEquals("toggling the alliance keeps the route", blue.routeIndex(), red.routeIndex());
        assertEquals(0, red.choice().errors);
    }

    /**
     * Situation: the buttons from the opening route, with a refused route added. Expected: one lap of the sets, with one lap of
     * the routes in each, reaches every route, going forward and going back.
     */
    @Test
    public void theButtonsStillReachEveryRouteIncludingTheRefusedOnes() {
        List<AutoRoute> routes = new ArrayList<AutoRoute>(RouteCatalog.all());
        routes.add(0, RemovedRoutes.redB1());
        for (int dir = 0; dir < 2; dir++) {
            RoutePicker p = new RoutePicker(routes, Alliance.RED);
            Set<String> seen = new HashSet<String>();
            for (int s = 0; s < p.setCount(); s++) {
                int inSet = p.routeNumbersInSet().size();
                for (int i = 0; i < inSet; i++) {
                    seen.add(p.choice().route.id());
                    press(p, dir == 0, dir == 1, false, false);
                }
                pressSet(p, dir == 0, dir == 1);
            }
            assertEquals(p.routeCount(), seen.size());
            assertTrue(seen.contains(RemovedRoutes.RED_B1));
        }
    }

    /** Situation: the first-run routes are missing. Expected: a runnable route without a camera wait, else any runnable, else route 1. */
    @Test
    public void ifTheFirstRunsAreNotThereItFallsBackToAnyRunnableRouteWithoutACameraWait() {
        List<AutoRoute> all = RouteCatalog.all();
        List<AutoRoute> noFirstRuns = new ArrayList<AutoRoute>();
        for (AutoRoute r : all) {
            // the GARDEN bank (route 2) is left out too: it is a TIP 1 route with no camera wait, so it would be taken first
            if (!Arrays.asList(RoutePicker.FIRST_RUN_IDS).contains(r.id()) && !r.id().equals(SelfTipRoutes.GARDEN_BANK_PARK)) {
                noFirstRuns.add(r);
            }
        }
        // with routes 1 and 2 left out the menu has no TIP 1 route: add the old route 5 (TIP 1, no camera wait) at the END of the list
        noFirstRuns.add(RemovedRoutes.byId(RemovedRoutes.GARDEN_THREE));
        RoutePicker p = new RoutePicker(noFirstRuns, Alliance.RED);
        // The first TIP 1 route with no camera wait and no ERROR is taken, even after routes of other sets.
        assertEquals(0, p.choice().errors);
        assertFalse("no camera wait", p.choice().waitsForTip);
        assertEquals(RemovedRoutes.GARDEN_THREE, p.choice().route.id());
        // With no TIP 1 route at all, the first route that needs no camera and has no ERROR is taken (red_leave_park, NO SHOT).
        List<AutoRoute> noTip1 = new ArrayList<AutoRoute>();
        for (AutoRoute r : noFirstRuns) {
            if (!r.title().startsWith("TIP 1")) {
                noTip1.add(r);
            }
        }
        assertEquals(RouteCatalog.RED_LEAVE_PARK, new RoutePicker(noTip1, Alliance.RED).choice().route.id());
        // Only refused routes: opens on route 1 (everything is refused anyway).
        RoutePicker bad = new RoutePicker(Arrays.asList(RemovedRoutes.redB1(), RemovedRoutes.redC1()), Alliance.RED);
        assertEquals(0, bad.routeIndex());
        assertFalse(bad.readiness(OK).canStart());
        // A route with no ERROR but a camera wait is the last resort.
        RoutePicker partnerOnly = new RoutePicker(Arrays.asList(RemovedRoutes.redB1(), all.get(indexOf(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK))), Alliance.RED);
        assertEquals(1, partnerOnly.routeIndex());
    }

    /**
     * Situation: Pedro or the Pinpoint failed at INIT.
     * Expected: the first line says every route is refused because odometry failed and names the config item.
     */
    @Test
    public void whenOdometryFailedTheTopLineRefusesEveryRouteAndNamesThePinpoint() {
        RoutePicker p = picker();
        assertTrue(p.readiness(OK).canStart());
        List<String> lines = p.screen(OK, "NO DRIVE (Pedro/Pinpoint failed: bus error)");
        String first = lines.get(0);
        assertTrue(first, first.startsWith(">>> REFUSED, EVERY route"));
        assertTrue(first, first.contains("EVERY route") && first.contains("odometry failed"));
        assertTrue(first, first.contains("bus error"));
        assertTrue("names the configuration item", first.contains("\"" + HardwareNames.PINPOINT + "\""));
        assertTrue(first, first.contains("Robot Configuration") && first.contains("Manual TeleOp"));
        assertFalse("no READY line while odometry is down", joined(lines).contains(">>> READY"));
        assertTrue("the route lines are still shown", joined(lines).contains("Route "));
        // With odometry the screen is the normal one.
        assertTrue(p.screen(OK, null).get(0).startsWith(">>> READY"));
        assertEquals(p.screen(OK), p.screen(OK, null));
    }

    /**
     * Situation: the Pinpoint is in the configuration (the drive is built) but a cable is loose, so its status is not READY.
     * Expected: only READY lets a route start; every other status refuses every route and says to check the cables.
     */
    @Test
    public void aPinpointThatIsNotReadyRefusesEveryRoute() {
        assertEquals(null, RoutePicker.pinpointProblem("READY"));
        String[] bad = {"NOT_READY", "CALIBRATING", "FAULT_X_POD_NOT_DETECTED", "FAULT_Y_POD_NOT_DETECTED", "FAULT_NO_PODS_DETECTED",
                "FAULT_IMU_RUNAWAY", "FAULT_BAD_READ", "no status"};
        RoutePicker p = picker();
        for (String status : bad) {
            String problem = RoutePicker.pinpointProblem(status);
            assertNotNull(status + " must refuse", problem);
            assertTrue(problem, problem.contains(status) && problem.contains("cable"));
            String first = p.screen(OK, problem).get(0);
            assertTrue(status + ": " + first, first.startsWith(">>> REFUSED") && first.contains("EVERY route"));
        }
    }

    /**
     * Situation: a partner route (needs the camera); the camera was OK in INIT, and the one read at PLAY is a bad frame.
     * Expected: a camera OK within PLAY_GRACE_SEC still counts as OK, so the route runs; a camera down longer is refused.
     */
    @Test
    public void oneBadCameraFrameAtPlayDoesNotRefuseAPartnerRoute() {
        RoutePicker p = picker();
        goTo(p, PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK);
        double grace = AutoPlanning.Run.PLAY_GRACE_SEC;
        VisionFrame.Status[] glitches = {VisionFrame.Status.STALLED, VisionFrame.Status.STALE, VisionFrame.Status.NO_RESULT};
        for (VisionFrame.Status glitch : glitches) {
            VisionFrame.Status atPlay = RoutePicker.playCamera(glitch, 60.0, 60.0 - grace / 2.0, grace);
            assertEquals(glitch + " right after an OK frame", OK, atPlay);
            assertTrue(p.readiness(atPlay).canStart());
            VisionFrame.Status down = RoutePicker.playCamera(glitch, 60.0, 60.0 - grace - 0.1, grace);
            assertEquals(glitch + " for longer than the grace time", glitch, down);
            assertFalse(p.readiness(down).canStart());
        }
        assertEquals("never OK in INIT", VisionFrame.Status.NOT_CONNECTED, RoutePicker.playCamera(VisionFrame.Status.NOT_CONNECTED, 60.0, Double.NaN, grace));
        assertEquals(OK, RoutePicker.playCamera(OK, 60.0, Double.NaN, grace));
        // The same window for a Pinpoint that was READY in INIT.
        assertTrue(RoutePicker.okRecently(60.0, 60.0 - grace / 2.0, grace));
        assertFalse(RoutePicker.okRecently(60.0, 60.0 - grace - 0.1, grace));
        assertFalse("never READY", RoutePicker.okRecently(60.0, Double.NaN, grace));
    }
}
