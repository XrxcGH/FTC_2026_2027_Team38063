package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/** The route catalog: ids, the menu order, both alliances, the two routes written in the catalog itself, and the validator findings of two refused routes. */
public class RouteCatalogTest {
    private static final double SIZE = FieldGeometry.SIZE_IN;
    /** The routes written in the catalog itself. */
    private static final String[] OWN_ROUTES = {RouteCatalog.RED_LEAVE_PARK};

    private static List<Issue> issues(String id, Alliance a) {
        return RouteValidator.check(RemovedRoutes.byId(id).forAlliance(a));
    }

    private static int count(List<Issue> issues, Rule rule, Severity severity) {
        int n = 0;
        for (Issue i : issues) {
            if (i.rule == rule && i.severity == severity) {
                n++;
            }
        }
        return n;
    }

    @Test
    public void idsAreUniqueStableAndFindable() {
        Set<String> seen = new HashSet<String>();
        for (AutoRoute r : RouteCatalog.all()) {
            assertTrue("duplicate id " + r.id(), seen.add(r.id()));
            assertSame(r, RouteCatalog.byId(r.id()));
        }
        assertTrue(seen.contains("red_leave_park"));
        for (String removed : new String[] {"red_b1", "red_c1", "wall_shoot_park", "self_garden_topup_park", "self_garden_topup_step_off",
                "partner_standard_b1_corridor", "garden_cycle", "test_flower_pickup", "test_second_tip", "self_shoot_step_off"}) {
            assertFalse("removed on 2026-12-04: " + removed, seen.contains(removed));
        }
        // removed on 2026-12-16: every HIDE and slide-off route, the GARDEN routes, the shoot-only and anchor routes, the other partner routes
        for (String removed : new String[] {"red_leave_hide", "self_leave_park", "self_leave_hide", "self_shoot_only", "self_shoot_slide_off",
                "self_anchor_shoot_park", "self_anchor_shoot_hide", "self_garden_carry_park", "self_garden_carry_hide", "self_garden_refill_ready",
                "self_rear_bank_park", "self_rear_bank_hide", "self_flower_collect_hide", "partner_b6_turn_shot_park", "partner_a6_shoot_park",
                "partner_a4_shoot_park", "partner_a2_shoot_park", "partner_b1_shoot_park", "partner_c1_shoot_park"}) {
            assertFalse("removed on 2026-12-16: " + removed, seen.contains(removed));
        }
        assertEquals("the route of the catalog itself, the GARDEN bank, plus whatever the partner file, the FLOWER file and the PARTNER TEAMS file hold",
                2 + PartnerTipRoutes.routes().size() + FlowerRoutes.routes().size() + PartnerTeamRoutes.routes().size(),
                RouteCatalog.all().size());
        assertEquals("9 routes in the menu (Route 9/9)", 9, RouteCatalog.all().size());
    }

    /** Situation: the menu. Expected: exactly the routes of the four places, each once, in RouteCatalog.MENU_ORDER (Route 1 = the FLOWER collect). */
    @Test
    public void theCatalogHoldsEveryRouteOnceInTheMenuOrder() {
        Set<String> expected = new HashSet<String>(Arrays.asList(OWN_ROUTES));
        expected.add(SelfTipRoutes.GARDEN_BANK_PARK);
        for (List<AutoRoute> family : Arrays.asList(PartnerTipRoutes.routes(), FlowerRoutes.routes(), PartnerTeamRoutes.routes())) {
            for (AutoRoute r : family) {
                assertTrue("duplicate id " + r.id(), expected.add(r.id()));
            }
        }
        List<String> actual = new ArrayList<String>();
        for (AutoRoute r : RouteCatalog.all()) {
            actual.add(r.id());
        }
        assertEquals(Arrays.asList(RouteCatalog.MENU_ORDER), actual);
        assertEquals(expected, new HashSet<String>(actual));
        assertEquals(actual.size(), expected.size());
        assertEquals(FlowerRoutes.FLOWER_COLLECT_PARK, actual.get(0));
        for (int i = 0; i < actual.size(); i++) {
            assertEquals(actual.get(i), i + 1, RouteCatalog.menuNumber(actual.get(i)));
        }
        assertEquals(0, RouteCatalog.menuNumber("no_such_route"));
    }

    /** Situation: a route left out of MENU_ORDER, or an id there with no route. Expected: building the catalog fails and names it. */
    @Test
    public void aRouteMissingFromTheMenuOrderIsCaught() {
        List<AutoRoute> all = new ArrayList<AutoRoute>(RouteCatalog.all());
        all.remove(0);
        try {
            RouteCatalog.inMenuOrder(all);
            fail("a missing route must be caught");
        } catch (IllegalStateException e) {
            assertTrue(e.getMessage(), e.getMessage().contains(FlowerRoutes.FLOWER_COLLECT_PARK));
        }
        all = new ArrayList<AutoRoute>(RouteCatalog.all());
        all.add(AutoRoute.builder("extra").start(58, 9.2, -90).build());
        try {
            RouteCatalog.inMenuOrder(all);
            fail("a route outside the menu order must be caught");
        } catch (IllegalStateException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("extra"));
        }
    }

    @Test
    public void everyRouteSaysWhoShootsTheFirstTipAndEachFamilyFileKeepsItsOwnAssumption() {
        for (AutoRoute r : RouteCatalog.all()) {
            assertNotNull(r.id(), r.firstTip());
            assertFalse(r.id(), r.firstTipSummary().isEmpty());
        }
        // the routes written in the catalog itself shoot the first tip themselves
        for (String id : OWN_ROUTES) {
            assertEquals(id, FirstTip.SELF, RouteCatalog.byId(id).firstTip());
        }
        assertEquals(Collections.<String>emptyList(),
                RouteCatalog.familyProblems("PartnerTipRoutes", PartnerTipRoutes.routes(), FirstTip.PARTNER));
        // FlowerRoutes: route 1 (we tip), then the partner FLOWER route
        assertEquals(FirstTip.SELF, RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK).firstTip());
        assertEquals(FirstTip.PARTNER, RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK).firstTip());
        // PartnerTeamRoutes: the partner tips first in all three (M&Ms too since 2026-12-14: 18233 tips first)
        assertEquals(Collections.<String>emptyList(),
                RouteCatalog.familyProblems("PartnerTeamRoutes", PartnerTeamRoutes.routes(), FirstTip.PARTNER));
    }

    @Test
    public void noRouteOfTheCatalogBreaksTheTipRulesForEitherAlliance() {
        // G417 (shot at a cell not UP, volley after the tip, shot before the camera sees the partner's tip) and G409 (standing where the
        // tipped cell spills): an ERROR of these rules means the route cannot be run as written.
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                List<Issue> l = RouteValidator.check(r.forAlliance(a));
                assertEquals(r.id() + " " + a + ": " + l, 0, count(l, Rule.SHOOT_TARGET, Severity.ERROR));
                assertEquals(r.id() + " " + a + ": " + l, 0, count(l, Rule.SPILL_G409, Severity.ERROR));
            }
        }
    }

    @Test
    public void everyPartnerRouteOfTheCatalogHasAMeasurableSlackAndWaitsForTheTipBeforeShootingAtIt() {
        for (AutoRoute r : RouteCatalog.all()) {
            RouteAnalysis a = r.analyze();
            if (r.firstTip() != FirstTip.PARTNER) {
                assertTrue(r.id(), Double.isNaN(a.latestPartnerTipSec()));
                continue;
            }
            assertFalse(r.id() + " has a latest partner tip", Double.isNaN(a.latestPartnerTipSec()));
            // a partner route that fires at the cell that comes up must hold a WAIT_FOR_TIP (the validator says so too)
            boolean waits = false;
            for (int i = 0; i < r.size(); i++) {
                waits |= r.step(i).kind() == StepKind.WAIT_FOR_TIP;
            }
            boolean dependsOnTip = !Double.isInfinite(a.latestPartnerTipSec());
            assertTrue(r.id() + ": a route that depends on the partner's tip waits for it", !dependsOnTip || waits);
        }
    }

    @Test
    public void aRouteInTheWrongFamilyFileIsReportedByName() {
        AutoRoute self = AutoRoute.builder("shoots_itself").start(58, 9.2, -90).waitSeconds(1).build();
        AutoRoute partner = AutoRoute.builder("waits_for_partner").start(61.5, 135.1, 90).partnerTipsFirst().waitSeconds(1).build();
        List<AutoRoute> both = Arrays.asList(self, partner);
        List<String> inPartnerFile = RouteCatalog.familyProblems("PartnerTipRoutes", both, FirstTip.PARTNER);
        assertEquals(inPartnerFile.toString(), 1, inPartnerFile.size());
        assertTrue(inPartnerFile.get(0), inPartnerFile.get(0).contains("shoots_itself"));
        assertTrue(inPartnerFile.get(0), inPartnerFile.get(0).contains("PartnerTipRoutes"));
        assertTrue(inPartnerFile.get(0), inPartnerFile.get(0).contains("partnerTipsFirst()"));
        List<String> inSelfFile = RouteCatalog.familyProblems("SelfTipRoutes", both, FirstTip.SELF);
        assertEquals(inSelfFile.toString(), 1, inSelfFile.size());
        assertTrue(inSelfFile.get(0), inSelfFile.get(0).contains("waits_for_partner"));
    }

    @Test
    public void theFamilyFilesHandOutAFreshListEveryTime() {
        // a route list that somebody changes must not change the catalog
        List<AutoRoute> a = FlowerRoutes.routes();
        a.add(AutoRoute.builder("stray").start(58, 9.2, -90).waitSeconds(1).build());
        assertEquals(a.size() - 1, FlowerRoutes.routes().size());
        List<AutoRoute> b = PartnerTipRoutes.routes();
        b.add(AutoRoute.builder("stray2").start(58, 9.2, -90).waitSeconds(1).build());
        assertEquals(b.size() - 1, PartnerTipRoutes.routes().size());
    }

    @Test
    public void anUnknownIdNamesTheKnownOnes() {
        try {
            RouteCatalog.byId("nope");
            fail("expected IllegalArgumentException");
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("red_leave_park"));
        }
    }

    @Test
    public void theCatalogListIsReadOnly() {
        try {
            RouteCatalog.all().clear();
            fail("all() must be unmodifiable");
        } catch (UnsupportedOperationException expected) {
            // good
        }
    }

    @Test
    public void everyRouteHasItsMetadataAndAStartTileThatMatchesItsStartPose() {
        for (AutoRoute r : RouteCatalog.all()) {
            assertFalse(r.id(), r.title().isEmpty());
            assertFalse(r.id(), r.description().isEmpty());
            Pose2 s = r.startPose();
            // the tiles have a 23.5 in pitch and their own seams (TileGrid), not 24 in
            assertEquals("start tile of " + r.id(), TileGrid.nameAt(s.x, s.y), r.startTile());
            assertEquals(Alliance.RED, r.alliance());
            assertEquals(StepKind.START, r.step(0).kind());
        }
    }

    @Test
    public void everyRouteBuildsAnalysesAndStaysWithinTheAutoTimeForBothAlliances() {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute x = r.forAlliance(a);
                assertEquals(a, x.alliance());
                RouteAnalysis an = x.analyze();
                assertEquals(r.size(), an.steps().size());
                assertTrue(r.id() + " " + a + " time " + an.totalSeconds(),
                        an.totalSeconds() > 0 && an.totalSeconds() <= GameRules.AUTO_DURATION_SEC);
                assertNotNull(RouteValidator.check(x));
            }
        }
    }

    @Test
    public void blueIsTheHalfTurnOfRedForEveryStepOfEveryRoute() {
        for (AutoRoute red : RouteCatalog.all()) {
            AutoRoute blue = red.forAlliance(Alliance.BLUE);
            List<Pose2> re = red.endPoses();
            List<Pose2> be = blue.endPoses();
            assertEquals(re.size(), be.size());
            for (int i = 0; i < re.size(); i++) {
                Pose2 expected = Alliance.BLUE.fromRed(re.get(i), SIZE);
                String where = red.id() + " step " + (i + 1);
                assertEquals(where, expected.x, be.get(i).x, 1e-6);
                assertEquals(where, expected.y, be.get(i).y, 1e-6);
                assertEquals(where, 0.0, Angles.distance(expected.heading, be.get(i).heading), 1e-6);
            }
            assertEquals(red.estimatedSeconds(), blue.estimatedSeconds(), 1e-9);
            assertEquals(red.claimablePoints(), blue.claimablePoints());
        }
    }

    @Test
    public void redAndBlueGiveTheSameValidatorFindings() {
        for (AutoRoute red : RouteCatalog.all()) {
            List<Issue> a = issues(red.id(), Alliance.RED);
            List<Issue> b = issues(red.id(), Alliance.BLUE);
            assertEquals(red.id(), a.size(), b.size());
            for (int i = 0; i < a.size(); i++) {
                assertEquals(red.id(), a.get(i).rule, b.get(i).rule);
                assertEquals(red.id(), a.get(i).severity, b.get(i).severity);
                assertEquals(red.id(), a.get(i).stepIndex, b.get(i).stepIndex);
            }
        }
    }

    /** Situation: the leave-and-park route. Expected: front on the red wall centered on A4, one drive along the wall into the low park, never shoots. */
    @Test
    public void redLeaveParkSlidesAlongTheRedWallIntoTheLowPark() {
        AutoRoute r = RouteCatalog.byId("red_leave_park");
        assertEquals(BioBuzzConstants.Robot.FRONT_EXTENT_IN, r.startPose().x, 1e-9);
        assertEquals(TileGrid.centerY(3), r.startPose().y, 1e-9);
        assertEquals(180.0, r.startPose().headingDegrees(), 1e-9);
        assertEquals("START, DRIVE, PARK", 3, r.size());
        Step.Drive d = (Step.Drive) r.step(1);
        assertEquals(ParkPoses.LOW_FACING_WALL.x, d.target().x, 1e-9);
        assertEquals(ParkPoses.LOW_FACING_WALL.y, d.target().y, 1e-9);
        assertEquals("no turn: it faces the red wall all the way", 180.0, d.target().headingDegrees(), 1e-9);
        for (Step s : r.steps()) {
            assertFalse("it never shoots", s.kind() == StepKind.SHOOT);
        }
    }

    /** The park note quotes how far the final footprint reaches into the LOADING ZONE; the number must be right. */
    @Test
    public void theParkNoteQuotesTheOverlapTheGeometryGives() {
        AutoRoute r = RouteCatalog.byId(RouteCatalog.RED_LEAVE_PARK);
        RouteAnalysis a = r.analyze();
        Rect c = Footprint.of(a.endPose()).clippedBounds(a.field().ownLoadingZone());
        String shallow = String.format(Locale.ROOT, "%.1f", Math.min(c.maxX - c.minX, c.maxY - c.minY));
        String note = r.step(r.size() - 1).note();
        assertTrue(note, note.contains(shallow + " in"));
    }

    /** red_c1 left the catalog on 2026-12-04; it is kept in {@link RemovedRoutes} as a refused example for the validator. */
    @Test
    public void redC1DrivesStraightThroughTheHiveFootprintAndTheValidatorSaysSo() {
        List<Issue> l = RouteValidator.check(RemovedRoutes.redC1());
        assertEquals(1, count(l, Rule.HIVE_KEEPOUT, Severity.ERROR));
        for (Issue i : l) {
            if (i.rule == Rule.HIVE_KEEPOUT) {
                assertEquals("path1", 3, i.stepIndex);
            }
        }
        // the old shot pose is inside the band now (the ball exit is 9.2 + 5.381 in from the wall): no SHOOT_POSE finding
        assertEquals(0, count(l, Rule.PARK_ZONE, Severity.WARN));
        assertEquals(0, count(l, Rule.SHOOT_POSE, Severity.WARN));
        // the old start y = 9.2 is more than the 8.639 in to the front edge (wedge tips): the front is 0.56 in off the audience wall,
        // so neither the start nor the first leg goes through it (with the old 9.744 in flat-wheel front both did)
        assertEquals(0, count(l, Rule.START_G304, Severity.ERROR));
        assertEquals(0, count(l, Rule.FIELD_BOUNDS, Severity.ERROR));
        // the old OpMode feeds for a fixed 5 s: the 4th POLLEN goes into a cell already tipping down (WARN: QA12 allows it, G417 does not)
        assertEquals(1, count(l, Rule.SHOOT_TARGET, Severity.WARN));
        // the side of the HIVE it drives past is on the center line: both HIVE legs reach over it (whole robot, G402)
        assertEquals(2, count(l, Rule.SIDE_G402, Severity.ERROR));
        // 3 ERRORs (the HIVE, 2 over the line) and 1 WARN (the timed volley); nothing else
        assertEquals(4, l.size());
        assertFalse(RouteValidator.isRunnable(l));
    }

    @Test
    public void everyStartOfTheCatalogsOwnRoutesHasItsFrontEdgeOnTheWall() {
        // the front edge just touches the wall: red_leave_park faces the red wall, garden_cycle the audience wall
        assertEquals(0.0, Footprint.of(RouteCatalog.byId("red_leave_park").startPose()).bounds().minX, 1e-9);
        Pose2 start = RemovedRoutes.byId("self_garden3_no_park").startPose();
        assertEquals(BioBuzzConstants.Robot.FRONT_EXTENT_IN, start.y, 1e-9);
        assertEquals(0.0, Footprint.of(start).bounds().minY, 1e-9);
    }

    /**
     * Situation: every catalog start, both alliances (plan decision 16).
     * Expected: the heading is within 0.5 deg of a multiple of 90 (straight, so the drive team can square it on the tiles) and one robot
     * side lies flat on a wall (gap under 0.05 in); the robot's middle is not on a tile seam (that would make its tile name a tie).
     */
    @Test
    public void everyStartIsStraightWithOneSideFlatOnAWall() {
        double size = FieldGeometry.SIZE_IN;
        for (AutoRoute red : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                Pose2 s = r.startPose();
                String what = r.id() + " " + a + " " + s;
                double deg = s.headingDegrees();
                double off = Math.abs(deg - 90.0 * Math.rint(deg / 90.0));
                assertTrue(what + ": " + off + " deg off straight", off <= 0.5);
                Rect b = Footprint.of(s).bounds();
                double gap = Math.min(Math.min(b.minX, b.minY), Math.min(size - b.maxX, size - b.maxY));
                assertTrue(what + ": no side on a wall, nearest gap " + gap, gap >= -1e-6 && gap < 0.05);
                for (int k = 0; k <= TileGrid.count(); k++) {
                    assertTrue(what + ": middle on a seam", Math.abs(s.x - TileGrid.seamIn(k)) > 0.01 && Math.abs(s.y - TileGrid.seamIn(k)) > 0.01);
                }
            }
        }
    }

    /**
     * Situation: every catalog start but M^2 (plan decision 2: tile-aligned starts; M^2 has no room for a mark).
     * Expected: the start is on a tile mark (centered on a tile, an edge on a seam, or in a corner), so the words need no tape measure.
     */
    @Test
    public void everyStartIsOnATileMark() {
        for (AutoRoute r : RouteCatalog.all()) {
            if (r.id().equals(PartnerTeamRoutes.M2)) {
                continue;       // squeezed between the rear FLOWER bracket and the 0.5 in line margin: measured, not on a mark
            }
            assertTrue(r.id() + ": " + StartPlacement.shortText(r), StartPlacement.onTileMarks(r.startPose()));
        }
    }

    /** Free length (in) of the LOADING ZONE that a parked robot leaves at the rear end, for the partner (plan decision 7). */
    private static final double ZONE_LENGTH_FREE_IN = 16.0;

    /**
     * Situation: every route that parks (RED frame).
     * Expected: it parks at the audience end of the LOADING ZONE and leaves at least 16 in of the zone's length free at the rear end.
     * The one exception is WATER BEARS: the user asked it to park by the corner (the rear end), so it leaves 16 in free at the audience end.
     * Every other route of the menu parks (2026-12-16: no HIDE or slide-off routes).
     */
    @Test
    public void everyParkLeavesSixteenInchesOfTheZoneFreeAtTheRearEnd() {
        int parks = 0;
        for (AutoRoute r : RouteCatalog.all()) {
            if (r.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
                Rect b = Footprint.of(r.endPoses().get(r.size() - 1)).bounds();
                double free = b.minY - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
                assertTrue(r.id() + ": " + String.format(Locale.ROOT, "%.1f", free) + " in free at the audience end", free >= ZONE_LENGTH_FREE_IN);
                continue;
            }
            for (Step step : r.steps()) {
                if (step instanceof Step.Park) {
                    Rect b = Footprint.of(((Step.Park) step).pose()).bounds();
                    double free = FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - b.maxY;
                    assertTrue(r.id() + ": " + String.format(Locale.ROOT, "%.1f", free) + " in free", free >= ZONE_LENGTH_FREE_IN);
                    parks++;
                }
            }
        }
        assertEquals("routes park: " + parks, RouteCatalog.all().size() - 1, parks);
    }

    /** red_b1 left the catalog on 2026-12-04; it is kept in {@link RemovedRoutes} as a refused example for the validator. */
    @Test
    public void redB1TurnsThroughTheWallAndShootsFromTooFar() {
        List<Issue> l = RouteValidator.check(RemovedRoutes.redB1());
        // the -115 deg hold swings a corner 2.8 in through the audience wall (9.2 in out, it needs 12.0); so does turning back for path1
        assertEquals(2, count(l, Rule.FIELD_BOUNDS, Severity.ERROR));
        assertEquals(1, count(l, Rule.SHOOT_POSE, Severity.WARN));
        // the zone starts at y 94.58 (CAD tape), so the park is 4.3 in deep, more than the 3 in the field tolerance asks for (no WARN)
        assertEquals(0, count(l, Rule.PARK_ZONE, Severity.WARN));
        // the robot's right edge (35.8 + 8.996 = 44.80 in) is 1.86 in inside the keep-out (frame x = 45.94 minus the 3 in margin):
        // path1 (step 4) enters it, and path2 (step 5) turns at (35.8, 90) with a corner even closer.
        assertEquals(2, count(l, Rule.HIVE_KEEPOUT, Severity.ERROR));
        List<Integer> keepOutSteps = new ArrayList<Integer>();
        for (Issue i : l) {
            if (i.rule == Rule.HIVE_KEEPOUT) {
                keepOutSteps.add(i.stepIndex);
            }
        }
        assertEquals(Arrays.asList(3, 4), keepOutSteps);
        assertFalse(RouteValidator.isRunnable(l));
    }

    @Test
    public void redLeaveParkIsLegalAndClaimsLeaveAndPark() {
        for (Alliance a : Alliance.values()) {
            List<Issue> l = issues("red_leave_park", a);
            assertEquals("findings: " + l, 0, l.size());
            assertTrue(RouteValidator.isRunnable(l));
        }
        assertEquals(GameRules.LEAVE_POINTS + GameRules.PARK_POINTS,
                RouteCatalog.byId("red_leave_park").claimablePoints());
    }

    /**
     * Situation: the GARDEN cycle route, both alliances.
     * Expected: no ERROR; one WARN: the spare 4th POLLEN is probably launched into the swinging cell (feeder stops about 0.85 s late).
     */
    @Test
    public void theGardenCycleHasNoErrorAndOnlyTheSpareWarningForBothAlliances() {
        for (String id : new String[] {"self_garden3_no_park"}) {
            for (Alliance a : Alliance.values()) {
                List<Issue> l = issues(id, a);
                assertEquals(id + " " + a + ": " + l, 1, l.size());
                assertEquals(l.toString(), Rule.SHOOT_TARGET, l.get(0).rule);
                assertEquals(l.toString(), Severity.WARN, l.get(0).severity);
                assertEquals("on the volley", 1, l.get(0).stepIndex);
                assertTrue(l.get(0).message, l.get(0).message.contains("the camera cannot stop the feeder at once"));
                assertTrue(l.get(0).message, l.get(0).message.contains("Auto.TIP_STOP_LATENCY_SEC"));
                // the same route for a robot whose feeder stops in time is clean
                assertTrue(id + " " + a, FastFeederRobot.check(RemovedRoutes.byId(id).forAlliance(a)).isEmpty());
            }
        }
    }

    /** wall_shoot_park left the catalog on 2026-12-04; {@link RemovedRoutes} keeps it for this check of a solver-picked volley pose. */
    @Test
    public void wallShootParkTipsTheHiveWithThePreloadsThenParksInTheCornerOfTheZone() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        assertEquals("C1", r.startTile());
        RouteAnalysis a = r.analyze();
        assertEquals("the volley tips on the 3rd POLLEN and the 4th is launched before the feeder can stop", 4, a.pollenShot());
        assertEquals("3 staged NECTAR + the 3rd of the 4 pre-loads: one volley is the first tip", 1, a.tips());
        assertEquals("the 4th pre-load is the planned spare", 1, a.minimumTipSpare());
        assertEquals("a feeder that stops in time would keep it", 3, FastFeederRobot.analyze(r).pollenShot());
        assertTrue(a.park());
        assertTrue(a.leave());
        assertEquals(GameRules.LEAVE_POINTS + GameRules.PARK_POINTS + GameRules.TIP_POINTS,
                r.claimablePoints());
        assertTrue(a.parkOverlapIn() > 7.0);
        // it slides along the wall first, STAYING LOW so the rear edge is out of the cell's spill zone (G409), then up the left corridor
        Step.Drive slide = (Step.Drive) r.step(2);
        assertEquals("a straight slide at the shooting pose's height", 0, slide.via().size());
        assertEquals(14.8, slide.target().y, 1e-9);
        double rearEdgeOutIn = FieldGeometry.CENTER_IN - (slide.target().y + BioBuzzConstants.Robot.REAR_EXTENT_IN);
        assertTrue("the rear edge stays beyond the spill reach while the robot is beside the cell: " + rearEdgeOutIn,
                rearEdgeOutIn > GameRules.TIP_SPILL_REACH_IN);
        for (RouteAnalysis.StepInfo s : a.steps()) {
            double keepOutMinX = a.field().hiveKeepOut().minX;
            assertTrue("never right of the HIVE keep-out (x = " + keepOutMinX + ") in the corridor part",
                    s.step.kind() != StepKind.DRIVE || s.to.x < keepOutMinX);
        }
    }

    /**
     * Situation: the red-wall FLOWER routes (route 1 and the side-FLOWER partner route). Expected: the collect stands centered on the FLOWER, front square to the wall,
     * Shovel.COLLECT_STANDOFF_IN (6 in) from the plate, drives in until the front is at the plate, and backs out to the spot.
     */
    @Test
    public void theRedWallFlowerCollectIsCenteredAndSquareToTheWall() {
        for (String id : new String[] {FlowerRoutes.FLOWER_COLLECT_PARK, PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK}) {
            FlowerCollectPlan c = null;
            for (RouteAnalysis.StepInfo s : RouteCatalog.byId(id).analyze().steps()) {
                if (s.collect != null && c == null) {
                    c = s.collect;      // the first collect: route 1's second one is the rear FLOWER
                }
            }
            assertNotNull(id, c);
            assertEquals(id, 0, c.flower);
            assertEquals(id + ": centered on the FLOWER", FieldGeometry.FLOWER_CENTERS_IN[0][1], c.spot.y, 1e-9);
            assertEquals(id + ": front toward the red wall", Math.PI, Math.abs(c.spot.heading), 1e-9);
            double plate = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN;
            double front = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
            assertEquals(id, plate + BioBuzzConstants.Shovel.COLLECT_STANDOFF_IN + front, c.spot.x, 1e-9);
            assertEquals(id + ": the front reaches the plate", plate + front, c.collected.x, 1e-9);
            assertEquals(id + ": backs out to the spot", c.spot.x, c.clear.x, 1e-9);
        }
    }

    @Test
    public void gardenCycleTipsWithThePreloadsThenCarriesTheGardenPollenAndStepsOffTheWall() {
        AutoRoute r = RemovedRoutes.byId("self_garden3_no_park");
        assertEquals("the anchor start: the volley needs no drive", "C1", r.startTile());
        assertEquals(0.0, r.startPose().distanceTo(SelfTipRoutes.ANCHOR_START), 1e-9);
        RouteAnalysis a = r.analyze();
        // one volley only (a second volley of 4 would not tip the empty cell, it needs 8); the spare is probably spent,
        // so the robot carries the 3 GARDEN POLLEN (4 if kept)
        assertEquals(4, a.pollenShot());
        assertEquals(3, a.pollenGained());
        assertEquals(1, a.tips());
        assertEquals(Side.REAR, a.step(1).upSideAfter);
        assertEquals(GameRules.LEAVE_POINTS + GameRules.TIP_POINTS, r.claimablePoints());
        assertEquals("the GARDEN POLLEN are carried into TELEOP (the spare was probably spent)", GameRules.GARDEN_POLLEN - 1,
                a.pollenEnd());
        assertEquals("with a feeder that stops in time the robot carries the most it may hold (G407)", GameRules.POLLEN_CAPACITY,
                FastFeederRobot.analyze(r).pollenEnd());
        assertEquals("own GARDEN", a.step(3).sourceName);
        assertTrue(a.leave());
        assertTrue(a.totalSeconds() < GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC);
    }

    @Test
    public void gardenCycleTouchesTheWallsButNeverClipsThemAndTheSameSweepADeeperIsStillAnError() {
        AutoRoute r = RemovedRoutes.byId("self_garden3_no_park");
        Step.Intake garden = (Step.Intake) r.step(3);
        Rect b = Footprint.of(garden.robotPose()).bounds();
        double tol = AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN;
        assertTrue("the left edge is on or inside the red wall: " + b, b.minX >= -tol);
        assertTrue("the front edge is on or inside the audience wall: " + b, b.minY >= -tol);
        assertTrue("but it really is at the wall, on the row of GARDEN POLLEN: " + b, b.minX < 1.5 && b.minY < 1.5);
        // wallContact() is only a note: at y 8.4 the front edge (8.639 in) goes 0.24 in into the wall, an ERROR on the drive...
        AutoRoute deeper = AutoRoute.builder("deeper").start(35.0, 9.2, -90).shootUp(4)
                .driveConstant(9.0, 18.0, -90).driveConstant(9.0, 8.4, -90).wallContact()
                .intakeGarden(5.9, 1.4, 9.0, 8.4, -90, 4).build();
        assertTrue(wallErrorAt(RouteValidator.check(deeper), 3));
        // ...and on an INTAKE that makes the move itself (here the drive stops short and the INTAKE steps into the wall)
        AutoRoute intakeDeeper = AutoRoute.builder("intake_deeper").start(35.0, 9.2, -90).shootUp(4)
                .driveConstant(9.0, 18.0, -90).intakeGarden(5.9, 1.4, 9.0, 8.4, -90, 4).build();
        assertTrue(wallErrorAt(RouteValidator.check(intakeDeeper), 3));
        // the real one is clean: the line-up drive and the INTAKE (its straight drive in and back-out)
        assertFalse(wallErrorAt(RouteValidator.check(r), 2) || wallErrorAt(RouteValidator.check(r), 3));
    }

    /** The catalog must hold a route of EACH family: a loop over an empty family would pass without checking anything. */
    @Test
    public void bothFirstTipFamiliesHaveARouteInTheCatalog() {
        int self = 0;
        int partner = 0;
        for (AutoRoute r : RouteCatalog.all()) {
            if (r.firstTip() == FirstTip.PARTNER) {
                partner++;
            } else {
                self++;
            }
        }
        assertTrue("the SELF family has routes: " + self, self >= 1);
        assertTrue("the PARTNER family must not be empty: " + partner, partner >= 1);
        assertFalse("PartnerTipRoutes holds the partner routes", PartnerTipRoutes.routes().isEmpty());
    }

    /**
     * Situation: the side-FLOWER partner route, both alliances.
     * Expected: one WARN, G407 (no tip seen: the FLOWER collect is skipped); waits for the tip BEFORE it shoots; 28 points (LEAVE + PARK
     * + our tip with the FLOWER's 4); the first 4 POLLEN do not tip the empty cell (needs 8); at least 3 s of partner slack; a partner
     * 3 s slower still gets the 4-shot volley (LATE branch); the full plan ends inside the 28 s budget with that 3 s to spare.
     */
    @Test
    public void thePartnerRouteWaitsForTheCameraThenShootsParksAndHasRoomToSpare() {
        AutoRoute r = RouteCatalog.byId(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK);
        assertEquals(FirstTip.PARTNER, r.firstTip());
        assertEquals("a short step toward the cell, made while the partner shoots", StepKind.DRIVE, r.step(1).kind());
        assertEquals(StepKind.WAIT_FOR_TIP, r.step(2).kind());
        assertEquals(StepKind.SHOOT, r.step(3).kind());
        for (Alliance a : Alliance.values()) {
            AutoRoute x = r.forAlliance(a);
            List<Issue> l = RouteValidator.check(x);
            assertEquals(a + ": " + l, 1, l.size());
            assertEquals(a + ": " + l, 1, count(l, Rule.CAPACITY_G407, Severity.WARN));
            RouteAnalysis an = x.analyze();
            assertTrue(an.partnerTipAssumed());
            assertTrue(an.leave());
            assertTrue(an.park());
            assertEquals("LEAVE 3 + PARK 5 + our tip 20; the partner's tip is not ours",
                    GameRules.LEAVE_POINTS + GameRules.PARK_POINTS + GameRules.TIP_POINTS, x.claimablePoints());
            assertFalse("4 POLLEN into the empty cell do not tip it", an.step(3).tipped);
            assertEquals("the FLOWER's 4 tip it", 1, an.tips());
            assertEquals(8, an.pollenShot());
            assertTrue("slack " + an.partnerTipSlackSec(), an.partnerTipSlackSec() >= AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
            double giveUp = ((Step.WaitForTip) an.step(2).step).giveUpSec();
            assertTrue("give-up " + giveUp, giveUp - an.tipSettleSec() - an.partnerTipSec() >= AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
            assertTrue(an.totalSeconds() + "", an.totalSeconds() <= RouteAnalysis.timeBudgetSec() - AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
        }
    }

    /**
     * Situation: partner tip (assumed at 12 s), we wait, shoot 4, collect the rear FLOWER, shoot its 4 in a second volley.
     * Expected (2026-12-16, 0.75 s a shot): the plan ends past the 28 s budget, inside the 2 s margin before 30 s (G401 WARN, no ERROR;
     * it was an ERROR with the slower feeder, 1.0 s a shot); the waits and the work alone leave less than the 3 s partner slack; the
     * checker flags the missing slack (TIP_ASSUMPTION: the 12 s partner is too late); it fits the budget only for a partner that tips
     * earlier, like our own anchor tip (complete at 9.75 s), and keeps the 3 s slack only for one 3 s earlier than its latest tip.
     */
    @Test
    public void theSecondTipOfThePartnerFamilyDoesNotFitWithTheShippedNumbers() {
        double[] rearFlower = FieldGeometry.FLOWER_CENTERS_IN[1];
        AutoRoute r = AutoRoute.builder("second_tip").partnerTipsFirst().start(61.5, SIZE - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90)
                .waitForTip(20).shootUp(61.5, 130.0, 90, 4).intakeFlower(rearFlower[0], rearFlower[1], 4)
                .shootUp(61.5, 130.0, 90, 4).build();
        RouteAnalysis a = r.analyze();
        // field timing (2026-12-16): it now ends just inside 30 s, but with less than the 3 s partner slack
        assertTrue("ends at " + a.totalSeconds(), a.totalSeconds() > RouteAnalysis.timeBudgetSec() - AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
        List<Issue> issues = RouteValidator.check(r);
        assertTrue("the checker flags the missing partner slack", count(issues, Rule.TIP_ASSUMPTION, Severity.WARN) >= 1);
        assertTrue("less than the 3 s slack: " + a.partnerTipSlackSec(), a.partnerTipSlackSec() < AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
        double withoutDriving = BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC + AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC
                + 2.0 * (BioBuzzConstants.Auto.AIM_SPINUP_SEC + 4.0 * BioBuzzConstants.Auto.TIME_PER_SHOT_SEC) + a.step(3).pickupSec;
        assertTrue("the waits and the work alone: " + withoutDriving,
                withoutDriving > RouteAnalysis.timeBudgetSec() - AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
        // a partner up to 3 s later than assumed does not fit
        assertTrue("latest partner tip " + a.latestPartnerTipSec(),
                a.latestPartnerTipSec() < BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC + AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
        double early = a.latestPartnerTipSec();
        assertTrue("some early partner tip still fits: " + early, early > 0.0);
        assertTrue(RouteAnalysis.ofWithPartnerTipAt(r, early).totalSeconds() <= RouteAnalysis.timeBudgetSec() + 1e-6);
        double withSlack = early - AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC;
        assertTrue(RouteAnalysis.ofWithPartnerTipAt(r, withSlack).totalSeconds()
                <= RouteAnalysis.timeBudgetSec() - AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC + 1e-6);
    }

    private static boolean wallErrorAt(List<Issue> issues, int stepIndex) {
        for (Issue i : issues) {
            if (i.rule == Rule.FIELD_BOUNDS && i.severity == Severity.ERROR && i.stepIndex == stepIndex) {
                return true;
            }
        }
        return false;
    }

}
