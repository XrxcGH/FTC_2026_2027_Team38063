package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.junit.Test;

/**
 * Every PARK route has a HIDE twin right after it in the menu, and the menu runs TIP 1, then TIP 2, then NO SHOT, then PARTNER TEAMS.
 * The PARTNER TEAMS routes have no HIDE twin: the user gave their exact endings.
 */
public class HideTwinsTest {

    private static boolean parks(AutoRoute r) {
        for (Step s : r.steps()) {
            if (s.kind() == StepKind.PARK) {
                return true;
            }
        }
        return false;
    }

    private static boolean shoots(AutoRoute r) {
        for (Step s : r.steps()) {
            if (s.kind() == StepKind.SHOOT) {
                return true;
            }
        }
        return false;
    }

    private static Pose2 endPose(AutoRoute r) {
        List<Pose2> ends = r.endPoses();
        return ends.get(ends.size() - 1);
    }

    /** True for a route made for one partner team (menu group PARTNER TEAMS, no HIDE twin). */
    private static boolean partnerTeam(AutoRoute r) {
        for (AutoRoute t : PartnerTeamRoutes.routes()) {
            if (t.id().equals(r.id())) {
                return true;
            }
        }
        return false;
    }

    /** The menu group a route belongs to: 1 = TIP 1, 2 = TIP 2, 3 = NO SHOT, 4 = PARTNER TEAMS. */
    private static int group(AutoRoute r) {
        if (partnerTeam(r)) {
            return 4;
        }
        if (!shoots(r)) {
            return 3;
        }
        return r.firstTip() == FirstTip.PARTNER ? 2 : 1;
    }

    /**
     * Situation: every route that ends with PARK. Expected: the next route in the menu is its HIDE twin (id with _park -> _hide),
     * from the same start, with the same steps up to the volley or pick-up, and with no PARK step.
     */
    @Test
    public void everyParkRouteIsFollowedByItsHideTwin() {
        List<AutoRoute> all = RouteCatalog.all();
        int pairs = 0;
        for (int i = 0; i < all.size(); i++) {
            AutoRoute park = all.get(i);
            if (!parks(park) || partnerTeam(park)) {
                continue;
            }
            assertTrue(park.id() + " parks, so its id ends with _park", park.id().endsWith("_park"));
            assertTrue(park.id() + " is the last route: it has no HIDE twin", i + 1 < all.size());
            AutoRoute hide = all.get(i + 1);
            assertEquals("the HIDE twin of " + park.id() + " sits right after it", park.id().replaceAll("_park$", "_hide"), hide.id());
            assertFalse(hide.id() + " must not park", parks(hide));
            assertEquals(hide.id() + " starts where its PARK twin starts", park.startPose().x, hide.startPose().x, 1e-9);
            assertEquals(hide.id() + " starts where its PARK twin starts", park.startPose().y, hide.startPose().y, 1e-9);
            assertEquals(hide.id(), park.startPose().headingDegrees(), hide.startPose().headingDegrees(), 1e-9);
            assertEquals(hide.id() + " has the same first tip assumption", park.firstTip(), hide.firstTip());
            // the scoring part is the same: every SHOOT, WAIT_FOR_TIP and INTAKE of the PARK route, in the same order
            assertEquals(hide.id(), scoringKinds(park), scoringKinds(hide));
            pairs++;
        }
        assertEquals("13 PARK routes, each with its HIDE twin (the TEAM ROUTES have none)", 13, pairs);
    }

    private static String scoringKinds(AutoRoute r) {
        StringBuilder b = new StringBuilder();
        for (Step s : r.steps()) {
            if (s.kind() == StepKind.SHOOT || s.kind() == StepKind.WAIT_FOR_TIP || s.kind() == StepKind.INTAKE) {
                b.append(s.kind()).append(' ');
            }
        }
        return b.toString();
    }

    /**
     * Situation: every HIDE twin, RED and BLUE. Expected: it ends in a corner tile of our half (A1 or A6 for RED), keeps the LEAVE,
     * earns no PARK, stays off the LOADING ZONE, validates with no ERROR and fits the AUTO budget.
     */
    @Test
    public void everyHideTwinEndsInAFreeCornerOutOfTheZone() {
        for (AutoRoute r : RouteCatalog.all()) {
            if (!r.id().endsWith("_hide")) {
                continue;
            }
            Pose2 end = endPose(r);
            String tile = TileGrid.nameAt(end.x, end.y);
            assertTrue(r.id() + " ends in " + tile + ", not a corner of our half", tile.equals("A1") || tile.equals("A6"));
            Rect b = Footprint.of(end).bounds();
            boolean inZone = b.minX < FieldGeometry.RED_LOADING_ZONE_X_MAX_IN && b.maxY > FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN
                    && b.minY < FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN;
            assertFalse(r.id() + " ends overlapping the LOADING ZONE", inZone);
            for (Alliance a : Alliance.values()) {
                AutoRoute own = r.forAlliance(a);
                RouteAnalysis an = own.analyze();
                assertTrue(r.id() + " " + a + " keeps the LEAVE", an.leave());
                assertFalse(r.id() + " " + a + " earns no PARK", an.park());
                double budget = GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC;
                assertTrue(r.id() + " " + a + " fits " + budget + " s: " + an.totalSeconds(), an.totalSeconds() <= budget);
                for (Issue i : RouteValidator.check(own)) {
                    assertFalse(r.id() + " " + a + ": " + i.message, i.isError());
                }
            }
        }
    }

    /** Situation: a HIDE twin that still has GARDEN POLLEN at the GARDEN corner. Expected: it hides in the rear corner, never on the POLLEN. */
    @Test
    public void onlyRoutesThatTookTheGardenHideInTheGardenCorner() {
        for (AutoRoute r : RouteCatalog.all()) {
            if (!r.id().endsWith("_hide")) {
                continue;
            }
            Pose2 end = endPose(r);
            if (TileGrid.nameAt(end.x, end.y).equals("A1")) {
                boolean tookGarden = false;
                for (Step s : r.steps()) {
                    tookGarden |= s instanceof Step.Intake && ((Step.Intake) s).source() == IntakeSource.GARDEN;
                }
                assertTrue(r.id() + " hides in the GARDEN corner without taking the GARDEN POLLEN", tookGarden);
            }
        }
    }

    /**
     * Situation: the whole menu. Expected: every TIP 1 route, then every TIP 2 route, then every NO SHOT route, then the PARTNER TEAMS
     * routes (named for their team, the partner tips first); default stays shoot-only.
     */
    @Test
    public void theMenuRunsTip1ThenTip2ThenNoShotThenPartnerTeams() {
        int last = 1;
        for (AutoRoute r : RouteCatalog.all()) {
            int g = group(r);
            assertTrue(r.id() + " (group " + g + ") comes after a route of group " + last, g >= last);
            last = g;
            if (g == 4) {
                // M&Ms is the one team route where we tip first
                assertEquals(r.id() + ": who tips first", r.id().equals(PartnerTeamRoutes.M_AND_MS) ? FirstTip.SELF : FirstTip.PARTNER, r.firstTip());
                String team = RouteMenuNames.of(r).substring(0, RouteMenuNames.of(r).indexOf(':') + 1);
                assertTrue(r.id() + ": the menu name starts with the team's name", team.length() > 1 && !team.startsWith("TIP") && !team.startsWith("NO SHOT"));
                assertTrue(r.id() + ": title '" + r.title() + "' starts with " + team, r.title().startsWith(team));
                continue;
            }
            String prefix = g == 1 ? "TIP 1:" : g == 2 ? "TIP 2:" : "NO SHOT:";
            String name = RouteMenuNames.of(r);
            // the set line says who tips, so the menu name does not: SELF TIP is just the plan, the others start with where the robot starts
            assertFalse(r.id() + ": menu name '" + name + "' does not repeat the set", name.startsWith("TIP") || name.startsWith("NO SHOT"));
            assertEquals(r.id() + ": menu name '" + name + "': a start-place word only outside SELF TIP", g != 1, name.contains(":"));
            assertTrue(r.id() + ": title '" + r.title() + "' starts with " + prefix, r.title().startsWith(prefix));
        }
        assertNotNull(RouteCatalog.byId(SelfTipRoutes.SHOOT_ONLY));
        assertEquals(1, RouteCatalog.menuNumber(SelfTipRoutes.SHOOT_ONLY));
    }

    /** Situation: the menu name of a HIDE twin. Expected: the PARK twin's name with "PARK" changed to "HIDE". */
    @Test
    public void aHideTwinIsNamedLikeItsParkTwin() {
        List<AutoRoute> all = RouteCatalog.all();
        for (int i = 0; i + 1 < all.size(); i++) {
            if (!parks(all.get(i)) || partnerTeam(all.get(i))) {
                continue;
            }
            // the volley counts may differ: a hide twin may keep 1 POLLEN when its longer drive leaves no time to fire it (routes 10/11)
            String park = RouteMenuNames.of(all.get(i)).replaceAll("SHOOT \\d+", "SHOOT #");
            String hide = RouteMenuNames.of(all.get(i + 1)).replaceAll("SHOOT \\d+", "SHOOT #");
            assertTrue(park, park.endsWith(" PARK"));
            String stem = park.substring(0, park.length() - "PARK".length());
            assertEquals(hide + " vs " + park, stem + "HIDE", hide);
        }
    }
}
