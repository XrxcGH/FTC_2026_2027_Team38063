package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/** Tests {@link SelfTipRoutes} (we shoot the first tip) and that the seconds and points in the route texts match the code. */
public class SelfTipRoutesTest {
    /** The menu groups of this family: we shoot the first tip, or the shooter is not used. */
    private static final String[] GROUP_WORDS = {"TIP 1", "NO SHOT"};
    private static final double TIME_LIMIT_SEC = GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC;

    private static List<AutoRoute> routes() {
        return SelfTipRoutes.routes();
    }

    /** The routes that fire at least one volley: every route of the family except {@link SelfTipRoutes#LEAVE_PARK} and its HIDE twin. */
    private static List<AutoRoute> shootingRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute r : routes()) {
            if (!isNoShot(r)) {
                out.add(r);
            }
        }
        return out;
    }

    private static boolean isNoShot(AutoRoute r) {
        return r.id().equals(SelfTipRoutes.LEAVE_PARK) || r.id().equals(SelfTipRoutes.LEAVE_HIDE);
    }

    private static boolean isRearBank(AutoRoute r) {
        return r.id().equals(SelfTipRoutes.REAR_BANK) || r.id().equals(SelfTipRoutes.REAR_BANK_HIDE);
    }

    private static AutoRoute route(String id) {
        for (AutoRoute r : routes()) {
            if (r.id().equals(id)) {
                return r;
            }
        }
        throw new AssertionError("no route " + id);
    }

    private static List<Issue> warnings(AutoRoute r, Rule rule) {
        List<Issue> out = new ArrayList<Issue>();
        for (Issue i : RouteValidator.check(r)) {
            if (i.severity == Severity.WARN && i.rule == rule) {
                out.add(i);
            }
        }
        return out;
    }

    /** Situation: the SELF route catalog. Expected: at least 8 routes with unique lowercase ids that do not clash with other routes. */
    @Test
    public void thereAreAtLeastEightRoutesWithUniqueLowercaseIds() {
        List<AutoRoute> all = routes();
        assertTrue("routes: " + all.size(), all.size() >= 8);
        Set<String> seen = new HashSet<String>();
        Pattern lowercase = Pattern.compile("[a-z][a-z0-9_]*");
        for (AutoRoute r : all) {
            assertTrue("id '" + r.id() + "' is lowercase with underscores", lowercase.matcher(r.id()).matches());
            assertTrue("duplicate id " + r.id(), seen.add(r.id()));
        }
        Set<String> inCatalog = new HashSet<String>();
        for (AutoRoute r : RouteCatalog.all()) {
            assertTrue("duplicate id in the catalog " + r.id(), inCatalog.add(r.id()));
        }
        assertTrue(inCatalog.containsAll(seen));
    }

    /** Situation: every route, both alliances. Expected: no ERROR; a WARN only for the G417 spare or top-up volley, with a step note. */
    @Test
    public void everyRouteValidatesWithNoErrorAndEveryWarnIsExplainedByItsStepNote() {
        for (AutoRoute red : routes()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                List<Issue> issues = RouteValidator.check(r);
                for (Issue i : issues) {
                    assertFalse(r.id() + " " + a + ": " + i, i.isError());
                    assertEquals(r.id() + " " + a + ": only G417 WARNs are expected: " + i, Rule.SHOOT_TARGET, i.rule);
                    String note = r.step(i.stepIndex).note();
                    assertNotNull(note);
                    assertTrue(r.id() + " " + a + ": the note of step " + (i.stepIndex + 1) + " explains the WARN", note.length() > 80);
                }
            }
        }
    }

    /**
     * Situation: each route's estimated time.
     * Expected: inside the AUTO limit minus the 2 s margin, with 9.5 s or more to spare (was 10 before the 1 s GARDEN waits, 2026-12-09). The rear bank (two volleys, the GARDEN and an end)
     * is the exception: both twins need only BANK_SPARE_SEC (0.2 s): the bank fires all it holds only if that much is left, else 1 less
     * (2026-12-16, GARDEN 4).
     */
    @Test
    public void everyRouteFinishesInsideTheAutoLimitMinusTheSafetyMarginWithSecondsToSpare() {
        for (AutoRoute r : routes()) {
            double sec = r.estimatedSeconds();
            assertTrue(r.id() + " takes " + sec + " s, limit " + TIME_LIMIT_SEC, sec <= TIME_LIMIT_SEC);
            double spare = r.id().equals(SelfTipRoutes.REAR_BANK) || r.id().equals(SelfTipRoutes.REAR_BANK_HIDE) ? SelfTipRoutes.BANK_SPARE_SEC - 1e-9 : 9.5;
            assertTrue(r.id() + " has only " + (TIME_LIMIT_SEC - sec) + " s to spare", TIME_LIMIT_SEC - sec >= spare);
        }
    }

    /** Situation: the route titles. Expected: each starts with its menu group (TIP 1, or NO SHOT for the routes that never shoot) and a colon. */
    @Test
    public void everyTitleStartsWithExactlyOneGroupWordAndAColon() {
        for (AutoRoute r : routes()) {
            assertEquals(r.id(), isNoShot(r), r.title().startsWith("NO SHOT:"));
            int matches = 0;
            for (String tier : GROUP_WORDS) {
                if (r.title().startsWith(tier + ":")) {
                    matches++;
                }
            }
            assertEquals(r.id() + ": '" + r.title() + "'", 1, matches);
        }
    }

    /** Situation: the family file. Expected: every route says SELF and names the tile of its start pose. */
    @Test
    public void everyRouteAssumesWeShootTheFirstTipAndNamesItsStartTile() {
        assertEquals(Collections.<String>emptyList(), RouteCatalog.familyProblems("SelfTipRoutes", routes(), FirstTip.SELF));
        for (AutoRoute r : routes()) {
            assertEquals(r.id(), FirstTip.SELF, r.firstTip());
            assertEquals(r.id(), TileGrid.nameAt(r.startPose().x, r.startPose().y), r.startTile());
            assertEquals(r.id(), Alliance.RED, r.alliance());
        }
    }

    /**
     * Situation: the route texts.
     * Expected: each description names points, spare POLLEN, risks and partner role; each start note says why.
     */
    @Test
    public void everyDescriptionSaysThePointsTheSpareWhatCanGoWrongAndThePartner() {
        for (AutoRoute r : routes()) {
            String d = r.description();
            for (String part : new String[] {"POINTS", "SPARE POLLEN", "WHAT CAN GO WRONG", "THE PARTNER"}) {
                assertTrue(r.id() + " says " + part, d.contains(part));
            }
            String why = isNoShot(r) ? "already checked" : "shooting pose";
            assertTrue(r.id() + " has a start note that says why", r.step(0).note().contains(why));
        }
    }

    /** Situation: each route set down 1 in and 3 degrees off, both alliances. Expected: still legal and valid. */
    @Test
    public void everyStartKeepsThePlacementMarginForBothAlliances() {
        for (AutoRoute red : routes()) {
            for (Alliance a : Alliance.values()) {
                StartRobustness.Report r = StartRobustness.check(red.forAlliance(a));
                assertTrue(red.id() + " " + a + ": " + r.summary(), r.placementSafe());
            }
        }
    }

    /**
     * Situation: the points each route claims.
     * Expected: LEAVE 3 + PARK 5 + one HIVE tip 20 = 28 (parking) or 23 (step-off); no second tip.
     */
    @Test
    public void thePointsAreWhatTheRouteRulesGive() {
        int leave = GameRules.LEAVE_POINTS;
        int park = GameRules.PARK_POINTS;
        int tip = GameRules.TIP_POINTS;
        assertEquals(28, leave + park + tip);
        for (String id : new String[] {SelfTipRoutes.ANCHOR_SHOOT_PARK, SelfTipRoutes.GARDEN_CARRY_PARK, SelfTipRoutes.REAR_BANK}) {
            assertEquals(id, leave + park + tip, route(id).claimablePoints());
        }
        for (String id : new String[] {SelfTipRoutes.SHOOT_SLIDE_OFF, SelfTipRoutes.GARDEN_REFILL_READY, SelfTipRoutes.GARDEN_CARRY_HIDE,
                SelfTipRoutes.ANCHOR_SHOOT_HIDE, SelfTipRoutes.REAR_BANK_HIDE}) {
            assertEquals(id, leave + tip, route(id).claimablePoints());
        }
        assertEquals("no LEAVE (the robot ends on the wall), no PARK: the tip only", tip,
                route(SelfTipRoutes.SHOOT_ONLY).claimablePoints());
        for (AutoRoute r : shootingRoutes()) {
            RouteAnalysis a = r.analyze();
            assertEquals(r.id() + " tips the HIVE once, with its own first volley", 1, a.tips());
            assertEquals(r.id() + " claims no tip of the partner", 0, a.partnerTipPoints());
            assertEquals(r.id(), a.leave(), a.endWallGapIn() >= AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN);
        }
    }

    /**
     * Situation: the broken-shooter route {@code self_leave_park}, both alliances.
     * Expected: no ERROR or WARN, no SHOOT or camera wait, LEAVE 3 + PARK 5 = 8 points and no tip, a Safe title, the start of the
     * basic route.
     */
    @Test
    public void theLeaveParkRouteNeverShootsAndEarnsLeaveAndPark() {
        AutoRoute red = route(SelfTipRoutes.LEAVE_PARK);
        assertTrue(red.title().startsWith("NO SHOT:"));
        assertEquals(0.0, route(SelfTipRoutes.ANCHOR_SHOOT_PARK).startPose().distanceTo(red.startPose()), 1e-9);
        for (Alliance a : Alliance.values()) {
            AutoRoute r = red.forAlliance(a);
            assertEquals(r.id() + " " + a + ": no ERROR and no WARN", new ArrayList<Issue>(), RouteValidator.check(r));
            for (Step s : r.steps()) {
                StepKind k = s.kind();
                assertFalse(a + ": " + k, k == StepKind.SHOOT || k == StepKind.WAIT_FOR_TIP || k == StepKind.INTAKE);
            }
            RouteAnalysis an = r.analyze();
            assertEquals(a + " no tip", 0, an.tips());
            assertTrue(a + " LEAVE", an.leave());
            assertTrue(a + " PARK", an.park());
            assertFalse(a + " needs no camera", an.dependsOnTipConfirmation());
            assertEquals(a + " LEAVE + PARK", GameRules.LEAVE_POINTS + GameRules.PARK_POINTS, r.claimablePoints());
        }
        assertEquals(8, red.claimablePoints());
    }

    /**
     * Situation: each route's first volley.
     * Expected: the first SHOOT fires 4 from the start pose (no drive) and tips the HIVE with 3 POLLEN.
     */
    @Test
    public void theFirstVolleyIsFiredFromTheStartPoseAndTipsTheHiveWithThreePollen() {
        for (AutoRoute r : shootingRoutes()) {
            RouteAnalysis a = r.analyze();
            RouteAnalysis.StepInfo first = a.step(1);
            assertEquals(r.id(), StepKind.SHOOT, first.step.kind());
            assertEquals(r.id(), 4, ((Step.Shoot) first.step).count());
            assertTrue(r.id() + " tips", first.tipped);
            assertEquals(r.id() + " 3 POLLEN tip a cell with 3 NECTAR", 3, first.tipNeeded);
            assertEquals(r.id(), 0.0, r.startPose().distanceTo(first.shootPose), 1e-9);
            assertEquals(r.id() + " fires at once", 0.0, first.startSec, 1e-9);
        }
    }

    /**
     * Situation: every volley.
     * Expected: inside the shooting cone ({@code AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG}); the validator does not check it.
     */
    @Test
    public void everyVolleyIsInsideTheShootingCone() {
        for (AutoRoute r : shootingRoutes()) {
            RouteAnalysis a = r.analyze();
            for (RouteAnalysis.StepInfo info : a.steps()) {
                if (!(info.step instanceof Step.Shoot)) {
                    continue;
                }
                CellSpec cell = a.field().cell(info.targetSide);
                Point2 launch = RouteShotGeometry.launchPoint(info.shootPose);
                double dx = launch.x - cell.originX;
                double dy = launch.y - cell.originY;
                double along = dx * Math.cos(cell.facingHeading) + dy * Math.sin(cell.facingHeading);
                double azimuth = Math.toDegrees(Math.acos(along / Math.hypot(dx, dy)));
                assertTrue(r.id() + " step " + (info.index + 1) + " stands " + azimuth + " degrees off the cell's direction",
                        azimuth <= AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG);
                double standoff = RouteShotGeometry.standoff(info.shootPose, cell);
                assertTrue(r.id() + " step " + (info.index + 1) + " is " + standoff + " in from the aim point",
                        standoff >= AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN && standoff <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
            }
        }
    }

    /**
     * Situation: a top-up route (no top-up route is in the catalog since 2026-12-04, so {@link RemovedRoutes} builds one).
     * Expected: the second volley shoots the AUDIENCE cell planned DOWN, with one G417 WARN (the camera decides); no second tip is claimed.
     * Every catalog route of this family fires one volley, except the rear bank (two).
     */
    @Test
    public void theTopUpVolleyIsGatedByTheCameraAndNeverClaimsAnotherTip() {
        AutoRoute r = RemovedRoutes.gardenTopUpPark();
        int topUpIndex = -1;
        for (int i = 2; i < r.size(); i++) {
            if (r.step(i).kind() == StepKind.SHOOT) {
                topUpIndex = i;
            }
        }
        assertTrue("it has a second volley", topUpIndex > 0);
        RouteAnalysis.StepInfo info = r.analyze().step(topUpIndex);
        assertFalse("the plan sees the audience cell as DOWN", info.targetWasUp);
        int count = 0;
        for (Issue i : warnings(r, Rule.SHOOT_TARGET)) {
            count += i.stepIndex == topUpIndex ? 1 : 0;
        }
        assertEquals(1, count);
        assertEquals(1, r.analyze().tips());
        for (AutoRoute self : shootingRoutes()) {
            int volleys = isRearBank(self) ? 2 : 1;
            assertEquals(self.id(), volleys, Collections.frequency(kinds(self), StepKind.SHOOT));
        }
    }

    /**
     * Situation: the rear bank route.
     * Expected: the volley needs the camera to see the cell UP, fires 4 into an EMPTY cell (no tip); skipping it keeps LEAVE.
     */
    @Test
    public void theRearBankIsFiredOnlyAfterTheCameraSeesTheCellUpAndStillKeepsTheLeaveWithoutIt() {
        AutoRoute r = route(SelfTipRoutes.REAR_BANK);
        RouteAnalysis a = r.analyze();
        assertTrue(a.dependsOnTipConfirmation());
        int bankIndex = -1;
        for (int i = 2; i < r.size(); i++) {
            bankIndex = r.step(i).kind() == StepKind.SHOOT ? i : bankIndex;
        }
        RouteAnalysis.StepInfo bank = a.step(bankIndex);
        assertEquals(StepKind.SHOOT, bank.step.kind());
        assertTrue("it is the cell that came up", bank.targetWasUp && bank.upSideBefore == bank.targetSide);
        assertFalse("3 POLLEN do not tip an empty cell", bank.tipped);
        assertEquals(0, bank.nectarInCellBefore);
        assertEquals(BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, bank.pollenInCellAfter);
        RouteAnalysis without = a.giveUpPlan();
        assertNotNull(without);
        assertEquals("the LEAVE does not depend on the bank", a.leave(), without.leave());
        assertTrue("it parks after the bank", a.park() && r.step(r.size() - 1).kind() == StepKind.PARK);
        assertEquals("the PARK does not depend on the bank", a.points(), without.points());
    }

    /**
     * Situation: the seconds the route texts quote.
     * Expected: the anchor start (a shooting pose, centered on C1) beats tile B1, where the solver must drive to a shooting pose first, by 1.5 s.
     */
    @Test
    public void theSecondsThatTheTextsQuoteAreTheSecondsTheCodeComputes() {
        double anchor = fromStart(SelfTipRoutes.ANCHOR_START).estimatedSeconds();
        assertEquals("the helper is the basic route", route(SelfTipRoutes.ANCHOR_SHOOT_PARK).estimatedSeconds(), anchor, 1e-6);
        double b1 = fromTile(1).estimatedSeconds();
        assertEquals("the basic route says 1.5 s against tile B1", 1.5, b1 - anchor, 0.25);
        assertTrue(route(SelfTipRoutes.ANCHOR_SHOOT_PARK).description().contains("1.5 s against tile B1"));
    }

    /** Basic route from a start that is already a shooting pose (shoots at once). */
    private static AutoRoute fromStart(Pose2 s) {
        return slideUpAndPark(AutoRoute.builder("park").title("park").startTile("B1").start(s.x, s.y, s.headingDegrees())
                .shootUp(s.x, s.y, s.headingDegrees(), 4));
    }

    /** Basic route from a standard tile start (front on the audience wall); the solver picks the shooting pose. */
    private static AutoRoute fromTile(int tileColumn) {
        double x = TileGrid.centerX(tileColumn);
        return slideUpAndPark(AutoRoute.builder("tile").title("tile").startTile("B1")
                .start(x, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90.0).shootUp(4));
    }

    /** The basic route after its volley: slide along the wall, up the left corridor, park low in the LOADING ZONE. */
    private static AutoRoute slideUpAndPark(AutoRoute.Builder b) {
        Pose2 park = SelfTipRoutes.PARK_LOW;
        return b.driveConstant(30.0, 14.8, -90.0)
                .driveLinear(park.x, park.y, 0.0)
                .park(park.x, park.y, 0.0).build();
    }

    private static List<StepKind> kinds(AutoRoute r) {
        List<StepKind> out = new ArrayList<StepKind>();
        for (Step s : r.steps()) {
            out.add(s.kind());
        }
        return out;
    }

    /** Situation: any two routes. Expected: they differ in step kinds or in end pose (by 0.5 in or more). */
    @Test
    public void noTwoRoutesAreNearDuplicates() {
        List<AutoRoute> all = routes();
        for (int i = 0; i < all.size(); i++) {
            for (int j = i + 1; j < all.size(); j++) {
                AutoRoute a = all.get(i);
                AutoRoute b = all.get(j);
                boolean sameEnd = a.endPoses().get(a.size() - 1).distanceTo(b.endPoses().get(b.size() - 1)) < 0.5;
                boolean sameKinds = kinds(a).equals(kinds(b));
                assertFalse(a.id() + " and " + b.id() + " have the same steps and the same end", sameKinds && sameEnd);
            }
        }
    }

    /** Situation: the id constants. Expected: they name the routes in catalog order. */
    @Test
    public void theIdConstantsAreTheRoutesInOrder() {
        List<String> ids = new ArrayList<String>();
        for (AutoRoute r : routes()) {
            ids.add(r.id());
        }
        assertEquals(Arrays.asList(SelfTipRoutes.ANCHOR_SHOOT_PARK, SelfTipRoutes.ANCHOR_SHOOT_HIDE, SelfTipRoutes.SHOOT_SLIDE_OFF, SelfTipRoutes.SHOOT_ONLY,
                SelfTipRoutes.LEAVE_PARK, SelfTipRoutes.LEAVE_HIDE, SelfTipRoutes.GARDEN_CARRY_PARK, SelfTipRoutes.GARDEN_CARRY_HIDE, SelfTipRoutes.GARDEN_REFILL_READY,
                SelfTipRoutes.REAR_BANK, SelfTipRoutes.REAR_BANK_HIDE), ids);
    }

    /**
     * Situation: the shared poses.
     * Expected: anchor start = the middle of tile C1, front on the wall; park is 6.5 in into the LOADING ZONE, 4.0 in off the red wall; rear shot clears the plate.
     */
    @Test
    public void theSharedPosesAreWhatTheTextsSay() {
        Pose2 anchor = SelfTipRoutes.ANCHOR_START;
        assertEquals(BioBuzzConstants.Robot.FRONT_EXTENT_IN, anchor.y, 1e-9);
        assertEquals(TileGrid.centerX(2), anchor.x, 1e-9);
        Pose2 park = SelfTipRoutes.PARK_LOW;
        double overlapY = park.y + BioBuzzConstants.Robot.LEFT_EXTENT_IN - FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN;
        assertEquals(6.5, overlapY, 1e-9);
        assertEquals("the back bumper 3.8 in off the red wall (12.0 - 8.228)", 3.772, park.x - BioBuzzConstants.Robot.REAR_EXTENT_IN, 1e-9);
        Pose2 rear = SelfTipRoutes.REAR_SHOT;
        double plateRight = FieldGeometry.FLOWER_CENTERS_IN[1][0] + FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN / 2.0;
        double robotLeft = rear.x - BioBuzzConstants.Robot.LEFT_EXTENT_IN;
        String gap = SelfTipRoutes.rearPlateGapText();
        assertEquals("the note says " + gap + " in clear of the rear FLOWER's plate", Double.parseDouble(gap),
                robotLeft - plateRight, 0.05);
        boolean said = false;
        for (Step s : route(SelfTipRoutes.REAR_BANK).steps()) {
            said |= s.note().contains(gap + " in clear of the rear-wall FLOWER's plate");
        }
        assertTrue("the note of the move says it", said);
        // the wedge tips (8.639 in front) are 4.7 in off the rear wall (3.6 in with the old 9.744 in flat-wheel front)
        assertEquals("the text says 4.7 in off the rear wall", 4.7,
                FieldGeometry.SIZE_IN - (rear.y + BioBuzzConstants.Robot.FRONT_EXTENT_IN), 0.05);
    }
}
