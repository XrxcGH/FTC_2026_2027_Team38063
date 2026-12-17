package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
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

/**
 * Tests the TIP 1 routes of the menu (we shoot the first tip; route 1 only since 2026-12-16) and the shared pieces in
 * {@link SelfTipRoutes}, and that the seconds and points in the texts match the code.
 */
public class SelfTipRoutesTest {
    private static final double TIME_LIMIT_SEC = GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC;

    /** The menu routes where we shoot the first tip (title "SELF TIP:"). */
    private static List<AutoRoute> routes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute r : RouteCatalog.all()) {
            if (r.title().startsWith("SELF TIP:")) {
                out.add(r);
            }
        }
        return out;
    }

    /** Every TIP 1 route fires at least one volley. */
    private static List<AutoRoute> shootingRoutes() {
        return routes();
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

    /**
     * Situation: the SELF TIP routes. Expected: route 1 (the FLOWER collect) and route 2 (the GARDEN bank, 2026-12-16), with lowercase
     * ids, first in the menu.
     */
    @Test
    public void routesOneAndTwoAreTheSelfTipRoutes() {
        List<AutoRoute> all = routes();
        assertEquals(2, all.size());
        assertEquals(FlowerRoutes.FLOWER_COLLECT_PARK, all.get(0).id());
        assertEquals(SelfTipRoutes.GARDEN_BANK_PARK, all.get(1).id());
        for (AutoRoute r : all) {
            assertTrue(Pattern.compile("[a-z][a-z0-9_]*").matcher(r.id()).matches());
        }
        assertEquals(1, RouteCatalog.menuNumber(FlowerRoutes.FLOWER_COLLECT_PARK));
        assertEquals(2, RouteCatalog.menuNumber(SelfTipRoutes.GARDEN_BANK_PARK));
        Set<String> inCatalog = new HashSet<String>();
        for (AutoRoute r : RouteCatalog.all()) {
            assertTrue("duplicate id in the catalog " + r.id(), inCatalog.add(r.id()));
        }
    }

    /**
     * Situation: every route, both alliances. Expected: no ERROR; a WARN only for the G417 spare or top-up volley, or the G407 no-tip
     * case of route 1's rear FLOWER collect (skipped when the rear volley is), with a step note.
     */
    @Test
    public void everyRouteValidatesWithNoErrorAndEveryWarnIsExplainedByItsStepNote() {
        for (AutoRoute red : routes()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                List<Issue> issues = RouteValidator.check(r);
                for (Issue i : issues) {
                    assertFalse(r.id() + " " + a + ": " + i, i.isError());
                    boolean noTipCollect = i.rule == Rule.CAPACITY_G407 && i.message.startsWith("if the tip is never confirmed");
                    assertTrue(r.id() + " " + a + ": only G417 (or the no-tip G407) WARNs are expected: " + i, i.rule == Rule.SHOOT_TARGET || noTipCollect);
                    String note = r.step(i.stepIndex).note();
                    assertNotNull(note);
                    assertTrue(r.id() + " " + a + ": the note of step " + (i.stepIndex + 1) + " explains the WARN", note.length() > 80);
                }
            }
        }
    }

    /**
     * Situation: each route's estimated time.
     * Expected: inside the AUTO limit minus the 2 s margin, with BANK_SPARE_SEC (0.2 s) or more to spare: the rear volley fires all it
     * holds only if that much is left, else 1 less.
     */
    @Test
    public void everyRouteFinishesInsideTheAutoLimitMinusTheSafetyMarginWithSecondsToSpare() {
        for (AutoRoute r : routes()) {
            double sec = r.estimatedSeconds();
            assertTrue(r.id() + " takes " + sec + " s, limit " + TIME_LIMIT_SEC, sec <= TIME_LIMIT_SEC);
            assertTrue(r.id() + " has only " + (TIME_LIMIT_SEC - sec) + " s to spare", TIME_LIMIT_SEC - sec >= SelfTipRoutes.BANK_SPARE_SEC - 1e-9);
        }
    }

    /** Situation: the family file. Expected: every route says SELF and names the tile of its start pose. */
    @Test
    public void everyRouteAssumesWeShootTheFirstTipAndNamesItsStartTile() {
        assertEquals(Collections.<String>emptyList(), RouteCatalog.familyProblems("FlowerRoutes (route 1)", routes(), FirstTip.SELF));
        for (AutoRoute r : routes()) {
            assertEquals(r.id(), FirstTip.SELF, r.firstTip());
            assertEquals(r.id(), TileGrid.nameAt(r.startPose().x, r.startPose().y), r.startTile());
            assertEquals(r.id(), Alliance.RED, r.alliance());
        }
    }

    /** Situation: the route texts. Expected: each description names the points and what to watch; the start note says why it starts there. */
    @Test
    public void everyDescriptionSaysThePointsAndWhatToWatch() {
        for (AutoRoute r : routes()) {
            String d = r.description();
            for (String part : new String[] {"POINTS", "WHAT TO WATCH"}) {
                assertTrue(r.id() + " says " + part, d.contains(part));
            }
            assertTrue(r.id() + " has a start note that says why", r.step(0).note().contains("shooting pose"));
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
     * Expected: LEAVE 3 + PARK 5 + one HIVE tip 20 = 28; no second tip (the rear volley banks 4 in an empty cell).
     */
    @Test
    public void thePointsAreWhatTheRouteRulesGive() {
        int leave = GameRules.LEAVE_POINTS;
        int park = GameRules.PARK_POINTS;
        int tip = GameRules.TIP_POINTS;
        assertEquals(28, leave + park + tip);
        assertEquals(leave + park + tip, route(FlowerRoutes.FLOWER_COLLECT_PARK).claimablePoints());
        for (AutoRoute r : shootingRoutes()) {
            RouteAnalysis a = r.analyze();
            assertEquals(r.id() + " tips the HIVE once, with its own first volley", 1, a.tips());
            assertEquals(r.id() + " claims no tip of the partner", 0, a.partnerTipPoints());
            assertEquals(r.id(), a.leave(), a.endWallGapIn() >= AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN);
        }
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
     * Route 1 fires two volleys: the first tip and the rear bank.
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
            assertEquals(self.id(), 2, Collections.frequency(kinds(self), StepKind.SHOOT));
        }
    }

    /**
     * Situation: route 1's rear volley (the FLOWER's 4).
     * Expected: the volley needs the camera to see the cell UP, fires 4 into an EMPTY cell (no tip); skipping it keeps LEAVE and PARK.
     */
    @Test
    public void theRearBankIsFiredOnlyAfterTheCameraSeesTheCellUpAndStillKeepsTheLeaveWithoutIt() {
        AutoRoute r = route(FlowerRoutes.FLOWER_COLLECT_PARK);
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
        assertEquals(GameRules.FLOWER_POLLEN, bank.pollenInCellAfter);
        RouteAnalysis without = a.giveUpPlan();
        assertNotNull(without);
        assertEquals("the LEAVE does not depend on the bank", a.leave(), without.leave());
        assertTrue("it parks after the bank", a.park() && r.step(r.size() - 1).kind() == StepKind.PARK);
        assertEquals("the PARK does not depend on the bank", a.points(), without.points());
    }

    /**
     * Situation: the seconds the route texts quote.
     * Expected: the anchor start (a shooting pose, centered on C1) beats tile B1, where the solver must drive to a shooting pose first, by
     * about 1.2 s (1.5 s at the old 48 in/s cruise); route 1 quotes its own end time (rounded to the second).
     */
    @Test
    public void theSecondsThatTheTextsQuoteAreTheSecondsTheCodeComputes() {
        double anchor = fromStart(SelfTipRoutes.ANCHOR_START).estimatedSeconds();
        double b1 = fromTile(1).estimatedSeconds();
        assertEquals("the anchor start saves about 1.2 s against tile B1", 1.2, b1 - anchor, 0.25);
        AutoRoute r = route(FlowerRoutes.FLOWER_COLLECT_PARK);
        assertTrue(r.description().contains(String.format(Locale.ROOT, "It ends at about %.0f s on the plan", r.analyze().totalSeconds())));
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
        Pose2 park = ParkPoses.LOW_FACING_FIELD;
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

    /**
     * Situation: the shared poses.
     * Expected: anchor start = the middle of tile C1, front on the wall; the low park is 6.5 in into the LOADING ZONE, 3.8 in off the red wall;
     * the rear shot clears the plate, and the partner FLOWER route quotes the gap.
     */
    @Test
    public void theSharedPosesAreWhatTheTextsSay() {
        Pose2 anchor = SelfTipRoutes.ANCHOR_START;
        assertEquals(BioBuzzConstants.Robot.FRONT_EXTENT_IN, anchor.y, 1e-9);
        assertEquals(TileGrid.centerX(2), anchor.x, 1e-9);
        Pose2 park = ParkPoses.LOW_FACING_FIELD;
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
        for (Step s : RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK).steps()) {
            said |= s.note().contains("the left edge " + gap + " in right of the plate");
        }
        assertTrue("the note of the move says it", said);
        // the wedge tips (8.639 in front) are 4.7 in off the rear wall (3.6 in with the old 9.744 in flat-wheel front)
        assertEquals("the text says 4.7 in off the rear wall", 4.7,
                FieldGeometry.SIZE_IN - (rear.y + BioBuzzConstants.Robot.FRONT_EXTENT_IN), 0.05);
    }
}
