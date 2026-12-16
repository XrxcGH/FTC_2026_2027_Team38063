package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.EnumSet;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.junit.Test;

/**
 * Tests {@link StartRobustness}: a robot placed an inch off or a few degrees turned.
 * Covers how a start moves, what the report finds, and every catalog route.
 */
public class StartRobustnessTest {
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double SIDE = BioBuzzConstants.Robot.LEFT_EXTENT_IN;
    private static final FieldModel MODEL = new FieldModel();
    private static final AllianceField RED = new AllianceField(MODEL, Alliance.RED);
    private static final double M_IN = AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN;
    private static final double M_DEG = AutoPlanning.Checker.START_PLACEMENT_MARGIN_DEG;

    /**
     * Situation: a robot on the audience wall, 1 in and 3 degrees off every way.
     * Expected: the wall removes moves toward or away from it (G304.C): 8 places besides the start, pushed back to the wall.
     */
    @Test
    public void aStartOnAWallSlidesAlongItAndTurnsAndStaysAgainstTheWall() {
        Pose2 start = Pose2.ofDegrees(58.0, FRONT, -90);
        List<StartRobustness.Move> moves = StartRobustness.moves(RED, start, M_IN, M_DEG);
        assertEquals(moves.toString(), 8, moves.size());
        boolean turned = false;
        boolean slid = false;
        for (StartRobustness.Move m : moves) {
            Rect b = Footprint.of(m.start).bounds();
            assertEquals(m.describe() + " touches the audience wall", 0.0, b.minY, 1e-9);
            assertFalse(m.describe() + " is the start",
                    Math.abs(m.start.x - start.x) < 1e-9 && Math.abs(m.start.heading - start.heading) < 1e-9);
            turned |= Math.abs(m.dHeadingDeg) > 0.0;
            slid |= Math.abs(m.start.x - start.x) > 0.5;
            assertTrue("the move is no bigger than the margin along the wall", Math.abs(m.start.x - start.x) <= M_IN + 1e-9);
        }
        assertTrue(turned && slid);
    }

    /**
     * Situation: a robot in the audience/red corner and a robot touching no wall.
     * Expected: the corner robot can only turn (2 moves); the free robot has all 26 margin combinations.
     */
    @Test
    public void aCornerStartOnlyTurnsAndAStartAwayFromTheWallsMovesEveryWay() {
        Pose2 corner = Pose2.ofDegrees(FRONT, SIDE, 180);
        List<StartRobustness.Move> inCorner = StartRobustness.moves(RED, corner, M_IN, M_DEG);
        assertEquals(inCorner.toString(), 2, inCorner.size());
        for (StartRobustness.Move m : inCorner) {
            Rect b = Footprint.of(m.start).bounds();
            assertEquals(0.0, b.minX, 1e-9);
            assertEquals(0.0, b.minY, 1e-9);
        }
        assertEquals(26, StartRobustness.moves(RED, Pose2.ofDegrees(35.0, 20.0, -90), M_IN, M_DEG).size());
    }

    /** Situation: the margin 0. Expected: nothing moves, so there are no moves. */
    @Test
    public void aMarginOfNothingMovesNothing() {
        assertEquals(0, StartRobustness.moves(RED, Pose2.ofDegrees(58.0, FRONT, -90), 0.0, 0.0).size());
    }

    /**
     * Situation: a robot on the red wall facing it, 0.5 in and 2.0 in beyond the red-wall FLOWER bracket.
     * Expected: with the real margin the first is too close, the second is fine; with 0.2 in both pass.
     */
    @Test
    public void aStartTooCloseToAFlowerFailsTheQuickCheckAndOneWithRoomPasses() {
        double bracketEnd = RED.flowerPlate(0).maxY + 0.36;           // the bracket, which the search also keeps clear of
        Pose2 close = Pose2.ofDegrees(FRONT, bracketEnd + SIDE + 0.5, 180);
        Pose2 roomy = Pose2.ofDegrees(FRONT, bracketEnd + SIDE + 2.0, 180);
        assertTrue(StartRules.isLegalAndClear(RED, close));
        assertFalse(StartRobustness.startsStayLegal(RED, close, M_IN, M_DEG));
        assertTrue(StartRobustness.startsStayLegal(RED, roomy, M_IN, M_DEG));
        assertTrue(StartRobustness.startsStayLegal(RED, close, 0.2, 0.0));
    }

    private static AutoRoute.Builder partnerStyle(double x) {
        return AutoRoute.builder("margin").partnerTipsFirst().start(x, SIZE - FRONT, 90)
                .waitForTip(16.0).shootUp(x, 130.0, 90, 4)
                .driveConstant(x, 112.0, 90).driveLinear(12.0, 108.0, 0.0).park(12.0, 108.0, 0.0);
    }

    /**
     * Situation: the partner start at x = 61.1 in (0.58 in from the center line, just past the 0.5 in margin) and a start with room all round.
     * Expected: the first is legal but 1 in off puts it in the other half (new START ERROR); the second passes.
     */
    @Test
    public void aStartNextToTheCenterLineIsFlaggedAndOneWithRoomIsNot() {
        StartRobustness.Report tight = StartRobustness.check(partnerStyle(61.1).build());
        assertTrue("legal as written", tight.nominalErrors.isEmpty());
        assertFalse("but not when it is an inch off: " + tight.summary(), tight.placementSafe());
        boolean startRule = false;
        for (Issue i : tight.newErrors()) {
            startRule |= i.rule == Rule.START_G304 && i.message.contains("opponent half");
        }
        assertTrue(tight.newErrors().toString(), startRule);
        assertTrue(tight.failedCases().size() >= 1);
        for (StartRobustness.Case c : tight.failedCases()) {
            assertTrue(c.move.describe(), c.failed());
        }

        StartRobustness.Report roomy = StartRobustness.check(RouteAnalysisTest.corridorPark().build());
        assertTrue(roomy.nominalErrors.toString(), roomy.nominalErrors.isEmpty());
        assertTrue(roomy.summary() + roomy.newErrors(), roomy.placementSafe());
        assertTrue(roomy.newErrors().isEmpty());
        assertTrue("some placements were tried", roomy.cases.size() >= 8);
        assertTrue(roomy.spreadSeconds() >= 0.0);
        assertEquals(roomy.maxSeconds() - roomy.minSeconds(), roomy.spreadSeconds(), 1e-12);
    }

    /**
     * Situation: a robot facing the rear wall between the rear FLOWER and the center line (gap 20.42 in, robot 17.992 in wide).
     * Expected: full margin (1 in, 3 degrees): NO position (17.992 + 2 x (1.0 + 0.51) exceeds 20.42 in); a smaller one fits (x about 60.5).
     */
    @Test
    public void theSlotBetweenTheRearFlowerAndTheCenterLineIsTooNarrowForTheFullMargin() {
        TimingModel timing = new TimingModel();
        RouteTemplate shootFromTheStart = from -> AutoRoute.builder("slot").partnerTipsFirst().start(from.x, from.y, from.headingDegrees())
                .waitForTip(16.0).shootUp(from.x, from.y, from.headingDegrees(), 4).build();
        for (double x = 58.0; x <= 63.0; x += 0.1) {
            Pose2 start = Pose2.ofDegrees(x, SIZE - FRONT, 90);
            StartRobustness.Report full = StartRobustness.check(shootFromTheStart, start, Alliance.RED, timing, M_IN, M_DEG);
            assertFalse("x = " + x + " passes the full margin?! " + full.summary(), full.placementSafe());
        }
        Pose2 smallerMarginStart = Pose2.ofDegrees(60.46, SIZE - FRONT, 90);
        StartRobustness.Report easier = StartRobustness.check(shootFromTheStart, smallerMarginStart, Alliance.RED, timing, 0.5, 1.0);
        assertTrue(easier.summary() + easier.newErrors(), easier.placementSafe());
    }

    /** Situation: the same two routes for BLUE. Expected: the same verdicts and number of failed placements. */
    @Test
    public void theBlueAllianceGetsTheSameVerdicts() {
        for (AutoRoute route : new AutoRoute[] {partnerStyle(61.1).build(), RouteAnalysisTest.corridorPark().build()}) {
            StartRobustness.Report red = StartRobustness.check(route);
            StartRobustness.Report blue = StartRobustness.check(route.forAlliance(Alliance.BLUE));
            assertEquals(route.id() + " cases", red.cases.size(), blue.cases.size());
            assertEquals(route.id() + " failed", red.failedCases().size(), blue.failedCases().size());
            assertEquals(route.id() + " safe", red.placementSafe(), blue.placementSafe());
            assertEquals(route.id() + " time", red.nominalSeconds, blue.nominalSeconds, 1e-9);
        }
    }

    /**
     * Situation: a start with an ERROR of its own (0.54 in through the audience wall).
     * Expected: not placement safe, and {@code newErrors} does not list its own ERRORs.
     */
    @Test
    public void anErrorTheStartAlreadyHasIsNotBlamedOnThePlacement() {
        AutoRoute old = AutoRoute.builder("old").start(35.0, 8.1, -90).waitSeconds(1).build();
        StartRobustness.Report r = StartRobustness.check(old);
        assertFalse(r.nominalErrors.isEmpty());
        assertFalse(r.placementSafe());
        for (Issue i : r.newErrors()) {
            assertFalse("the start's own ERROR is not new: " + i, i.rule == Rule.START_G304 && i.stepIndex == 0);
        }
        boolean ownRule = false;
        for (Issue i : r.nominalErrors) {
            ownRule |= i.rule == Rule.START_G304 && i.stepIndex == 0;
        }
        assertTrue("the start has its own G304 ERROR: " + r.nominalErrors, ownRule);
    }

    /**
     * Situation: a template that changes the route with the start.
     * Expected: the route is built again for every placement (the shot pose follows the start); no ERROR.
     */
    @Test
    public void aTemplateIsBuiltAgainForEveryPlacement() {
        final int[] built = {0};
        RouteTemplate shootWhereItStands = from -> {
            built[0]++;
            return AutoRoute.builder("t").start(from.x, from.y, from.headingDegrees())
                    .shootUp(from.x, from.y, from.headingDegrees(), 4).driveConstant(30.0, 14.8, -90).build();
        };
        Pose2 start = Pose2.ofDegrees(58.0, FRONT, -90);
        StartRobustness.Report r = StartRobustness.check(shootWhereItStands, start, Alliance.RED, new TimingModel(), M_IN, M_DEG);
        assertEquals("the start itself and every placement", 1 + r.cases.size(), built[0]);
        assertTrue(r.cases.size() >= 8);
        for (StartRobustness.Case c : r.cases) {
            assertTrue(c.move.describe() + " " + c.errors, !c.failed());
        }
    }

    /**
     * Known placement findings (ERRORs caused only by moving the robot); delete a route here when it is fixed. One at the moment: M^2 (route 35).
     */
    private static Map<String, Set<Rule>> knownPlacementFindings() {
        Map<String, Set<Rule>> known = new HashMap<String, Set<Rule>>();
        // M^2 (user, 2026-12-05): the right edge is set ON the center line (G304.A allows touching it from our side). Set down 1 in or
        // 3 degrees toward the line, a corner is over it (G304.A) and the first move starts over it (G402). The FLOWER side has 2.1 in
        // to spare: no FLOWER finding.
        known.put(PartnerTeamRoutes.M2, EnumSet.of(Rule.START_G304, Rule.SIDE_G402));
        return known;
    }

    /**
     * Situation: every catalog route, both alliances, moved by the margin and validated.
     * Expected: ERRORs caused only by the move are the known ones above; the alliances agree; the time spread is under a second.
     */
    @Test
    public void theCatalogsPlacementFindingsAreTheKnownOnesAndBothAlliancesAgree() {
        Map<String, Set<Rule>> known = knownPlacementFindings();
        StringBuilder table = new StringBuilder("\nPLACEMENT CHECK of the catalog (the robot set down " + M_IN + " in along the wall and "
                + M_DEG + " degrees off)\n");
        for (AutoRoute route : RouteCatalog.all()) {
            StartRobustness.Report red = StartRobustness.check(route);
            StartRobustness.Report blue = StartRobustness.check(route.forAlliance(Alliance.BLUE));
            table.append(String.format(Locale.ROOT, "  %-26s start %s  own ERRORs %d  %s%n", route.id(), route.startPose(),
                    red.nominalErrors.size(), red.summary()));
            Set<Rule> found = EnumSet.noneOf(Rule.class);
            for (Issue i : red.newErrors()) {
                found.add(i.rule);
                table.append("      new ERROR: ").append(i.rule).append(", step ").append(i.stepNumber()).append(": ").append(i.message)
                        .append('\n');
            }
            Set<Rule> expected = known.containsKey(route.id()) ? known.get(route.id()) : EnumSet.noneOf(Rule.class);
            assertEquals(route.id() + ": the rules of the ERRORs that only the placement causes\n" + table, expected, found);
            assertEquals(route.id() + " red and blue agree on the number of placements", red.cases.size(), blue.cases.size());
            assertEquals(route.id() + " red and blue agree on how many fail", red.failedCases().size(), blue.failedCases().size());
            assertEquals(route.id() + " red and blue agree on the time", red.nominalSeconds, blue.nominalSeconds, 1e-9);
            assertEquals(route.id() + " red and blue agree on the spread", red.spreadSeconds(), blue.spreadSeconds(), 1e-9);
            assertTrue(route.id() + " spread " + red.spreadSeconds(), red.spreadSeconds() >= 0.0 && red.spreadSeconds() < 1.0);
            // A route with no ERROR of its own and no placement finding keeps the margin.
            assertEquals(route.id(), red.nominalErrors.isEmpty() && found.isEmpty(), red.placementSafe());
        }
        System.out.println(table);
    }
}
