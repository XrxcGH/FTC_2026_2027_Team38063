package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.junit.Test;

/**
 * Tests the best-start search ({@link StartPoseSearch#bestStart}) and its shortcuts ({@link StartShortcuts}) on a coarse grid
 * (every inch, every 5 degrees); {@code tools/start-shortcuts.sh} runs the full grid.
 */
public class StartBestSearchTest {
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double AXIS = FieldGeometry.RED_HIVE_AXIS_X_IN;
    private static final double M_IN = AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN;
    private static final double M_DEG = AutoPlanning.Checker.START_PLACEMENT_MARGIN_DEG;
    private static final FieldModel MODEL = new FieldModel();
    private static final AllianceField RED = new AllianceField(MODEL, Alliance.RED);

    private static StartShortcuts.Shortcut family(String id) {
        for (StartShortcuts.Shortcut s : StartShortcuts.all()) {
            if (s.id.equals(id)) {
                return s;
            }
        }
        throw new AssertionError("no family " + id);
    }

    /** The coarse search grid (every inch, every 5 degrees); partner uses half-inch steps (its safe places are about 2 in wide). */
    private static StartPoseSearch.Settings coarse(StartShortcuts.Shortcut s) {
        return StartPoseSearch.Settings.standard().withTiming(s.timing).withResolution(s.id.startsWith("partner") ? 0.5 : 1.0, 5.0);
    }

    /** Searches already made (a search takes seconds and several tests reuse it). */
    private static final Map<String, StartPoseSearch.Best> MADE = new HashMap<String, StartPoseSearch.Best>();

    private static StartPoseSearch.Best best(StartShortcuts.Shortcut s, boolean withMargin) {
        String key = s.id + (withMargin ? "/margin" : "/none");
        if (!MADE.containsKey(key)) {
            StartPoseSearch.Settings st = withMargin ? coarse(s) : coarse(s).withMargin(0.0, 0.0);
            MADE.put(key, StartPoseSearch.bestStart(s.template, s.standardStarts, st));
        }
        return MADE.get(key);
    }

    /**
     * Situation: the best start for four families.
     * Expected: legal, clear, no validator ERROR, keeps the margin, never slower than the standard; BLUE the same.
     */
    @Test
    public void theBestStartIsLegalValidAndKeepsItsMarginAndIsNeverSlowerThanTheStandardStart() {
        for (String id : new String[] {"shoot_park", "shoot_garden", "partner_park", "leave_park"}) {
            StartShortcuts.Shortcut s = family(id);
            StartPoseSearch.Best best = best(s, true);
            assertTrue(id + ": " + best.reason, best.found);
            assertNotNull(best.start);
            assertTrue(id + " legal and clear: " + StartRules.check(RED, best.start), StartRules.isLegalAndClear(RED, best.start));
            RouteValidator validator = new RouteValidator(MODEL, s.timing);
            for (Issue i : validator.validate(best.route)) {
                assertFalse(id + " has an ERROR: " + i, i.isError());
            }
            assertTrue(id + " placement: " + best.placement.summary(), best.placement.placementSafe());
            assertTrue(id + " placement, the full report again",
                    StartRobustness.check(s.template, best.start, Alliance.RED, s.timing, M_IN, M_DEG).placementSafe());
            assertEquals(id + " time", RouteAnalysis.of(best.route, MODEL, s.timing).totalSeconds(), best.seconds, 1e-9);
            if (!Double.isNaN(best.standardSeconds)) {
                assertTrue(id + " best " + best.seconds + " standard " + best.standardSeconds,
                        best.seconds <= best.standardSeconds + 1e-9);
                assertTrue(best.secondsSaved() >= -1e-9);
            }
            AutoRoute blue = best.route.forAlliance(Alliance.BLUE);
            for (Issue i : validator.validate(blue)) {
                assertFalse(id + " blue has an ERROR: " + i, i.isError());
            }
            assertEquals(id + " blue time", best.seconds, RouteAnalysis.of(blue, MODEL, s.timing).totalSeconds(), 1e-9);
            assertTrue(id + " counts: " + best.legalStarts + " legal, " + best.keepingTheMargin + " keep the margin",
                    best.keepingTheMargin <= best.legalStarts && best.validated >= 1);
        }
    }

    private static final class Timed {
        final Pose2 start;
        final double seconds;

        Timed(Pose2 start, double seconds) {
            this.start = start;
            this.seconds = seconds;
        }
    }

    /**
     * Situation: every legal coarse-grid start FASTER than the best (the first 40 are checked).
     * Expected: each is really unusable by the full report, so nothing better was skipped.
     */
    @Test
    public void everyStartThatIsFasterThanTheBestOneReallyIsUnusable() {
        for (String id : new String[] {"shoot_park", "partner_park", "leave_park"}) {
            StartShortcuts.Shortcut s = family(id);
            StartPoseSearch.Settings st = coarse(s);
            StartPoseSearch.Best best = best(s, true);
            assertTrue(id, best.found);
            List<Timed> faster = new ArrayList<Timed>();
            for (Pose2 p : StartPoseSearch.legalStarts(Alliance.RED, st.stepIn, st.headingStepDeg)) {
                double sec = RouteAnalysis.of(s.template.build(p), MODEL, s.timing).totalSeconds();
                if (sec < best.seconds - AutoPlanning.Checker.START_SEARCH_TIE_SEC * 2.0) {
                    faster.add(new Timed(p, sec));
                }
            }
            Collections.sort(faster, (a, b) -> Double.compare(a.seconds, b.seconds));
            for (int i = 0; i < Math.min(40, faster.size()); i++) {
                Timed t = faster.get(i);
                StartRobustness.Report r = StartRobustness.check(s.template, t.start, Alliance.RED, s.timing, M_IN, M_DEG);
                assertFalse(id + ": the start " + t.start + " (" + t.seconds + " s) is faster than " + best.start + " (" + best.seconds
                        + " s) and keeps its margin: " + r.summary(),
                        r.placementSafe() && StartRobustness.startsStayLegal(RED, t.start, M_IN, M_DEG));
            }
        }
    }

    /** Situation: the quick yes/no ({@link StartRobustness#passes}) and the full report for several starts. Expected: they agree. */
    @Test
    public void theQuickPlacementCheckAgreesWithTheFullReport() {
        StartShortcuts.Shortcut partner = family("partner_park");
        List<Pose2> starts = new ArrayList<Pose2>();
        starts.add(Pose2.ofDegrees(61.5, SIZE - FRONT, 90));                     // legal, fails the margin (the center line)
        starts.add(Pose2.ofDegrees(60.75, SIZE - FRONT, 90));                    // legal, fails the full margin, passes a smaller one
        starts.add(Pose2.ofDegrees(36.25, 128.24, 125));                         // the best start of the family
        starts.add(Pose2.ofDegrees(20.0, 20.0, -90));                            // touches no wall
        starts.add(Pose2.ofDegrees(58.0, FRONT, -90));                           // the audience wall: the route is not meant for it
        for (Pose2 p : starts) {
            for (double scale : new double[] {1.0, 0.5, 0.0}) {
                double in = M_IN * scale;
                double deg = M_DEG * scale;
                boolean quick = StartRobustness.passes(partner.template, p, Alliance.RED, partner.timing, in, deg);
                StartRobustness.Report full = StartRobustness.check(partner.template, p, Alliance.RED, partner.timing, in, deg);
                assertEquals(p + " at " + scale + " of the margin: " + full.summary(), full.placementSafe(), quick);
            }
        }
    }

    /**
     * Situation: the partner route from the rear wall, searched with and without the margin.
     * Expected: no margin is at least as fast; the catalog's partner start (x = 61.1 in) fails the margin.
     */
    @Test
    public void theMarginCostsSomeTimeButNeverMakesTheAnswerIllegal() {
        StartShortcuts.Shortcut s = family("partner_park");
        StartPoseSearch.Best with = best(s, true);
        StartPoseSearch.Best without = best(s, false);
        assertTrue(with.found && without.found);
        assertTrue("no margin is never slower: " + without.seconds + " vs " + with.seconds, without.seconds <= with.seconds + 1e-9);
        assertFalse("the catalog's partner start does not keep the margin",
                StartRobustness.passes(s.template, s.standardStarts.get(0), Alliance.RED, s.timing, M_IN, M_DEG));
        assertTrue("so the standard start is not the answer", with.start.distanceTo(s.standardStarts.get(0)) > 1.0);
        assertTrue("and the answer saves time", with.secondsSaved() > 0.0);
        assertTrue(StartRules.isLegalAndClear(RED, without.start));
    }

    /**
     * Situation: a route so long (a 40 s wait) that it never fits in 30 s.
     * Expected: no start is found, the reason names the validator's finding, and the search stops at its check limit.
     */
    @Test
    public void aRouteThatCanNeverFitHasNoBestStartAndSaysWhy() {
        RouteTemplate tooLong = start -> AutoRoute.builder("long").start(start.x, start.y, start.headingDegrees())
                .waitSeconds(40.0).build();
        StartPoseSearch.Best best = StartPoseSearch.bestStart(tooLong, Collections.<Pose2>emptyList(),
                StartPoseSearch.Settings.standard().withResolution(2.0, 30.0).withMaxValidations(25));
        assertFalse(best.found);
        assertNull(best.start);
        assertTrue(best.reason, best.reason.contains("25 fastest starts") && best.reason.contains("longer than"));
        assertEquals(25, best.validated);
        assertTrue(Double.isNaN(best.secondsSaved()));
    }

    /**
     * Situation: a template valid only near the LOADING ZONE (a straight drive to its park pose).
     * Expected: a start with a short drive, faster than the invalid audience-wall start.
     */
    @Test
    public void aShortDriveBeatsALongOneAndAnInvalidStandardStartIsLeftOut() {
        StartShortcuts.Shortcut s = family("leave_park");
        StartPoseSearch.Best best = best(s, true);
        assertTrue(best.reason, best.found);
        assertTrue("C1 is not valid for this route (the straight drive crosses the HIVE): the standard start is B1",
                best.standardStart != null && Math.abs(best.standardStart.x - s.standardStarts.get(0).x) < 1e-9);
        assertTrue("it saves seconds against B1: " + best.secondsSaved(), best.secondsSaved() > 1.0);
        assertTrue("and its drive is short: the start is near the LOADING ZONE", best.start.distanceTo(15.0, 108.0) < 30.0);
    }

    /**
     * Situation: shortcuts of {@link StartPoseSearch#nearestSafeStart}: front on the audience wall, and front on the rear wall.
     * Expected: the audience start keeps the full margin and shoots at the anchor start range (40.14 in with the wedge front); on the rear wall only 0.65 of it fits
     * (0.7 did with the frame as the edge; the bumpers made the robot 0.2 in wider, 2026-12-09).
     */
    @Test
    public void theTwoShootingPoseShortcutsAreConfirmedAndTheRearOneNeedsASmallerMargin() {
        Pose2 audience = StartPoseSearch.nearestSafeStart(Alliance.RED, Wall.AUDIENCE, -90.0, AXIS, M_IN, M_DEG);
        assertNotNull(audience);
        assertEquals(AXIS, audience.x, 0.25);
        assertEquals(FRONT, audience.y, 1e-9);
        assertEquals("the ball exit is the anchor start range from the aim point", ANCHOR_START_RANGE_IN,
                RouteShotGeometry.standoff(audience, RED.cell(Side.AUDIENCE)), 0.1);
        assertTrue(StartShortcuts.isShootingPose(audience, Side.AUDIENCE));
        RouteAnalysis a = RouteAnalysis.of(family("shoot_park").template.build(audience), MODEL, new TimingModel());
        assertNull("no move before the volley", a.step(1).approach);
        assertFalse("the volley is fired from the start itself, not from the solver's pose", a.step(1).shootPoseIsNominal);
        assertEquals(0.0, a.step(1).startSec - a.step(0).endSec(), 1e-9);

        assertNull("the full margin does not fit between the rear FLOWER and the center line, near the axis",
                nearInTheSlot(StartPoseSearch.nearestSafeStart(Alliance.RED, Wall.REAR, 90.0, AXIS, M_IN, M_DEG)));
        Pose2 rear = StartPoseSearch.nearestSafeStart(Alliance.RED, Wall.REAR, 90.0, AXIS, 0.65 * M_IN, 0.65 * M_DEG);
        assertNotNull(rear);
        assertTrue("clear of the rear FLOWER plate: the robot's left edge is more than the margin past it: x " + rear.x,
                rear.x - BioBuzzConstants.Robot.LEFT_EXTENT_IN > RED.flowerPlate(1).maxX + 0.65 * M_IN);
        assertEquals(SIZE - FRONT, rear.y, 1e-9);
        assertEquals("the same distance from the aim point, the anchor start range", ANCHOR_START_RANGE_IN,
                RouteShotGeometry.standoff(rear, RED.cell(Side.REAR)), 0.15);
        assertTrue(StartShortcuts.isShootingPose(rear, Side.REAR));
    }

    /** Range (in) from a front-on-the-wall start in line with the HIVE: 54.156 aim point - (8.639 front + 5.381 ball exit). */
    private static final double ANCHOR_START_RANGE_IN = 40.14;

    /** Returns the start if it is in the narrow slot next to the axis, else null. */
    private static Pose2 nearInTheSlot(Pose2 p) {
        return p != null && Math.abs(p.x - AXIS) < 6.0 ? p : null;
    }

    /**
     * Situation: the fastest shoot-and-park start on the coarse grid.
     * Expected: at least 0.3 s better than the in-line start, and turned off the straight headings.
     */
    @Test
    public void aTurnedStartBeatsTheStraightOneForShootAndPark() {
        StartShortcuts.Shortcut s = family("shoot_park");
        StartPoseSearch.Best best = best(s, true);
        assertTrue(best.found);
        assertTrue("saves at least 0.3 s: " + best.secondsSaved(), best.secondsSaved() >= 0.3);
        double offStraight = Math.abs(Math.IEEEremainder(best.start.headingDegrees(), 90.0));
        assertTrue("turned off the straight headings by " + offStraight + " degrees: " + best.start, offStraight > 10.0);
    }

    /** Situation: a setting changed with a with-method. Expected: a new object; the original and the other values stay the same. */
    @Test
    public void settingsAreChangedByCopying() {
        StartPoseSearch.Settings a = StartPoseSearch.Settings.standard();
        StartPoseSearch.Settings b = a.withResolution(2.0, 10.0).withMargin(0.5, 1.0).withMaxValidations(7);
        assertEquals(AutoPlanning.Checker.START_SEARCH_STEP_IN, a.stepIn, 0.0);
        assertEquals(AutoPlanning.Checker.START_PLACEMENT_MARGIN_IN, a.marginIn, 0.0);
        assertEquals(AutoPlanning.Checker.START_SEARCH_MAX_VALIDATIONS, a.maxValidations);
        assertEquals(2.0, b.stepIn, 0.0);
        assertEquals(10.0, b.headingStepDeg, 0.0);
        assertEquals(0.5, b.marginIn, 0.0);
        assertEquals(1.0, b.marginDeg, 0.0);
        assertEquals(7, b.maxValidations);
        assertEquals(a.timing, b.timing);
    }

    /** Situation: a wall that is not the alliance's own. Expected: an IllegalArgumentException that names the wall. */
    @Test
    public void aWallOfTheOtherAllianceIsRefused() {
        IllegalArgumentException e = assertThrows("a red robot cannot start against the blue wall", IllegalArgumentException.class,
                () -> StartPoseSearch.nearestSafeStart(Alliance.RED, Wall.BLUE, 0.0, 100.0, M_IN, M_DEG));
        assertTrue(e.getMessage(), e.getMessage().contains("blue wall"));
    }

    /**
     * Situation: the shortcut table for two families (leave-and-park, partner) on the coarse grid.
     * Expected: the standard, best (with and without margin) and named starts, in plain words with units.
     */
    @Test
    public void theTablePrintsTheStandardStartsTheBestStartsAndTheNamedOnes() {
        StringBuilder all = new StringBuilder();
        for (String id : new String[] {"leave_park", "partner_park"}) {
            StartPoseSearch.Settings st = StartPoseSearch.Settings.standard().withResolution(id.startsWith("partner") ? 0.5 : 1.0, 5.0);
            String text = StartShortcuts.table(st, id);
            assertTrue(text, text.contains("standard, "));
            assertTrue(text, text.contains("best start: "));
            assertTrue(text, text.contains("best start with NO margin: "));
            assertTrue(text, text.contains("named, "));
            assertTrue(text, text.contains(" s"));
            all.append(text).append("\n");
        }
        assertTrue("the rear shortcut says plainly that the full margin does not fit",
                all.toString().contains("NO start there keeps the margin"));
        assertTrue("and how much of the margin does", Pattern.compile("it works with \\d+% of it").matcher(all.toString()).find());
        System.out.println(all);
    }

    /** Situation: an unknown family id. Expected: a table with the header and no family (a typo gives an empty table, not a crash). */
    @Test
    public void anUnknownFamilyGivesAnEmptyTable() {
        String text = StartShortcuts.table(StartPoseSearch.Settings.standard().withResolution(5.0, 45.0), "no_such_family");
        assertTrue(text, text.contains("WHERE TO SET THE ROBOT UP"));
        assertFalse(text, text.contains("best start"));
    }
}
