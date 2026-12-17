package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import com.kinetic.core.Json;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.FirstTip;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteShotGeometry;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;
import org.firstinspires.ftc.teamcode.logic.run.RouteWorld;

/** Tests {@link AutoPlan}: catalog routes become well-formed Kinetic route plans that follow the executor's steps. */
public class AutoPlanTest {
    private static final double FIELD_IN = FieldGeometry.SIZE_IN;
    /** A point may sit this far (in) past a wall face. */
    private static final double EDGE_IN = 1.0;

    @SuppressWarnings("unchecked")
    private static List<Map<String, Object>> steps(Map<String, Object> plan) {
        return (List<Map<String, Object>>) plan.get("steps");
    }

    @SuppressWarnings("unchecked")
    private static List<Object> list(Map<String, Object> step, String key) {
        return (List<Object>) step.get(key);
    }

    private static double num(Object o) {
        return ((Number) o).doubleValue();
    }

    private static void assertOnField(String what, double x, double y) {
        assertTrue(what + " x " + x, x >= -EDGE_IN && x <= FIELD_IN + EDGE_IN);
        assertTrue(what + " y " + y, y >= -EDGE_IN && y <= FIELD_IN + EDGE_IN);
    }

    /**
     * Situation: every catalog route, both alliances. Expected: a plan from start to end with no NaN, steps in route order,
     * times, kinds, error flags, counts and poses that match the analysis, all on the field.
     */
    @Test
    public void everyRouteBecomesAWellFormedPlan() {
        List<AutoRoute> routes = RouteCatalog.all();
        RoutePicker picker = new RoutePicker(routes, Alliance.RED);
        for (Alliance alliance : Alliance.values()) {
            picker.setAlliance(alliance);
            for (int r = 0; r < routes.size(); r++) {
                picker.select(r);
                RoutePicker.Choice c = picker.choice();
                RouteAnalysis a = c.analysis;
                AutoPlan p = AutoPlan.of("Auto", a, c.issues, alliance);
                String where = c.route.id() + " " + alliance;
                String json = p.plan.toJson();
                assertFalse(where + ": no NaN or infinity in the JSON", json.contains("NaN") || json.contains("Infinity"));
                Map<String, Object> plan = Json.parseObject(json);
                assertEquals(where, c.route.id(), plan.get("id"));
                assertEquals(where, c.route.title(), plan.get("name"));
                assertEquals(where, alliance.name().toLowerCase(java.util.Locale.ROOT), plan.get("alliance"));
                assertEquals(where, a.totalSeconds(), num(plan.get("totalSec")), 1e-9);
                List<Map<String, Object>> steps = steps(plan);
                assertEquals(where, p.plan.size(), steps.size());
                assertEquals(where + ": first step", "start", steps.get(0).get("kind"));
                assertEquals(where + ": last step", "end", steps.get(steps.size() - 1).get("kind"));
                assertEquals(where, steps.size() - 1, p.endIndex());

                int previous = -1;
                for (RouteAnalysis.StepInfo full : a.steps()) {
                    // a step only for "no tip seen" is drawn as the no-tip run plays it
                    RouteAnalysis.StepInfo info = a.stepAsPlayed(full.index);
                    int main = p.mainIndex(info.index);
                    int approach = p.approachIndex(info.index);
                    assertTrue(where + ": plan steps keep the route order", main > previous);
                    if (approach >= 0) {
                        assertEquals(where + ": the approach comes right before its action", main - 1, approach);
                        assertEquals(where, "drive", steps.get(approach).get("kind"));
                    }
                    previous = main;
                    Map<String, Object> s = steps.get(main);
                    double actionT0 = info.startSec;
                    if (approach >= 0) {
                        // the move takes the first part of the step, the action the rest: no overlap
                        Map<String, Object> ap = steps.get(approach);
                        assertEquals(where + " step " + info.index + " approach start", info.startSec, num(ap.get("t0")), 1e-9);
                        actionT0 = num(ap.get("t1"));
                        assertTrue(where + " step " + info.index + " approach ends inside the step",
                                actionT0 >= info.startSec - 1e-9 && actionT0 <= info.endSec() + 1e-9);
                    }
                    assertEquals(where + " step " + info.index + " start time", actionT0, num(s.get("t0")), 1e-9);
                    assertEquals(where + " step " + info.index + " end time", info.endSec(), num(s.get("t1")), 1e-9);
                    StepKind kind = info.step.kind();
                    String expected = kind == StepKind.START ? "start" : kind == StepKind.DRIVE ? "drive"
                            : kind == StepKind.INTAKE ? "intake" : kind == StepKind.SHOOT ? "score"
                            : kind == StepKind.PARK ? "park" : "wait";
                    assertEquals(where + " step " + info.index, expected, s.get("kind"));
                    boolean error = false;
                    for (Issue i : c.issues) {
                        error |= i.isError() && i.stepIndex == info.index;
                    }
                    assertEquals(where + " step " + info.index + " error flag", error, Boolean.TRUE.equals(s.get("error")));
                    if ("drive".equals(expected)) {
                        List<Object> path = list(s, "path");
                        assertTrue(where + ": a path has at least 2 points", path.size() >= 4 && path.size() % 2 == 0);
                        assertTrue(where + ": at most " + AutoPlan.MAX_POINTS + " points", path.size() <= 2 * AutoPlan.MAX_POINTS);
                        for (int k = 0; k < path.size(); k += 2) {
                            assertOnField(where + " path", num(path.get(k)), num(path.get(k + 1)));
                        }
                    } else {
                        List<Object> pose = list(s, "pose");
                        assertEquals(where, 3, pose.size());
                        assertOnField(where + " pose of step " + info.index, num(pose.get(0)), num(pose.get(1)));
                    }
                    if (kind == StepKind.SHOOT) {
                        Step.Shoot sh = (Step.Shoot) info.step;
                        assertEquals(where, sh.count(), num(s.get("count")), 0.0);
                        assertNotNull(where + ": a shot has an aim point", s.get("target"));
                        assertEquals(where + ": nominal flag", info.shootPoseIsNominal, Boolean.TRUE.equals(s.get("nominal")));
                        List<Object> pose = list(s, "pose");
                        assertEquals(where, info.shootPose.x, num(pose.get(0)), 1e-9);
                        assertEquals(where, info.shootPose.y, num(pose.get(1)), 1e-9);
                    }
                    if (kind == StepKind.INTAKE) {
                        Step.Intake in = (Step.Intake) info.step;
                        assertEquals(where, in.expectedCount(), num(s.get("count")), 0.0);
                        List<Object> t = list(s, "target");
                        assertEquals(where, in.target().x, num(t.get(0)), 1e-9);
                        assertEquals(where, in.target().y, num(t.get(1)), 1e-9);
                        if (info.collect != null) {
                            assertEquals(where + ": FLOWER stance = the end of the collect drive in", info.collect.collected.x,
                                    num(list(s, "pose").get(0)), 1e-9);
                        }
                    }
                }
                List<Object> end = list(steps.get(steps.size() - 1), "pose");
                assertEquals(where, a.endPose().x, num(end.get(0)), 1e-9);
                assertEquals(where, a.endPose().y, num(end.get(1)), 1e-9);
            }
        }
    }

    /**
     * Situation: route 5 (GARDEN partner route), its steps only for "no tip seen", both alliances.
     * Expected: the drive along the wall to the anchor spot (tile C1, BLUE D6) and the shot from there,
     * aimed at the cell UP at the start, with the no-tip run's times and the "only if no tip" mark.
     */
    @Test
    public void gardenRouteDrawsTheNoTipDriveAndShotAtTheAnchorSpot() {
        for (Alliance alliance : Alliance.values()) {
            AutoRoute own = RouteCatalog.byId(PartnerTipRoutes.B6_GARDEN_TIP_PARK).forAlliance(alliance);
            RouteAnalysis a = RouteAnalysis.of(own, new FieldModel(), new TimingModel());
            AutoPlan p = AutoPlan.of("Auto", a, null, alliance);
            List<Map<String, Object>> steps = steps(Json.parseObject(p.plan.toJson()));
            RouteAnalysis.StepInfo shot = a.noTipVolley();
            assertNotNull(alliance + ": route 5 has a no-tip volley", shot);
            String where = "route 5 " + alliance;
            String tile = alliance == Alliance.RED ? "C1" : "D6";
            // the drive before it: a real leg (not zero length at the GARDEN) that ends at the anchor spot
            Map<String, Object> drive = steps.get(p.mainIndex(shot.index - 1));
            assertTrue(where, own.giveUpOnly(shot.index - 1));
            assertEquals(where, "drive", drive.get("kind"));
            List<Object> path = list(drive, "path");
            double x0 = num(path.get(0));
            double y0 = num(path.get(1));
            double x1 = num(path.get(path.size() - 2));
            double y1 = num(path.get(path.size() - 1));
            assertTrue(where + ": drive length " + Math.hypot(x1 - x0, y1 - y0), Math.hypot(x1 - x0, y1 - y0) > 12.0);
            assertEquals(where + ": drive ends in " + tile, tile, TileGrid.nameAt(x1, y1));
            assertTrue(where, String.valueOf(drive.get("label")).endsWith("(only if no tip)"));
            assertTrue(where, String.valueOf(drive.get("note")).startsWith("Only if no tip is seen"));
            // the shot: from the anchor spot, at the no-tip run's times
            Map<String, Object> score = steps.get(p.mainIndex(shot.index));
            assertEquals(where, "score", score.get("kind"));
            List<Object> pose = list(score, "pose");
            assertEquals(where + ": shot in " + tile, tile, TileGrid.nameAt(num(pose.get(0)), num(pose.get(1))));
            assertEquals(where, x1, num(pose.get(0)), 1e-6);
            assertEquals(where, y1, num(pose.get(1)), 1e-6);
            // the cell UP at the start (RED: the audience cell)
            assertEquals(where, a.field().initialUpSide(), shot.targetSide);
            assertEquals(where, Side.AUDIENCE, own.forAlliance(Alliance.RED).analyze().noTipVolley().targetSide);
            Point2 aim = RouteShotGeometry.aimPoint(a.field().cell(shot.targetSide));
            List<Object> target = list(score, "target");
            assertEquals(where + ": aims at the start UP cell", aim.x, num(target.get(0)), 1e-9);
            assertEquals(where + ": aims at the start UP cell", aim.y, num(target.get(1)), 1e-9);
            assertTrue(where, String.valueOf(score.get("label")).endsWith("(only if no tip)"));
            assertEquals(where, shot.endSec(), num(score.get("t1")), 1e-9);
            double giveUp = Double.NaN;
            for (RouteAnalysis.StepInfo info : a.steps()) {
                giveUp = info.step instanceof Step.WaitForTip ? a.effectiveGiveUpSec(info) : giveUp;
            }
            assertTrue(where + ": the no-tip drive starts after the give-up (s) " + giveUp, num(drive.get("t0")) >= giveUp - 1e-9);
        }
    }

    /**
     * Situation: each route step in each executor phase (BLUE). Expected: the move is current while MOVING, the action while
     * SHOOTING or STOPPED, the end step once FINISHED.
     */
    @Test
    public void progressFollowsTheExecutor() {
        // the catalog and the removed routes the tests keep (2026-12-16: no menu route has an implicit move to its first shot now)
        List<AutoRoute> routes = new ArrayList<AutoRoute>(RouteCatalog.all());
        routes.addAll(RemovedRoutes.all());
        RoutePicker picker = new RoutePicker(routes, Alliance.BLUE);
        boolean sawApproach = false;
        for (int r = 0; r < routes.size(); r++) {
            picker.select(r);
            RoutePicker.Choice c = picker.choice();
            AutoPlan p = AutoPlan.of("Auto", c.analysis, c.issues, Alliance.BLUE);
            assertEquals(-1, p.planIndex(-1, RouteExecutor.Phase.START));
            assertEquals(0, p.planIndex(0, RouteExecutor.Phase.START));
            assertEquals(p.endIndex(), p.planIndex(c.analysis.steps().size(), RouteExecutor.Phase.FINISHED));
            assertEquals(p.endIndex(), p.planIndex(1, RouteExecutor.Phase.FINISHED));
            for (RouteAnalysis.StepInfo info : c.analysis.steps()) {
                int approach = p.approachIndex(info.index);
                assertEquals(p.mainIndex(info.index), p.planIndex(info.index, RouteExecutor.Phase.SHOOTING));
                // stopped early (AUTO clock): stays on its step, not the end marker
                assertEquals(p.mainIndex(info.index), p.planIndex(info.index, RouteExecutor.Phase.STOPPED));
                RouteExecutor.Phase moving = info.collect != null ? RouteExecutor.Phase.FLOWER_LINE_UP : RouteExecutor.Phase.MOVING;
                StepKind kind = info.step.kind();
                if (approach >= 0 && (kind == StepKind.INTAKE || kind == StepKind.SHOOT)) {
                    // moving to an intake, FLOWER line-up or shooting pose: the move is current
                    assertEquals(approach, p.planIndex(info.index, moving));
                } else if (approach < 0) {
                    // no move step: the step's own marker stays current
                    assertEquals(p.mainIndex(info.index), p.planIndex(info.index, moving));
                }
                if (approach >= 0) {
                    sawApproach = true;
                }
            }
        }
        assertTrue("some route has an implicit move (approach) to a shoot, intake, or park pose", sawApproach);
    }

    /**
     * Situation: every route the checker accepts, run in the simulated world. Expected: the highlighted step only moves
     * forward, a long move to a shooting or intake pose is shown, and the end step is current at the end.
     */
    @Test
    public void progressFollowsASimulatedRun() {
        List<AutoRoute> routes = RouteCatalog.all();
        RoutePicker picker = new RoutePicker(routes, Alliance.RED);
        int runs = 0;
        for (Alliance alliance : Alliance.values()) {
            picker.setAlliance(alliance);
            for (int r = 0; r < routes.size(); r++) {
                picker.select(r);
                RoutePicker.Choice c = picker.choice();
                if (c.errors > 0) {
                    continue;   // the picker refuses it: it never runs
                }
                String where = c.route.id() + " " + alliance;
                AutoPlan p = AutoPlan.of("Auto", c.analysis, c.issues, alliance);
                RouteWorld w = new RouteWorld(c.analysis);
                w.partnerTipAt = c.route.firstTip() == FirstTip.PARTNER ? c.route.partnerTipSec() : Double.POSITIVE_INFINITY;
                java.util.Set<Integer> seen = new java.util.HashSet<Integer>();
                int last = -1;
                while (w.t < 31.0 && !w.executor.finished()) {
                    w.tick();
                    int index = p.planIndex(w.executor.stepIndex(), w.executor.phase());
                    assertTrue(where + ": progress went back from " + last + " to " + index + " at " + w.t + " s", index >= last);
                    last = index;
                    seen.add(index);
                }
                runs++;
                if (!w.executor.stoppedBy().isEmpty()) {
                    continue;
                }
                assertEquals(where + ": the end step is current once the route is over", p.endIndex(), last);
                for (RouteAnalysis.StepInfo info : c.analysis.steps()) {
                    int approach = p.approachIndex(info.index);
                    StepKind kind = info.step.kind();
                    // a long move to a shooting or intake pose; an AUTO-pose volley with no tip has no move of its own
                    // (the shooting controller drives while SHOOTING)
                    boolean solverMoves = kind == StepKind.SHOOT && info.shootPoseIsNominal && !info.tipDependent;
                    if (approach >= 0 && (kind == StepKind.SHOOT || kind == StepKind.INTAKE) && !info.skipped && !solverMoves
                            && info.approach.length() > 6.0) {
                        assertTrue(where + ": the approach drive of step " + info.index + " (" + kind + ") was current",
                                seen.contains(approach));
                    }
                }
            }
        }
        // the catalog may reach every shooting pose with DRIVE legs; the next test covers a real move
        assertTrue("some catalog route ran", runs > 0);
    }

    /**
     * Situation: a volley at a pose about 20 in from the start. Expected: the move is current while the robot drives there
     * (MOVING), then the volley.
     */
    @Test
    public void approachToAnExplicitShootingPoseIsCurrentWhileTheRobotDrivesIt() {
        AutoRoute route = AutoRoute.builder("approach_test").title("Approach test").description("d").startTile("C1")
                .start(58, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(58, 30, -90, 4).build();
        RouteAnalysis a = route.analyze();
        AutoPlan p = AutoPlan.of("Auto", a, null, Alliance.RED);
        int approach = p.approachIndex(1);
        assertTrue("the volley has an approach drive", approach >= 0);
        RouteWorld w = new RouteWorld(a);
        boolean sawApproach = false;
        boolean sawAction = false;
        while (w.t < 12.0 && !w.executor.finished()) {
            w.tick();
            int index = p.planIndex(w.executor.stepIndex(), w.executor.phase());
            if (index == approach) {
                sawApproach = true;
                assertFalse("the approach comes before the volley", sawAction);
            } else if (index == p.mainIndex(1)) {
                sawAction = true;
            }
        }
        assertTrue("the approach drive was current while the robot drove to the shooting pose", sawApproach);
        assertTrue("then the volley was current", sawAction);
    }

    /** Situation: a turn in place, a 100 in leg and a 1000 in leg. Expected: 2, 51 and MAX_POINTS points. */
    @Test
    public void legSamplingIsBounded() {
        Pose2 a = new Pose2(10, 10, 0);
        double[] shortLeg = AutoPlan.sample(DrivePath.straight(a, new Pose2(10, 10, 1)));
        assertEquals("a turn in place is still 2 points", 4, shortLeg.length);
        double[] leg = AutoPlan.sample(DrivePath.straight(a, new Pose2(110, 10, 0)));
        assertEquals("100 in every 2 in = 51 points", 102, leg.length);
        assertEquals(110.0, leg[leg.length - 2], 1e-9);
        double[] longLeg = AutoPlan.sample(DrivePath.straight(a, new Pose2(10, 10 + 1000, 0)));
        assertEquals("capped at " + AutoPlan.MAX_POINTS + " points", 2 * AutoPlan.MAX_POINTS, longLeg.length);
    }
}
