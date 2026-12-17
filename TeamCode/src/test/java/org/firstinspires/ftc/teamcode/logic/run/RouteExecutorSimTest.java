package org.firstinspires.ftc.teamcode.logic.run;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.position.PoseStore;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.FirstTip;
import org.firstinspires.ftc.teamcode.logic.routes.HeadingMode;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerRoutes;
import org.firstinspires.ftc.teamcode.logic.shooting.ScoringPlanner;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotGeometry;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotTable;

/**
 * Drives every route the checker accepts, for both alliances, with the real {@link RouteExecutor} on a simulated robot.
 * Checks: 30 s limit, G407 (max 4 POLLEN), UP cells only, field and HIVE limits, late or missing partner tip, dead camera, stuck robot.
 */
public class RouteExecutorSimTest {
    private static final double SETTLE = AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
    private static final double LIMIT = GameRules.AUTO_DURATION_SEC;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    @After
    public void clearTheStore() {
        PoseStore.clear();
    }

    private static boolean hasError(AutoRoute route) {
        for (Issue i : RouteValidator.check(route)) {
            if (i.isError()) {
                return true;
            }
        }
        return false;
    }

    /** Every catalog route (both alliances) that the route checker accepts. */
    private static List<AutoRoute> runnableRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute red : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                if (!hasError(r)) {
                    out.add(r);
                }
            }
        }
        return out;
    }

    private static RouteWorld worldFor(AutoRoute route) {
        return new RouteWorld(route.analyze());
    }

    /**
     * A world on the realistic drive (speeds that lag, as on the robot), for the whole-route timing checks: the FLOWER seating and the
     * straight collect drive in and out use robot power, whose braking eases in slowly on the ideal drive (speed jumps at once), so the
     * tight routes would only run out of time there.
     */
    private static RouteWorld realisticWorldFor(AutoRoute route) {
        RouteWorld w = worldFor(route);
        w.realisticDrive = true;
        return w;
    }

    private static String name(AutoRoute r) {
        return r.id() + "/" + r.alliance();
    }

    /** True if the drive command needs no odometry and gives zero power (the motors brake). */
    private static boolean zeroPowerWithoutOdometry(DriveCommand d) {
        return !d.needsOdometry() && d.forward == 0.0 && d.strafe == 0.0 && d.turn == 0.0;
    }

    @Test
    public void theCatalogHasRunnableRoutesOfBothFamiliesForBothAlliances() {
        boolean self = false;
        boolean partner = false;
        int red = 0;
        int blue = 0;
        for (AutoRoute r : runnableRoutes()) {
            self |= r.firstTip() == FirstTip.SELF;
            partner |= r.firstTip() == FirstTip.PARTNER;
            red += r.alliance() == Alliance.RED ? 1 : 0;
            blue += r.alliance() == Alliance.BLUE ? 1 : 0;
        }
        assertTrue("a route that we tip first with, and one that the partner tips first with, both without ERROR", self && partner);
        assertTrue(red + " red and " + blue + " blue routes", red >= 3 && red == blue);
    }

    /** What every run must satisfy, whatever the route and whatever the partner does. */
    private static void assertSafeRun(String what, RouteWorld w) {
        assertTrue(what + ": the runner is over (finished or stopped by the clock) at " + w.t + " s: " + w.lastOut.status.line(), w.executor.finished());
        assertTrue(what + ": inside the AUTO limit, ended at " + w.t, w.t <= LIMIT + 2 * RouteWorld.DT);
        assertTrue(what + ": never more than 4 POLLEN held (G407), the most was " + w.maxHeld, w.maxHeld <= GameRules.POLLEN_CAPACITY);
        // at most one loop: the intake goes off the loop after the last POLLEN that fits came in (no time for another; maxHeld checks that)
        assertEquals(what + ": the intake never ran while the robot held 4", 0.0, w.intakeOnWhenFullSec, RouteWorld.DT + 1e-9);
        assertEquals(what + ": the robot stayed on the field and out of the HIVE and the FLOWER plates; first clip " + w.firstClip, 0, w.clipTicks);
        assertEquals(what + ": no POLLEN into a cell that faces down", 0, w.shotsAtDownCell);
        assertEquals(what + ": no ball was badly aimed or too slow", 0, w.badShots);
        // One spare POLLEN of a tipping volley may enter the swinging cell (the plan counts it as spent); never more.
        assertTrue(what + ": " + w.shotsIntoSwingingCell + " balls into a swinging cell, the plan allows one per tip of ours", w.shotsIntoSwingingCell <= w.plan.tips());
        assertEquals(what + ": the runner's POLLEN count is the simulation's", w.balls, w.executor.pollenHeld());
    }

    @Test
    public void everyRunnableCatalogRouteFinishesSafelyForBothAlliances() {
        for (AutoRoute r : runnableRoutes()) {
            RouteWorld w = realisticWorldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
            w.runUntilFinished(LIMIT + 1.0);
            assertSafeRun(name(r), w);
            assertEquals(name(r) + ": the clock did not have to stop it", "", w.executor.stoppedBy());
            assertTrue(name(r) + ": no problem was recorded: " + w.executor.failures(), w.executor.failures().isEmpty());
            assertEquals(name(r) + ": took every FLOWER POLLEN the plan collects", w.plannedFlowerPollen(), w.takenFromFlowers);
            RouteAnalysis a = w.plan;
            // It ends where the plan says (within a few inches: the simulated follower stops short), parked if the plan parks.
            Pose2 planned = a.endPose();
            assertTrue(name(r) + ": ends within 5 in of the planned end " + planned + ", at " + w.pose(), w.pose().distanceTo(planned) < 5.0);
            assertTrue(name(r) + ": fired " + w.shotsFired + ", the plan fires " + a.pollenShot(), w.shotsFired <= a.pollenShot());
            // At least 3 shots, or all of them if it plans fewer (M^2 plans 2).
            assertTrue(name(r) + ": the volleys it planned happened, fired " + w.shotsFired, w.shotsFired >= Math.min(3, a.pollenShot()));
        }
    }

    /**
     * Situation: every runnable route whose SHOOT steps all name a pose inside the planner's range band, both alliances, partner tip on time.
     * Expected: every ball leaves within 1.5 in of one of those poses, turned at most 15 deg: the planner never moves the robot.
     */
    @Test
    public void aShootStepWithAPoseFiresFromThatPoseNotFromAPlannerSpot() {
        int checked = 0;
        for (AutoRoute r : runnableRoutes()) {
            List<Pose2> poses = new ArrayList<Pose2>();
            boolean allNamed = true;
            for (RouteAnalysis.StepInfo info : r.analyze().steps()) {
                if (info.step instanceof Step.Shoot && !info.skipped) {
                    Pose2 p = ((Step.Shoot) info.step).poseOrNull();
                    // A pose outside the band is left to the planner (see the partner_shoot_flower_park test below).
                    allNamed &= p != null && inPlannerBand(r, p, info.targetSide);
                    poses.add(p);
                }
            }
            if (poses.isEmpty() || !allNamed) {
                continue;
            }
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
            int seen = 0;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                if (w.shotTimes.size() > seen) {
                    seen = w.shotTimes.size();
                    Pose2 at = w.pose();
                    boolean near = false;
                    for (Pose2 p : poses) {
                        near |= at.distanceTo(p) <= AutoAimSettings.AutoShoot.ALIGN_POS_TOL_IN
                                && Math.toDegrees(Angles.distance(at.heading, p.heading)) <= BioBuzzConstants.CameraServo.LEASH_TURN_DEG;
                    }
                    assertTrue(name(r) + ": shot " + seen + " left from " + at + ", not from a route pose " + poses, near);
                    checked++;
                }
            }
        }
        assertTrue("some shots were checked: " + checked, checked > 50);
    }

    /** True if the shooting sequence keeps this route pose: its range (aimed if the turn is safe) is inside the planner's band. */
    private static boolean inPlannerBand(AutoRoute r, Pose2 p, Side target) {
        RouteWorld w = worldFor(r);
        ScoringPlanner planner = new ScoringPlanner(w.field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
        return planner.inBand(planner.standAt(p, w.field.cell(r.alliance(), target), p).rangeIn);
    }

    /**
     * Situation: partner_shoot_flower_park, both alliances, partner tip on time. Its shooting pose is about 35.5 in from the aim point, inside the band.
     * Expected: 8 shots (the 4 pre-loads, then the rear FLOWER's 4), each from a range inside the band (not 0.1 in past the shot table's end,
     * where a small camera error refuses them).
     * The robot shoots from its own pose (no step); the hold may drift a few hundredths of an inch: 0.05 in is allowed.
     */
    @Test
    public void theSecondTipTestFiresFromInsideTheRangeBand() {
        double driftIn = 0.05;     // in: hold drift allowed
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK).forAlliance(a);
            RouteWorld w = worldFor(r);
            ScoringPlanner planner = new ScoringPlanner(w.field, ScoringPlanner.Config.fromConstants(ShotTable.fromConstants()));
            w.partnerTipAt = r.partnerTipSec();
            int seen = 0;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                if (w.shotTimes.size() > seen) {
                    seen = w.shotTimes.size();
                    CellSpec cell = w.field.cell(a, w.shotSides.get(seen - 1));
                    double range = ShotGeometry.rangeTo(w.pose(), BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                            BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN, cell.originX, cell.originY);
                    assertTrue(name(r) + ": shot " + seen + " from " + range + " in",
                            planner.inBand(range - driftIn) || planner.inBand(range + driftIn));
                }
            }
            assertEquals(name(r) + ": both volleys fired", 2 * GameRules.FLOWER_POLLEN, seen);
        }
    }

    @Test
    public void theRunTakesTheTimeThePlanSaysWithinTheSlowFollowerOfTheSimulation() {
        for (AutoRoute r : runnableRoutes()) {
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
            w.runUntilFinished(LIMIT + 1.0);
            double planned = r.analyze().totalSeconds();
            double took = w.t;
            assertTrue(name(r) + ": planned " + planned + " s, took " + took + " s", took < planned * 1.6 + 2.0);
        }
    }

    private static List<AutoRoute> partnerRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute r : runnableRoutes()) {
            if (r.firstTip() == FirstTip.PARTNER) {
                out.add(r);
            }
        }
        return out;
    }

    @Test
    public void thePartnerRoutesShootOnlyAfterTheCameraHasSeenTheCellUpForTheSettleTime() {
        assertFalse(partnerRoutes().isEmpty());
        for (AutoRoute r : partnerRoutes()) {
            // The latest tip the plan promises still works; 4 s and 12 s (or the route's own assumed time, if earlier: a TEST route) are inside it.
            int planned = r.analyze().pollenShot();
            for (double tipAt : new double[] {4.0, Math.min(12.0, r.partnerTipSec())}) {
                RouteWorld w = realisticWorldFor(r);
                w.partnerTipAt = tipAt;
                w.runUntilFinished(LIMIT + 1.0);
                String what = name(r) + ", tip at " + tipAt;
                assertSafeRun(what, w);
                assertEquals(what + ": the planned POLLEN were fired", planned, w.shotTimes.size());
                for (double shot : w.shotTimes) {
                    assertTrue(what + ": a POLLEN left at " + shot + " s, before the camera could have seen the cell UP for " + SETTLE + " s after " + tipAt,
                            shot >= tipAt + SETTLE);
                }
                assertEquals(what + ": every ball into the cell that came up", planned, w.shotsIntoUpCell);
                assertFalse(what, w.executor.tipNeverConfirmed());
                assertTrue(what + ": it parked in the zone and kept its LEAVE", w.executor.failures().isEmpty());
                assertParkedInTheZone(what, w);
            }
        }
    }

    @Test
    public void aTipThatComesAfterTheGiveUpDeadlineMakesTheRobotSkipTheVolleyAndStillPark() {
        for (AutoRoute r : partnerRoutes()) {
            // A tip one second after the latest tip the route can use (each route has its own deadline), and a tip that never comes.
            // With a LATE branch (route 2) a tip after the full plan's deadline still gets a volley: its deadline is the wait's give-up.
            double deadline = r.analyze().latestPartnerTipSec();
            RouteAnalysis.StepInfo late = r.analyze().lateBranchWait();
            if (late != null) {
                deadline = ((Step.WaitForTip) late.step).giveUpSec() - AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
            }
            for (double tipAt : new double[] {deadline + 1.0, Double.POSITIVE_INFINITY}) {
                RouteWorld w = worldFor(r);
                w.partnerTipAt = tipAt;
                w.runUntilFinished(LIMIT + 1.0);
                String what = name(r) + ", tip at " + tipAt;
                assertSafeRun(what, w);
                assertTrue(what + ": the runner knows the tip was never confirmed", w.executor.tipNeverConfirmed());
                if (r.hasGiveUpOnlySteps() && Double.isInfinite(tipAt)) {
                    // route 5 with no tip at all: its 4 pre-loads go into the cell UP from the start (GardenNoTipSimTest)
                    assertEquals(what + ": the no-tip volley", GameRules.PRELOAD_POLLEN, w.shotTimes.size());
                    assertEquals(what + ": ends empty", 0, w.balls);
                } else {
                    assertEquals(what + ": no POLLEN left the robot", 0, w.shotTimes.size());
                    assertEquals(what + ": it still holds its 4 POLLEN (the volley was left out)", 4, w.balls);
                }
                assertTrue(what + ": the reason is recorded: " + w.executor.failures(), w.executor.failures().toString().contains("gave up waiting"));
                assertEquals(what + ": it did not wait past the end", "", w.executor.stoppedBy());
                assertParkedInTheZone(what, w);
            }
        }
    }

    @Test
    public void withADeadCameraTheRobotShootsNothingAtACellThatCameUpEvenThoughItReallyIsUp() {
        for (AutoRoute r : partnerRoutes()) {
            RouteWorld w = worldFor(r);
            w.partnerTipAt = 4.0;
            w.cameraAlive = false;
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", dead camera";
            assertSafeRun(what, w);
            assertEquals(what + ": no camera, no shot", 0, w.shotTimes.size());
            assertTrue(what, w.executor.tipNeverConfirmed());
            assertParkedInTheZone(what, w);
        }
    }

    @Test
    public void aCameraThatDiesAfterTheTipStopsTheVolleyAtOnce() {
        for (AutoRoute r : partnerRoutes()) {
            RouteWorld w = worldFor(r);
            w.partnerTipAt = 4.0;
            w.cameraDeadFrom = 6.0;
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", camera lost at 6 s";
            assertSafeRun(what, w);
            for (double shot : w.shotTimes) {
                assertTrue(what + ": a ball left at " + shot + " s, after the camera was gone", shot < 6.0 + RouteWorld.DT);
            }
            assertParkedInTheZone(what, w);
        }
    }

    @Test
    public void whateverTheTimeOfThePartnersTipNoPollenIsFiredBeforeTheCameraConfirmsAndTheRobotAlwaysParks() {
        for (AutoRoute r : partnerRoutes()) {
            for (double tipAt = 0.5; tipAt <= 26.0; tipAt += 2.3) {
                RouteWorld w = worldFor(r);
                w.partnerTipAt = tipAt;
                w.runUntilFinished(LIMIT + 1.0);
                String what = name(r) + ", tip at " + tipAt;
                assertSafeRun(what, w);
                Side startUp = w.field.initialUpSide(w.alliance);
                int noTipShots = 0;
                for (int k = 0; k < w.shotTimes.size(); k++) {
                    double shot = w.shotTimes.get(k);
                    if (r.hasGiveUpOnlySteps() && w.shotSides.get(k) == startUp) {
                        // route 5's no-tip volley: at the cell UP from the start, only before the partner's tip brings it down
                        assertTrue(what + ": a no-tip ball at " + shot + " before the tip", shot < tipAt);
                        noTipShots++;
                        continue;
                    }
                    assertTrue(what + ": a ball at " + shot, shot >= tipAt + SETTLE);
                }
                // whole volleys only (the route's own volley size), never more than the plan fires
                int planned = r.analyze().pollenShot();
                int volley = volleySize(r);
                int tipShots = w.shotTimes.size() - noTipShots;
                assertTrue(what + ": " + tipShots + " balls", tipShots % volley == 0 && tipShots <= planned);
                assertTrue(what + ": " + noTipShots + " no-tip balls", noTipShots <= GameRules.PRELOAD_POLLEN);
                assertParkedInTheZone(what, w);
            }
        }
    }

    /** Balls in the route's first volley: 4 for most routes, 3 for WATER BEARS. */
    private static int volleySize(AutoRoute r) {
        for (Step s : r.steps()) {
            if (s instanceof Step.Shoot) {
                return ((Step.Shoot) s).count();
            }
        }
        return 4;
    }

    /**
     * The robot ended off every wall (LEAVE) and where its plan ends: overlapping its own LOADING ZONE for a PARK route,
     * or (a HIDE twin) fully out of the zone.
     */
    private static void assertParkedInTheZone(String what, RouteWorld w) {
        Pose2 p = w.pose();
        Footprint f = Footprint.of(p);
        Rect zone = w.plan.field().ownLoadingZone();
        if (w.plan.park()) {
            assertNotNull(what + ": in the LOADING ZONE at " + p, f.clippedBounds(zone));
        } else {
            assertNull(what + ": a HIDE route ends out of the LOADING ZONE, at " + p, f.clippedBounds(zone));
        }
        Rect b = f.bounds();
        double m = AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN - 0.5;      // half an inch for the simulated follower's stopping error
        double s = w.field.size();
        assertTrue(what + ": off every wall (LEAVE) at " + p, b.minX >= m && b.minY >= m && b.maxX <= s - m && b.maxY <= s - m);
    }

    @Test
    public void aRouteWeTipFirstWithShootsItsVolleyAndTheHiveTipsOnTheThirdPollen() {
        for (AutoRoute r : runnableRoutes()) {
            if (r.firstTip() != FirstTip.SELF || r.analyze().tips() == 0) {
                continue;
            }
            RouteWorld w = worldFor(r);
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r);
            assertSafeRun(what, w);
            // "Finished" comes when the last POLLEN leaves; let the balls in the air land and the HIVE swing.
            w.runFor(w.flightSec + w.swingSec + 0.5);
            // The first volley fires 3 or 4 (4th = spare); a later volley at the cell that came up with our tip fires its own count.
            int most = 4;
            for (RouteAnalysis.StepInfo info : r.analyze().steps()) {
                if (info.step.kind() == StepKind.SHOOT && info.tipDependent) {
                    most += ((Step.Shoot) info.step).count();
                }
            }
            assertTrue(what + ": the volley happened: " + w.shotsFired, w.shotsFired >= 3 && w.shotsFired <= most);
            assertTrue(what + ": the 3rd POLLEN tipped the HIVE, so the other cell is up", w.trueUp != w.field.initialUpSide(w.alliance));
        }
    }

    @Test
    public void aTopUpVolleyFiresOnlyWhenTheFirstVolleyDidNotTipAndTheCameraStillSeesTheCellUp() {
        // no catalog route has a top-up since 2026-12-04: the removed top-up route is kept as a test route, both alliances
        List<AutoRoute> routes = new ArrayList<AutoRoute>(runnableRoutes());
        for (Alliance a : Alliance.values()) {
            routes.add(RemovedRoutes.gardenTopUpPark().forAlliance(a));
        }
        int topUps = 0;
        for (AutoRoute r : routes) {
            int wanted = 0;
            for (RouteAnalysis.StepInfo info : r.analyze().steps()) {
                if (info.step.kind() == StepKind.SHOOT && !info.tipDependent && !info.targetWasUp) {
                    wanted += ((Step.Shoot) info.step).count();
                }
            }
            if (r.firstTip() != FirstTip.SELF || wanted == 0) {
                continue;
            }
            topUps++;
            // The first volley misses the tip (the HIVE never tips): the camera still sees the cell UP, so the second volley goes into it.
            RouteWorld miss = worldFor(r);
            miss.tipAfterHits = 1000;
            miss.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", the first volley did not tip";
            assertSafeRun(what, miss);
            assertEquals(what + ": the second volley fired as well", 4 + wanted, miss.shotsFired);
            assertEquals(what + ": every ball into the cell that is up", 4 + wanted, miss.shotsIntoUpCell);
            // The first volley tips (normal case): the camera sees the cell fall, the second volley is left out, no problem recorded.
            RouteWorld tipped = worldFor(r);
            tipped.runUntilFinished(LIMIT + 1.0);
            assertSafeRun(name(r), tipped);
            assertTrue(name(r) + ": the second volley was left out: " + tipped.shotsFired, tipped.shotsFired <= 4);
            assertTrue(name(r) + ": nothing went wrong: " + tipped.executor.failures(), tipped.executor.failures().isEmpty());
            RouteWorld blind = worldFor(r);
            blind.tipAfterHits = 1000;
            blind.cameraDeadFrom = 1.0;
            blind.runUntilFinished(LIMIT + 1.0);
            assertSafeRun(name(r) + ", the camera lost at 1 s", blind);
            assertTrue(name(r) + ": no second volley without a camera: " + blind.shotsFired, blind.shotsFired <= 4);
        }
        assertTrue("the top-up route ran for both alliances", topUps >= 2);
    }

    @Test
    public void ifThePartnerTipsBeforeOurVolleyTheRobotDoesNotFireAtTheCellThatNowFacesDown() {
        for (AutoRoute r : runnableRoutes()) {
            if (r.firstTip() != FirstTip.SELF || r.analyze().tips() == 0) {
                continue;
            }
            RouteWorld w = worldFor(r);
            w.partnerTipAt = 0.8;                       // long before the first POLLEN could leave (aiming and spinning up take seconds)
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", the partner tipped at 0.8 s";
            assertTrue(what + ": finished", w.executor.finished());
            assertEquals(what + ": nothing fired at a cell that faces down", 0, w.shotsAtDownCell);
            // The first volley wants the cell that was UP, but the partner tipped it: skip it. Only a LATER volley at the OTHER cell fires.
            Side wanted = w.field.initialUpSide(w.alliance);
            int atTheCellThatIsDown = 0;
            for (Side side : w.shotSides) {
                atTheCellThatIsDown += side == wanted ? 1 : 0;
            }
            assertEquals(what + ": no POLLEN at the cell the route wants, it is down", 0, atTheCellThatIsDown);
            int allowed = 0;
            boolean first = true;
            for (RouteAnalysis.StepInfo info : w.plan.steps()) {
                if (info.step.kind() != StepKind.SHOOT) {
                    continue;
                }
                if (!first && info.targetSide == wanted.opposite()) {
                    allowed += ((Step.Shoot) info.step).count();
                }
                first = false;
            }
            assertTrue(what + ": " + w.shotTimes.size() + " POLLEN fired, the plan has " + allowed + " for a later volley at the cell that comes up", w.shotTimes.size() <= allowed);
            assertTrue(what + ": inside the field", w.clipTicks == 0);
        }
    }

    @Test
    public void theFinalPoseTheAllianceAndTheHiveBeliefAreSavedForTheTeleOp() {
        for (AutoRoute r : runnableRoutes()) {
            PoseStore.clear();
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? 4.0 : Double.POSITIVE_INFINITY;
            w.runUntilFinished(LIMIT + 1.0);
            long now = System.nanoTime();
            w.executor.saveForTeleOp(now);
            PoseStore.Snapshot s = PoseStore.load(now, AutoAimSettings.Positioning.POSE_CARRYOVER_MAX_AGE_SEC);
            assertNotNull(name(r), s);
            assertEquals(name(r), r.alliance(), s.alliance);
            assertTrue(name(r) + ": the pose the runner took last", s.pose == w.executor.poseForTeleOp());
            assertTrue(name(r) + ": where the robot is, at " + s.pose, w.pose().distanceTo(s.pose) < 0.5);
            assertEquals(name(r) + ": the belief the TeleOp starts with is the runner's", w.executor.tracker().upSide(), s.hiveUpSide);
        }
    }

    @Test
    public void theBlueRunIsTheHalfTurnOfTheRedRun() {
        for (AutoRoute red : RouteCatalog.all()) {
            AutoRoute r = red.forAlliance(Alliance.RED);
            AutoRoute b = red.forAlliance(Alliance.BLUE);
            if (hasError(r) || hasError(b)) {
                continue;
            }
            RouteWorld wr = worldFor(r);
            RouteWorld wb = worldFor(b);
            wr.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? 4.0 : Double.POSITIVE_INFINITY;
            wb.partnerTipAt = wr.partnerTipAt;
            wr.runUntilFinished(LIMIT + 1.0);
            wb.runUntilFinished(LIMIT + 1.0);
            Pose2 turned = Alliance.BLUE.fromRed(wr.pose(), FieldGeometry.SIZE_IN);
            assertEquals(red.id(), turned.x, wb.x, 1.0);
            assertEquals(red.id(), turned.y, wb.y, 1.0);
            assertEquals(red.id(), wr.shotTimes.size(), wb.shotTimes.size());
        }
    }

    private static final double[] FLOWER = {FieldGeometry.FLOWER_CENTERS_IN[0][0], FieldGeometry.FLOWER_CENTERS_IN[0][1]};

    /** Shoot 4 (tips the HIVE, the robot is empty), wait for the spill, collect the 4 POLLEN of the red-wall FLOWER with the shovel. */
    private static AutoRoute flowerRoute() {
        return AutoRoute.builder("flower_run").start(35, FRONT, -90).shootUp(4).waitSeconds(5).intakeFlower(FLOWER[0], FLOWER[1], 4).build();
    }

    /** The FLOWER collect step of a plan (index 3 in {@link #flowerRoute()}). */
    private static RouteAnalysis.StepInfo collectStep(RouteAnalysis plan) {
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            if (info.collect != null) {
                return info;
            }
        }
        throw new AssertionError("no FLOWER collect");
    }

    /**
     * Situation: an empty robot collects the red-wall FLOWER, both alliances.
     * Expected: line up, shovel out, drive in, wait, back out, in that order; the shovel is out only from the extend to the end of the
     * back-out; the robot never turns, ends at the clear pose and holds the FLOWER's 4 POLLEN (the runner counts the same).
     */
    @Test
    public void theFlowerCollectRunsInOrderAndTheRobotKeepsThePollen() {
        for (Alliance a : Alliance.values()) {
            AutoRoute route = flowerRoute().forAlliance(a);
            assertTrue("the route is valid: " + RouteValidator.check(route), RouteValidator.isRunnable(RouteValidator.check(route)));
            RouteWorld w = new RouteWorld(route.analyze());
            RouteAnalysis.StepInfo info = collectStep(w.plan);
            boolean shovelOutsideCollect = false;
            boolean shovelOutInCollect = false;
            int jogs = 0;
            boolean wasLifted = false;
            boolean liftedOutsideWait = false;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                String ph = w.lastOut.status.phase.name();
                boolean collecting = ph.equals("FLOWER_EXTEND") || ph.equals("FLOWER_DRIVE_IN") || ph.equals("FLOWER_COLLECT")
                        || ph.equals("FLOWER_BACK_OUT");
                // the shovel may also start out in the last of the line-up (seating), within 1.5 in of the spot
                boolean seatingClose = ph.equals("FLOWER_LINE_UP")
                        && w.pose().distanceTo(info.collect.spot) <= 1.5 + 0.2;
                shovelOutsideCollect |= w.lastOut.shovelOut && !collecting && !seatingClose;
                shovelOutInCollect |= w.lastOut.shovelOut && ph.equals("FLOWER_COLLECT");
                if (w.lastOut.shovelLift && !wasLifted) {
                    jogs++;
                }
                wasLifted = w.lastOut.shovelLift;
                liftedOutsideWait |= w.lastOut.shovelLift && !(ph.equals("FLOWER_COLLECT") && w.lastOut.shovelOut);
            }
            String what = "flower/" + a;
            assertTrue(what + ": finished", w.executor.finished());
            assertTrue(what + ": no failure: " + w.executor.failures(), w.executor.failures().isEmpty());
            assertEquals(what + ": no clip: " + w.firstClip, 0, w.clipTicks);
            assertEquals(what + ": 4 POLLEN came from the FLOWER", 4, w.takenFromFlowers);
            assertEquals(what + ": the robot keeps them", 4, w.balls);
            assertEquals(what + ": the runner counts what the simulation holds", w.balls, w.executor.pollenHeld());
            assertTrue(what + ": never more than 4: " + w.maxHeld, w.maxHeld <= 4);
            assertEquals(what + ": the intake never ran full where it could take more", 0.0, w.intakeOnWhenFullSec, 1e-9);
            assertTrue(what + ": the shovel was out while it waited", shovelOutInCollect);
            assertFalse(what + ": the shovel is out only during the collect", shovelOutsideCollect);
            assertEquals(what + ": the shovel jogs at the back wall", BioBuzzConstants.Shovel.COLLECT_JOG_COUNT, jogs);
            assertFalse(what + ": it jogs only in the wait at the back wall", liftedOutsideWait);
            List<RouteExecutor.Phase> p = w.phases;
            int lineUp = p.indexOf(RouteExecutor.Phase.FLOWER_LINE_UP);
            int extend = p.indexOf(RouteExecutor.Phase.FLOWER_EXTEND);
            int in = p.indexOf(RouteExecutor.Phase.FLOWER_DRIVE_IN);
            int wait = p.indexOf(RouteExecutor.Phase.FLOWER_COLLECT);
            int out = p.indexOf(RouteExecutor.Phase.FLOWER_BACK_OUT);
            assertTrue(what + ": " + p, lineUp >= 0 && lineUp < extend && extend < in && in < wait && wait < out);
            for (Pose2 at : w.collectPoses) {
                assertTrue(what + ": the robot turned during the collect: " + at,
                        Math.abs(Angles.error(at.heading, info.collect.spot.heading)) < Math.toRadians(3.0));
            }
            assertTrue(what + ": ends at the clear pose " + info.collect.clear + ", is at " + w.pose(), w.pose().distanceTo(info.collect.clear) < 1.5);
        }
    }

    /**
     * Situation: the collect on a drive with stiction (forward or sideways power under 0.1 and slow turns do not move it).
     * Expected: the straight drive in and out is robot-centric power at Shovel.COLLECT_DRIVE_POWER, it still gets in, takes the 4 POLLEN,
     * no clip.
     */
    @Test
    public void theFlowerCollectDrivesStraightWithRobotPowerEvenWithStiction() {
        for (Alliance a : Alliance.values()) {
            RouteWorld w = new RouteWorld(flowerRoute().forAlliance(a).analyze());
            w.minDrivePower = 0.1;
            w.minTurnRateRadS = 0.5;
            boolean robotPower = false;
            boolean slow = true;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                RouteExecutor.Outputs out = w.lastOut;
                if (w.executor.phase() == RouteExecutor.Phase.FLOWER_DRIVE_IN && out.drive != null) {
                    robotPower |= out.drive.kind == DriveCommand.Kind.ROBOT;
                    slow &= Math.abs(out.drive.forward) <= BioBuzzConstants.Shovel.COLLECT_DRIVE_POWER + 1e-9;
                }
            }
            String what = "flower collect with stiction/" + a;
            assertTrue(what + ": finished", w.executor.finished());
            assertTrue(what + ": robot-centric power", robotPower);
            assertTrue(what + ": at the slow collect power", slow);
            assertEquals(what + ": 4 POLLEN came from the FLOWER", 4, w.takenFromFlowers);
            assertEquals(what + ": no clip: " + w.firstClip, 0, w.clipTicks);
        }
    }

    /**
     * Situation (user, 2026-12-16): route 1 on the realistic drive, both alliances: after backing clear of a FLOWER the robot curves
     * into its next drive. Expected: the shovel stays down Shovel.AUTO_STOW_DELAY_SEC (0.5 s) more with the intake on, during the next
     * drive, then goes up; each FLOWER collected gives 4 (the rear one may be skipped for time on the slower simulated drive); no clip;
     * parked in time.
     */
    @Test
    public void inAutoTheShovelStaysDownALittleAfterTheBackOut() {
        double hold = BioBuzzConstants.Shovel.AUTO_STOW_DELAY_SEC;
        assertTrue("a short hold", hold > 0.0 && hold <= 1.0);
        for (Alliance a : Alliance.values()) {
            RouteWorld w = realisticWorldFor(RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK).forAlliance(a));
            List<Double> holds = new ArrayList<Double>();
            double since = Double.NaN;
            boolean intakeOn = true;
            boolean wasFlower = false;
            boolean creepAtCollect = false;
            boolean creepWithoutShovel = false;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                RouteExecutor.Phase ph = w.executor.phase();
                boolean flower = ph.name().startsWith("FLOWER_");
                creepAtCollect |= ph == RouteExecutor.Phase.FLOWER_COLLECT && w.lastOut.feederCreep;
                creepWithoutShovel |= w.lastOut.feederCreep && (!w.lastOut.shovelOut || w.lastOut.gateOpen || w.lastOut.feederOn);
                if (wasFlower && !flower) {
                    since = w.t;                    // the back-out is over: the next drive starts
                }
                if (!flower && !Double.isNaN(since)) {
                    if (w.lastOut.shovelOut) {
                        intakeOn &= w.lastOut.intakeOn;
                    } else {
                        holds.add(w.t - since);     // the shovel went up
                        since = Double.NaN;
                    }
                }
                wasFlower = flower;
            }
            String what = "route 1/" + a;
            assertTrue(what + ": every collect holds the shovel down: " + holds, holds.size() >= 1 && holds.size() <= 2);
            for (double s : holds) {
                assertEquals(what + ": held " + s + " s", hold, s, 2.5 * RouteWorld.DT);
            }
            assertTrue(what + ": intake on while it is held", intakeOn);
            assertTrue(what + ": the feeder creeps at the back wall (field 2026-12-16: POLLEN stuck on it)", creepAtCollect);
            assertFalse(what + ": it creeps only with the shovel out, the gate closed and no feeding", creepWithoutShovel);
            assertEquals(what + ": 4 POLLEN from each FLOWER collected", 4 * holds.size(), w.takenFromFlowers);
            assertEquals(what + ": no clip: " + w.firstClip, 0, w.clipTicks);
            assertTrue(what + ": parked in time at " + w.t, w.t <= LIMIT + 2 * RouteWorld.DT);
        }
    }

    /**
     * Situation: partner_shoot_flower_park, both alliances, and the partner never tips, so the volley is skipped and the robot still
     * holds its 4 pre-loads at the rear FLOWER.
     * Expected: the collect is skipped (G407: a FLOWER collect needs an empty robot): no shovel, no POLLEN taken, still 4, and it parks.
     */
    @Test
    public void aRobotThatStillHoldsPollenSkipsTheFlowerCollect() {
        for (Alliance a : Alliance.values()) {
            AutoRoute r = RouteCatalog.byId(FlowerRoutes.PARTNER_FLOWER_PARK).forAlliance(a);
            RouteWorld w = worldFor(r);
            w.partnerTipAt = Double.POSITIVE_INFINITY;
            boolean shovel = false;
            while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
                w.tick();
                shovel |= w.lastOut.shovelOut;
            }
            String what = name(r) + ", no tip";
            assertSafeRun(what, w);
            assertEquals(what + ": the volley was left out", 0, w.shotTimes.size());
            assertFalse(what + ": the shovel never went out", shovel);
            assertFalse(what + ": " + w.phases, w.phases.contains(RouteExecutor.Phase.FLOWER_EXTEND));
            assertEquals(what + ": no FLOWER POLLEN taken", 0, w.takenFromFlowers);
            assertEquals(what + ": the robot still holds its 4", 4, w.balls);
            assertEquals(4, w.executor.pollenHeld());
            assertTrue(what + ": the skip is recorded: " + w.executor.failures(), w.executor.failures().toString().contains("needs an empty robot"));
            assertParkedInTheZone(what, w);
        }
    }

    /**
     * Situation: the robot is blocked for good while it backs out of the FLOWER. Expected: the stuck back-out is recorded once, the
     * robot keeps backing out (the next step never starts with the shovel inside the FLOWER), the shovel stays out, and the runner still
     * counts the 4 POLLEN it collected. The AUTO clock stops it.
     */
    @Test
    public void aStuckBackOutKeepsBackingOutAndKeepsTheShovelOutUntilClear() {
        RouteWorld w = new RouteWorld(flowerRoute().analyze());
        while (w.t < LIMIT && w.executor.phase() != RouteExecutor.Phase.FLOWER_BACK_OUT) {
            w.tick();
        }
        assertEquals(RouteExecutor.Phase.FLOWER_BACK_OUT, w.executor.phase());
        w.frozen = true;
        boolean stowedEarly = false;
        boolean leftBackOut = false;
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            stowedEarly |= !w.lastOut.shovelOut;
            leftBackOut |= !w.executor.finished() && w.executor.phase() != RouteExecutor.Phase.FLOWER_BACK_OUT;
        }
        String failures = w.executor.failures().toString();
        assertTrue("the failure is recorded: " + failures, failures.contains("stuck backing out"));
        assertEquals("recorded once: " + failures, failures.indexOf("stuck backing out"), failures.lastIndexOf("stuck backing out"));
        assertTrue("the clock stopped it: " + w.executor.stoppedBy(), w.executor.stoppedBy().contains("clock"));
        assertFalse("it kept backing out until the clock stopped it", leftBackOut);
        assertFalse("the shovel stayed out: the robot never got clear", stowedEarly);
        assertEquals(4, w.executor.pollenHeld());
    }

    /**
     * Situation: the robot catches on something for 1 s while it backs out, then comes free. Expected: it keeps backing out, gets
     * clear, and only then the step ends (the shovel stows) and the route goes on; no clip.
     */
    @Test
    public void aShortCatchWhileBackingOutStillEndsClearOfTheFlower() {
        RouteWorld w = new RouteWorld(flowerRoute().analyze());
        RouteAnalysis.StepInfo info = collectStep(w.plan);
        while (w.t < LIMIT && w.executor.phase() != RouteExecutor.Phase.FLOWER_BACK_OUT) {
            w.tick();
        }
        w.frozen = true;
        w.runFor(1.0);
        w.frozen = false;
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
        }
        double gap = org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect.gapIn(w.plan.field(), info.collect.flower, w.pose(),
                BioBuzzConstants.Robot.FRONT_EXTENT_IN, FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN);
        assertTrue("finished before the clock: " + w.executor.stoppedBy(), w.executor.finished() && w.executor.stoppedBy().isEmpty());
        assertTrue("the catch is recorded: " + w.executor.failures(), w.executor.failures().toString().contains("stuck backing out"));
        assertTrue("ended clear of the FLOWER (gap " + gap + " in)", gap >= BioBuzzConstants.Shovel.CLEAR_BEFORE_STOW_IN - 1e-6);
        assertFalse("the shovel stowed once clear", w.lastOut.shovelOut);
        assertEquals("no clip: " + w.firstClip, 0, w.clipTicks);
        assertEquals(4, w.executor.pollenHeld());
    }

    /**
     * Runs {@code w} until the move to the collect spot is within {@code in} inches of the spot, then puts the robot {@code in} inches
     * straight behind the spot, turned to it, and holds it still there.
     */
    private static void stopShortOfTheCollectSpot(RouteWorld w, RouteAnalysis.StepInfo info, double in) {
        Pose2 spot = info.collect.spot;
        while (w.t < LIMIT && !(w.executor.phase() == RouteExecutor.Phase.FLOWER_LINE_UP && w.pose().distanceTo(spot) <= in)) {
            w.tick();
        }
        assertEquals(RouteExecutor.Phase.FLOWER_LINE_UP, w.executor.phase());
        w.x = spot.x - in * Math.cos(spot.heading);
        w.y = spot.y - in * Math.sin(spot.heading);
        w.heading = spot.heading;
        w.frozen = true;
    }

    /** Ticks {@code w} until the runner starts seating on the collect spot. */
    private static void runUntilSeating(RouteWorld w) {
        while (w.t < LIMIT && !w.executor.finished() && !w.lastOut.status.doing.startsWith("seating")) {
            w.tick();
        }
    }

    /**
     * Situation: the move to the collect spot comes to rest 2.5 in short (like Pedro's hold stopping close by); the robot can move
     * again once the seating starts. Expected: stopped close by counts as arrived, the seating slides it onto the spot, the shovel goes
     * out and the 4 POLLEN are collected; no failure.
     */
    @Test
    public void aMoveThatStopsShortOfTheCollectSpotStillSeatsAndCollects() {
        for (Alliance a : Alliance.values()) {
            RouteWorld w = new RouteWorld(flowerRoute().forAlliance(a).analyze());
            stopShortOfTheCollectSpot(w, collectStep(w.plan), 2.5);
            runUntilSeating(w);
            w.frozen = false;
            w.runUntilFinished(LIMIT + 1.0);
            String what = "stopped short/" + a;
            assertTrue(what + ": no failure: " + w.executor.failures(), w.executor.failures().isEmpty());
            assertTrue(what + ": " + w.phases, w.phases.contains(RouteExecutor.Phase.FLOWER_EXTEND));
            assertEquals(what + ": 4 POLLEN came from the FLOWER", 4, w.takenFromFlowers);
            assertEquals(what + ": no clip: " + w.firstClip, 0, w.clipTicks);
        }
    }

    /**
     * Situation: the robot stops 2.5 in short of the collect spot and stays stuck there through the seating.
     * Expected: the check after the seating skips the collect: the shovel never goes out, nothing is collected, and the reason is
     * recorded.
     */
    @Test
    public void aRobotStillOffTheSpotAfterSeatingNeverPutsTheShovelOut() {
        RouteWorld w = new RouteWorld(flowerRoute().analyze());
        stopShortOfTheCollectSpot(w, collectStep(w.plan), 2.5);
        boolean shovel = false;
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            shovel |= w.lastOut.shovelOut;
        }
        String failures = w.executor.failures().toString();
        assertTrue("the skip is recorded: " + failures, failures.contains("not on the FLOWER collect spot after seating"));
        assertFalse("the shovel never went out", shovel);
        assertFalse(w.phases.toString(), w.phases.contains(RouteExecutor.Phase.FLOWER_EXTEND));
        assertEquals("nothing collected", 0, w.takenFromFlowers);
        assertEquals(0, w.executor.pollenHeld());
    }

    /**
     * Situation: the robot is stuck far from the collect spot (more than ARRIVE_LOOSE_IN) for the whole move.
     * Expected: the move gives up in time, the collect is skipped with its reason, and the shovel never goes out.
     */
    @Test
    public void aRobotThatCannotReachTheCollectSpotSkipsTheCollect() {
        RouteWorld w = new RouteWorld(flowerRoute().analyze());
        RouteAnalysis.StepInfo info = collectStep(w.plan);
        while (w.t < LIMIT && w.executor.phase() != RouteExecutor.Phase.FLOWER_LINE_UP) {
            w.tick();
        }
        assertTrue("test premise: far from the spot", w.pose().distanceTo(info.collect.spot) > AutoPlanning.Run.ARRIVE_LOOSE_IN);
        w.frozen = true;
        boolean shovel = false;
        while (w.t < LIMIT + 1.0 && !w.executor.finished()) {
            w.tick();
            shovel |= w.lastOut.shovelOut;
        }
        String failures = w.executor.failures().toString();
        assertTrue("finished before the clock: " + w.executor.stoppedBy(), w.executor.finished() && w.executor.stoppedBy().isEmpty());
        assertTrue("the skip is recorded: " + failures, failures.contains("could not reach the FLOWER collect spot"));
        assertFalse("the shovel never went out", shovel);
        assertEquals("nothing collected", 0, w.takenFromFlowers);
    }

    /**
     * Situation: the robot slips 2 in toward the FLOWER while the shovel goes out, so the drive in starts 2 in closer than planned.
     * Expected: the drive in still ends at the planned depth (front at the plate edge), not 6 in from where it started; the wedge tips
     * never go over the plate (one 20 ms loop of travel at most).
     */
    @Test
    public void theDriveInEndsAtThePlateEdgeEvenIfItStartsCloser() {
        RouteWorld w = new RouteWorld(flowerRoute().analyze());
        RouteAnalysis.StepInfo info = collectStep(w.plan);
        while (w.t < LIMIT && w.executor.phase() != RouteExecutor.Phase.FLOWER_EXTEND) {
            w.tick();
        }
        w.x += 2.0 * Math.cos(w.heading);
        w.y += 2.0 * Math.sin(w.heading);
        w.frozen = true;        // stays 2 in closer while the shovel goes out
        while (w.t < LIMIT && w.executor.phase() == RouteExecutor.Phase.FLOWER_EXTEND) {
            w.tick();
        }
        w.frozen = false;
        w.collectPoses.clear();
        while (w.t < LIMIT && w.executor.phase() != RouteExecutor.Phase.FLOWER_BACK_OUT) {
            w.tick();
        }
        double worst = Double.POSITIVE_INFINITY;
        for (Pose2 at : w.collectPoses) {
            worst = Math.min(worst, org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect.gapIn(w.plan.field(), info.collect.flower, at,
                    BioBuzzConstants.Robot.FRONT_EXTENT_IN, FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN));
        }
        assertTrue("the wedge tips went " + (-worst) + " in over the plate", worst >= -0.3);
    }

    @Test
    public void aRobotThatIsStuckGivesUpOnEachMoveRecordsWhyAndIsStoppedByTheClockNeverFiringBlind() {
        for (AutoRoute r : runnableRoutes()) {
            if (r.alliance() != Alliance.RED) {
                continue;
            }
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? 4.0 : Double.POSITIVE_INFINITY;
            w.frozen = true;
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", stuck";
            assertTrue(what + ": over (finished or stopped by the clock)", w.executor.finished());
            assertTrue(what + ": inside the AUTO limit " + w.t, w.t <= LIMIT + 2 * RouteWorld.DT);
            assertEquals(what, 0, w.shotsAtDownCell);
            assertTrue(what + ": never more than 4", w.maxHeld <= 4);
            // A stuck robot never arrives; each give-up is recorded with its reason (a route that only shoots has none).
            boolean hasAMove = false;
            for (Step s : r.steps()) {
                hasAMove |= s.kind() == StepKind.DRIVE || s.kind() == StepKind.INTAKE || s.kind() == StepKind.PARK;
            }
            if (hasAMove) {
                assertFalse(what + ": the problems are recorded", w.executor.failures().isEmpty());
            }
        }
    }

    @Test
    public void aRouteThatWouldTakeAFifthPollenTakesNone() {
        // The robot holds 4 and shoots nothing: it must not touch the GARDEN (G407). The checker flags it; the runner is the last net.
        AutoRoute r = AutoRoute.builder("fifth").start(35, FRONT, -90)
                .intakeGarden(5.7, 1.4, 9.0, FRONT + 0.8, -90, 3).build();
        RouteWorld w = worldFor(r);
        w.runUntilFinished(LIMIT + 1.0);
        assertTrue(w.executor.finished());
        assertEquals(0, w.takenFromGarden);
        assertEquals(4, w.maxHeld);
        assertEquals(4, w.executor.pollenHeld());
        assertTrue(w.executor.failures().toString(), w.executor.failures().toString().contains("holds 4"));
    }

    @Test
    public void aRouteLongerThanTheAutoIsStoppedByTheClockAndEverythingIsSwitchedOff() {
        AutoRoute r = AutoRoute.builder("long").start(35, FRONT, -90).shootUp(4).waitSeconds(60).build();
        RouteWorld w = worldFor(r);
        w.runUntilFinished(LIMIT + 5.0);
        assertTrue(w.executor.finished());
        assertTrue("stopped by the clock: " + w.executor.stoppedBy(), w.executor.stoppedBy().contains("clock"));
        assertEquals("it stopped at the AUTO limit, not later", LIMIT, w.t, 2 * RouteWorld.DT);
        RouteExecutor.Outputs out = w.lastOut;
        assertEquals(0.0, out.flywheelTps, 0.0);
        assertFalse(out.feederOn);
        assertFalse(out.intakeOn);
        assertTrue(out.finished);
        assertEquals("the drive only holds", DriveCommand.Kind.HOLD, out.drive.kind);
        w.runFor(1.0);
        assertEquals(0.0, w.lastOut.flywheelTps, 0.0);
        assertFalse(w.lastOut.feederOn);
    }

    /**
     * Situation: the wall shoot-and-park route; the robot was set down 3 degrees off, but the odometry is told the planned heading (so
     * every pose-based check believes it is aimed). The camera sees the UP cell.
     * Expected: the camera turns the robot onto the cell (a ROBOT drive command), the true aim error ends small, no ball is badly aimed.
     */
    @Test
    public void inAutonomousTheCameraTurnsARobotThatWasSetDownCrookedOntoTheCell() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        RouteWorld w = worldFor(r);
        w.odoHeadingErrorRad = Math.toRadians(3.0);
        double worstAimWhileFeedingDeg = 0.0;
        CellSpec cell = w.field.cell(r.alliance(), w.trueUp);
        while (!w.executor.finished() && w.t < LIMIT + 5.0) {
            w.tick();
            if (w.lastOut.feederOn) {
                double aim = Math.toDegrees(Math.abs(ShotGeometry.aimError(w.pose(), BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                        BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN, cell.originX, cell.originY)));
                worstAimWhileFeedingDeg = Math.max(worstAimWhileFeedingDeg, aim);
            }
        }
        assertTrue("the camera steered the aim", w.cameraSteered);
        assertTrue("shots were fired", w.shotTimes.size() >= 3);
        assertEquals("no badly aimed ball", 0, w.badShots);
        assertTrue("true aim error while feeding was " + worstAimWhileFeedingDeg + " deg (the robot started 3 deg off)",
                worstAimWhileFeedingDeg <= AutoAimSettings.AutoShoot.ALIGN_HEADING_TOL_DEG);
    }

    @Test
    public void theFirstLoopOnlySetsThePoseAndTheStartStepIsNeverRunTwice() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        RouteAnalysis plan = r.analyze();
        RouteExecutor ex = new RouteExecutor(plan);
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.pose = new Pose2(0, 0, 0);               // garbage: the odometry has not been told yet
        in.nowSec = 0.02;
        RouteExecutor.Outputs first = ex.update(in);
        assertNotNull(first.setPose);
        assertEquals(r.startPose().x, first.setPose.x, 1e-9);
        // START sends zero power: Pedro must not run a hold against the Pinpoint's old reading.
        assertTrue("zero power at START: " + first.drive, zeroPowerWithoutOdometry(first.drive));
        assertFalse(first.finished);
        assertEquals("the first loop is the START step", 1, first.status.stepNumber);
        assertEquals(4, first.status.pollenHeld);
        in.pose = r.startPose();
        in.nowSec = 0.04;
        RouteExecutor.Outputs second = ex.update(in);
        assertNull(second.setPose);
        assertTrue(second.status.stepNumber >= 2);
    }

    @Test
    public void theStatusSaysWhichStepWhatItDoesHowManyPollenAndHowMuchTimeIsLeft() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        RouteWorld w = worldFor(r);
        w.runFor(3.0);
        RouteExecutor.Status s = w.lastOut.status;
        assertEquals(r.size(), s.stepCount);
        assertTrue(s.stepNumber >= 2 && s.stepNumber <= s.stepCount);
        assertTrue(s.pollenHeld >= 0 && s.pollenHeld <= 4);
        assertEquals(LIMIT - w.t, s.timeLeftSec, 2 * RouteWorld.DT);
        assertFalse(s.doing.isEmpty());
        assertTrue(s.line(), s.line().contains("step " + s.stepNumber + "/" + s.stepCount) && s.line().contains("POLLEN") && s.line().contains("s left"));
    }

    @Test
    public void aRouteThatNeedsNoCameraStillShootsItsFirstVolleyAndParksWithoutOne() {
        for (AutoRoute r : runnableRoutes()) {
            if (r.firstTip() != FirstTip.SELF || r.analyze().pollenShot() == 0) {
                continue;
            }
            RouteWorld w = worldFor(r);
            w.cameraAlive = false;
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", dead camera";
            assertSafeRun(what, w);
            assertTrue(what + ": the volley at the cell that is up from the start needs no camera: " + w.shotsFired, w.shotsFired >= 3);
            assertEquals(what, "", w.executor.stoppedBy());
            if (r.analyze().dependsOnTipConfirmation()) {
                // A later volley at the cell that came up with our own tip needs the camera: with none it is left out.
                assertTrue(what + ": the volley that needs a camera was left out", w.executor.tipNeverConfirmed());
                assertTrue(what + ": only the first volley was fired: " + w.shotsFired, w.shotsFired <= 4);
            } else {
                assertFalse(what + ": nothing was left out for want of a tip", w.executor.tipNeverConfirmed());
            }
        }
    }

    @Test
    public void aCameraThatWorksButSeesNoTagsStillLetsTheFirstVolleyGoAfterTheWaitAndNeverFlipsTheBelief() {
        // route 1 (its rear volley needs the camera, so it is left out) and the old one-volley route 5 (kept in RemovedRoutes)
        String[] ids = {FlowerRoutes.FLOWER_COLLECT_PARK, RemovedRoutes.GARDEN_THREE};
        for (String id : ids) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = RemovedRoutes.byId(id).forAlliance(a);
                RouteWorld w = worldFor(r);
                w.dropoutRate = 1.0;                      // the camera is healthy (status OK) but never sees a tag
                w.runUntilFinished(LIMIT + 1.0);
                String what = name(r) + ", camera OK but blind";
                assertTrue(what + ": finished", w.executor.finished());
                assertEquals(what + ": no POLLEN into a cell that faces down", 0, w.shotsAtDownCell);
                assertTrue(what + ": the first volley was fired: " + w.shotsFired + " " + w.executor.failures(), w.shotsFired >= 3);
                assertTrue(what + ": it waited the unseen time before the first POLLEN: " + w.shotTimes.get(0),
                        w.shotTimes.get(0) >= AutoAimSettings.AutoShoot.HIVE_UNSEEN_FLIP_SEC);
                assertEquals(what + ": the belief was never flipped", 0, w.executor.tracker().changeCount());
                for (RouteExecutor.Event e : w.executor.events()) {
                    assertFalse(what + ": a false claim in the log: " + e.text, e.text.contains("saw the HIVE tip") || e.text.contains("changed its mind"));
                }
            }
        }
    }

    @Test
    public void aRunnerThatLosesTheOdometryStopsEverythingAndSaysWhy() {
        RouteExecutor ex = new RouteExecutor(RemovedRoutes.wallShootPark().analyze());
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.pose = RemovedRoutes.wallShootPark().startPose();
        in.nowSec = 0.02;
        ex.update(in);
        in.nowSec = 0.04;
        in.pose = null;
        RouteExecutor.Outputs out = ex.update(in);
        assertTrue(out.finished);
        assertTrue(ex.stoppedBy(), ex.stoppedBy().contains("odometry"));
        assertEquals(0.0, out.flywheelTps, 0.0);
        assertFalse(out.feederOn || out.intakeOn);
        assertTrue("zero power, no hold: " + out.drive, zeroPowerWithoutOdometry(out.drive));
    }

    /**
     * Situation: the Pinpoint's I2C cable is loose from the start but its status still says READY; its pose stays (0, 0, 0).
     * Expected: the robot only holds where the odometry says it is (Pedro sees no error, so no motion), then stops with the reason
     * and zero drive power (no hold on the bad pose). Before: the route drove from the believed (0, 0) at path speed into walls
     * (the "strafing ran away" robot day).
     */
    @Test
    public void anOdometryThatNeverShowsTheStartPoseStopsTheRobotBeforeItMoves() {
        for (AutoRoute r : runnableRoutes()) {
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? 4.0 : Double.POSITIVE_INFINITY;
            w.odometryDeadFrom = 0.0;
            w.deadOdometryFault = "";
            w.tick();                                   // START: sets the pose (the dead Pinpoint ignores it)
            while (!w.executor.finished() && w.t < LIMIT) {
                w.tick();
                DriveCommand d = w.lastOut.drive;
                if (w.executor.finished()) {
                    assertTrue(name(r) + ": zero power once stopped: " + d, zeroPowerWithoutOdometry(d));
                } else {
                    assertTrue(name(r) + ": zero power while waiting for the start pose: " + d, zeroPowerWithoutOdometry(d));
                }
                assertFalse(name(r) + ": nothing fed", w.lastOut.feederOn || w.lastOut.intakeOn);
            }
            assertTrue(name(r) + ": stopped: " + w.executor.stoppedBy(), w.executor.stoppedBy().contains("start pose"));
            assertTrue(name(r) + ": stopped soon, at " + w.t, w.t <= AutoPlanning.Run.START_POSE_CONFIRM_SEC + 3 * RouteWorld.DT);
            assertEquals(name(r) + ": nothing was fired", 0, w.shotsFired);
            w.runFor(0.5);
            assertTrue(name(r) + ": still zero power: " + w.lastOut.drive, zeroPowerWithoutOdometry(w.lastOut.drive));
            w.executor.saveForTeleOp(0L);
            assertNull(name(r) + ": no dead-odometry pose for the TeleOp", PoseStore.load(0L, 1.0).pose);
            assertEquals(r.alliance(), PoseStore.load(0L, 1.0).alliance);
        }
    }

    /**
     * Situation: the Pinpoint's I2C cable comes loose 3 s into the route (or half way, if shorter) for good: its pose freezes,
     * its status says FAULT_BAD_READ.
     * Expected: after ODOMETRY_FAULT_LOOPS bad loops in a row the route stops for good: zero drive power (never a hold on the
     * frozen pose), no new leg or other command that needs the odometry, nothing fed, flywheel idle, no pose for the TeleOp.
     */
    @Test
    public void aLastingPinpointFaultStopsTheRouteForGood() {
        int loops = AutoPlanning.Run.ODOMETRY_FAULT_LOOPS;
        for (AutoRoute r : runnableRoutes()) {
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? 4.0 : Double.POSITIVE_INFINITY;
            double deadAt = Math.min(3.0, r.analyze().totalSeconds() / 2.0);
            w.odometryDeadFrom = deadAt;
            String what = name(r) + ", Pinpoint dead at " + deadAt + " s";
            w.runUntilFinished(LIMIT + 1.0);
            assertTrue(what + ": stopped by the fault: " + w.executor.stoppedBy(), w.executor.stoppedBy().contains("FAULT_BAD_READ"));
            assertTrue(what + ": not before " + loops + " bad loops, at " + w.t, w.t >= deadAt + (loops - 1) * RouteWorld.DT - 1e-9);
            assertTrue(what + ": right after " + loops + " bad loops, at " + w.t, w.t <= deadAt + loops * RouteWorld.DT + 1e-9);
            int legs = w.legsFollowed.size();
            int shots = w.shotsFired;
            Pose2 stillAt = w.pose();
            for (int i = 0; i < 100; i++) {
                assertTrue(what + ": zero power, nothing that needs the odometry: " + w.lastOut.drive, zeroPowerWithoutOdometry(w.lastOut.drive));
                assertFalse(what + ": nothing fed", w.lastOut.feederOn || w.lastOut.intakeOn);
                assertEquals(what + ": flywheel idle", BioBuzzConstants.Shooter.FLYWHEEL_IDLE_TPS, w.lastOut.flywheelTps, 0.0);
                w.tick();
            }
            assertEquals(what + ": no new leg", legs, w.legsFollowed.size());
            assertEquals(what + ": no shot after the stop", shots, w.shotsFired);
            assertEquals(what + ": the robot does not move", 0.0, w.pose().distanceTo(stillAt), 1e-9);
            w.executor.saveForTeleOp(0L);
            assertNull(what + ": no dead-odometry pose for the TeleOp", PoseStore.load(0L, 1.0).pose);
        }
    }

    /**
     * Situation: the Pinpoint is not READY for 0.5 s (longer than ODOMETRY_FAULT_LOOPS loops), then READY again.
     * Expected: the route stopped for good: no going on when READY comes back, still zero drive power, no new leg, nothing fed,
     * no pose for the TeleOp.
     */
    @Test
    public void aPinpointThatIsReadyAgainAfterTheStopStaysStopped() {
        for (AutoRoute r : runnableRoutes()) {
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
            double deadAt = Math.min(3.0, r.analyze().totalSeconds() / 2.0);
            w.odometryDeadFrom = deadAt;
            w.odometryDeadUntil = deadAt + 0.5;
            String what = name(r) + ", Pinpoint glitch at " + deadAt + " s";
            w.runUntilFinished(LIMIT + 1.0);
            assertTrue(what + ": stopped by the fault: " + w.executor.stoppedBy(), w.executor.stoppedBy().contains("FAULT_BAD_READ"));
            int legs = w.legsFollowed.size();
            int shots = w.shotsFired;
            w.runFor(2.0);                              // READY again after 0.5 s
            assertTrue(what + ": still zero power: " + w.lastOut.drive, zeroPowerWithoutOdometry(w.lastOut.drive));
            assertFalse(what + ": nothing fed", w.lastOut.feederOn || w.lastOut.intakeOn);
            assertEquals(what + ": no new leg", legs, w.legsFollowed.size());
            assertEquals(what + ": no shot after the stop", shots, w.shotsFired);
            w.executor.saveForTeleOp(0L);
            assertNull(what + ": no pose for the TeleOp", PoseStore.load(0L, 1.0).pose);
        }
    }

    /**
     * Situation: good odometry, then one bad Pinpoint read on the last loop before STOP (too few to stop the route).
     * Expected: no pose for the TeleOp, since the last loop was not READY. After one READY loop the pose the runner took is
     * saved again.
     */
    @Test
    public void aFaultOnTheLastLoopBeforeStopSavesNoPose() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        RouteExecutor ex = new RouteExecutor(r.analyze());
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.pose = r.startPose();
        int i = 1;
        for (; i <= 25; i++) {                          // 0.5 s of READY loops
            in.nowSec = i * RouteWorld.DT;
            ex.update(in);
        }
        ex.saveForTeleOp(0L);
        assertNotNull("READY: the pose is saved", PoseStore.load(0L, 1.0).pose);
        assertEquals(0.0, PoseStore.load(0L, 1.0).pose.distanceTo(r.startPose()), 1e-9);

        in.nowSec = i++ * RouteWorld.DT;
        in.odometryFault = "Pinpoint FAULT_BAD_READ";
        ex.update(in);
        assertEquals("one bad read does not stop the route", "", ex.stoppedBy());
        ex.saveForTeleOp(0L);
        assertNull("the last loop was not READY: no pose", PoseStore.load(0L, 1.0).pose);
        assertEquals("the alliance still carries over", r.alliance(), PoseStore.load(0L, 1.0).alliance);

        in.nowSec = i * RouteWorld.DT;
        in.odometryFault = "";
        ex.update(in);
        ex.saveForTeleOp(0L);
        assertNotNull("READY again: the pose is saved", PoseStore.load(0L, 1.0).pose);
    }

    /**
     * Situation: the Pinpoint goes bad 2 loops before the AUTO clock stop (a 1 s clock here, so the route is still running).
     * Expected: the clock stops the route; no pose is saved while the fault count is not cleared; once the fault lasts
     * ODOMETRY_FAULT_LOOPS loops the drive gets zero power (no hold on the bad pose) and still no pose.
     */
    @Test
    public void aFaultJustBeforeTheClockStopSavesNoPoseAndEndsWithZeroPower() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.clockStopSec = 1.0;
        cfg.odometryFaultLoops = 5;
        double faultFrom = cfg.clockStopSec - 2.5 * RouteWorld.DT;   // s
        RouteExecutor ex = new RouteExecutor(r.analyze(), cfg);
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.pose = r.startPose();
        RouteExecutor.Outputs out = null;
        for (int i = 1; i * RouteWorld.DT < 2.0; i++) {
            in.nowSec = i * RouteWorld.DT;
            in.odometryFault = in.nowSec >= faultFrom ? "Pinpoint FAULT_BAD_READ" : "";
            out = ex.update(in);
            if (in.nowSec >= faultFrom) {
                ex.saveForTeleOp(0L);
                assertNull("no pose while the fault is not cleared, at " + in.nowSec, PoseStore.load(0L, 1.0).pose);
            }
            if (in.nowSec >= faultFrom + cfg.odometryFaultLoops * RouteWorld.DT) {
                assertTrue("zero power at " + in.nowSec + ": " + out.drive, zeroPowerWithoutOdometry(out.drive));
                assertFalse("nothing fed", out.feederOn || out.intakeOn);
            }
        }
        assertTrue(ex.stoppedBy(), ex.stoppedBy().contains("AUTO clock"));
        assertTrue("zero power after the stop: " + out.drive, zeroPowerWithoutOdometry(out.drive));
    }

    /**
     * Situation: the AUTO clock stops a run with good odometry; later the Pinpoint goes bad.
     * Expected: the stop pose is held while the odometry is good; once it is not READY for ODOMETRY_FAULT_LOOPS loops: zero power
     * and no pose for the TeleOp.
     */
    @Test
    public void aPinpointThatGoesBadAfterTheStopIsNotHeldOn() {
        AutoRoute r = RemovedRoutes.wallShootPark();
        RouteExecutor.Config cfg = RouteExecutor.Config.fromConstants();
        cfg.clockStopSec = 1.0;
        double faultFrom = 1.5;                     // s, after the clock stop
        RouteExecutor ex = new RouteExecutor(r.analyze(), cfg);
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.pose = r.startPose();
        for (int i = 1; i * RouteWorld.DT < 2.0; i++) {
            in.nowSec = i * RouteWorld.DT;
            in.odometryFault = in.nowSec >= faultFrom ? "Pinpoint FAULT_BAD_READ" : "";
            RouteExecutor.Outputs out = ex.update(in);
            if (in.nowSec > cfg.clockStopSec && in.nowSec < faultFrom) {
                assertEquals("good odometry: holds the stop pose at " + in.nowSec, DriveCommand.Kind.HOLD, out.drive.kind);
            }
            if (in.nowSec >= faultFrom + cfg.odometryFaultLoops * RouteWorld.DT) {
                assertTrue("zero power at " + in.nowSec + ": " + out.drive, zeroPowerWithoutOdometry(out.drive));
            }
        }
        assertTrue(ex.stoppedBy(), ex.stoppedBy().contains("AUTO clock"));
        ex.saveForTeleOp(0L);
        assertNull("no pose for the TeleOp", PoseStore.load(0L, 1.0).pose);
    }

    /** Situation: a healthy Pinpoint with one bad read every 10 loops. Expected: no false stop; every route still finishes cleanly. */
    @Test
    public void oneBadPinpointReadNowAndThenDoesNotStopTheRoute() {
        for (AutoRoute r : runnableRoutes()) {
            RouteWorld w = realisticWorldFor(r);
            w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
            w.badReadEvery = 10;
            w.runUntilFinished(LIMIT + 1.0);
            assertSafeRun(name(r) + ", a bad read every 10 loops", w);
            assertEquals(name(r) + ": not stopped", "", w.executor.stoppedBy());
            assertTrue(name(r) + ": no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
            assertEquals(name(r) + ": took every FLOWER POLLEN the plan collects", w.plannedFlowerPollen(), w.takenFromFlowers);
            assertTrue(name(r) + ": the route finished", w.executor.finished());
        }
    }

    /**
     * Situation: the partner tips just before the latest time the route can use, and every volley is slow (a weak flywheel that
     * spins up late, and the feeder needs 1 s per ball).
     * Expected: the robot still parks before 30 s (a slow volley is cut at the latest time that still fits the rest of the route).
     * A route whose volley tips the HIVE itself keeps shooting until the tip's POLLEN are out (only the 30 s clock stops it).
     * Before: only the 12 s step time-out cut it, the 30 s clock stopped the robot at the shot pose, PARK and LEAVE were lost.
     */
    @Test
    public void aSlowVolleyAfterALateTipIsCutSoTheRobotStillParks() {
        assertFalse(partnerRoutes().isEmpty());
        int parked = 0;
        for (AutoRoute r : partnerRoutes()) {
            RouteWorld w = worldFor(r);
            w.partnerTipAt = r.analyze().latestPartnerTipSec() - 0.3;
            w.flyMaxFrac = 0.95;
            w.feedSecPerBall = 1.0;
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", late tip and slow volley";
            // Not assertSafeRun: after a cut volley a FLOWER pick-up counts POLLEN by its plan, not by a sensor (a separate topic).
            assertTrue(what + ": over at " + w.t, w.executor.finished() && w.t <= LIMIT + 2 * RouteWorld.DT);
            assertTrue(what + ": never more than 4 POLLEN held (G407), the most was " + w.maxHeld, w.maxHeld <= GameRules.POLLEN_CAPACITY);
            assertEquals(what + ": no POLLEN into a cell that faces down", 0, w.shotsAtDownCell);
            assertEquals(what + ": on the field, out of the HIVE; first clip " + w.firstClip, 0, w.clipTicks);
            RouteAnalysis.StepInfo ownTip = firstOwnTip(w.plan);
            if (ownTip != null) {
                // our own tip is worth more than PARK: that volley is never cut for time, the clock may stop it (an earlier volley that
                // does not tip, as in route 14, may be cut)
                assertFalse(what + ": the tipping volley was cut: " + w.executor.failures(),
                        w.executor.failures().toString().contains("step " + (ownTip.index + 1) + ": the volley ran past"));
                continue;
            }
            assertEquals(what + ": the clock did not have to stop it", "", w.executor.stoppedBy());
            assertParkedInTheZone(what, w);
            parked++;
        }
        assertTrue("at least one route without a tip of its own was checked", parked > 0);
    }

    /**
     * Situation: the partner tips just before the latest time the route can use; the volley is a little slow (flywheel 97 %,
     * 0.9 s per ball), so it runs into TIME_SAFETY_MARGIN but still fits before the 30 s clock stop.
     * Expected: the volley is not cut (the cut uses the clock stop: the planned times are not measured yet), and the robot still
     * parks before 30 s. Before: the cut used the 28 s budget and threw away the last POLLEN of a tip-capable volley.
     */
    @Test
    public void aSlightlySlowVolleyAfterALateTipIsNotCutByTheSafetyMargin() {
        assertFalse(partnerRoutes().isEmpty());
        for (AutoRoute r : partnerRoutes()) {
            RouteWorld w = realisticWorldFor(r);
            w.partnerTipAt = r.analyze().latestPartnerTipSec() - 0.3;
            w.flyMaxFrac = 0.97;
            // 0.65 s per POLLEN (the field's 0.55 + 0.1); was 0.9 while the plan still had the old 2.0 s spin-up as hidden slack
            w.feedSecPerBall = 0.65;
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", late tip and slightly slow volley";
            assertFalse(what + ": cut: " + w.executor.failures(), w.executor.failures().toString().contains("leaves time for LEAVE and PARK"));
            assertTrue(what + ": over at " + w.t, w.executor.finished() && w.t <= LIMIT + 2 * RouteWorld.DT);
            assertEquals(what + ": the clock did not have to stop it", "", w.executor.stoppedBy());
            assertParkedInTheZone(what, w);
        }
    }

    /** The first SHOOT step of the plan that tips the HIVE itself; null if there is none. */
    private static RouteAnalysis.StepInfo firstOwnTip(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.tipped && info.tipNeeded > 0) {
                return info;
            }
        }
        return null;
    }

    /**
     * Situation: a route we tip first with starts late: its first DRIVE begins the route's slack (30 s minus the plan) plus the
     * tipping step's planned time up to the tip after PLAY. So every volley runs past the latest end that still fits LEAVE and PARK.
     * Expected: the volley the plan marks as tipping is not cut before the POLLEN the tip needs are fired: the HIVE still tips
     * before the 30 s clock stop. Its spare POLLEN after those are still cut, so the rest of the route keeps its time.
     * Before: the late-volley cut threw that volley away to save LEAVE and PARK, and the tip was lost.
     */
    @Test
    public void aLateStartNeverCutsTheVolleyThatTipsTheHive() {
        int checked = 0;
        int spareCut = 0;
        for (AutoRoute r : runnableRoutes()) {
            RouteAnalysis a = r.analyze();
            RouteAnalysis.StepInfo tipping = firstOwnTip(a);
            if (r.firstTip() != FirstTip.SELF || tipping == null) {
                continue;
            }
            // s: the slack, plus the step's planned time up to the tip, so the old cut came before the tip
            double delay = Math.max(0.0, LIMIT - a.totalSeconds()) + (tipping.tipSec - tipping.startSec);
            if (tipping.tipSec + delay > LIMIT - 3.0) {
                continue;    // the tip itself would not fit before the clock stop
            }
            RouteWorld w = worldFor(r);
            w.t = delay;     // the first loop (START), and so the first DRIVE, comes this late
            w.runUntilFinished(LIMIT + 1.0);
            String what = name(r) + ", started " + delay + " s late";
            assertFalse(what + ": the HIVE tipped; problems: " + w.executor.failures(), w.flipTimes.isEmpty());
            assertTrue(what + ": tipped before the clock stop, at " + w.flipTimes.get(0), w.flipTimes.get(0) <= LIMIT);
            assertEquals(what + ": no POLLEN into a cell that faces down", 0, w.shotsAtDownCell);
            assertTrue(what + ": never more than 4 POLLEN held (G407), the most was " + w.maxHeld, w.maxHeld <= GameRules.POLLEN_CAPACITY);
            assertTrue(what + ": over at " + w.t, w.executor.finished() && w.t <= LIMIT + 2 * RouteWorld.DT);
            String cutLine = "step " + (tipping.index + 1) + ": the volley ran past";
            for (String problem : w.executor.failures()) {
                if (problem.startsWith(cutLine)) {
                    Matcher m = Pattern.compile("given up after (\\d+) shot").matcher(problem);
                    assertTrue(problem, m.find());
                    assertTrue(what + ": cut before the tip's " + tipping.tipNeeded + " POLLEN: " + problem,
                            Integer.parseInt(m.group(1)) >= tipping.tipNeeded);
                    spareCut++;
                }
            }
            checked++;
        }
        assertTrue("at least one own-tip route was checked", checked > 0);
        assertTrue("the spare POLLEN after a tip are still cut late", spareCut > 0);
    }

    @Test
    public void everyHeadingModeOfADriveIsHandedToTheDriveAsTheLegTheValidatorSweepsAfterATurnOnTheSpot() {
        AutoRoute r = AutoRoute.builder("modes").start(58, 22, -90)
                .driveConstant(58, 30, 0)                 // CONSTANT: turn 90 degrees first, then strafe
                .driveTangent(40, 30)                     // TANGENT: faces the way it drives (180 degrees: a 180 degree turn first)
                .driveReverseTangent(40, 20)              // REVERSE_TANGENT: drives backwards down the field
                .driveLinear(55, 20, 0)                   // LINEAR: turns evenly while it drives
                .driveFacing(55, 28, 70.0, 70.0)          // FACE_POINT: keeps its front toward the HIVE
                .build();
        RouteWorld w = worldFor(r);
        w.runUntilFinished(LIMIT + 1.0);
        assertTrue(w.executor.finished());
        assertTrue("no problem: " + w.executor.failures(), w.executor.failures().isEmpty());
        assertEquals("no clip: " + w.firstClip, 0, w.clipTicks);
        List<HeadingMode> modes = new ArrayList<HeadingMode>();
        for (DrivePath leg : w.legsFollowed) {
            modes.add(leg.mode());
        }
        assertEquals(Arrays.asList(HeadingMode.CONSTANT, HeadingMode.TANGENT, HeadingMode.REVERSE_TANGENT, HeadingMode.LINEAR,
                HeadingMode.FACE_POINT), modes);
        assertTrue("it turned on the spot before a leg that starts with a big turn: " + w.phases, w.phases.contains(RouteExecutor.Phase.TURNING));
        double towardThePoint = Math.atan2(70.0 - w.y, 70.0 - w.x);
        assertEquals("it ends facing the point", 0.0, Math.toDegrees(Angles.error(w.heading, towardThePoint)), 6.0);
        assertEquals(55.0, w.x, 2.0);
        assertEquals(28.0, w.y, 2.0);
    }

    @Test
    public void aVolleyAtTheCellThatCameUpWithOurOwnTipWaitsAtItsPoseForTheCameraAndFiresOnlyAfterTheSettleTime() {
        // 4 POLLEN (the 3rd tips the HIVE), the robot takes the GARDEN's 4 (2026-12-16, was 3 after a volley of 3), then shoots 4 into
        // the far cell that came up.
        AutoRoute r = AutoRoute.builder("own_tip").start(35, FRONT, -90).shootUp(4)
                .driveConstant(9.3, 18.0, -90).driveConstant(9.3, FRONT + 0.8, -90).intakeGarden(5.735, 1.4, 9.3, FRONT + 0.8, -90, 4)
                .shootUp(4).build();
        RouteAnalysis plan = r.analyze();
        assertTrue("the second volley is the one that depends on our own tip", plan.step(plan.steps().size() - 1).tipDependent);
        RouteWorld w = worldFor(r);
        w.runUntilFinished(LIMIT + 1.0);
        assertTrue("finished: " + w.lastOut.status.line(), w.executor.finished());
        assertEquals("no clip: " + w.firstClip, 0, w.clipTicks);
        assertEquals("no ball at a cell that faces down", 0, w.shotsAtDownCell);
        assertTrue("the HIVE tipped once from our first volley: " + w.flipTimes, w.flipTimes.size() >= 1);
        double tipped = w.flipTimes.get(0);
        int second = 0;
        for (double shot : w.shotTimes) {
            if (shot > tipped) {
                second++;
                assertTrue("a ball at " + shot + " s before the camera could have seen the new cell steady (tip done at " + tipped + " s)", shot >= tipped + SETTLE);
            }
        }
        assertEquals("the volley at the cell that came up fired its 4", 4, second);
        assertTrue("it stood at the far side to wait: " + w.phases, w.phases.contains(RouteExecutor.Phase.CONFIRMING_TIP) || w.executor.events().toString().contains("up and steady"));
        assertTrue("the far side of the HIVE: y " + w.y, w.y > w.field.center());
        assertEquals(w.balls, w.executor.pollenHeld());
        assertTrue(w.maxHeld <= 4);
    }
    /** The first SHOOT step of a route (its index), or -1 if it has none. */
    private static int firstShootStep(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.Shoot) {
                return info.index;
            }
        }
        return -1;
    }

    /** A route world with the real robot's delays: images 80 ms old, commands one loop late, a slow turn command does not turn. */
    private static RouteWorld delayedWorld(AutoRoute r, double cameraRangeBiasIn) {
        RouteWorld w = worldFor(r);
        w.cameraRangeBiasIn = cameraRangeBiasIn;
        w.cameraLatencySec = 0.08;
        w.commandDelayTicks = 1;
        w.minTurnRateRadS = 0.5;          // stiction: below about 0.08 turn power (x 6 rad/s) the robot does not turn, as in CameraAimDelaySimTest
        w.partnerTipAt = r.firstTip() == FirstTip.PARTNER ? r.partnerTipSec() : Double.POSITIVE_INFINITY;
        return w;
    }

    /**
     * Situation: every runnable route, both alliances; the camera reads every range 7 in too long or too short along the line of sight
     * (a wrong mount or tag size: the anchor's 39 in reads about 44.4 in, past the 43 in shot table end), with the camera and command
     * delays. Today's robot report: the
     * flywheel spun, the feeder never ran, the robot stepped off.
     * Expected: the route's FIRST volley fires exactly the POLLEN the plan says; at the anchor the log names the camera range difference.
     */
    @Test
    public void everyRoutesFirstVolleyFiresItsPlannedShotsWithACameraRangeErrorAndDelays() {
        int volleys = 0;
        boolean anchorChecked = false;
        for (AutoRoute r : runnableRoutes()) {
            RouteAnalysis a = r.analyze();
            int first = firstShootStep(a);
            if (first < 0 || a.step(first).skipped) {
                continue;
            }
            RouteAnalysis.StepInfo info = a.step(first);
            int planned = info.pollenBefore - info.pollenAfter;
            for (double bias : new double[]{7.0, -7.0}) {
                String what = name(r) + ", camera range " + (bias > 0 ? "+" : "") + bias + " in";
                RouteWorld w = delayedWorld(r, bias);
                int fired = 0;
                while (w.t < LIMIT + 1.0 && !w.executor.finished() && w.executor.stepIndex() <= first) {
                    w.tick();
                    if (w.executor.stepIndex() == first) {
                        fired = w.shotTimes.size();
                    }
                }
                assertEquals(what + ": first volley; problems " + w.executor.failures(), planned, fired);
                if (r.id().equals(FlowerRoutes.FLOWER_COLLECT_PARK)) {
                    // At the anchor (39 in) a 7 in error is plainly visible: the log names it once.
                    int named = 0;
                    for (RouteExecutor.Event e : w.executor.events()) {
                        named += e.text.startsWith("camera range") ? 1 : 0;
                    }
                    assertEquals(what + ": the log names the camera range difference once", 1, named);
                    anchorChecked = true;
                }
                volleys++;
            }
        }
        assertTrue("volleys checked: " + volleys, volleys >= 8);
        assertTrue("the anchor route (route 1, self_flower_collect_park) was among them", anchorChecked);
    }

    /** Runs the wall shoot-and-park route with the robot set down 8 deg off; the heading is stuck until {@code unfreezeAfterSec} (s) of SHOOTING. */
    private static RouteWorld crookedAndStuck(double unfreezeAfterSec) {
        RouteWorld w = worldFor(RemovedRoutes.wallShootPark());
        w.odoHeadingErrorRad = Math.toRadians(8.0);
        w.headingFrozen = true;
        double shootingSince = Double.NaN;
        boolean fedWhileStuck = false;
        while (!w.executor.finished() && w.t < LIMIT + 1.0) {
            w.tick();
            if (Double.isNaN(shootingSince) && w.lastOut.status.phase == RouteExecutor.Phase.SHOOTING) {
                shootingSince = w.t;
            }
            if (w.headingFrozen && w.lastOut.feederOn) {
                fedWhileStuck = true;
            }
            if (!Double.isNaN(shootingSince) && w.t - shootingSince >= unfreezeAfterSec) {
                w.headingFrozen = false;
            }
        }
        assertFalse("the feeder never ran while the aim was 8 deg off", fedWhileStuck);
        return w;
    }

    /**
     * Situation: the robot was set down 8 deg off and cannot turn (stuck); the camera sees the 8 deg error.
     * Expected (fail-closed): no POLLEN is fired; after the ALIGN time-out plus the short grace the volley stops with ALIGN_TIMEOUT.
     */
    @Test
    public void aRobotThatCannotTurnOntoTheCellNeverFeedsAndGivesUpAfterTheGrace() {
        RouteWorld w = crookedAndStuck(Double.POSITIVE_INFINITY);
        assertEquals("no POLLEN fired", 0, w.shotTimes.size());
        boolean timedOut = false;
        for (String f : w.executor.failures()) {
            timedOut |= f.contains("ALIGN_TIMEOUT");
        }
        assertTrue("stopped with ALIGN_TIMEOUT: " + w.executor.failures(), timedOut);
    }

    /**
     * Situation: the same stuck robot, but it can turn again 0.3 s after the ALIGN time-out (3 s).
     * Expected: inside the grace it turns onto the cell and the volley fires (it does not give up at 3 s on the dot).
     */
    @Test
    public void aRobotAimedJustAfterTheAlignTimeOutStillFeedsInTheGrace() {
        RouteWorld w = crookedAndStuck(AutoAimSettings.AutoShoot.ALIGN_TIMEOUT_SEC + 0.3);
        assertTrue("shots after the grace: " + w.shotTimes.size() + " " + w.executor.failures(), w.shotTimes.size() >= 3);
        assertEquals("no badly aimed ball", 0, w.badShots);
    }
    /**
     * Situation: route 1 (anchor start, shoot 4 first), but the hopper is really empty (the plan says 4 POLLEN).
     * Expected: during the volley the Driver Station's Shooter line shows the speeds, "at speed" and the gate; the volley that ends with
     * no shot counted leaves a PROBLEM line saying why (it is no longer a plain "volley done: 0 shot(s)").
     */
    @Test
    public void aVolleyThatEndsWithNoShotLeavesAProblemLineAndTheShooterLineShowsTheGate() {
        RouteWorld w = worldFor(RouteCatalog.byId(FlowerRoutes.FLOWER_COLLECT_PARK));
        w.balls = 0;
        String shooterSeen = "";
        while (!w.executor.finished() && w.t < LIMIT + 1.0) {
            w.tick();
            String line = w.executor.shooterLine();
            if (w.lastOut.status.phase == RouteExecutor.Phase.SHOOTING && line.contains("gate open")) {
                shooterSeen = line;
            }
        }
        assertTrue("Shooter line while feeding: '" + shooterSeen + "'",
                shooterSeen.matches("[0-9]+ / [0-9]+ tps, at speed (yes|no), gate open"));
        assertEquals("no Shooter line once the volley is over", "", w.executor.shooterLine());
        boolean problem = false;
        for (String f : w.executor.failures()) {
            problem |= f.contains("0 shots");
        }
        assertTrue("a PROBLEM line for the empty volley: " + w.executor.failures(), problem);
    }
}
