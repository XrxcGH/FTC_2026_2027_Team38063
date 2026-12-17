package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.junit.Test;

/**
 * The two PARTNER TEAMS routes: M^2 (for TEAM M) and WATER BEARS (for COASTSIDE CIRCUITS) do what the user asked, in that order, legally,
 * in time, and fit the partners' real match timelines (user's match videos, 2026-12-05).
 */
public class PartnerTeamRoutesTest {
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final double SEAM_3 = TileGrid.seamIn(3);
    private static final double EPS = 1e-6;

    private static AutoRoute m2() {
        return RouteCatalog.byId(PartnerTeamRoutes.M2);
    }

    private static AutoRoute waterBears() {
        return RouteCatalog.byId(PartnerTeamRoutes.WATER_BEARS);
    }

    private static List<AutoRoute> both() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        out.add(m2());
        out.add(waterBears());
        return out;
    }

    private static String kinds(AutoRoute r) {
        StringBuilder b = new StringBuilder();
        for (Step s : r.steps()) {
            b.append(s.kind()).append(' ');
        }
        return b.toString().trim();
    }

    /** The FLOWER collect steps of a route, in order. */
    private static List<RouteAnalysis.StepInfo> releases(RouteAnalysis a) {
        List<RouteAnalysis.StepInfo> out = new ArrayList<RouteAnalysis.StepInfo>();
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.collect != null) {
                out.add(info);
            }
        }
        return out;
    }

    private static RouteAnalysis.StepInfo waitStep(RouteAnalysis a) {
        for (RouteAnalysis.StepInfo info : a.steps()) {
            if (info.step instanceof Step.WaitForTip) {
                return info;
            }
        }
        throw new AssertionError("no WAIT_FOR_TIP");
    }

    private static List<Issue> issuesOf(AutoRoute r, Issue.Rule rule) {
        List<Issue> out = new ArrayList<Issue>();
        for (Issue i : RouteValidator.check(r)) {
            if (i.rule == rule) {
                out.add(i);
            }
        }
        return out;
    }

    /** Situation: the menu. Expected: the team routes are the last three (5 to 7: WATER BEARS, M&Ms, M^2), each named for its route. */
    @Test
    public void bothRoutesAreTheLastTwoOfTheMenuAndNamedForTheirTeam() {
        int n = RouteCatalog.all().size();
        assertEquals(n - 2, RouteCatalog.menuNumber(PartnerTeamRoutes.WATER_BEARS));
        assertEquals(n - 1, RouteCatalog.menuNumber(PartnerTeamRoutes.M_AND_MS));
        assertEquals(n, RouteCatalog.menuNumber(PartnerTeamRoutes.M2));
        AutoRoute mm = RouteCatalog.byId(PartnerTeamRoutes.M_AND_MS);
        assertTrue(RouteMenuNames.of(mm).startsWith("M&Ms:"));
        assertTrue(mm.title().startsWith("M&Ms:"));
        assertTrue(RouteMenuNames.of(mm).length() <= RouteMenuNames.MAX_LENGTH);
        assertEquals("18233 tips first (2026-12-16 rework)", FirstTip.PARTNER, mm.firstTip());
        assertTrue(RouteMenuNames.of(m2()).startsWith("M^2:"));
        assertTrue(RouteMenuNames.of(waterBears()).startsWith("WATER BEARS:"));
        assertTrue(m2().title().startsWith("M^2:"));
        assertTrue(waterBears().title().startsWith("WATER BEARS:"));
        for (AutoRoute r : both()) {
            assertEquals(r.id() + ": the partner tips first", FirstTip.PARTNER, r.firstTip());
            assertTrue(r.id(), RouteMenuNames.of(r).length() <= RouteMenuNames.MAX_LENGTH);
        }
        // the partners are Team M and Coastside Circuits (the route names stay M^2 and WATER BEARS)
        assertTrue(m2().description().startsWith("MADE FOR TEAM M,"));
        assertTrue(waterBears().description().startsWith("MADE FOR COASTSIDE CIRCUITS,"));
    }

    /**
     * Situation: the M^2 start (the user's "inside of the FLOWER on the audience wall" = our END-wall FLOWER: rear wall for RED; user,
     * 2026-12-05: "start on the field midline"). Expected: front flat ON the rear wall facing it, right edge ON the C6/D6 seam (the center
     * line), never over it, the left edge clear of the rear FLOWER's bracket; a legal start (G304.A), only a WARN for the line margin, and
     * the first move ends 0.5 in or more off the line; the words say which wall it is for each alliance and to never go over the line.
     */
    @Test
    public void m2StartsFrontOnTheEndWallInsideItsFlowerWithTheRightEdgeOnTheCenterSeam() {
        AutoRoute r = m2();
        Pose2 s = r.startPose();
        Rect b = Footprint.of(s).bounds();
        assertEquals(90.0, s.headingDegrees(), EPS);
        assertEquals("front on the rear wall", SIZE, b.maxY, EPS);
        assertEquals("right edge on the C6/D6 seam", SEAM_3, b.maxX, EPS);
        assertEquals("C6", r.startTile());
        Rect bracket = new AllianceField(new org.firstinspires.ftc.teamcode.logic.field.FieldModel(), Alliance.RED).flowerBracket(1);
        assertTrue("inside (right of) the rear FLOWER", b.minX > bracket.maxX + 2.0);
        assertEquals(PartnerTeamRoutes.m2StartRoom(), b.minX - bracket.maxX, EPS);
        for (Alliance a : Alliance.values()) {
            AutoRoute ra = r.forAlliance(a);
            RouteAnalysis an = ra.analyze();
            assertTrue(a + ": " + StartRules.check(an.field(), ra.startPose()), StartRules.isLegal(an.field(), ra.startPose()));
            List<Issue> side = issuesOf(ra, Issue.Rule.SIDE_G402);
            assertEquals(a + ": " + side, 1, side.size());
            assertFalse(a + ": only a WARN at the START", side.get(0).isError());
            assertEquals(0, side.get(0).stepIndex);
            double past = an.field().bodyPastCenterLine(Footprint.of(an.step(1).to));
            assertTrue(a + ": the first move ends " + (-past) + " in off the line", past <= -AutoPlanning.Checker.SIDE_LINE_MARGIN_IN + EPS);
        }
        assertTrue(r.description(), r.description().contains("rear wall for RED, audience wall for BLUE"));
        assertTrue(r.description(), r.description().contains("right edge on the center line (C6/D6 seam), never over it"));
        assertTrue(r.step(0).note(), r.step(0).note().contains("right edge on the center line (C6/D6 seam), never over it"));
    }

    /** Situation: the WATER BEARS start. Expected: front flat ON the red wall facing it, right edge ON the A3/A4 seam, above the red-wall FLOWER plate. */
    @Test
    public void waterBearsStartsFrontOnTheSideWallJustInsideItsFlower() {
        AutoRoute r = waterBears();
        Pose2 s = r.startPose();
        Rect b = Footprint.of(s).bounds();
        assertEquals(180.0, Math.abs(s.headingDegrees()), EPS);
        assertEquals("front on the red wall", 0.0, b.minX, EPS);
        assertEquals("right edge on the A3/A4 seam", SEAM_3, b.maxY, EPS);
        assertEquals("A3", r.startTile());
        Rect plate = new AllianceField(new org.firstinspires.ftc.teamcode.logic.field.FieldModel(), Alliance.RED).flowerBracket(0);
        assertTrue("above (inside) the red-wall FLOWER and its bracket", b.minY > plate.maxY);
        for (Alliance a : Alliance.values()) {
            assertTrue(a + "", StartRules.isLegal(r.forAlliance(a).analyze().field(), r.forAlliance(a).startPose()));
        }
    }

    /**
     * Situation: the steps. Expected: M^2: tiny settle move, wait, shoot 2, creep to the hold above the HIVE, hold until 14.5 s, one curve across and
     * down the side (square to the rear wall until it is past the HIVE: a rotation target), slow slide, park (no FLOWER: it holds 2). WATER
     * BEARS (2026-12-16, 28 points): up the side and across early, up to the wall, wait, shoot ALL 4 (decision 27), hold until a clock
     * time (Coastside parked), rear FLOWER, back to the rear shot, shoot its 4 (our tip), park.
     */
    @Test
    public void theStepsComeInTheOrderTheUserGave() {
        // M^2: a WAIT until a clock time above the HIVE, until Team M is in its spot
        assertEquals("START DRIVE WAIT_FOR_TIP SHOOT DRIVE WAIT DRIVE DRIVE PARK", kinds(m2()));
        Step.Drive corner = (Step.Drive) m2().step(6);
        assertEquals("one curve, no stop at the corner", 2, corner.via().size());
        assertEquals(1, corner.plan().rotationTargets().size());
        assertEquals("START DRIVE DRIVE DRIVE WAIT_FOR_TIP SHOOT WAIT DRIVE INTAKE DRIVE SHOOT DRIVE PARK", kinds(waterBears()));
        RouteAnalysis a = m2().analyze();
        assertTrue(a.step(3).shootPose.distanceTo(PartnerTeamRoutes.M2_SHOT) < EPS);
        assertEquals(PartnerTeamRoutes.M2_VOLLEY, ((Step.Shoot) m2().step(3)).count());
        assertEquals("2 of the 4 pre-loads: 3 end too late to leave Team M's spot in time", 2, PartnerTeamRoutes.M2_VOLLEY);
        Step.Wait m2Hold = (Step.Wait) m2().step(5);
        assertTrue(m2Hold.isUntil());
        assertEquals(PartnerTeamRoutes.M2_HOLD_UNTIL_SEC, m2Hold.untilSec(), EPS);
        assertEquals("ALL 4 pre-loads (decision 27)", 4, ((Step.Shoot) waterBears().step(5)).count());
        assertEquals(4, PartnerTeamRoutes.WATER_BEARS_VOLLEY);
        assertEquals("the FLOWER's 4", GameRules.FLOWER_POLLEN, ((Step.Shoot) waterBears().step(10)).count());
        // WATER BEARS shoots first from its spot at the rear wall (above Coastside's crossing), then from the rear shot right of the
        // rear FLOWER, inside the range band and aimed at the cell, so the second volley needs no step and no camera turn
        RouteAnalysis w = waterBears().analyze();
        assertTrue(w.step(5).shootPose.distanceTo(PartnerTeamRoutes.WB_SHOT) < EPS);
        assertTrue(w.step(10).shootPose.distanceTo(FlowerRoutes.REAR_FLOWER_SHOT) < EPS);
        assertEquals(FlowerRoutes.REAR_FLOWER_SHOT.heading, w.step(10).shootPose.heading, 1e-9);
        assertFalse(w.step(10).cameraTurnsAfterWait);
        // the hold is a wait until a route clock time, so an early robot still waits: it never leaves the wall before Coastside must be parked
        Step.Wait hold = (Step.Wait) waterBears().step(6);
        assertTrue(hold.isUntil());
        assertEquals(PartnerTeamRoutes.COASTSIDE_PARKED_SEC, hold.untilSec(), EPS);
        assertTrue(w.step(6).endSec() + "", w.step(6).endSec() >= PartnerTeamRoutes.COASTSIDE_PARKED_SEC - EPS);
    }

    /**
     * Situation: every FLOWER collect, both alliances.
     * Expected: the robot comes empty (G407), takes the FLOWER's 4 POLLEN with the shovel, and stands centered on the FLOWER.
     */
    @Test
    public void everyFlowerIsCollectedEmptyAndCentered() {
        for (Alliance al : Alliance.values()) {
            RouteAnalysis m = m2().forAlliance(al).analyze();
            RouteAnalysis w = waterBears().forAlliance(al).analyze();
            assertEquals("M^2 holds 2 there: no FLOWER (2026-12-16)", 0, releases(m).size());
            assertEquals("only the rear FLOWER, after the volley", 1, releases(w).size());
            for (RouteAnalysis a : new RouteAnalysis[] {m, w}) {
                for (RouteAnalysis.StepInfo info : releases(a)) {
                    assertEquals(al + ": the robot comes empty", 0, info.pollenBefore);
                    assertEquals(al + ": and takes the FLOWER's POLLEN", GameRules.FLOWER_POLLEN, info.pollenAfter);
                    Pose2 line = org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect.onLine(a.field(), info.collect.flower, info.collect.spot);
                    assertTrue(al + ": centered on the FLOWER", line.distanceTo(info.collect.spot) < 1e-9);
                }
            }
        }
    }

    private static double distance(Pose2 p, Point2 q) {
        return Math.hypot(p.x - q.x, p.y - q.y);
    }

    /**
     * Situation (user, 2026-12-05: stay on the proper half in AUTO), both routes, both alliances. Expected: the WHOLE robot outline stays
     * at least SIDE_LINE_MARGIN_IN on our side of the center line at every pose, and neither route drives under the HIVE: on our half
     * the lane between the HIVE's legs is too narrow for the robot plus the lane margin on both sides.
     */
    @Test
    public void bothRoutesStayOnOurHalfAndNeverDriveUnderTheHive() {
        for (Alliance al : Alliance.values()) {
            for (AutoRoute red : both()) {
                AutoRoute r = red.forAlliance(al);
                RouteAnalysis a = r.analyze();
                // M^2 starts with its right edge ON the line (G304.A): the start and its first move only leave the line
                double startPast = a.field().bodyPastCenterLine(Footprint.of(r.startPose()));
                for (RouteAnalysis.StepInfo info : a.steps()) {
                    boolean leaving = startPast > -AutoPlanning.Checker.SIDE_LINE_MARGIN_IN && info.index <= 1;
                    double allowed = leaving ? Math.min(startPast, 0.0) : -AutoPlanning.Checker.SIDE_LINE_MARGIN_IN;
                    for (Pose2 p : a.posesDuring(info, 0.0, Double.POSITIVE_INFINITY)) {
                        double past = a.field().bodyPastCenterLine(Footprint.of(p));
                        assertTrue(r.id() + " " + al + ": " + past + " at " + p, past <= allowed + 1e-6);
                    }
                }
                assertTrue(r.id() + " " + al + ": never under the HIVE", Double.isNaN(PartnerTeamRoutes.underHiveWindow(a)[0]));
                for (Step s : r.steps()) {
                    assertFalse(r.id() + " " + al + ": no allowUnderHive", s instanceof Step.Drive && ((Step.Drive) s).allowsUnderHive());
                }
            }
        }
        // the lane on our half, from the leaning leg to the center line, is less than the robot plus the lane margin plus the line margin
        RouteAnalysis a = m2().analyze();
        double need = PartnerTeamRoutes.ownLaneNeedIn();
        assertTrue(PartnerTeamRoutes.ownLaneWidth(a) + " vs " + need, PartnerTeamRoutes.ownLaneWidth(a) < need);
        assertTrue(m2().description().contains("It does NOT drive under the HIVE"));
    }

    /**
     * Situation: the M^2 park (the user: "leave as much room as possible open in the LOADING ZONE for the partner team").
     * Expected: at the zone's HIVE end (RED: audience end), overlapping it only a little (3 to 4 in, PARK needs 3), LEAVE kept, most of the zone free.
     */
    @Test
    public void m2ParksWithASmallOverlapAtTheHiveEndOfTheZone() {
        RouteAnalysis a = m2().analyze();
        assertTrue(a.park());
        assertTrue(a.leave());
        double overlap = PartnerTeamRoutes.parkOverlap(PartnerTeamRoutes.M2_PARK);
        assertTrue("overlap " + overlap, overlap >= AutoPlanning.Checker.PARK_MIN_OVERLAP_IN && overlap <= AutoPlanning.Checker.PARK_MIN_OVERLAP_IN + 1.0);
        Rect b = Footprint.of(a.endPose()).bounds();
        assertTrue("hangs out of the audience end", b.minY < FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN);
        assertTrue("most of the zone stays free: " + PartnerTeamRoutes.zoneFreeAbove(PartnerTeamRoutes.M2_PARK), PartnerTeamRoutes.zoneFreeAbove(PartnerTeamRoutes.M2_PARK) > 18.0);
        assertEquals("only a slide along the wall after the FLOWER: still facing it", 180.0, Math.abs(a.endPose().headingDegrees()), EPS);
    }

    /**
     * Situation (user, 2026-12-07): M^2 "slides into the LOADING ZONE too quickly". Expected: the last slide drives at
     * Auto.M2_SLIDE_SPEED_FRACTION (0.4) of full speed, so it takes longer than at full speed; the texts say so; the route still fits
     * the 30 s time budget.
     */
    @Test
    public void m2SlidesSlowlyIntoTheZone() {
        AutoRoute r = m2();
        Step.Drive slide = (Step.Drive) r.step(7);
        assertEquals("slide into the zone", slide.label());
        assertEquals(0.4, BioBuzzConstants.Auto.M2_SLIDE_SPEED_FRACTION, EPS);
        assertEquals(BioBuzzConstants.Auto.M2_SLIDE_SPEED_FRACTION, slide.speedFraction(), EPS);
        RouteAnalysis a = r.analyze();
        RouteAnalysis.StepInfo info = a.step(7);
        double fullSpeed = a.timing().legSeconds(info.path, 1.0, info.pollenBefore > 0);
        assertTrue(info.durationSec + " s vs " + fullSpeed + " s at full speed", info.durationSec > fullSpeed + 0.4);
        assertTrue(r.description(), r.description().contains("Last it slides slowly (40% of full speed)"));
        assertTrue(slide.note(), slide.note().startsWith("Slides slowly (40% of full speed)"));
        assertTrue("needed " + a.totalSeconds(), a.totalSeconds() <= RouteAnalysis.timeBudgetSec());
        assertTrue("total " + a.totalSeconds(), a.totalSeconds() <= GameRules.AUTO_DURATION_SEC);
    }

    /**
     * Situation (user, 2026-12-07): "M^2 should shoot from the back wall where it starts". Turning ON the start would push a front
     * corner into the wall and the right corner over the center line (G402). Expected: the shooting spot is the smallest settle move
     * that fixes both: back on the rear cell, front corners exactly WALL_CLEARANCE_IN (0.25 in) off the wall and the outline exactly
     * 0.5 in from the line at the worst heading the camera may stop at (aim +/- 2 deg, its ALIGN tolerance), a standoff in the band
     * near the 39 in anchor, and a turn far inside the camera's 15 deg leash. The texts say so.
     */
    @Test
    public void m2ShootsByTheRearWallWhereItStarts() {
        RouteAnalysis a = m2().analyze();
        CellSpec rear = a.field().cell(a.step(3).targetSide);
        Point2 aim = RouteShotGeometry.aimPoint(rear);
        Pose2 s = m2().startPose();
        double h = s.heading;
        for (int i = 0; i < 20; i++) {      // back on the aim point (the launch point moves a little with the heading)
            Point2 l = RouteShotGeometry.launchPoint(new Pose2(s.x, s.y, h));
            h = Math.atan2(l.y - aim.y, l.x - aim.x);
        }
        Rect turnedOnStart = Footprint.of(new Pose2(s.x, s.y, h)).bounds();
        assertTrue("on the start: a front corner in the rear wall " + turnedOnStart.maxY, turnedOnStart.maxY > SIZE + AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN);
        assertTrue("on the start: a corner over the center line " + turnedOnStart.maxX, turnedOnStart.maxX > SEAM_3);
        // the shooting spot: aimed, and legal at every heading the camera may stop at, with no room to spare (the least move)
        Pose2 shot = PartnerTeamRoutes.M2_SHOT;
        assertTrue("aimed", Math.toDegrees(RouteShotGeometry.aimError(shot, rear)) < 0.01);
        assertTrue("the band covers the camera's ALIGN tolerance",
                PartnerTeamRoutes.M2_AIM_BAND_DEG >= AutoAimSettings.AutoShoot.ALIGN_HEADING_TOL_DEG);
        assertEquals(AutoAimSettings.AutoShoot.WALL_CLEARANCE_IN, PartnerTeamRoutes.M2_SHOT_WALL_GAP_IN, 0.0);
        double maxX = Double.NEGATIVE_INFINITY;
        double maxY = Double.NEGATIVE_INFINITY;
        for (double d = -PartnerTeamRoutes.M2_AIM_BAND_DEG; d <= PartnerTeamRoutes.M2_AIM_BAND_DEG + 1e-9; d += 0.1) {
            Rect b = Footprint.of(new Pose2(shot.x, shot.y, shot.heading + Math.toRadians(d))).bounds();
            maxX = Math.max(maxX, b.maxX);
            maxY = Math.max(maxY, b.maxY);
        }
        assertEquals("front corners just off the wall", SIZE - PartnerTeamRoutes.M2_SHOT_WALL_GAP_IN, maxY, 1e-3);
        assertEquals("0.5 in from the line", SEAM_3 - AutoPlanning.Checker.SIDE_LINE_MARGIN_IN, maxX, 1e-3);
        double move = s.distanceTo(shot);
        double turnDeg = s.headingDegrees() - shot.headingDegrees();
        assertTrue("a tiny settle move: " + move, move < 2.0);
        assertTrue("turns clockwise a little: " + turnDeg, turnDeg > 2.0 && turnDeg < 5.0);
        assertTrue("far inside the camera's leash", turnDeg < BioBuzzConstants.CameraServo.LEASH_TURN_DEG);
        double standoff = RouteShotGeometry.standoff(shot, rear);
        assertTrue("standoff " + standoff, standoff >= AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN && standoff <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
        assertEquals("near the anchor range", AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN, standoff, 1.5);
        // the drive to the shot is the settle move itself; the volley needs no step
        assertTrue(a.step(1).to.distanceTo(shot) < EPS);
        assertNull("no move in the volley", a.step(3).approach);
        String d = m2().description();
        assertTrue(d, d.contains("It shoots by the rear wall where it starts: one tiny settle move (" + PartnerTipRoutes.oneDecimal(move) + " in)"));
        assertTrue(m2().step(1).note(), m2().step(1).note().startsWith("A tiny settle move (" + PartnerTipRoutes.oneDecimal(move) + " in)"));
    }

    /**
     * Situation (user, 2026-12-07): after the volley M^2 should CREEP to the hold instead of jerking. Expected: the drive to the hold
     * runs at Auto.M2_CREEP_SPEED_FRACTION (0.35) of full speed and stops gently, so it takes longer than at full speed; it is still
     * 3 in clear of Team M's spot by 13.5 s, also with the latest tip, and reaches the hold before 14.5 s; the texts say so.
     */
    @Test
    public void m2CreepsSlowlyToTheHold() {
        AutoRoute r = m2();
        Step.Drive creep = (Step.Drive) r.step(4);
        assertEquals("above the HIVE", creep.label());
        assertEquals(0.35, BioBuzzConstants.Auto.M2_CREEP_SPEED_FRACTION, EPS);
        assertEquals(BioBuzzConstants.Auto.M2_CREEP_SPEED_FRACTION, creep.speedFraction(), EPS);
        assertEquals("a gentle stop", LegStop.GENTLE, creep.stop());
        RouteAnalysis a = r.analyze();
        RouteAnalysis.StepInfo info = a.step(4);
        double fullSpeed = a.timing().legSeconds(info.path, 1.0, info.pollenBefore > 0);
        assertTrue(info.durationSec + " s vs " + fullSpeed + " s at full speed", info.durationSec > fullSpeed + 0.25);
        assertTrue("at the hold before it ends: " + info.endSec(), info.endSec() < PartnerTeamRoutes.M2_HOLD_UNTIL_SEC);
        for (RouteAnalysis plan : new RouteAnalysis[] {a, RouteAnalysis.ofWithPartnerTipAt(r, a.latestPartnerTipSec())}) {
            assertTrue("out of Team M's spot at " + PartnerTeamRoutes.m2SpotClearSec(plan),
                    PartnerTeamRoutes.m2SpotClearSec(plan) <= PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC + 1e-9);
            assertEquals("the full volley", PartnerTeamRoutes.M2_VOLLEY, plan.pollenShot());
        }
        PartnerTeamRoutes.TeamMGap gap = PartnerTeamRoutes.teamMGapOfAllPlans(r);
        assertTrue(gap.toString(), gap.gapIn >= PartnerTeamRoutes.TEAM_M_CLEARANCE_IN - 1e-9);
        assertTrue(r.description(), r.description().contains("It creeps slowly (35% of full speed) down to a hold above the HIVE"));
        assertTrue(creep.note(), creep.note().startsWith("Creeps slowly (35% of full speed)"));
    }

    /**
     * Situation: the WATER BEARS park ("PARK in corner"), with Coastside parked across from the lane exit (assumed 18 x 18 in against the
     * red wall, centered at y 104). Expected: at the zone's corner end, PARK (3 in or more), LEAVE kept, clear of the parked Coastside with
     * the biggest gap the chosen park depth leaves (within 0.2 in), below the POLLEN released along the rear wall.
     */
    @Test
    public void waterBearsParksAtTheCornerEndClearOfTheParkedCoastside() {
        for (Alliance al : Alliance.values()) {
            RouteAnalysis a = waterBears().forAlliance(al).analyze();
            assertTrue(al + "", a.park());
            assertTrue(al + "", a.leave());
            assertFalse(al + ": not on the parked Coastside", Footprint.of(a.endPose()).overlaps(PartnerTeamRoutes.inFrame(a, PartnerTeamRoutes.COASTSIDE_PARKED)));
        }
        double overlap = PartnerTeamRoutes.parkOverlap(PartnerTeamRoutes.WATER_BEARS_PARK);
        assertTrue("overlap " + overlap, overlap >= AutoPlanning.Checker.PARK_MIN_OVERLAP_IN);
        Rect b = Footprint.of(PartnerTeamRoutes.WATER_BEARS_PARK).bounds();
        assertTrue("reaches past the zone's rear end, toward the corner", b.maxY > FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN);
        double gap = PartnerTeamRoutes.parkGapToCoastside();
        // the biggest gap the chosen park depth (overlap) leaves
        double biggest = PartnerTeamRoutes.COASTSIDE_PARKED.maxY < FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - overlap
                ? FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - overlap - PartnerTeamRoutes.COASTSIDE_PARKED.maxY : 0.0;
        assertTrue("gap " + gap, gap > 0.0 && gap >= biggest - 0.2);
        assertTrue("close to the red wall", b.minX < 4.0);
        assertTrue(b.maxY < FieldGeometry.FLOWER_CENTERS_IN[1][1] - 5.0);
        assertTrue(waterBears().description().contains(String.format(Locale.ROOT, "%.1f in above the parked Coastside", gap)));
    }

    /**
     * Situation: both routes, both alliances. Expected: no ERROR, inside the 28 s budget, LEAVE and PARK. WATER BEARS (outside the
     * HIVE, 28 points with our tip) has one WARN, G407 (the rear FLOWER is skipped if the tip is never seen: it still holds 4); the
     * faster feeder (0.75 s a shot) gives it the full 3 s of partner-tip slack again. M^2 (8 points) has three WARNs: the start ON the center line
     * (G304.A allows it; the first move leaves the line), the small slack (its give-up keeps the robot 3 in clear of Team M's spot by
     * 13.5 s, so Team M must tip on time) and the hold inside the opponent HIVE's spill zone (G409). Neither takes the side-wall FLOWER
     * now (2026-12-16): it would be collected while holding POLLEN.
     */
    @Test
    public void bothRoutesAreLegalAndFitTheBudget() {
        double budget = GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC;
        for (AutoRoute red : both()) {
            for (Alliance al : Alliance.values()) {
                AutoRoute r = red.forAlliance(al);
                RouteAnalysis a = r.analyze();
                assertTrue(r.id() + " " + al + ": " + a.totalSeconds(), a.totalSeconds() <= budget);
                assertEquals(red.id().equals(PartnerTeamRoutes.WATER_BEARS) ? 28 : 8, a.points());
                List<Issue> issues = RouteValidator.check(r);
                for (Issue i : issues) {
                    assertFalse(r.id() + " " + al + ": " + i, i.isError());
                }
                if (red.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
                    assertEquals(r.id() + " " + al + ": " + issues, 1, issues.size());
                    assertEquals(1, issuesOf(r, Issue.Rule.CAPACITY_G407).size());
                    assertEquals(0, issuesOf(r, Issue.Rule.TIP_ASSUMPTION).size());
                    assertEquals("one FLOWER", 1, releases(a).size());
                } else {
                    assertEquals(r.id() + " " + al + ": " + issues, 3, issues.size());
                    assertEquals(1, issuesOf(r, Issue.Rule.SIDE_G402).size());
                    assertEquals(1, issuesOf(r, Issue.Rule.TIP_ASSUMPTION).size());
                    assertEquals(1, issuesOf(r, Issue.Rule.SPILL_G409).size());
                    assertTrue("no FLOWER", releases(a).isEmpty());
                }
            }
        }
    }

    /**
     * Situation: the wait for the partner's tip. Expected: WATER BEARS gives up at the latest the time budget allows (rounded down to a
     * tenth) with at least the minimum slack; M^2 gives up at the latest tip confirm that still has it out of Team M's spot by 13.5 s;
     * the texts quote the real numbers.
     */
    @Test
    public void theGiveUpTimesAreTheLatestThatStillWorkAndTheTextsQuoteThem() {
        RouteAnalysis w = waterBears().analyze();
        double wGiveUp = ((Step.WaitForTip) waitStep(w).step).giveUpSec();
        double latest = w.latestGiveUpSec(waitStep(w));
        assertTrue(wGiveUp + " vs " + latest, wGiveUp <= latest + 1e-9 && wGiveUp > latest - 0.1 - 1e-9);
        assertTrue("slack " + w.partnerTipSlackSec(), w.partnerTipSlackSec() >= AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);

        RouteAnalysis m = m2().analyze();
        double mGiveUp = ((Step.WaitForTip) waitStep(m).step).giveUpSec();
        assertEquals(PartnerTeamRoutes.m2GiveUp(m), mGiveUp, EPS);
        assertTrue("inside the time budget too", mGiveUp <= m.latestGiveUpSec(waitStep(m)) + 1e-9);
        // a tip confirmed right at the give-up time still has the robot out of Team M's spot by 13.5 s; 0.1 s later would not
        RouteAnalysis atGiveUp = RouteAnalysis.ofWithPartnerTipAt(m2(), mGiveUp - m.tipSettleSec());
        assertEquals(PartnerTeamRoutes.M2_VOLLEY, atGiveUp.pollenShot());
        double spotClear = PartnerTeamRoutes.m2SpotClearSec(atGiveUp);
        assertTrue(spotClear + "", spotClear <= PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC + 1e-9);
        // past the give-up plus its cushion (the real volley may be slower than the plan) Team M's spot is not clear in time
        double late = PartnerTeamRoutes.m2SpotClearSec(m) + (mGiveUp + PartnerTeamRoutes.M2_VOLLEY_CUSHION_SEC + 0.1 - waitStep(m).endSec());
        assertTrue(late + "", late > PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC);

        for (AutoRoute r : both()) {
            RouteAnalysis a = r.analyze();
            double giveUp = ((Step.WaitForTip) waitStep(a).step).giveUpSec();
            String d = r.description();
            assertTrue(d, d.contains(String.format(Locale.ROOT, "the robot gives up waiting at %.1f s", giveUp)));
            assertTrue(d, d.contains(String.format(Locale.ROOT, "The route ends at %.1f s", a.totalSeconds())));
            double quoted = PartnerTeamRoutes.quotedLatestTip(a);
            assertTrue(r.id() + ": " + quoted, quoted <= a.latestPartnerTipSec() - PartnerTeamRoutes.TIP_TEXT_MARGIN_SEC + EPS);
        }
        assertTrue(m2().description().contains(String.format(Locale.ROOT, "It needs Team M's tip COMPLETE by %.1f s; the latest tip that still works is %.1f s "
                + "(tell Team M %.1f s at the latest", m.partnerTipSec(), m.latestPartnerTipSec(), PartnerTeamRoutes.quotedLatestTip(m))));
        assertTrue(waterBears().description().contains(String.format(Locale.ROOT, "needs the partner to be done tipping by %.1f s and PARKED by %.1f s",
                w.partnerTipSec(), PartnerTeamRoutes.COASTSIDE_PARKED_SEC)));
        // the latest tip only says how long our camera may take; Coastside must still be parked by 11.0 s
        assertTrue(waterBears().description().contains(String.format(Locale.ROOT, "The latest tip that still gets our volleys is %.1f s (tell them %.1f s), "
                + "but only if Coastside is still parked by %.1f s", w.latestPartnerTipSec(), PartnerTeamRoutes.quotedLatestTip(w),
                PartnerTeamRoutes.COASTSIDE_PARKED_SEC)));
        // both partners tip by 2:22 on the match clock (8 s)
        assertEquals(8.0, PartnerTeamRoutes.M2_TIP_SEC, EPS);
        assertEquals(8.0, PartnerTeamRoutes.WATER_BEARS_TIP_SEC, EPS);
        assertEquals(PartnerTeamRoutes.M2_TIP_SEC, m2().partnerTipSec(), EPS);
        assertEquals(PartnerTeamRoutes.WATER_BEARS_TIP_SEC, waterBears().partnerTipSec(), EPS);
        assertTrue(m2().title().contains(PartnerTipRoutes.seconds(PartnerTeamRoutes.M2_TIP_SEC)));
        assertTrue(waterBears().title().contains(PartnerTipRoutes.seconds(PartnerTeamRoutes.WATER_BEARS_TIP_SEC)));
        // WATER BEARS is at the wall long before the 8 s tip (2026-12-16: it crosses early) and waits until the camera saw it steady
        assertTrue(waitStep(w).startSec + "", waitStep(w).startSec < w.partnerTipSec());
        assertEquals(w.partnerTipSec() + w.tipSettleSec(), waitStep(w).endSec(), EPS);
    }

    /**
     * Situation: M^2 with TEAM M (tip 8.0 s; Team M drives up our side corridor and into its spot in front of the rear FLOWER by 14 s,
     * its earliest 4th rear shot at 16.0 s). Expected, both alliances: the robot shoots in column C (standoff band, back at the cell),
     * leaves Team M's spot by 13.5 s, holds above the HIVE until 14.5 s (14.0 + 0.5 to spare), reaches the side corridor only after Team M, and is out of
     * the rear cell's spill zone by 15.5 s. 3 shots would leave Team M's spot with under 1 s to spare (about 0.5 s since the 56 in/s
     * cruise, 2026-12-16; the simulation runs about 0.4 s behind the plan), so it shoots 2; the text says what 3 would do.
     */
    @Test
    public void m2KeepsClearOfTeamM() {
        for (Alliance al : Alliance.values()) {
            RouteAnalysis a = m2().forAlliance(al).analyze();
            double spotClear = PartnerTeamRoutes.m2SpotClearSec(a);
            assertTrue(al + ": out of Team M's spot at " + spotClear, spotClear <= PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC + 1e-9);
            assertFalse(al + ": not back in Team M's spot", PartnerTeamRoutes.inBetween(a, PartnerTeamRoutes.TEAM_M_SPOT,
                    PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC, Double.POSITIVE_INFINITY));
            assertTrue(al + ": shooting spot reached long before the tip", PartnerTeamRoutes.waitStart(a) < PartnerTeamRoutes.M2_TIP_SEC);
            double outBy = PartnerTeamRoutes.m2OutBy(a);
            assertTrue(al + ": out of the rear spill zone by " + outBy, outBy <= PartnerTeamRoutes.M2_SAFE_BY_SEC + 1e-9);
            double corridor = PartnerTeamRoutes.firstTimeIn(a, PartnerTeamRoutes.TEAM_M_CORRIDOR);
            assertTrue(al + ": side corridor at " + corridor, corridor >= PartnerTeamRoutes.TEAM_M_AT_REAR_FLOWER_SEC);
            assertEquals(al + ": across only after the hold", PartnerTeamRoutes.M2_HOLD_UNTIL_SEC, a.step(6).startSec, 1e-6);
        }
        // the hold: above the HIVE keep-out, below Team M's spot, outside the corridor
        RouteAnalysis a = m2().analyze();
        Rect hold = Footprint.of(PartnerTeamRoutes.M2_HOLD).bounds();
        assertTrue("above the HIVE keep-out", hold.minY > a.field().hiveKeepOut().maxY);
        assertTrue("below Team M's spot", hold.maxY < PartnerTeamRoutes.TEAM_M_SPOT.minY);
        assertTrue("right of the corridor", hold.minX > PartnerTeamRoutes.TEAM_M_CORRIDOR.maxX);
        // the planner's shooting band (31.5 to 41.5 in) and the back pointed at the cell
        double standoff = RouteShotGeometry.standoff(PartnerTeamRoutes.M2_SHOT, a.field().cell(a.step(3).targetSide));
        assertTrue("standoff " + standoff, standoff >= 31.5 && standoff <= 41.5);
        assertTrue(Math.toDegrees(RouteShotGeometry.aimError(PartnerTeamRoutes.M2_SHOT, a.field().cell(a.step(3).targetSide))) < 2.0);
        assertTrue("column C", PartnerTeamRoutes.M2_SHOT.x > TileGrid.seamIn(2) && PartnerTeamRoutes.M2_SHOT.x < SEAM_3);
        // our 2 + Team M's 4 = 6: no tip (their next 2 tip it); 3 would leave Team M's spot with less than 1 s to spare
        assertEquals(6, PartnerTeamRoutes.M2_VOLLEY + 4);
        assertTrue(PartnerTeamRoutes.M2_VOLLEY + 4 < GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD);
        RouteAnalysis more = PartnerTeamRoutes.m2WithVolley(PartnerTeamRoutes.M2_VOLLEY + 1).analyze();
        assertTrue("3 shots: out of the spot at " + PartnerTeamRoutes.m2SpotClearSec(more),
                PartnerTeamRoutes.m2SpotClearSec(more) > PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC - 1.0);
        assertTrue("2 shots leave more room", PartnerTeamRoutes.m2SpotClearSec(a) < PartnerTeamRoutes.m2SpotClearSec(more));
        assertTrue(m2().description().contains(PartnerTeamRoutes.m2MoreText(more)));
        assertTrue(m2().description().contains("their next 2 tip it (about 20 s)"));
    }

    /**
     * Situation: WATER BEARS with COASTSIDE CIRCUITS (tip 8 s; Coastside crosses from the top of the HIVE lane into the zone about 9 to
     * 11 s, then stays parked against the red wall across from the lane exit). Expected, both alliances: the robot is never in that
     * crossing band from 9.0 to 11.0 s, never in the spill zone of the cell Coastside tipped while its POLLEN fall (G409), and passes the parked
     * Coastside with at least 3 in to spare.
     */
    @Test
    public void waterBearsObeysTheCoastsideRules() {
        for (Alliance al : Alliance.values()) {
            RouteAnalysis a = waterBears().forAlliance(al).analyze();
            assertFalse(al + ": in Coastside's crossing", PartnerTeamRoutes.inBetween(a, PartnerTeamRoutes.COASTSIDE_CROSSING,
                    PartnerTeamRoutes.COASTSIDE_CROSSING_FROM_SEC, PartnerTeamRoutes.COASTSIDE_PARKED_SEC));
            assertFalse(al + "", PartnerTeamRoutes.inPartnerSpill(a));
            double passing = PartnerTeamRoutes.gapBetween(a, PartnerTeamRoutes.COASTSIDE_PARKED, PartnerTeamRoutes.COASTSIDE_PARKED_SEC,
                    PartnerTeamRoutes.waitStart(a));
            assertTrue(al + ": passing gap " + passing, passing >= 3.0);
            assertTrue(al + "", PartnerTeamRoutes.hiveFrameGap(a) > AutoPlanning.Checker.HIVE_KEEPOUT_MARGIN_IN - 1e-6);
        }
        RouteAnalysis m = m2().analyze();
        assertFalse(PartnerTeamRoutes.inPartnerSpill(m));
    }

    /**
     * Situation: the user asked whether the path outside the HIVE (PATH B) is more time efficient than the one under it (PATH A); checked
     * again with the falling-POLLEN rule and the own-half rule (PATH A now goes up the lane in our column C). Expected: PATH A breaks the
     * HIVE lane margin (our half of the lane is too narrow) and is not 0.5 s or more faster (its G409 finding, if any, only adds to
     * that). Both do the same work (8 shot, our tip), so the times compare fairly. PATH B fits with no finding, so it
     * is route 5, and the text quotes both times.
     */
    @Test
    public void theOutsidePathIsKeptBecauseTheHivePathDoesNotFitOnOurHalf() {
        AutoRoute pathA = PartnerTeamRoutes.waterBearsUnderHive();
        assertFalse(issuesOf(pathA, Issue.Rule.HIVE_KEEPOUT).isEmpty());
        assertTrue(issuesOf(pathA, Issue.Rule.SIDE_G402).isEmpty());
        RouteAnalysis a = pathA.analyze();
        RouteAnalysis b = waterBears().analyze();
        assertTrue(a.totalSeconds() + " vs " + b.totalSeconds(), a.totalSeconds() > b.totalSeconds() - 0.5);
        assertTrue(b.totalSeconds() <= RouteAnalysis.timeBudgetSec());
        assertEquals(8, b.pollenShot());
        assertEquals("PATH A does the same work", b.pollenShot(), a.pollenShot());
        assertEquals("PATH A does the same work", b.points(), a.points());
        String d = waterBears().description();
        assertTrue(d, d.contains(String.format(Locale.ROOT, "would end at %.1f s, %.1f s %s than this way", a.totalSeconds(),
                Math.abs(b.totalSeconds() - a.totalSeconds()), a.totalSeconds() < b.totalSeconds() ? "faster" : "slower")));
    }

    /**
     * Situation: what the drive team tells TEAM M. Expected: their first rear volley of 4 is fine, but no 8th POLLEN before our robot is
     * out of the rear cell's spill zone (on plan); a late first tip is no danger (the robot never enters that cell's spill zone, even
     * after a give-up); the hold above the HIVE is named.
     */
    @Test
    public void m2TellsTeamMWhenNotToFeedOurHive() {
        RouteAnalysis a = m2().analyze();
        RouteAnalysis g = a.giveUpPlan();
        String d = m2().description();
        assertTrue(d, d.contains(String.format(Locale.ROOT, "put no 8th POLLEN into that cell before about %.1f s",
                Math.ceil(PartnerTeamRoutes.m2OutBy(a) * 10.0 - 1e-9) / 10.0)));
        assertTrue(d, d.contains("Your first rear volley of 4 is fine (with our 2 it makes 6)"));
        for (RouteAnalysis r : new RouteAnalysis[] {a, g}) {
            assertTrue("never in the spill zone of the cell Team M tips", Double.isNaN(PartnerTeamRoutes.unsafeTipWindow(r, a.field().initialUpSide())[0]));
        }
        assertTrue(d, d.contains("A late tip is no danger to it"));
    }

    /**
     * Situation: the robot reaches its WAIT_FOR_TIP after the partner's tip (the camera starts a new 0.5 s steady count when the wait
     * starts). Expected: the plan charges that count, and the give-up time leaves the arrival plus the count plus 0.2 s for the camera's
     * frame timing.
     */
    @Test
    public void theGiveUpTimeLeavesTheCameraTimeToSeeTheTipAfterTheRobotArrives() {
        for (AutoRoute r : both()) {
            RouteAnalysis a = r.analyze();
            RouteAnalysis.StepInfo wait = waitStep(a);
            double giveUp = ((Step.WaitForTip) wait.step).giveUpSec();
            double confirmed = Math.max(wait.startSec, a.partnerTipSec()) + a.tipSettleSec();
            assertEquals(r.id() + ": the wait ends when the camera has seen the cell steady", confirmed, wait.endSec(), 1e-6);
            assertTrue(r.id() + ": give-up " + giveUp + " vs arrival " + wait.startSec, giveUp >= wait.startSec + a.tipSettleSec() + 0.2);
            assertTrue(r.id() + ": give-up " + giveUp + " vs the tip " + a.partnerTipSec(), giveUp >= confirmed + 0.2);
        }
    }

    /** Situation: every DRIVE of both routes. Expected: none starts with a turn on the spot (each turns while it drives, or not at all). */
    @Test
    public void noLegTurnsOnTheSpot() {
        TimingModel t = new TimingModel();
        for (AutoRoute r : both()) {
            RouteAnalysis a = r.analyze();
            for (RouteAnalysis.StepInfo info : a.steps()) {
                if (info.path != null && info.step instanceof Step.Drive) {
                    assertEquals(r.id() + " step " + info.index, 0.0, t.preTurnSeconds(info.path), 0.0);
                }
            }
        }
    }

    /**
     * Situation: the tip never comes (give-up plan). Expected: the volley is left out, so the robot still holds its pre-loads and skips
     * every FLOWER collect (G407: it must come empty), and it still parks with its LEAVE inside the budget; M^2 still crosses above the
     * HIVE at 14.0 s.
     */
    @Test
    public void withoutATipTheRobotSkipsTheVolleyAndTheCollectsButStillParks() {
        for (AutoRoute r : both()) {
            RouteAnalysis g = r.analyze().giveUpPlan();
            assertNotNull(r.id(), g);
            assertEquals(r.id(), 0, g.pollenShot());
            assertTrue(r.id(), g.park());
            assertTrue(r.id(), g.leave());
            for (RouteAnalysis.StepInfo info : g.steps()) {
                boolean flower = info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.FLOWER;
                assertTrue(r.id() + " step " + (info.index + 1) + ": a collect is skipped", !flower || info.skipped);
            }
            assertTrue(r.id(), g.totalSeconds() <= GameRules.AUTO_DURATION_SEC - AutoPlanning.Checker.TIME_SAFETY_MARGIN_SEC);
            assertTrue(r.id(), g.totalSeconds() <= GameRules.AUTO_DURATION_SEC);
        }
        RouteAnalysis m = m2().analyze();
        RouteAnalysis g = m.giveUpPlan();
        double holdUntil = ((Step.Wait) m2().step(5)).untilSec();
        assertEquals("across after the hold", holdUntil, g.step(6).startSec, 1e-6);
    }

    /**
     * Situation: M^2 after a give-up (the tip never came). Expected: the robot holds above the HIVE until 14.5 s (Team M in its spot by 14.0),
     * reaches the side corridor only after Team M, and still parks in time; on plan the hold is short.
     */
    @Test
    public void m2HoldsAboveTheHiveUntilTeamMHasPassed() {
        for (Alliance al : Alliance.values()) {
            AutoRoute r = m2().forAlliance(al);
            RouteAnalysis a = r.analyze();
            RouteAnalysis g = a.giveUpPlan();
            Step.Wait hold = (Step.Wait) r.step(5);
            assertTrue(hold.isUntil());
            assertEquals(PartnerTeamRoutes.M2_HOLD_UNTIL_SEC, hold.untilSec(), 1e-9);
            // 2026-12-16: with the 0.75 s shot and the measured 1.1 s spin-up the robot reaches the hold sooner (was under 1.0 s)
            assertTrue(al + ": on plan the hold is short", a.step(5).durationSec < 2.5);
            assertTrue(al + ": and shorter than after a give-up", a.step(5).durationSec < g.step(5).durationSec);
            double corridor = PartnerTeamRoutes.firstTimeIn(g, PartnerTeamRoutes.TEAM_M_CORRIDOR);
            assertTrue(al + ": side corridor at " + corridor, corridor >= PartnerTeamRoutes.TEAM_M_AT_REAR_FLOWER_SEC);
            assertTrue(al + ": still parks in time", g.park() && g.totalSeconds() <= RouteAnalysis.timeBudgetSec()
                    && g.totalSeconds() <= GameRules.AUTO_DURATION_SEC);
        }
        String d = m2().description();
        assertTrue(d, d.contains(String.format(Locale.ROOT, "waits there until %.1f s on the route clock", PartnerTeamRoutes.M2_HOLD_UNTIL_SEC)));
    }

    /**
     * Situation (review): a slow flywheel stretches the M^2 volley. Expected: the volley has its own end-by time: a volley that ends then
     * still has the robot out of Team M's spot by 13.5 s; the plan's volley ends before it.
     */
    @Test
    public void theM2VolleyEndsInTimeToLeaveTeamMsSpot() {
        RouteAnalysis a = m2().analyze();
        Step.Shoot shoot = (Step.Shoot) m2().step(3);
        assertTrue(shoot.hasEndBy());
        assertEquals(PartnerTeamRoutes.m2VolleyEndBy(a), shoot.endBySec(), 1e-9);
        RouteAnalysis.StepInfo info = a.step(3);
        assertTrue("the plan's volley ends first", info.endSec() < shoot.endBySec());
        double outIfCut = PartnerTeamRoutes.m2SpotClearSec(a) + (shoot.endBySec() - info.endSec());
        assertTrue("out by " + outIfCut, outIfCut <= PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC + 1e-9);
        assertTrue("0.1 s later would not be", outIfCut + 0.1 > PartnerTeamRoutes.M2_SPOT_CLEAR_BY_SEC);
        assertEquals("kept for BLUE", shoot.endBySec(), ((Step.Shoot) m2().forAlliance(Alliance.BLUE).step(3)).endBySec(), 1e-9);
        assertTrue(m2().description().contains(String.format(Locale.ROOT, "it stops at %.1f s at the latest", shoot.endBySec())));
    }

    /**
     * Situation (2026-12-16, WATER BEARS goes to the rear early; the hold below Coastside's path is gone): Coastside may turn as soon as it
     * is clear of the HIVE frame (y 90.1). Expected: the crossing starts at the HIVE frame's top edge; at the first shooting spot the robot's
     * back edge is above the crossing and its outline is clear of the spill zone of the cell Coastside tips; the robot has left the
     * crossing more than 3 s before Coastside may come (9 s) and is back in it only after Coastside must be parked (11 s).
     */
    @Test
    public void theWaterBearsShotIsAboveWhereCoastsideCanCross() {
        RouteAnalysis a = waterBears().analyze();
        Rect frame = a.field().hiveFrame();
        assertEquals(frame.maxY, PartnerTeamRoutes.COASTSIDE_CROSSING.minY, 1e-9);
        Rect shot = Footprint.of(PartnerTeamRoutes.WB_SHOT).bounds();
        assertTrue("back edge " + shot.minY, shot.minY > PartnerTeamRoutes.COASTSIDE_CROSSING.maxY);
        Rect tipSpill = a.field().spillZone(a.field().alliance(), a.field().initialUpSide());
        assertFalse("clear of the spill", Footprint.of(PartnerTeamRoutes.WB_SHOT).overlaps(tipSpill));
        double[] early = PartnerTeamRoutes.timesIn(a, PartnerTeamRoutes.COASTSIDE_CROSSING, 0.0, PartnerTeamRoutes.COASTSIDE_CROSSING_FROM_SEC);
        assertTrue("out of the crossing by " + early[1], early[1] <= PartnerTeamRoutes.COASTSIDE_CROSSING_FROM_SEC - 3.0);
        double backIn = PartnerTeamRoutes.coastsideCrossingAfterParkedSec(a);
        assertTrue("back in at " + backIn, backIn >= PartnerTeamRoutes.COASTSIDE_PARKED_SEC);
        assertTrue(waterBears().description().contains(String.format(Locale.ROOT, "It is back in Coastside's crossing only from %.1f s", backIn)));
    }

    /**
     * Situation (review): WATER BEARS gave up 0.24 s after a robot on plan reaches the rear FLOWER plus the camera's 0.5 s, so a
     * quarter-second stall cost all 4 shots. Expected: its give-up counts to the end of AUTO (a late volley skips the FLOWER collect after it),
     * leaving at least 1.5 s for a late arrival; the route still fits the 28 s budget on plan.
     */
    @Test
    public void waterBearsGivesUpByTheEndOfAutoSoALateArrivalStillShoots() {
        RouteAnalysis a = waterBears().analyze();
        RouteAnalysis.StepInfo wait = waitStep(a);
        assertTrue(((Step.WaitForTip) wait.step).giveUpByAutoEnd());
        assertEquals(GameRules.AUTO_DURATION_SEC, a.giveUpLimitSec(wait), 1e-9);
        double giveUp = ((Step.WaitForTip) wait.step).giveUpSec();
        assertEquals(GameRules.AUTO_DURATION_SEC - (a.totalSeconds() - wait.endSec()), a.latestGiveUpSec(wait), 1e-9);
        double arrivalSlack = giveUp - a.tipSettleSec() - wait.startSec;
        // the hold until Coastside is parked sets when it gets there; at least 1.2 s for a late arrival
        assertTrue("arrival slack " + arrivalSlack, arrivalSlack >= 1.2);
        assertTrue(a.totalSeconds() <= RouteAnalysis.timeBudgetSec());
        assertFalse("M^2 keeps the budget (its give-up is set by Team M's spot)", ((Step.WaitForTip) waitStep(m2().analyze()).step).giveUpByAutoEnd());
        assertTrue(waterBears().description().contains("The give-up time counts to the end of AUTO"));
    }

    /**
     * Situation (review): "no higher than the middle of the zone" let an 18 in Coastside overlap our park. Expected: the text gives the
     * real limit: Coastside reaches no more than 16.4 in into the zone (our park is 5.1 in deep, past the tape), and that leaves a gap.
     */
    @Test
    public void coastsideIsToldHowFarIntoTheZoneItMayReach() {
        double depth = PartnerTeamRoutes.coastsideZoneDepth();
        assertEquals(16.4, depth, 0.05);
        assertEquals("our park reaches 5.1 in into the zone", 5.1, PartnerTeamRoutes.parkOverlap(PartnerTeamRoutes.WATER_BEARS_PARK), 0.05);
        Rect park = Footprint.of(PartnerTeamRoutes.WATER_BEARS_PARK).bounds();
        assertTrue("our park is above it", park.minY > FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + depth);
        double middle = (FieldGeometry.RED_LOADING_ZONE_Y_MIN_IN + FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN) / 2.0;
        assertTrue("an 18 in robot centered on the middle would touch ours", middle + 9.0 > park.minY);
        String d = waterBears().description();
        assertTrue(d, d.contains(String.format(Locale.ROOT, "reaching no more than %.1f in into the zone", depth)));
        assertFalse(d, d.contains("middle of the zone"));
    }

    /**
     * Situation: M&Ms (2026-12-16 rework for TEAM 18233, who tips first), both alliances, on plan and when the tip never comes.
     * Expected: the plan assumes 18233's tip no later than our own anchor tip (9.75 s), with at least 3 s of slack (Checker); the
     * full plan ends inside the 28 s budget with that 3 s to spare; a tip seen after the switch takes the LATE branch (first volley,
     * collect, park: 4 shot, 8 points), the switch leaves the runner's park margin; no ERROR, 8 shot, 28 points, inside AUTO; our
     * outline stays 3 in or more from 18233's parked robot;
     * it holds until 21.0 s (18233 parked by 20.0 s + 1.0 s) and touches 18233's way in only after that; the text says it NEEDS 18233's OK.
     */
    @Test
    public void mAndMsWaitsFor18233AndKeepsClearOfItsParkAndWayIn() {
        AutoRoute red = RouteCatalog.byId(PartnerTeamRoutes.M_AND_MS);
        assertEquals(FirstTip.PARTNER, red.firstTip());
        assertTrue(red.partnerTipSec() + "", red.partnerTipSec() <= FlowerRoutes.anchorTipDoneSec() + EPS);
        RouteAnalysis plan = red.analyze();
        assertTrue("slack " + plan.partnerTipSlackSec(), plan.partnerTipSlackSec() >= AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
        assertTrue("ends at " + plan.totalSeconds(), plan.totalSeconds() <= RouteAnalysis.timeBudgetSec() - AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
        RouteAnalysis.StepInfo wait = plan.lateBranchWait();
        assertNotNull("M&Ms has a LATE branch", wait);
        double switchSec = plan.lateAfterSec(wait);
        assertEquals(Math.floor((plan.latestGiveUpSec(wait) - AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC) * 10.0) / 10.0, switchSec, 1e-6);
        assertTrue(((Step.WaitForTip) wait.step).giveUpSec() > switchSec);
        assertEquals("LATE: the first volley only", 4, plan.latePlan().pollenShot());
        assertEquals("LATE: LEAVE + PARK", 8, plan.latePlan().points());
        assertEquals(21.0, PartnerTeamRoutes.MM_HOLD_UNTIL_SEC, EPS);
        assertTrue(red.description().contains("NEEDS MERCY MECHS' OK"));
        assertTrue(red.description().contains(String.format(Locale.ROOT, "never closer than %.1f in to MERCY MECHS' parked robot",
                Math.floor(PartnerTeamRoutes.t18233Gap(red.analyze()) * 10.0) / 10.0)));
        int holds = 0;
        for (Step s : red.steps()) {
            if (s instanceof Step.Wait && ((Step.Wait) s).isUntil()) {
                assertEquals(PartnerTeamRoutes.MM_HOLD_UNTIL_SEC, ((Step.Wait) s).untilSec(), EPS);
                holds++;
            }
        }
        assertEquals("one hold until 18233 is parked", 1, holds);
        for (Alliance al : Alliance.values()) {
            AutoRoute r = red.forAlliance(al);
            RouteAnalysis a = r.analyze();
            for (Issue i : RouteValidator.check(r)) {
                assertFalse(al + ": " + i, i.isError());
            }
            assertEquals(al + "", 8, a.pollenShot());
            assertEquals(al + "", 28, a.points());
            RouteAnalysis[] plans = {a, a.latePlan(), a.giveUpPlan()};
            String[] names = {" on plan", " LATE", " no tip"};
            for (int k = 0; k < plans.length; k++) {
                RouteAnalysis p = plans[k];
                String what = al + names[k];
                assertTrue(what + ": " + p.totalSeconds(), p.totalSeconds() <= GameRules.AUTO_DURATION_SEC);
                assertTrue(what + " PARKS", p.park() && p.leave());
                double gap = PartnerTeamRoutes.t18233Gap(p);
                assertTrue(what + ": gap to 18233's park " + gap, gap >= PartnerTeamRoutes.T18233_CLEARANCE_IN - EPS);
                assertFalse(what + ": in 18233's way in before the hold ends",
                        PartnerTeamRoutes.inBetween(p, PartnerTeamRoutes.T18233_WAY, 0.0, PartnerTeamRoutes.MM_HOLD_UNTIL_SEC - 1e-6));
                assertTrue(what + ": it does slide in across that way after the hold",
                        PartnerTeamRoutes.inBetween(p, PartnerTeamRoutes.T18233_WAY, PartnerTeamRoutes.MM_HOLD_UNTIL_SEC, Double.POSITIVE_INFINITY));
            }
        }
    }

    /** Situation: a WAIT until a route clock time. Expected: it ends at that time whenever it starts, and takes no time if it starts later. */
    @Test
    public void aWaitUntilEndsAtItsClockTime() {
        AutoRoute r = AutoRoute.builder("until").start(58, org.firstinspires.ftc.teamcode.config.BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90)
                .waitSeconds(2.0).waitUntil(5.0).waitUntil(3.0).build();
        RouteAnalysis a = r.analyze();
        assertEquals(3.0, a.step(2).durationSec, EPS);
        assertEquals(5.0, a.step(2).endSec(), EPS);
        assertEquals(0.0, a.step(3).durationSec, EPS);
        assertEquals("WAIT until 5.0 s", r.step(2).describe());
        assertEquals(5.0, ((Step.Wait) r.forAlliance(Alliance.BLUE).step(2)).untilSec(), EPS);
    }

}
