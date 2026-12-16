package org.firstinspires.ftc.teamcode.logic.routes;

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
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Rule;
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/**
 * Tests the partner-tips-first routes ({@code PartnerTipRoutes}): the partner tips first, we shoot 4 into the REAR cell, then park.
 * Each route must be valid for both alliances, placeable (1 in, 3 degree margin), have slack for a late partner, and differ.
 */
public class PartnerTipRoutesTest {
    private static final double EPS = 1e-9;
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final Pattern TITLE = Pattern.compile("^TIP 2: \\S.*");
    private static final Pattern ID = Pattern.compile("^[a-z0-9]+(_[a-z0-9]+)*$");

    /** Every partner route except the single corner route {@code B6_TURN_SHOT_PARK}. */
    /** The PARK routes from the other starts (not the turned-shot route, not the HIDE twins). */
    private static List<AutoRoute> newRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute r : parkRoutes()) {
            if (!r.id().equals(PartnerTipRoutes.B6_TURN_SHOT_PARK)) {
                out.add(r);
            }
        }
        return out;
    }

    /** Every route of the family that ends with PARK (each has a HIDE twin, see HideTwinsTest). */
    private static List<AutoRoute> parkRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute r : PartnerTipRoutes.routes()) {
            if (!r.id().endsWith("_hide")) {
                out.add(r);
            }
        }
        return out;
    }

    private static AutoRoute byId(String id) {
        for (AutoRoute r : PartnerTipRoutes.routes()) {
            if (r.id().equals(id)) {
                return r;
            }
        }
        throw new AssertionError("no partner route " + id);
    }

    private static CellSpec rearCell() {
        return new AllianceField(new FieldModel(), Alliance.RED).cell(Side.REAR);
    }

    private static RouteAnalysis.StepInfo firstOf(RouteAnalysis a, Class<? extends Step> kind) {
        for (RouteAnalysis.StepInfo s : a.steps()) {
            if (kind.isInstance(s.step)) {
                return s;
            }
        }
        throw new AssertionError("no " + kind.getSimpleName());
    }

    /**
     * Situation: the whole family. Expected: 5 routes besides the turned B6 route (the straight B6 and the B6 side-shot routes left on
     * 2026-12-05: too close to the turned B6 route), all partnerTipsFirst(), with unique lowercase ids.
     */
    @Test
    public void theFamilyHasFiveNewRoutesAllPartnerFirstWithUniqueLowercaseIds() {
        List<AutoRoute> routes = PartnerTipRoutes.routes();
        assertEquals("5 routes besides the turned one", 5, newRoutes().size());
        Set<String> ids = new HashSet<String>();
        for (AutoRoute r : routes) {
            assertEquals(r.id() + " assumes the partner shoots the first tip", FirstTip.PARTNER, r.firstTip());
            assertTrue(r.id() + " is lowercase with underscores", ID.matcher(r.id()).matches());
            assertTrue("duplicate id " + r.id(), ids.add(r.id()));
        }
        Set<String> catalog = new HashSet<String>();
        for (AutoRoute r : RouteCatalog.all()) {
            assertTrue("duplicate id in the catalog: " + r.id(), catalog.add(r.id()));
        }
        assertTrue(catalog.containsAll(ids));
    }

    /** Situation: every title. Expected: it starts with the menu group "TIP 2:" once, and says how it ends (park or hide). */
    @Test
    public void everyTitleStartsWithTheGroupWordAndSaysHowItEnds() {
        for (AutoRoute r : PartnerTipRoutes.routes()) {
            assertTrue(r.id() + ": '" + r.title() + "'", TITLE.matcher(r.title()).matches());
            String rest = r.title().substring(r.title().indexOf(':') + 1);
            assertFalse(r.id() + " has a second group word in its title", rest.contains("TIP "));
            assertTrue(r.id() + ": '" + r.title() + "'", r.id().endsWith("_hide") ? r.title().contains("hide in the corner") : r.title().endsWith("park"));
        }
    }

    /** Situation: every route, for RED and BLUE. Expected: no ERROR; a WARN is allowed only if its step carries a note that explains it. */
    @Test
    public void everyRouteValidatesWithNoErrorForBothAlliances() {
        for (AutoRoute r : PartnerTipRoutes.routes()) {
            for (Alliance a : Alliance.values()) {
                for (Issue i : RouteValidator.check(r.forAlliance(a))) {
                    assertFalse(r.id() + " " + a + ": " + i.message, i.severity == Severity.ERROR);
                    assertTrue(r.id() + " " + a + " WARN on a step without a note: " + i.message, !r.step(i.stepIndex).note().isEmpty());
                }
            }
        }
    }

    /** Situation: robot set down 1 in and 3 degrees off, in all combinations. Expected: every placement is legal and valid. */
    @Test
    public void everyRouteSurvivesThePlacementMargin() {
        for (AutoRoute r : PartnerTipRoutes.routes()) {
            for (Alliance a : Alliance.values()) {
                StartRobustness.Report report = StartRobustness.check(r.forAlliance(a));
                assertTrue(r.id() + " " + a + ": " + report.summary() + " " + (report.newErrors().isEmpty() ? "" : report.newErrors().get(0).message), report.placementSafe());
            }
        }
    }

    /**
     * Situation: every SHOOT at the cell that comes up.
     * Expected: a WAIT_FOR_TIP before it ends at tip + settle time; no shot at a cell still down.
     */
    @Test
    public void everyShotAtTheCellThatComesUpWaitsForTheCameraFirst() {
        for (AutoRoute r : PartnerTipRoutes.routes()) {
            RouteAnalysis a = r.analyze();
            assertTrue(r.id(), a.partnerTipAssumed());
            Side comesUp = a.field().initialUpSide().opposite();
            int shoots = 0;
            for (RouteAnalysis.StepInfo s : a.steps()) {
                if (!(s.step instanceof Step.Shoot)) {
                    continue;
                }
                shoots++;
                assertEquals(r.id() + " shoots at the cell that comes up", comesUp, s.targetSide);
                assertTrue(r.id() + " the tip is there before the volley", s.targetWasUp);
                int wait = -1;
                for (int i = 0; i < s.index; i++) {
                    if (r.step(i).kind() == StepKind.WAIT_FOR_TIP) {
                        wait = i;
                    }
                }
                assertTrue(r.id() + " has a WAIT_FOR_TIP before the shot", wait >= 0);
                assertTrue(r.id() + " the wait lasts until the tip is confirmed (the tip plus the settle time)", a.step(wait).endSec() >= a.partnerTipConfirmedSec() - EPS);
                assertTrue(r.id() + " the volley starts only after that", s.launchSec >= a.partnerTipConfirmedSec() - EPS);
                assertTrue(r.id() + " is a tip-dependent volley", s.tipDependent);
            }
            assertEquals(r.id() + " fires one volley", 1, shoots);
        }
    }

    /** Situation: each wait's give-up time. Expected: latest the route allows, rounded down to a tenth of a second; the text quotes it. */
    @Test
    public void theGiveUpTimeIsTheLatestTheRouteAllowsAndTheTextQuotesIt() {
        for (AutoRoute r : newRoutes()) {
            RouteAnalysis a = r.analyze();
            RouteAnalysis.StepInfo wait = firstOf(a, Step.WaitForTip.class);
            double giveUp = ((Step.WaitForTip) wait.step).giveUpSec();
            double latest = a.latestGiveUpSec(wait);
            assertTrue(r.id() + ": " + giveUp + " is later than " + latest, giveUp <= latest + EPS);
            assertTrue(r.id() + ": " + giveUp + " is more than 0.1 s earlier than " + latest, giveUp > latest - 0.1 - EPS);
            assertTrue(r.id() + " says the give-up time", r.description().contains(String.format(Locale.ROOT, "gives up waiting at %.1f s", giveUp)));
        }
    }

    /** Situation: each route's partner slack. Expected: a finite latest partner tip after the assumed one; slack at least the minimum. */
    @Test
    public void everyRouteReportsAPositiveSlackForTheAssumedPartnerTime() {
        for (AutoRoute r : PartnerTipRoutes.routes()) {
            RouteAnalysis a = r.analyze();
            double latest = a.latestPartnerTipSec();
            double slack = a.partnerTipSlackSec();
            assertFalse(r.id() + " has a latest partner tip", Double.isNaN(latest) || Double.isInfinite(latest));
            assertEquals(r.id() + ": the slack is the latest tip minus the assumed one", latest - BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC, slack, EPS);
            assertTrue(r.id() + " slack " + slack, slack >= AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
        }
        for (AutoRoute r : newRoutes()) {
            RouteAnalysis a = r.analyze();
            assertTrue(r.id() + " prints the latest partner tip", r.description().contains(String.format(Locale.ROOT, "tips as late as %.1f s", a.latestPartnerTipSec())));
            assertTrue(r.id() + " prints the slack", r.description().contains(String.format(Locale.ROOT, "which is %.1f s of slack", a.partnerTipSlackSec())));
        }
    }

    /**
     * Situation: the partner tip at the latest reported time, then 0.5 s later.
     * Expected: at the latest time the robot still shoots and ends in budget; 0.5 s later the wait gives up and no volley is fired.
     */
    @Test
    public void theLatestPartnerTipReallyIsTheLatest() {
        for (AutoRoute r : newRoutes()) {
            double latest = r.analyze().latestPartnerTipSec();
            RouteAnalysis ok = RouteAnalysis.ofWithPartnerTipAt(r, latest);
            assertTrue(r.id() + " ends at " + ok.totalSeconds(), ok.totalSeconds() <= RouteAnalysis.timeBudgetSec() + 0.05);
            RouteAnalysis.StepInfo shoot = firstOf(ok, Step.Shoot.class);
            assertTrue(r.id() + " still shoots after the tip", shoot.launchSec >= latest + ok.tipSettleSec() - EPS);
            double lateTip = latest + 0.5;
            RouteAnalysis tooLate = RouteAnalysis.ofWithPartnerTipAt(r, lateTip);
            assertTrue(r.id() + ": a tip 0.5 s later is confirmed after the wait has given up", lateTip + tooLate.tipSettleSec() > ((Step.WaitForTip) firstOf(tooLate, Step.WaitForTip.class).step).giveUpSec());
        }
    }

    /**
     * Situation: what each new route can claim.
     * Expected: 3 + 5 = 8 points (LEAVE + PARK); our 4 POLLEN do not tip the empty cell; the partner's 20 is not ours.
     */
    @Test
    public void everyNewRouteIsWorthEightPointsAndBanksFourPollen() {
        int leave = GameRules.LEAVE_POINTS;
        int park = GameRules.PARK_POINTS;
        assertEquals(8, leave + park);
        for (AutoRoute r : PartnerTipRoutes.routes()) {
            boolean hide = r.id().endsWith("_hide");
            for (Alliance al : Alliance.values()) {
                RouteAnalysis a = r.forAlliance(al).analyze();
                assertTrue(r.id() + " " + al + " keeps its LEAVE", a.leave());
                assertEquals(r.id() + " " + al + " earns its PARK (a HIDE twin does not)", !hide, a.park());
                assertEquals(r.id() + " " + al, hide ? leave : leave + park, a.points());
                assertEquals(r.id() + " none of our volleys tips", 0, a.tips());
                assertEquals(r.id() + " the partner's tip is planned", 1, a.partnerTips());
                assertEquals(r.id() + " and is never counted as ours", GameRules.TIP_POINTS, a.partnerTipPoints());
                RouteAnalysis.StepInfo shoot = firstOf(a, Step.Shoot.class);
                assertEquals(r.id() + " the empty cell holds our 4", 4, shoot.pollenInCellAfter);
                assertEquals(r.id() + " the cell that came up holds no NECTAR", 0, shoot.nectarInCellBefore);
                assertEquals(r.id() + " ends with no POLLEN held", 0, a.pollenEnd());
            }
        }
    }

    /**
     * Situation: the volley clock by hand.
     * Expected: tip at 12 s, confirmed 0.5 s later, the volley starts then and the route ends inside the AUTO budget with minimum slack.
     * The flywheel spun up during the drive and the wait, so the volley costs only the aim time after a pre-spin, plus the part of
     * the gate opening not hidden behind the robot standing still (the wait, then the ALIGN settle), plus the shots.
     */
    @Test
    public void theVolleyStartsWhenTheCameraConfirmsAndEveryRouteFinishesWithMargin() {
        double confirmed = BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC + AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
        for (AutoRoute r : PartnerTipRoutes.routes()) {
            RouteAnalysis a = r.analyze();
            RouteAnalysis.StepInfo shoot = firstOf(a, Step.Shoot.class);
            double volley = BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC
                    + new TimingModel().gateWaitSeconds(BioBuzzConstants.Auto.AIM_SPINUP_SEC, shoot.stillWaitSec)
                    + 4 * BioBuzzConstants.Auto.TIME_PER_SHOT_SEC;
            if (!r.id().equals(PartnerTipRoutes.B6_TURN_SHOT_PARK)) {
                // the corner route steps about 2 in toward the cell first, so its volley starts a moment later
                assertEquals(r.id() + " fires when the tip is confirmed", confirmed, shoot.launchSec, 1e-6);
                assertEquals(r.id() + " the volley's length", volley, shoot.durationSec, 1e-6);
            }
            assertTrue(r.id() + " ends at " + a.totalSeconds(), a.totalSeconds() <= RouteAnalysis.timeBudgetSec() - AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
        }
    }

    /**
     * Situation: the robot while the partner shoots.
     * Expected: at its shooting pose before the assumed tip (the 12 s wait hides the drive); the nearest start (the A6 corner) is ready first.
     */
    @Test
    public void everyNewRouteIsReadyBeforeThePartnerTipsAndTheNearestOneIsReadyFirst() {
        double fastest = Double.POSITIVE_INFINITY;
        String fastestId = "";
        for (AutoRoute r : newRoutes()) {
            double ready = firstOf(r.analyze(), Step.WaitForTip.class).startSec;
            assertTrue(r.id() + " ready at " + ready, ready < BioBuzzConstants.Auto.PARTNER_FIRST_TIP_DONE_SEC - 3.0);
            assertTrue(r.id() + " says when it is ready", r.description().contains(String.format(Locale.ROOT, "at its shooting pose %.1f s after AUTO starts", ready)));
            if (ready < fastest) {
                fastest = ready;
                fastestId = r.id();
            }
        }
        assertEquals(PartnerTipRoutes.A6_SHOOT_PARK, fastestId);
    }

    /**
     * Situation: where each new route shoots from.
     * Expected: in the 30 to 38 in band, back to the cell, inside the TeleOp cone (30 degrees each side); the corner route is exempt.
     */
    @Test
    public void everyNewRouteShootsInsideTheBandAndTheConeOfTheSolver() {
        CellSpec cell = rearCell();
        for (AutoRoute r : newRoutes()) {
            Pose2 p = firstOf(r.analyze(), Step.Shoot.class).shootPose;
            double standoff = RouteShotGeometry.standoff(p, cell);
            assertTrue(r.id() + " standoff " + standoff, standoff >= AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN && standoff <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
            assertTrue(r.id() + " back at the cell", Math.toDegrees(RouteShotGeometry.aimError(p, cell)) <= AutoPlanning.Checker.SHOOT_AIM_TOLERANCE_DEG);
            Point2 launch = RouteShotGeometry.launchPoint(p);
            double offAxis = Math.toDegrees(Math.atan2(Math.abs(launch.x - cell.originX), launch.y - cell.originY));
            assertTrue(r.id() + " is " + offAxis + " degrees off the cell's axis", offAxis <= AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG);
        }
    }

    /**
     * Situation: the two shooting poses and the numbers the route texts quote.
     * Expected: pose 1 (A6, A4, A2, B1 routes): 38.7 in from the aim point (wedge tips 1.5 in off the rear wall), 0.75 in past the FLOWER keep-out, 1.18 in short of the center line (bumpers); pose 2 (C1 corridor route): 32.8 in out.
     */
    @Test
    public void theQuotedShootingPoseNumbersAreRight() {
        CellSpec cell = rearCell();
        Rect plate = new AllianceField(new FieldModel(), Alliance.RED).flowerPlate(1);
        double keepOutRight = plate.maxX + AutoPlanning.Checker.FLOWER_KEEPOUT_MARGIN_IN;
        // pose 1
        Pose2 one = firstOf(byId(PartnerTipRoutes.A6_SHOOT_PARK).analyze(), Step.Shoot.class).shootPose;
        assertEquals(60.5, one.x, 1e-9);
        // facing +y the robot's left is -x, so the launch point is right of the middle, toward +x
        double dx = (one.x - BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN) - cell.originX;
        double dy = (one.y + BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN) - cell.originY;
        assertEquals("by hand: the hypotenuse of the launch point to the aim point", Math.hypot(dx, dy), RouteShotGeometry.standoff(one, cell), 1e-9);
        assertEquals("38.7 in", 38.7, RouteShotGeometry.standoff(one, cell), 0.06);
        assertEquals("1.5 in off the rear wall", 1.5, FieldGeometry.SIZE_IN - (one.y + BioBuzzConstants.Robot.FRONT_EXTENT_IN), 1e-9);
        assertTrue("inside the band", RouteShotGeometry.standoff(one, cell) <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
        assertEquals("0.75 in past the FLOWER keep-out", 0.75, (one.x - BioBuzzConstants.Robot.LEFT_EXTENT_IN) - keepOutRight, 0.05);
        assertEquals("1.18 in short of the center line", 1.18, FieldGeometry.CENTER_IN - (one.x + BioBuzzConstants.Robot.RIGHT_EXTENT_IN), 0.05);
        String a6 = byId(PartnerTipRoutes.A6_SHOOT_PARK).description();
        assertTrue(a6, a6.contains(String.format(Locale.ROOT, "the shooting pose is %.1f in from the FLOWER keep-out and %.1f in from the center line",
                PartnerTipRoutes.keepOutGap1(), PartnerTipRoutes.centerGap1())));
        assertEquals("1.5 in off the wall (room for the camera turn)", 1.5, SIZE - BioBuzzConstants.Robot.FRONT_EXTENT_IN - one.y, 1e-9);
        // C1 (2026-12-16): the in-line pose 2 was 32.8 in, too close for the 33 in shot table; it now shoots from pose 1 too
        Pose2 two = firstOf(byId(PartnerTipRoutes.C1_SHOOT_PARK).analyze(), Step.Shoot.class).shootPose;
        assertTrue("C1 shoots from pose 1", two.distanceTo(one) < 1e-9);
        assertTrue("the text says so: " + byId(PartnerTipRoutes.C1_SHOOT_PARK).description(),
                byId(PartnerTipRoutes.C1_SHOOT_PARK).description().contains("in-line pose was 32.8 in from the aim point, too close for the shot table"));
    }

    /** Situation: each route's park note. Expected: it quotes the real LOADING ZONE overlap, wall gap and free zone length; the gap keeps LEAVE. */
    @Test
    public void theParkNotesQuoteTheRealOverlapAndWallGap() {
        for (AutoRoute r : parkRoutes()) {
            RouteAnalysis a = r.analyze();
            RouteAnalysis.StepInfo park = a.step(r.size() - 1);
            String note = park.step.note();
            assertTrue(r.id() + ": " + note, note.contains(String.format(Locale.ROOT, "overlapping it by %.1f in (PARK needs", a.parkOverlapIn())));
            Rect parked = Footprint.of(((Step.Park) park.step).pose()).bounds();
            double gap = parked.minX;
            assertTrue(r.id() + ": " + note, note.contains(String.format(Locale.ROOT, "%.1f in of the zone's length stays free",
                    FieldGeometry.RED_LOADING_ZONE_Y_MAX_IN - parked.maxY)));
            assertTrue(r.id() + ": " + note, note.contains(String.format(Locale.ROOT, "standing %.1f in off the wall", gap)));
            assertTrue(r.id() + " keeps LEAVE", gap >= AutoPlanning.Checker.LEAVE_WALL_MARGIN_IN);
        }
    }

    /**
     * Situation: all routes side by side.
     * Expected: no two routes drive the same poses (a start may be shared: the fastest legal start wins, plan decision 20); starts cover
     * the audience, red and rear walls; each has a description.
     */
    @Test
    public void theRoutesAreDifferentFromEachOtherAndEachIsDescribed() {
        Set<String> shapes = new HashSet<String>();
        Set<String> walls = new HashSet<String>();
        for (AutoRoute r : PartnerTipRoutes.routes()) {
            Pose2 s = r.startPose();
            StringBuilder shape = new StringBuilder();
            for (RouteAnalysis.StepInfo info : r.analyze().steps()) {
                shape.append(String.format(Locale.ROOT, "%.1f,%.1f,%.0f;", info.to.x, info.to.y, info.to.headingDegrees()));
            }
            assertTrue(r.id() + " has the same poses as another route", shapes.add(shape.toString()));
            walls.add(s.x < BioBuzzConstants.Robot.LEFT_EXTENT_IN + 1.0 ? "red" : s.y < 20.0 ? "audience" : "rear");
        }
        assertTrue("the starts use every own wall: " + walls, walls.containsAll(Arrays.asList("audience", "red", "rear")));
        for (AutoRoute r : newRoutes()) {
            String d = r.description();
            for (String part : new String[]{"WHY THIS START", "READY", "THE PARTNER MUST", "WE DO", "OUR POINTS", "WHY NO SECOND TIP", "WHAT COULD GO WRONG"}) {
                assertTrue(r.id() + " is missing the part " + part, d.contains(part));
            }
            assertTrue(r.id() + " says that about 60 percent of shots land", d.contains("60 percent"));
            assertFalse(r.id() + " has the start tile", r.startTile().isEmpty());
        }
    }

    /**
     * Situation: 4 into the rear cell, the rear FLOWER collect (the empty robot takes its 4), a second volley of those 4, partner tip at 12 s.
     * Expected: the plan ends after the AUTO budget: only an early partner makes it fit (FlowerRoutes).
     */
    @Test
    public void aSecondTipDoesNotFitSoNoRouteTriesIt() {
        double[] flower = FieldGeometry.FLOWER_CENTERS_IN[1];
        AutoRoute second = AutoRoute.builder("second_tip_try").partnerTipsFirst().title("Aggressive: try the second tip")
                .start(28.0, SIZE - BioBuzzConstants.Robot.FRONT_EXTENT_IN, 90.0)
                .driveConstant(28.0, 123.0, 90.0)
                .driveConstant(60.5, 123.0, 90.0)
                .driveConstant(60.5, SIZE - BioBuzzConstants.Robot.FRONT_EXTENT_IN - 0.6, 90.0)
                .waitForTip(GameRules.AUTO_DURATION_SEC)
                .shootUp(60.5, SIZE - BioBuzzConstants.Robot.FRONT_EXTENT_IN - 0.6, 90.0, 4)
                .driveConstant(60.5, 118.0, 90.0)
                .intakeFlower(flower[0], flower[1], 4)
                .shootUp(4)
                .park(12.0, 108.0, 0.0)
                .build();
        RouteAnalysis a = second.analyze();
        assertNotNull(a.step(0));
        assertTrue("it ends at " + a.totalSeconds() + " s, over the " + RouteAnalysis.timeBudgetSec() + " s budget",
                a.totalSeconds() > RouteAnalysis.timeBudgetSec());
        assertTrue("and tolerates no partner at 12 s: latest tip " + a.latestPartnerTipSec(), a.partnerTipSlackSec() < 0.0);
    }

    /**
     * Situation: the two PARK routes with the longest drive from the audience wall (B1 and C1, back on that wall).
     * Expected: they park 2 in farther off the red wall than the other parks facing it (odometry drifts more on a long drive), and still
     * overlap the LOADING ZONE by 3 in or more.
     */
    @Test
    public void theLongDrivesFromTheAudienceWallParkFartherOffTheWall() {
        for (String id : new String[]{PartnerTipRoutes.B1_SHOOT_PARK, PartnerTipRoutes.C1_SHOOT_PARK}) {
            AutoRoute r = RouteCatalog.byId(id);
            Step last = r.steps().get(r.steps().size() - 1);
            Pose2 park = ((Step.Park) last).pose();
            assertEquals(id, ParkPoses.LOW_FACING_WALL.x + ParkPoses.LONG_DRIVE_EXTRA_GAP_IN, park.x, EPS);
            assertTrue(id, RouteCatalog.parkDepth(park.x, park.y, park.headingDegrees()) >= AutoPlanning.Checker.PARK_MIN_OVERLAP_IN);
        }
    }

    /**
     * Situation: routes from A2 (the longest run to the rear shooting pose). Expected: the corner before the leg up to the shooting pose is
     * past the shooting pose (east) and 6 in lower than the other routes' corner, and the robot there stays 0.5 in or more off the center line.
     */
    @Test
    public void theA2RoutesTurnUpFromPastTheShootingPoseAndLower() {
        for (String id : new String[]{PartnerTipRoutes.A2_SHOOT_PARK, PartnerTipRoutes.A2_SHOOT_HIDE}) {
            AutoRoute r = RouteCatalog.byId(id);
            Step.Drive past = null;
            for (Step s : r.steps()) {
                if (s instanceof Step.Drive && "past the FLOWER".equals(((Step.Drive) s).label())) {
                    past = (Step.Drive) s;
                }
            }
            assertNotNull(id, past);
            Pose2 corner = past.target();
            assertEquals(PartnerTipRoutes.A2_CORNER_X, corner.x, EPS);
            assertEquals(PartnerTipRoutes.ACROSS_Y - 6.0, corner.y, EPS);
            double centerGap = FieldGeometry.CENTER_IN - Footprint.of(corner).bounds().maxX;
            assertTrue(id + " center-line gap " + centerGap, centerGap >= AutoPlanning.Checker.SIDE_LINE_MARGIN_IN);
        }
    }
}
