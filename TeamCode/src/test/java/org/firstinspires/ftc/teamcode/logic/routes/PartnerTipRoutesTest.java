package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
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
import org.firstinspires.ftc.teamcode.logic.routes.Issue.Severity;
import org.junit.Test;

/**
 * Tests the TIP 2 routes of the menu (the partner tips first, since 2026-12-16: the merged partner FLOWER route and the side-FLOWER
 * route of {@code PartnerTipRoutes}): we shoot 4 into the REAR cell, collect a FLOWER, shoot its 4 (our tip), then park. Each route must
 * be valid for both alliances, placeable (1 in, 3 degree margin), have slack for a late partner, and differ.
 */
public class PartnerTipRoutesTest {
    private static final double EPS = 1e-9;
    private static final double SIZE = FieldGeometry.SIZE_IN;
    private static final Pattern TITLE = Pattern.compile("^PARTNER TIP: \\S.*");
    private static final Pattern ID = Pattern.compile("^[a-z0-9]+(_[a-z0-9]+)*$");

    /** The menu routes where the partner shoots the first tip (title "PARTNER TIP:"). */
    private static List<AutoRoute> routes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        for (AutoRoute r : RouteCatalog.all()) {
            if (r.title().startsWith("PARTNER TIP:")) {
                out.add(r);
            }
        }
        return out;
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

    /** Routes 4 and 5 (the B6 routes): both shoot from the same turned pose (one builder in PartnerTipRoutes), so both are treated alike. */
    private static boolean isSideFlower(AutoRoute r) {
        return r.id().equals(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK) || r.id().equals(PartnerTipRoutes.B6_GARDEN_TIP_PARK);
    }

    /** Situation: routes 4 and 5. Expected: every planned volley fires from one pose, the reason isSideFlower() groups them. */
    @Test
    public void routesFourAndFiveShootFromTheSamePose() {
        Pose2 first = null;
        int volleys = 0;
        for (String id : new String[]{PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK, PartnerTipRoutes.B6_GARDEN_TIP_PARK}) {
            AutoRoute r = RouteCatalog.byId(id);
            for (RouteAnalysis.StepInfo s : r.analyze().steps()) {
                if (!(s.step instanceof Step.Shoot) || r.giveUpOnly(s.index)) {
                    continue;
                }
                first = first == null ? s.shootPose : first;
                assertTrue(id + " shoots from " + s.shootPose + ", not " + first + ": check isSideFlower()",
                        s.shootPose.distanceTo(first) < 0.01 && Math.abs(s.shootPose.headingDegrees() - first.headingDegrees()) < 0.01);
                volleys++;
            }
        }
        assertTrue("both routes have volleys", volleys >= 2);
    }

    /** Situation: the TIP 2 routes. Expected: the merged FLOWER route and the side-FLOWER route, both partnerTipsFirst(), unique lowercase ids. */
    @Test
    public void theTipTwoRoutesAreTheTwoFlowerRoutesAllPartnerFirstWithUniqueLowercaseIds() {
        List<String> ids = new ArrayList<String>();
        for (AutoRoute r : routes()) {
            assertEquals(r.id() + " assumes the partner shoots the first tip", FirstTip.PARTNER, r.firstTip());
            assertTrue(r.id() + " is lowercase with underscores", ID.matcher(r.id()).matches());
            ids.add(r.id());
        }
        assertEquals(java.util.Arrays.asList(FlowerRoutes.PARTNER_FLOWER_PARK, PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK,
                PartnerTipRoutes.B6_GARDEN_TIP_PARK), ids);
        assertEquals("PartnerTipRoutes holds the side-FLOWER and GARDEN routes", 2, PartnerTipRoutes.routes().size());
        Set<String> catalog = new HashSet<String>();
        for (AutoRoute r : RouteCatalog.all()) {
            assertTrue("duplicate id in the catalog: " + r.id(), catalog.add(r.id()));
        }
    }

    /** Situation: every title. Expected: it starts with the menu group "PARTNER TIP:" once and says that it parks. */
    @Test
    public void everyTitleStartsWithTheGroupWordAndSaysItParks() {
        for (AutoRoute r : routes()) {
            assertTrue(r.id() + ": '" + r.title() + "'", TITLE.matcher(r.title()).matches());
            String rest = r.title().substring(r.title().indexOf(':') + 1);
            assertFalse(r.id() + " has a second group word in its title", rest.contains("TIP "));
            assertTrue(r.id() + ": '" + r.title() + "'", r.title().contains("park"));
        }
    }

    /** Situation: every route, for RED and BLUE. Expected: no ERROR; a WARN is allowed only if its step carries a note that explains it. */
    @Test
    public void everyRouteValidatesWithNoErrorForBothAlliances() {
        for (AutoRoute r : routes()) {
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
        for (AutoRoute r : routes()) {
            for (Alliance a : Alliance.values()) {
                StartRobustness.Report report = StartRobustness.check(r.forAlliance(a));
                assertTrue(r.id() + " " + a + ": " + report.summary() + " " + (report.newErrors().isEmpty() ? "" : report.newErrors().get(0).message), report.placementSafe());
            }
        }
    }

    /**
     * Situation: every SHOOT at the cell that comes up.
     * Expected: a WAIT_FOR_TIP before it ends at tip + settle time; no shot at a cell still down; two volleys, both tip-dependent.
     */
    @Test
    public void everyShotAtTheCellThatComesUpWaitsForTheCameraFirst() {
        for (AutoRoute r : routes()) {
            RouteAnalysis a = r.analyze();
            assertTrue(r.id(), a.partnerTipAssumed());
            Side comesUp = a.field().initialUpSide().opposite();
            int shoots = 0;
            for (RouteAnalysis.StepInfo s : a.steps()) {
                if (!(s.step instanceof Step.Shoot) || r.giveUpOnly(s.index)) {
                    continue;       // a volley only for "no tip seen" fires at the cell UP from the start (GardenNoTipSimTest)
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
            assertEquals(r.id() + " fires two volleys", 2, shoots);
        }
    }

    /**
     * Situation: the side-FLOWER route's switch and give-up times (the merged route's are checked in LateBranchTest).
     * Expected (2026-12-16, it has a LATE branch now): the switch is the full plan's latest give-up less the runner's late-volley park
     * margin, rounded down to a tenth; the give-up is the LATE branch's latest (rounded down to a tenth), after the switch; both count to
     * the end of AUTO; the text quotes both.
     */
    @Test
    public void theGiveUpTimeIsTheLatestTheRouteAllowsAndTheTextQuotesIt() {
        AutoRoute r = RouteCatalog.byId(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK);
        RouteAnalysis a = r.analyze();
        RouteAnalysis.StepInfo wait = a.lateBranchWait();
        assertNotNull(r.id() + " has a LATE branch", wait);
        assertTrue(((Step.WaitForTip) wait.step).giveUpByAutoEnd());
        double switchSec = a.lateAfterSec(wait);
        double fullLatest = a.latestGiveUpSec(wait);
        assertEquals(Math.floor((fullLatest - AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC) * 10.0) / 10.0, switchSec, 1e-6);
        double giveUp = ((Step.WaitForTip) wait.step).giveUpSec();
        RouteAnalysis late = a.latePlan();
        double latest = late.latestGiveUpSec(late.step(wait.index));
        assertTrue(r.id() + ": " + giveUp + " is later than " + latest, giveUp <= latest + EPS);
        assertTrue(r.id() + ": " + giveUp + " is more than 0.1 s earlier than " + latest, giveUp > latest - 0.1 - EPS);
        assertTrue(giveUp > switchSec);
        assertTrue(r.id() + " says the switch time", r.description().contains(String.format(Locale.ROOT, "SEEN BY %.1f s", switchSec)));
        assertTrue(r.id() + " says the give-up time", r.description().contains(String.format(Locale.ROOT, "SEEN LATER, up to %.1f s", giveUp)));
        assertTrue(r.id() + " says the give-up time", r.description().contains(String.format(Locale.ROOT, "NOT SEEN by %.1f s", giveUp)));
    }

    /**
     * Situation: each route's partner slack.
     * Expected: the assumed tip is no later than our own anchor tip; a finite latest partner tip with at least the minimum slack (3 s)
     * after the assumed one; a partner the minimum slack slower still gets the 4-shot volley before the give-up (the LATE branch).
     */
    @Test
    public void everyRouteReportsAPositiveSlackForTheAssumedPartnerTime() {
        for (AutoRoute r : routes()) {
            RouteAnalysis a = r.analyze();
            double latest = a.latestPartnerTipSec();
            double slack = a.partnerTipSlackSec();
            assertFalse(r.id() + " has a latest partner tip", Double.isNaN(latest) || Double.isInfinite(latest));
            assertEquals(r.id() + ": the slack is the latest tip minus the assumed one", latest - a.partnerTipSec(), slack, EPS);
            assertTrue(r.id() + " assumes a partner no slower than our anchor tip", a.partnerTipSec() <= FlowerRoutes.anchorTipDoneSec() + EPS);
            assertTrue(r.id() + " slack " + slack, slack >= AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
            RouteAnalysis.StepInfo wait = a.lateBranchWait();
            assertNotNull(r.id() + " has a LATE branch", wait);
            double lastVolleyTip = ((Step.WaitForTip) wait.step).giveUpSec() - a.tipSettleSec();
            assertTrue(r.id() + ": a slower partner still gets a volley until " + lastVolleyTip,
                    lastVolleyTip - a.partnerTipSec() >= AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
        }
    }

    /**
     * Situation: the side-FLOWER route with the partner tip at the latest reported time, then 0.5 s later.
     * Expected: at the latest time the robot still shoots and ends by its give-up limit (the end of AUTO: its give-up counts to 30 s);
     * a tip 0.5 s later is confirmed after the switch, so the robot takes the LATE branch (no second volley).
     */
    @Test
    public void theLatestPartnerTipReallyIsTheLatest() {
        AutoRoute r = RouteCatalog.byId(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK);
        double latest = r.analyze().latestPartnerTipSec();
        RouteAnalysis ok = RouteAnalysis.ofWithPartnerTipAt(r, latest);
        RouteAnalysis.StepInfo okWait = firstOf(ok, Step.WaitForTip.class);
        assertEquals(GameRules.AUTO_DURATION_SEC, ok.giveUpLimitSec(okWait), 0.0);
        assertTrue(r.id() + " ends at " + ok.totalSeconds(), ok.totalSeconds() <= ok.giveUpLimitSec(okWait) + 0.05);
        RouteAnalysis.StepInfo shoot = firstOf(ok, Step.Shoot.class);
        assertTrue(r.id() + " still shoots after the tip", shoot.launchSec >= latest + ok.tipSettleSec() - EPS);
        double lateTip = latest + 0.5;
        RouteAnalysis tooLate = RouteAnalysis.ofWithPartnerTipAt(r, lateTip);
        assertTrue(r.id() + ": a tip 0.5 s later is confirmed after the switch", lateTip + tooLate.tipSettleSec() > tooLate.lateAfterSec(tooLate.lateBranchWait()));
        assertTrue(r.id() + ": the full plan would end after AUTO", tooLate.totalSeconds() > GameRules.AUTO_DURATION_SEC - AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC);
    }

    /**
     * Situation: what each route can claim.
     * Expected: 3 + 5 + 20 = 28 points (LEAVE + PARK + our tip with the FLOWER's 4); the first 4 do not tip the empty cell; the
     * partner's 20 is not ours; the robot ends empty.
     */
    @Test
    public void everyRouteIsWorthTwentyEightPointsWithItsOwnTip() {
        int leave = GameRules.LEAVE_POINTS;
        int park = GameRules.PARK_POINTS;
        int tip = GameRules.TIP_POINTS;
        assertEquals(28, leave + park + tip);
        for (AutoRoute r : routes()) {
            for (Alliance al : Alliance.values()) {
                RouteAnalysis a = r.forAlliance(al).analyze();
                assertTrue(r.id() + " " + al + " keeps its LEAVE", a.leave());
                assertTrue(r.id() + " " + al + " earns its PARK", a.park());
                assertEquals(r.id() + " " + al, leave + park + tip, a.points());
                assertEquals(r.id() + " the second volley tips the cell (our tip)", 1, a.tips());
                assertEquals(r.id() + " the partner's tip is planned", 1, a.partnerTips());
                assertEquals(r.id() + " and is never counted as ours", GameRules.TIP_POINTS, a.partnerTipPoints());
                RouteAnalysis.StepInfo shoot = firstOf(a, Step.Shoot.class);
                assertEquals(r.id() + " the empty cell holds our 4", 4, shoot.pollenInCellAfter);
                assertFalse(r.id() + " the first 4 do not tip it", shoot.tipped);
                assertEquals(r.id() + " the cell that came up holds no NECTAR", 0, shoot.nectarInCellBefore);
                assertEquals(r.id() + " ends with no POLLEN held", 0, a.pollenEnd());
            }
        }
    }

    /**
     * Situation: the volley clock by hand.
     * Expected: the merged route fires when the camera confirms the tip; the flywheel spun up during the drive and the wait, so the
     * volley costs only the aim time after a pre-spin, plus the part of the gate opening not hidden behind the robot standing still,
     * plus the shots. Routes 4 and 5 (side FLOWER, GARDEN) shoot from a turned pose and are not held to that clock. The full plan ends inside
     * the AUTO budget with the minimum slack. Both count their give-up to the end of AUTO (30 s): with the latest tip the full plan ends
     * the runner's late-volley park margin before it; the LATE branch and the no-tip plan end by 30 s.
     */
    @Test
    public void theVolleyStartsWhenTheCameraConfirmsAndEveryRouteFinishesInTheBudget() {
        for (AutoRoute r : routes()) {
            RouteAnalysis a = r.analyze();
            RouteAnalysis.StepInfo shoot = firstOf(a, Step.Shoot.class);
            double confirmed = a.partnerTipSec() + AutoAimSettings.Tags.HIVE_STABLE_SEEN_SEC;
            double volley = BioBuzzConstants.Auto.AIM_AFTER_PRESPIN_SEC
                    + new TimingModel().gateWaitSeconds(BioBuzzConstants.Auto.AIM_SPINUP_SEC, shoot.stillWaitSec)
                    + 4 * BioBuzzConstants.Auto.TIME_PER_SHOT_SEC;
            if (!isSideFlower(r)) {
                assertEquals(r.id() + " fires when the tip is confirmed", confirmed, shoot.launchSec, 1e-6);
                assertEquals(r.id() + " the volley's length", volley, shoot.durationSec, 1e-6);
            }
            double margin = AutoPlanning.Run.LATE_VOLLEY_PARK_MARGIN_SEC;
            assertTrue(r.id() + " ends at " + a.totalSeconds(), a.totalSeconds() <= RouteAnalysis.timeBudgetSec() - AutoPlanning.Checker.PARTNER_TIP_MIN_SLACK_SEC);
            RouteAnalysis latest = RouteAnalysis.ofWithPartnerTipAt(r, a.latestPartnerTipSec());
            assertTrue(r.id() + " with the latest tip ends at " + latest.totalSeconds(), latest.totalSeconds() <= GameRules.AUTO_DURATION_SEC - margin + 0.05);
            assertTrue(r.id() + " LATE ends at " + a.latePlan().totalSeconds(), a.latePlan().totalSeconds() <= GameRules.AUTO_DURATION_SEC);
            assertTrue(r.id() + " no tip ends at " + a.giveUpPlan().totalSeconds(), a.giveUpPlan().totalSeconds() <= GameRules.AUTO_DURATION_SEC);
        }
    }

    /** Situation: the robot while the partner shoots. Expected: at its shooting pose 1 s or more before the assumed tip. */
    @Test
    public void everyRouteIsReadyBeforeThePartnerTips() {
        for (AutoRoute r : routes()) {
            RouteAnalysis a = r.analyze();
            double ready = firstOf(a, Step.WaitForTip.class).startSec;
            assertTrue(r.id() + " ready at " + ready, ready <= a.partnerTipSec() - 1.0);
        }
    }

    /**
     * Situation: where each route shoots from.
     * Expected: in the range band, back to the cell, inside the shooting cone ({@code AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG}, 50 degrees
     * each side); the turned shot of routes 4 and 5 is exempt from the cone (it is checked in PartnerRouteDataTest).
     */
    @Test
    public void everyRouteShootsInsideTheBandAndTheConeOfTheSolver() {
        CellSpec cell = rearCell();
        for (AutoRoute r : routes()) {
            for (RouteAnalysis.StepInfo s : r.analyze().steps()) {
                if (!(s.step instanceof Step.Shoot) || r.giveUpOnly(s.index)) {
                    continue;       // a volley only for "no tip seen" fires at the other cell (checked by the route check)
                }
                Pose2 p = s.shootPose;
                double standoff = RouteShotGeometry.standoff(p, cell);
                assertTrue(r.id() + " standoff " + standoff, standoff >= AutoPlanning.Checker.SHOOT_STANDOFF_MIN_IN && standoff <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
                assertTrue(r.id() + " back at the cell", Math.toDegrees(RouteShotGeometry.aimError(p, cell)) <= AutoPlanning.Checker.SHOOT_AIM_TOLERANCE_DEG);
                if (isSideFlower(r)) {
                    continue;
                }
                Point2 launch = RouteShotGeometry.launchPoint(p);
                double offAxis = Math.toDegrees(Math.atan2(Math.abs(launch.x - cell.originX), launch.y - cell.originY));
                assertTrue(r.id() + " is " + offAxis + " degrees off the cell's axis", offAxis <= AutoAimSettings.AutoShoot.SHOOT_CONE_HALF_ANGLE_DEG);
            }
        }
    }

    /**
     * Situation: the old partner shooting pose 1 (the A6 to B1 routes until 2026-12-16), now WATER BEARS' first shot.
     * Expected: 38.7 in from the aim point (wedge tips 1.5 in off the rear wall), 0.75 in past the FLOWER keep-out, 1.18 in short of the
     * center line (bumpers).
     */
    @Test
    public void theQuotedShootingPoseNumbersAreRight() {
        CellSpec cell = rearCell();
        Rect plate = new AllianceField(new FieldModel(), Alliance.RED).flowerPlate(1);
        double keepOutRight = plate.maxX + AutoPlanning.Checker.FLOWER_KEEPOUT_MARGIN_IN;
        Pose2 one = PartnerTeamRoutes.WB_SHOT;
        assertEquals(60.5, one.x, 1e-9);
        // facing +y the robot's left is -x, so the launch point is right of the middle, toward +x
        double dx = (one.x - BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN) - cell.originX;
        double dy = (one.y + BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN) - cell.originY;
        assertEquals("by hand: the hypotenuse of the launch point to the aim point", Math.hypot(dx, dy), RouteShotGeometry.standoff(one, cell), 1e-9);
        assertEquals("38.7 in", 38.7, RouteShotGeometry.standoff(one, cell), 0.06);
        assertEquals("1.5 in off the rear wall", 1.5, SIZE - (one.y + BioBuzzConstants.Robot.FRONT_EXTENT_IN), 1e-9);
        assertTrue("inside the band", RouteShotGeometry.standoff(one, cell) <= AutoPlanning.Checker.SHOOT_STANDOFF_MAX_IN);
        assertEquals("0.75 in past the FLOWER keep-out", 0.75, (one.x - BioBuzzConstants.Robot.LEFT_EXTENT_IN) - keepOutRight, 0.05);
        assertEquals("1.18 in short of the center line", 1.18, FieldGeometry.CENTER_IN - (one.x + BioBuzzConstants.Robot.RIGHT_EXTENT_IN), 0.05);
        Pose2 used = firstOf(RouteCatalog.byId(PartnerTeamRoutes.WATER_BEARS).analyze(), Step.Shoot.class).shootPose;
        assertTrue("WATER BEARS shoots its first 4 from it", used.distanceTo(one) < 1e-9);
    }

    /** Situation: each route's park note. Expected: it quotes the real LOADING ZONE overlap, wall gap and free zone length; the gap keeps LEAVE. */
    @Test
    public void theParkNotesQuoteTheRealOverlapAndWallGap() {
        for (AutoRoute r : routes()) {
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

    /** Situation: the routes side by side. Expected: no two routes drive the same poses; each has a description and a start tile. */
    @Test
    public void theRoutesAreDifferentFromEachOtherAndEachIsDescribed() {
        Set<String> shapes = new HashSet<String>();
        for (AutoRoute r : routes()) {
            StringBuilder shape = new StringBuilder();
            for (RouteAnalysis.StepInfo info : r.analyze().steps()) {
                shape.append(String.format(Locale.ROOT, "%.1f,%.1f,%.0f;", info.to.x, info.to.y, info.to.headingDegrees()));
            }
            assertTrue(r.id() + " has the same poses as another route", shapes.add(shape.toString()));
            assertTrue(r.id() + " has a description", r.description().contains("POINTS") && r.description().contains("WHAT TO WATCH"));
            assertFalse(r.id() + " has the start tile", r.startTile().isEmpty());
        }
    }

    /**
     * Situation: 4 into the rear cell, the rear FLOWER collect (the empty robot takes its 4), a second volley of those 4, partner tip at 12 s.
     * Expected: the plan ends after the AUTO budget. The TIP 2 routes assume a partner no slower than our anchor tip (about 9.75 s); a
     * tip at 12 s gets only their LATE branch (no second tip).
     */
    @Test
    public void aSecondTipDoesNotFitWithAPartnerTipAtTwelveSeconds() {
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
        for (AutoRoute r : routes()) {
            assertTrue(r.id() + " assumes a partner no slower than our anchor tip", r.partnerTipSec() <= FlowerRoutes.anchorTipDoneSec() + EPS);
            assertTrue(r.id() + ": a tip at 12 s gets only the LATE branch", r.analyze().latestPartnerTipSec() < 12.0);
        }
    }
}
