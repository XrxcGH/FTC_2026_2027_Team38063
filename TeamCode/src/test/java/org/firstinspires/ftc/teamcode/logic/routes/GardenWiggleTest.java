package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import com.kinetic.KineticTunable;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.render.RouteStepList;

/**
 * The GARDEN pick-up of all 4 in the plan (mentor, after watching the robot: "the robot should not pause to try and intake; move
 * forward intaking, then immediately back up once the wall is hit, and repeat"). It drives in to the wall, backs up
 * {@code Auto.GARDEN_WIGGLE_BACK_IN} (6 in) at once and drives in again to the same pose, never deeper, then backs out. No standing
 * dwell. A pick-up of fewer than 4 (or with POLLEN held) keeps the old standing pick-up.
 */
public class GardenWiggleTest {
    private static final double EPS = 1e-9;
    private static final double FRONT = BioBuzzConstants.Robot.FRONT_EXTENT_IN;
    private static final double FRAC = BioBuzzConstants.Auto.INTAKE_APPROACH_SPEED_FRACTION;
    private final int shippedCount = BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT;
    private final double shippedBack = BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN;
    private final double shippedDwell = BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC;

    @After
    public void restore() {
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = shippedCount;
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = shippedBack;
        BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC = shippedDwell;
    }

    private static Step.Intake garden() {
        return (Step.Intake) AutoRoute.builder("g").start(9.5, 30, -90).intakeGarden(5.9, 1.4, 9.5, FRONT + 0.2, -90, 4).build().step(1);
    }

    private static RouteAnalysis.StepInfo firstGarden(RouteAnalysis plan) {
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                return info;
            }
        }
        throw new AssertionError("no GARDEN INTAKE in " + plan.route().id());
    }

    /** Situation: the shipped settings. Expected: one wiggle of 6.0 in, a 0.2 s wall stop (the mentor's ask). */
    @Test
    public void theShippedWiggleIsOnceAndSixInches() {
        assertEquals(1, BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT);
        assertEquals(6.0, BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN, 0.0);
        assertEquals(0.2, BioBuzzConstants.Auto.GARDEN_WALL_STALL_SEC, 0.0);
        assertTrue("6 in stays in front of the 7 in line-up pose", BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN < BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN);
    }

    /**
     * Situation: a GARDEN pick-up of all 4 facing the audience wall.
     * Expected: no standing dwell; the wiggle backs up 6 in straight along the heading from the pick-up pose and drives in again to
     * exactly that pose: no pose of it is deeper (closer to the wall) than the pick-up pose or behind the line-up pose, none is beside
     * the line in.
     */
    @Test
    public void theWiggleBacksUpAlongTheLineAndComesBackToThePickUpPoseNeverDeeper() {
        StraightPickup sp = StraightPickup.of(garden());
        assertFalse("no standing dwell", sp.dwells);
        assertEquals(1, sp.wiggles);
        assertEquals(6.0, sp.wiggleBackIn, EPS);
        assertTrue("starts at the pick-up pose", sp.wiggleOut.start().distanceTo(sp.pickUp) < EPS);
        assertTrue("ends at the pick-up pose", sp.wiggleIn.end().distanceTo(sp.pickUp) < EPS);
        Pose2 backed = sp.wiggleOut.end();
        assertEquals("backed up 6 in, away from the wall (facing it: up the field)", sp.pickUp.y + 6.0, backed.y, EPS);
        assertEquals(sp.pickUp.x, backed.x, EPS);
        for (DrivePath leg : new DrivePath[] {sp.wiggleOut, sp.wiggleIn}) {
            for (int i = 0; i <= 20; i++) {
                Pose2 p = leg.poseAt(leg.length() * i / 20.0);
                assertTrue("never deeper than the pick-up pose: " + p, sp.alongIn(p) <= sp.standoffIn + EPS);
                assertTrue("never behind the line-up pose: " + p, sp.alongIn(p) >= -EPS);
                assertEquals("on the line in", 0.0, sp.offLineIn(p), 1e-6);
                assertEquals("never turns", sp.pickUp.heading, p.heading, 1e-9);
            }
        }
        // the copies the runner makes keep the wiggle and the no-dwell rule
        assertEquals(1, sp.startingAt(sp.lineUp).wiggles);
        assertEquals(1, sp.alongside(sp.lineUp).wiggles);
        assertFalse(sp.startingAt(sp.lineUp).dwells);
        // the old standing pick-up: no wiggle, it stands
        assertTrue(sp.standing().dwells);
        assertEquals(0, sp.standing().wiggles);
    }

    /**
     * Situation: a floor pick-up, and a GARDEN one with the count or the back-up at 0.
     * Expected: the floor one stands for its dwell (as before). The GARDEN one has no wiggle and no standing: in, the wait at the wall, out.
     */
    @Test
    public void aFloorPickUpStandsAndAZeroSettingGardenGoesInAndOutAtOnce() {
        Step.Intake floor = (Step.Intake) AutoRoute.builder("f").start(40, 40, -90).intakeFloor(40, 20, 40, 30, -90, 1).build().step(1);
        StraightPickup f = StraightPickup.of(floor);
        assertTrue(f.dwells);
        assertEquals(0, f.wiggles);
        assertNull(f.wiggleOut);
        TimingModel m = new TimingModel();
        assertEquals(floor.dwellSec(), m.atPickupSeconds(f, floor, false), 0.0);
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 0;
        assertEquals(0, StraightPickup.of(garden()).wiggles);
        double pause = BioBuzzConstants.Auto.GARDEN_WALL_PAUSE_SEC;
        assertEquals("only the wait at the wall", pause, m.atPickupSeconds(StraightPickup.of(garden()), garden(), false), 1e-12);
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 1;
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = 0.0;
        assertEquals(0, StraightPickup.of(garden()).wiggles);
        assertEquals(0.0, m.gardenWiggleSeconds(StraightPickup.of(garden()), false), 0.0);
        assertEquals("only the wait at the wall", pause, m.atPickupSeconds(StraightPickup.of(garden()), garden(), false), 1e-12);
    }

    /**
     * Situation: the plan of a GARDEN pick-up after a volley of 4 (holds 0) and after a volley of 3 (holds 1, room for only 3 of 4).
     * Expected: BOTH wiggle with no standing (drive in + wiggle + back-out): the GARDEN always wiggles (2026-12-09); holding 1, the
     * runner's G407 clock turns the intake off in time.
     */
    @Test
    public void withoutRoomForAllTheGardenPollenItStillWiggles() {
        RouteAnalysis.StepInfo empty = firstGarden(holding(4).analyze());
        RouteAnalysis.StepInfo one = firstGarden(holding(3).analyze());
        assertEquals(0, empty.pollenBefore);
        assertEquals(1, one.pollenBefore);
        assertEquals(1, empty.straightPickup.wiggles);
        assertFalse(empty.straightPickup.dwells);
        assertEquals(1, one.straightPickup.wiggles);
        assertFalse(one.straightPickup.dwells);
        TimingModel m = new TimingModel();
        StraightPickup e = empty.straightPickup;
        assertEquals("no standing", m.legSeconds(e.approach, FRAC) + m.gardenWiggleSeconds(e, false) + m.gardenWallPauseSeconds(e)
                + m.legSeconds(e.retreatPath, FRAC, true), empty.pickupSec, 1e-9);
        StraightPickup o = one.straightPickup;
        Step.Intake in = (Step.Intake) one.step;
        assertEquals("no standing either", m.legSeconds(o.approach, FRAC, true) + m.gardenWiggleSeconds(o, true) + m.gardenWallPauseSeconds(o)
                + m.legSeconds(o.retreatPath, FRAC, true), one.pickupSec, 1e-9);
        assertEquals(m.gardenWallPauseSeconds(o), m.atPickupSeconds(o, in, true) - m.gardenWiggleSeconds(o, true), 1e-12);
    }

    /**
     * Situation: the GARDEN start shortcut (holds 0, room for 4, asks for all 4 like the routes; 2026-12-16, was 3).
     * Expected: it wiggles too (the GARDEN always wiggles); its time is the wiggle, not the dwell.
     */
    @Test
    public void theGardenShortcutWigglesToo() {
        int seen = 0;
        for (StartShortcuts.Shortcut s : StartShortcuts.all()) {
            for (Pose2 start : s.standardStarts) {
                RouteAnalysis plan = s.template.build(start).analyze();
                for (RouteAnalysis.StepInfo info : plan.steps()) {
                    if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                        Step.Intake in = (Step.Intake) info.step;
                        assertEquals("test premise: the shortcut takes 4", BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN, in.expectedCount());
                        assertEquals("test premise: it holds 0", 0, info.pollenBefore);
                        assertEquals(plan.route().id() + ": it wiggles", 1, info.straightPickup.wiggles);
                        assertFalse(plan.route().id() + ": no standing", info.straightPickup.dwells);
                        assertEquals(plan.route().id() + ": the wiggle and the waits are its time", plan.timing().gardenWiggleSeconds(info.straightPickup, false)
                                + plan.timing().gardenWallPauseSeconds(info.straightPickup), plan.timing().atPickupSeconds(info.straightPickup, in, false), 1e-12);
                        seen++;
                    }
                }
            }
        }
        assertTrue("found the GARDEN shortcut", seen > 0);
    }

    /** Shoots {@code shots} of the 4 pre-loads, drives to the GARDEN line-up pose and takes the GARDEN (RED frame, facing the wall). */
    private static AutoRoute holding(int shots) {
        return AutoRoute.builder("hold").start(FieldGeometry.RED_HIVE_AXIS_X_IN, FRONT, -90).shootUp(shots)
                .driveConstant(9.5, FRONT + 0.8 + BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN, -90)
                .intakeGarden(5.9, 1.4, 9.5, FRONT + 0.8, -90, 4).build();
    }

    /**
     * Situation: a back-up longer than the 7 in line-up standoff (only possible past Kinetic's range), and Kinetic's max.
     * Expected: it stops at the line-up pose; Kinetic's max never goes behind it.
     */
    @Test
    public void theBackUpNeverGoesBehindTheLineUpPose() throws Exception {
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = 20.0;
        StraightPickup sp = StraightPickup.of(garden());
        assertEquals(sp.standoffIn, sp.wiggleBackIn, EPS);
        assertTrue(sp.wiggleOut.end().distanceTo(sp.lineUp) < 1e-9);
        KineticTunable back = BioBuzzConstants.Auto.class.getField("GARDEN_WIGGLE_BACK_IN").getAnnotation(KineticTunable.class);
        assertTrue("Kinetic max " + back.max() + " <= the standoff", back.max() <= BioBuzzConstants.Auto.INTAKE_LINEUP_STANDOFF_IN);
    }

    /**
     * Situation: the time of a GARDEN pick-up of all 4, with the shipped 3.0 s dwell and with other dwells.
     * Expected: drive in + the wiggle (back-up leg and drive-in leg of 6 in, each with its settle) + back-out: no dwell at all, so
     * INTAKE_DWELL_GARDEN_SEC changes nothing. The wiggle (about 1.9 s) is shorter than the old 3.0 s stand.
     */
    @Test
    public void aFullGardenPickUpHasNoStandingDwell() {
        TimingModel m = new TimingModel();
        Step.Intake in = garden();
        StraightPickup sp = StraightPickup.of(in);
        double wiggle = m.legSeconds(sp.wiggleOut, FRAC) + m.legSeconds(sp.wiggleIn, FRAC);
        assertEquals(wiggle, m.gardenWiggleSeconds(sp, false), EPS);
        assertEquals(wiggle + m.gardenWallPauseSeconds(sp), m.atPickupSeconds(sp, in, false), EPS);
        assertTrue("about 1.9 s: " + wiggle, wiggle > 1.7 && wiggle < 2.1);
        // 6 in at 30 % of the cruise speed, twice, each with its settle
        assertEquals(2 * (m.translationSeconds(6.0, FRAC) + BioBuzzConstants.Auto.SETTLE_SEC), wiggle, 1e-9);
        double inOut = m.legSeconds(sp.approach, FRAC) + m.legSeconds(sp.retreatPath, FRAC);
        double waits = m.gardenWallPauseSeconds(sp);
        assertEquals("no dwell, only the waits at the wall", inOut + wiggle + waits, m.straightPickupSeconds(sp, in), EPS);
        assertTrue("shorter than the old stand", wiggle < in.dwellSec());
        for (double dwell : new double[] {0.5, 5.0}) {
            BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC = dwell;
            Step.Intake other = garden();
            assertEquals(dwell, other.dwellSec(), 0.0);
            assertEquals("the dwell " + dwell + " s changes nothing", inOut + wiggle + waits, m.straightPickupSeconds(StraightPickup.of(other), other), EPS);
        }
    }

    /**
     * Situation: route 5 (shoot 4, GARDEN 4, park), planned with the wiggle and with none.
     * Expected: the GARDEN step takes drive in + wiggle + back-out (none: drive in + back-out), never a dwell; the step list says
     * "back 6 in, in again" and the route note says it does not stop.
     */
    @Test
    public void route5HasNoDwellAndItsStepListNamesTheWiggle() {
        AutoRoute r = RouteCatalog.byId(SelfTipRoutes.GARDEN_CARRY_PARK);
        RouteAnalysis with = r.analyze();
        RouteAnalysis.StepInfo g = firstGarden(with);
        TimingModel m = with.timing();
        StraightPickup sp = g.straightPickup;
        double wiggle = m.gardenWiggleSeconds(sp, g.pollenBefore > 0);
        assertTrue(wiggle > 1.7);
        double waits = m.gardenWallPauseSeconds(sp);
        assertEquals(m.legSeconds(sp.approach, FRAC) + wiggle + waits + m.legSeconds(sp.retreatPath, FRAC, true), g.pickupSec, 1e-9);
        boolean listed = false;
        for (RouteStepList.Line line : RouteStepList.of(r, Alliance.RED).lines()) {
            listed |= line.text.equals("Take 4 POLLEN at GARDEN (back 6 in, in again)");
        }
        assertTrue("the step list names the wiggle", listed);
        // built fresh: RouteCatalog keeps the notes of the first build in this run (a test may have set other numbers then)
        String note = null;
        for (AutoRoute fresh : SelfTipRoutes.routes()) {
            if (fresh.id().equals(r.id())) {
                note = fresh.step(g.index).note();
            }
        }
        assertTrue("the route note names the wiggle: " + note, note.contains("WIGGLES once") && note.contains("backs up 6.0 in"));
        assertTrue("the route note names the wait at the wall: " + note, note.contains("it waits 1.0 s"));
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = 0;
        RouteAnalysis without = r.analyze();
        RouteAnalysis.StepInfo g0 = firstGarden(without);
        assertEquals(0, g0.straightPickup.wiggles);
        double oneWait = m.gardenWallPauseSeconds(g0.straightPickup);
        assertEquals("in, one wait, out", m.legSeconds(sp.approach, FRAC) + oneWait + m.legSeconds(sp.retreatPath, FRAC, true), g0.pickupSec, 1e-9);
        assertEquals("the wiggle and its wait are the only difference", with.totalSeconds() - wiggle - (waits - oneWait), without.totalSeconds(), 1e-6);
        for (RouteStepList.Line line : RouteStepList.of(r, Alliance.RED).lines()) {
            assertFalse("no wiggle, no wiggle words: " + line.text, line.text.contains("in again"));
        }
    }

    /** Every route the robot can run with a GARDEN pick-up: the catalog and the GARDEN start shortcut from its standard starts. */
    private static List<AutoRoute> gardenRoutes() {
        List<AutoRoute> out = new ArrayList<AutoRoute>();
        List<AutoRoute> red = new ArrayList<AutoRoute>(RouteCatalog.all());
        for (StartShortcuts.Shortcut s : StartShortcuts.all()) {
            for (Pose2 start : s.standardStarts) {
                red.add(s.template.build(start));
            }
        }
        for (AutoRoute r : red) {
            for (Step s : r.steps()) {
                if (s instanceof Step.Intake && ((Step.Intake) s).source() == IntakeSource.GARDEN) {
                    out.add(r);
                    break;
                }
            }
        }
        return out;
    }

    /**
     * Situation: the longest wiggle Kinetic accepts (its max count and back-up), every GARDEN route, RED and BLUE.
     * Expected: the wiggle is still shorter than the old 3.0 s stand, and no route gets a time ERROR (over 30 s), so no wiggle value
     * Kinetic saves can refuse a route at INIT.
     */
    @Test
    public void theLongestWiggleKineticAcceptsNeverRefusesAGardenRoute() throws Exception {
        List<AutoRoute> routes = gardenRoutes();
        assertTrue("some GARDEN routes: " + routes.size(), routes.size() >= 5);
        KineticTunable count = BioBuzzConstants.Auto.class.getField("GARDEN_WIGGLE_COUNT").getAnnotation(KineticTunable.class);
        KineticTunable back = BioBuzzConstants.Auto.class.getField("GARDEN_WIGGLE_BACK_IN").getAnnotation(KineticTunable.class);
        BioBuzzConstants.Auto.GARDEN_WIGGLE_COUNT = (int) count.max();
        BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN = back.max();
        StraightPickup longest = StraightPickup.of(garden());
        assertTrue("the longest wiggle is shorter than the old stand", new TimingModel().gardenWiggleSeconds(longest, false) < shippedDwell);
        for (AutoRoute red : routes) {
            for (Alliance a : Alliance.values()) {
                AutoRoute r = red.forAlliance(a);
                RouteAnalysis plan = r.analyze();
                assertTrue(r.id() + "/" + a + " fits the 30 s AUTO: " + plan.totalSeconds(), plan.totalSeconds() <= GameRules.AUTO_DURATION_SEC);
                for (Issue i : RouteValidator.check(r)) {
                    assertFalse(r.id() + "/" + a + ": " + i, i.isError() && i.rule == Issue.Rule.TIME_G401);
                }
            }
        }
    }
}
