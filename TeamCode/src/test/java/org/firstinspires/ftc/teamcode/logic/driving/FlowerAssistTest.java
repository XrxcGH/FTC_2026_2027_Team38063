package org.firstinspires.ftc.teamcode.logic.driving;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;

/**
 * The FLOWER collect (hold LT in BioBuzzRobot) on a simple test robot: FOLLOW drives at 20 in/s toward each point and turns to the end
 * heading; HOLD stands still; ROBOT power moves it at 40 in/s per unit of power. FLOWER 0 is on the left wall at y = 47.3 in: the
 * robot faces the wall (heading 180 deg) and its center's x is its distance from the wall. The settings are fixed here (not the
 * constants files), so the numbers below stay true while the team tunes: standoff 6 in, drive in at most 6 in, clear 6 in.
 */
public class FlowerAssistTest {
    private static final double DT = 0.02;
    private static final double FLOWER_Y = 47.281;
    /** The robot center's distance from the wall at the collect spot: plate edge + standoff + robot center to front edge. */
    private static final double START_X = FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN + 6.0 + BioBuzzConstants.Robot.FRONT_EXTENT_IN;

    private final AllianceField field = new AllianceField(new FieldModel(), Alliance.RED);

    private static FlowerAssist.Config cfg() {
        FlowerAssist.Config c = FlowerAssist.Config.fromConstants();
        c.maxRangeIn = 36.0;
        c.lineUpTolIn = 0.5;
        c.lineUpDeg = 2.0;
        c.arriveSpeedInS = 1.0;
        c.timeoutSpeedInS = 10.0;
        c.timeoutExtraSec = 2.0;
        c.overrideStick = 0.5;
        c.overrideSec = 0.2;
        c.standoffIn = 6.0;
        c.driveInMaxIn = 6.0;
        c.clearIn = 6.0;
        c.drivePower = 0.25;
        c.centerKpPerIn = 0.05;
        c.headingKpPerDeg = 0.02;
        c.progressIn = 0.05;
        c.stallSec = 0.3;
        c.extendSec = 0.55;
        c.collectSec = 1.5;
        c.stowTimeoutSec = 3.0;
        return c;
    }

    /** A tiny robot that does what the assist says. {@code wallX}: the shovel stops against the FLOWER's back wall at this x (NaN = none). */
    private final class Bot {
        Pose2 pose;
        double speed;
        double t;
        int next;
        List<double[]> route;
        final FlowerAssist assist = new FlowerAssist(field, cfg());
        FlowerAssist.Outputs last;
        boolean trusted = true;
        double stick;
        boolean other;
        double wallX = Double.NaN;
        boolean blockedOut;
        /** s for the robot's speed to follow the power (0 = at once); a real robot coasts on after the power turns around. */
        double lagSec;
        double vfNow;
        double vlNow;

        Bot(Pose2 start) {
            pose = start;
            step(false);              // the button is seen up once first
        }

        FlowerAssist.Outputs step(boolean held) {
            FlowerAssist.Inputs in = new FlowerAssist.Inputs();
            in.nowSec = t;
            in.held = held;
            in.otherFeatureActive = other;
            in.pose = pose;
            in.speedInS = speed;
            in.poseTrusted = trusted;
            in.stickMagnitude = stick;
            last = assist.update(in);
            move(last);
            t += DT;
            return last;
        }

        void move(FlowerAssist.Outputs o) {
            double x = pose.x;
            double y = pose.y;
            double h = pose.heading;
            if (o.driveMode == AutoShootController.DriveMode.FOLLOW) {
                if (o.waypoints != route) {
                    route = o.waypoints;
                    next = 0;
                }
                if (next < route.size()) {
                    double[] p = route.get(next);
                    double d = Math.hypot(p[0] - x, p[1] - y);
                    double s = Math.min(d, 20.0 * DT);
                    if (d > 1e-9) {
                        x += (p[0] - x) / d * s;
                        y += (p[1] - y) / d * s;
                    }
                    speed = s / DT;
                    if (d <= 0.3) {
                        next++;
                    }
                } else {
                    speed = 0.0;
                }
                double e = Angles.error(h, o.holdPose.heading);
                h += Math.max(-3.0 * DT, Math.min(3.0 * DT, e));
            } else if (o.driveMode == AutoShootController.DriveMode.ROBOT) {
                double vf = o.cmdForward * 40.0;
                double vl = o.cmdStrafe * 40.0;
                if (lagSec > 0.0) {
                    vfNow += (vf - vfNow) * DT / lagSec;
                    vlNow += (vl - vlNow) * DT / lagSec;
                    vf = vfNow;
                    vl = vlNow;
                }
                if (blockedOut && vf < 0.0) {
                    vf = 0.0;
                    vl = 0.0;
                }
                x += (vf * Math.cos(h) - vl * Math.sin(h)) * DT;
                y += (vf * Math.sin(h) + vl * Math.cos(h)) * DT;
                h += o.cmdTurn * 4.0 * DT;
                if (!Double.isNaN(wallX) && x < wallX) {
                    x = wallX;            // the shovel is against the FLOWER's back wall
                }
                speed = Math.hypot(x - pose.x, y - pose.y) / DT;
            } else {
                speed = 0.0;
            }
            pose = new Pose2(x, y, Angles.normalize(h));
        }

        /** Holds the button up to {@code sec} seconds or until the state is {@code until}; true if it got there. */
        boolean holdUntil(FlowerAssist.State until, double sec) {
            double end = t + sec;
            while (t < end) {
                if (step(true).state == until) {
                    return true;
                }
            }
            return false;
        }
    }

    /** A robot already in front of FLOWER 0, a little off the spot and turned (it lines up first). */
    private Bot nearFlower() {
        return new Bot(Pose2.ofDegrees(START_X + 4.0, FLOWER_Y - 5.0, 160.0));
    }

    /** Situation: the collect spot of FLOWER 0. Expected: robot center on the FLOWER's centerline, facing the wall, front edge 6 in from the plate. */
    @Test
    public void theCollectSpotIsCenteredAndFacingTheFlower() {
        FlowerAssist a = new FlowerAssist(field, cfg());
        assertEquals(0, a.nearestFlower(Pose2.ofDegrees(24.0, FLOWER_Y - 8.0, 0.0)));
        assertEquals("no FLOWER near the field center", -1, a.nearestFlower(Pose2.ofDegrees(72.0, 72.0, 0.0)));
        Pose2 spot = a.collectStart(0);
        assertEquals("centered on the FLOWER", FLOWER_Y, spot.y, 1e-9);
        assertEquals(START_X, spot.x, 1e-9);
        assertEquals("front (the intake) toward the FLOWER", 180.0, Math.abs(spot.headingDegrees()), 1e-9);
        assertEquals("front edge 6 in from the plate", 6.0, a.gapIn(0, spot), 1e-9);
    }

    /** Situation: hold the button near FLOWER 0. Expected: shovel stowed while lining up, then out with the robot still for EXTEND_SEC, then it drives in. */
    @Test
    public void theShovelGoesOutOnTheSpotBeforeDrivingIn() {
        Bot b = nearFlower();
        assertEquals(FlowerAssist.State.LINE_UP, b.step(true).state);
        assertEquals(AutoShootController.DriveMode.FOLLOW, b.last.driveMode);
        assertFalse("stowed while lining up", b.last.shovelOut);
        assertFalse(b.last.intakeOn);
        // the shovel may start out in the last 1.5 in of the seating (the swing stays clear of the plate there)
        double outAt = Double.NaN;
        for (double end = b.t + 4.0; b.t < end && b.last.state != FlowerAssist.State.EXTEND; ) {
            b.step(true);
            if (b.last.shovelOut && Double.isNaN(outAt)) {
                outAt = b.t;
                assertTrue("out only close to the spot", b.pose.distanceTo(new Pose2(START_X, FLOWER_Y, b.pose.heading)) <= 1.5 + 0.5);
            }
        }
        assertEquals("reaches the spot: " + b.last.message, FlowerAssist.State.EXTEND, b.last.state);
        if (Double.isNaN(outAt)) {
            outAt = b.t;
        }
        assertTrue(b.last.shovelOut);
        assertEquals(AutoShootController.DriveMode.HOLD, b.last.driveMode);
        assertEquals("on the centerline", FLOWER_Y, b.pose.y, 0.5);
        assertTrue(b.holdUntil(FlowerAssist.State.DRIVE_IN, 2.0));
        assertTrue("the shovel was out EXTEND_SEC before driving in", b.t - outAt >= 0.55 - 0.05);
        assertTrue(b.last.shovelOut);
        assertEquals(AutoShootController.DriveMode.ROBOT, b.last.driveMode);
        assertEquals("slowly forward", BioBuzzConstants.Shovel.COLLECT_DRIVE_IN_POWER, b.last.cmdForward, 1e-9);
    }

    /** Situation: the shovel hits the FLOWER's back wall 3 in after the spot. Expected: the stall stops the drive in there (before the 6 in limit). */
    @Test
    public void aStallAgainstTheBackWallEndsTheDriveIn() {
        Bot b = nearFlower();
        b.wallX = START_X - 3.0;
        assertTrue(b.holdUntil(FlowerAssist.State.DRIVE_IN, 6.0));
        assertTrue("stops: " + b.last.message, b.holdUntil(FlowerAssist.State.COLLECT, 3.0));
        assertEquals("against the back wall", START_X - 3.0, b.pose.x, 1e-9);
        assertEquals(AutoShootController.DriveMode.ROBOT, b.last.driveMode);
        assertEquals(0.0, b.last.cmdForward, 0.0);
    }

    /** Situation: nothing stops the robot. Expected: it stops at the longest drive in (6 in past the spot). */
    @Test
    public void theLongestDriveInIsTheHardLimit() {
        Bot b = nearFlower();
        assertTrue(b.holdUntil(FlowerAssist.State.DRIVE_IN, 6.0));
        double startX = b.pose.x;
        assertTrue(b.holdUntil(FlowerAssist.State.COLLECT, 3.0));
        double in = startX - b.pose.x;
        assertTrue("about 6 in: " + in, in >= 6.0 - 0.3 && in <= 6.0 + 0.3);
    }

    /** Situation: at the back wall. Expected: the robot waits COLLECT_SEC with the intake on and the shovel out, then wiggles. */
    @Test
    public void itWaitsWithTheIntakeOnThenBacksOut() {
        Bot b = nearFlower();
        b.wallX = START_X - 3.0;
        assertTrue(b.holdUntil(FlowerAssist.State.COLLECT, 6.0));
        double collectAt = b.t;
        int jogs = 0;
        boolean wasLifted = false;
        while (b.step(true).state == FlowerAssist.State.COLLECT) {
            assertTrue(b.last.intakeOn);
            assertTrue(b.last.shovelOut);
            assertEquals(0.0, b.last.cmdForward, 0.0);
            if (b.last.shovelLift && !wasLifted) {
                jogs++;
            }
            wasLifted = b.last.shovelLift;
        }
        assertEquals("shovel jogs at the back wall", BioBuzzConstants.Shovel.COLLECT_JOG_COUNT, jogs);
        assertFalse("down again before the wiggle", b.last.shovelLift);
        assertEquals(FlowerAssist.State.WIGGLE, b.last.state);
        assertTrue("waited COLLECT_SEC", b.t - collectAt >= BioBuzzConstants.Shovel.COLLECT_SEC - 1e-9);
    }

    /** Situation: the wait is over. Expected: it backs up COLLECT_WIGGLE_IN, pushes in again (shovel out, intake on), then backs out. */
    @Test
    public void itWigglesOnceThenBacksOut() {
        for (double lag : new double[] {0.0, 0.25}) {
            wigglesOnce(lag);
        }
    }

    /** One wiggle with the robot's speed lagging the power by {@code lagSec}: it still pushes the full wiggle back in. */
    private void wigglesOnce(double lagSec) {
        Bot b = nearFlower();
        b.lagSec = lagSec;
        b.wallX = START_X - 3.0;
        assertTrue(b.holdUntil(FlowerAssist.State.WIGGLE, 8.0));
        boolean backed = false;
        boolean pushed = false;
        double farX = b.pose.x;
        double backInX = 0.0;
        while (b.step(true).state == FlowerAssist.State.WIGGLE) {
            assertTrue("the TeleOp applies the assist's drive while it wiggles", b.assist.driving());
            assertTrue(b.last.intakeOn);
            assertTrue(b.last.shovelOut);
            backed |= b.last.cmdForward < 0.0;
            pushed |= backed && b.last.cmdForward > 0.0;
            farX = Math.max(farX, b.pose.x);
            backInX = Math.max(backInX, farX - b.pose.x);
            assertTrue("gives up in time", b.t < 20.0);
        }
        assertTrue("backed up, lag " + lagSec, backed);
        assertTrue("pushed in again, lag " + lagSec, pushed);
        // x grows away from this FLOWER: from its farthest point it really drove back in about the whole wiggle
        assertTrue("drove back in " + backInX + " in, lag " + lagSec, backInX >= BioBuzzConstants.Shovel.COLLECT_WIGGLE_IN - 0.3);
        assertEquals(FlowerAssist.State.BACK_OUT, b.last.state);
    }

    /** Situation: backing out. Expected: the shovel stays out until the front edge is 6 in from the plate, then it stows with a DONE rumble. */
    @Test
    public void itBacksOutToTheClearanceThenStows() {
        Bot b = nearFlower();
        b.wallX = START_X - 3.0;
        assertTrue(b.holdUntil(FlowerAssist.State.BACK_OUT, 8.0));
        boolean done = false;
        for (int i = 0; i < 5.0 / DT && !done; i++) {
            FlowerAssist.Outputs o = b.step(true);
            if (o.state == FlowerAssist.State.BACK_OUT) {
                assertTrue("out while backing out", o.shovelOut);
                assertTrue(o.cmdForward < 0.0);
            } else {
                done = true;
                assertEquals(FlowerAssist.State.DONE, o.state);
                assertFalse("stowed when clear", o.shovelOut);
                assertFalse(o.intakeOn);
                assertEquals(AutoShootController.Cue.DONE, o.cue);
                assertTrue("clear of the FLOWER: " + o.gapIn, o.gapIn >= 6.0);
                assertEquals(AutoShootController.DriveMode.MANUAL, o.driveMode);
            }
        }
        assertTrue(done);
        assertEquals("still held: stays done", FlowerAssist.State.DONE, b.step(true).state);
        assertEquals(FlowerAssist.State.IDLE, b.step(false).state);
    }

    /** Situation: LT let go while driving in. Expected: drive and intake stop at once; the shovel stays out until the robot is clear. */
    @Test
    public void lettingGoEarlyKeepsTheShovelOutUntilClear() {
        Bot b = nearFlower();
        assertTrue(b.holdUntil(FlowerAssist.State.DRIVE_IN, 6.0));
        b.step(true);
        b.step(true);
        FlowerAssist.Outputs o = b.step(false);
        assertEquals(FlowerAssist.State.IDLE, o.state);
        assertEquals(AutoShootController.DriveMode.MANUAL, o.driveMode);
        assertFalse("intake off", o.intakeOn);
        assertTrue("shovel still out: it may be inside the FLOWER", o.shovelOut);
        assertTrue(b.assist.waitingToStow());
        // The driver backs away by hand.
        while (b.pose.x < START_X + 0.5) {
            b.pose = new Pose2(b.pose.x + 0.2, b.pose.y, b.pose.heading);
            o = b.step(false);
            if (b.assist.gapIn(0, b.pose) < 6.0 - 0.2) {
                assertTrue("out until clear", o.shovelOut);
            }
        }
        assertFalse("stowed once clear", o.shovelOut);
        assertFalse(b.assist.waitingToStow());
    }

    /** Situation: let go while collecting and the robot does not move (or the pose is lost). Expected: stowed after STOW_TIMEOUT_SEC. */
    @Test
    public void lettingGoEarlyStowsAfterTheTimeoutIfNeverClear() {
        Bot b = nearFlower();
        b.wallX = START_X - 3.0;
        assertTrue(b.holdUntil(FlowerAssist.State.COLLECT, 6.0));
        double letGo = b.t;
        b.trusted = false;
        FlowerAssist.Outputs o = b.step(false);
        assertTrue(o.shovelOut);
        while (b.t - letGo < 3.0 - DT) {
            assertTrue("out before the timeout", b.step(false).shovelOut);
        }
        b.step(false);
        b.step(false);
        assertFalse("stowed after the timeout", b.last.shovelOut);
    }

    /** Situation: no trusted pose, or no FLOWER near. Expected: HAND: shovel out and intake on while held, the driver drives; let go = stowed. */
    @Test
    public void withoutAPoseOrFarAwayTheButtonIsTheShovelByHand() {
        Bot lost = new Bot(Pose2.ofDegrees(24.0, FLOWER_Y, 180.0));
        lost.trusted = false;
        FlowerAssist.Outputs o = lost.step(true);
        assertEquals(FlowerAssist.State.HAND, o.state);
        assertEquals(FlowerAssist.Fault.NO_POSE, o.fault);
        assertEquals(AutoShootController.DriveMode.MANUAL, o.driveMode);
        assertEquals(AutoShootController.Cue.FAULT, o.cue);
        assertTrue(o.shovelOut);
        assertTrue(o.intakeOn);
        assertTrue(lost.step(true).shovelOut);
        o = lost.step(false);
        assertEquals(FlowerAssist.State.IDLE, o.state);
        assertFalse("let go: stowed", o.shovelOut);
        assertFalse(o.intakeOn);

        Bot far = new Bot(Pose2.ofDegrees(72.0, 72.0, 0.0));
        o = far.step(true);
        assertEquals(FlowerAssist.Fault.TOO_FAR, o.fault);
        assertTrue(o.shovelOut);
        assertEquals(AutoShootController.DriveMode.MANUAL, far.step(true).driveMode);
        assertFalse(far.step(false).shovelOut);
    }

    /** Situation: the stick is pushed hard while driving in. Expected: HAND (the driver drives); after a let-go the shovel waits until clear. */
    @Test
    public void aHardStickPushHandsItToTheDriverWithTheShovelStillOut() {
        Bot b = nearFlower();
        assertTrue(b.holdUntil(FlowerAssist.State.DRIVE_IN, 6.0));
        b.stick = 1.0;
        assertTrue(b.holdUntil(FlowerAssist.State.HAND, 1.0));
        assertEquals(FlowerAssist.Fault.DRIVER_OVERRIDE, b.last.fault);
        assertEquals(AutoShootController.DriveMode.MANUAL, b.last.driveMode);
        assertTrue(b.last.shovelOut);
        assertTrue("let go inside the FLOWER: still out", b.step(false).shovelOut);
    }

    /** Situation: something holds the robot while it backs out. Expected: HAND (STUCK) with the shovel kept out. */
    @Test
    public void stuckBackingOutHandsItToTheDriver() {
        Bot b = nearFlower();
        b.wallX = START_X - 3.0;
        b.blockedOut = true;
        assertTrue(b.holdUntil(FlowerAssist.State.BACK_OUT, 8.0));
        assertTrue(b.holdUntil(FlowerAssist.State.HAND, 2.0));
        assertEquals(FlowerAssist.Fault.STUCK, b.last.fault);
        assertTrue(b.last.shovelOut);
        assertTrue(b.step(false).shovelOut);
    }

    /** Situation: shoot or park is active, or the button was already held at the start. Expected: no start until a fresh press. */
    @Test
    public void itNeedsAFreshPressAndYieldsToOtherFeatures() {
        FlowerAssist a = new FlowerAssist(field, cfg());
        FlowerAssist.Inputs in = new FlowerAssist.Inputs();
        in.held = true;
        in.pose = Pose2.ofDegrees(24.0, FLOWER_Y, 180.0);
        in.poseTrusted = true;
        assertEquals("held from the start: nothing", FlowerAssist.State.IDLE, a.update(in).state);

        Bot b = nearFlower();
        assertEquals(FlowerAssist.State.LINE_UP, b.step(true).state);
        b.other = true;
        FlowerAssist.Outputs o = b.step(true);
        assertEquals(FlowerAssist.State.IDLE, o.state);
        assertFalse("lining up: the shovel was never out", o.shovelOut);
        assertTrue(o.message.contains("priority"));
        b.other = false;
        assertEquals("still held: waits for a fresh press", FlowerAssist.State.IDLE, b.step(true).state);
        b.step(false);
        assertEquals(FlowerAssist.State.LINE_UP, b.step(true).state);
    }

    /**
     * Situation: shovel out by hand (no pose), then a jam-clearing button while the button is still held. Expected: the shovel stays out
     * (intake off while the jam button runs, on again after) until the button is let go; then stowed.
     */
    @Test
    public void aJamButtonInHandModeKeepsTheShovelOutWhileHeld() {
        Bot b = new Bot(Pose2.ofDegrees(START_X - 3.0, FLOWER_Y, 180.0));
        b.trusted = false;
        assertEquals(FlowerAssist.State.HAND, b.step(true).state);
        b.other = true;
        FlowerAssist.Outputs o = b.step(true);
        assertTrue("may be inside the FLOWER: still out", o.shovelOut);
        assertFalse("the jam button wins over the intake", o.intakeOn);
        assertTrue(o.message, o.message.contains("still OUT"));
        b.other = false;
        o = b.step(true);
        assertTrue(o.shovelOut);
        assertTrue("jam button let go: intake on again", o.intakeOn);
        o = b.step(false);
        assertFalse("let go: stowed", o.shovelOut);
        assertFalse(o.intakeOn);
    }

    /**
     * Situation: collecting, then auto-score or park forces the shovel in (forceStowed) and ends while the robot is still at the FLOWER.
     * Expected: the shovel does not swing back out by itself.
     */
    @Test
    public void aForcedStowEndsTheWaitToStow() {
        Bot b = nearFlower();
        b.wallX = START_X - 3.0;
        assertTrue(b.holdUntil(FlowerAssist.State.COLLECT, 6.0));
        b.other = true;
        assertTrue("stopped inside the FLOWER: waits to stow", b.step(true).shovelOut);
        b.assist.forceStowed();
        assertFalse(b.assist.waitingToStow());
        b.other = false;
        assertFalse("auto-score ended: stays stowed", b.step(true).shovelOut);
        assertFalse(b.step(false).shovelOut);

        Bot h = new Bot(Pose2.ofDegrees(START_X - 3.0, FLOWER_Y, 180.0));
        h.trusted = false;
        assertEquals(FlowerAssist.State.HAND, h.step(true).state);
        h.other = true;
        h.step(true);
        h.assist.forceStowed();
        h.other = false;
        assertFalse("hand shovel: stowed until a fresh press", h.step(true).shovelOut);
    }

    /** Situation: the robot stands closer to the wall than the collect spot, beside the FLOWER. Expected: the road first goes straight out. */
    @Test
    public void besideTheFlowerItBacksOutBeforeItLinesUp() {
        FlowerAssist a = new FlowerAssist(field, cfg());
        Pose2 beside = Pose2.ofDegrees(10.0, FLOWER_Y - 14.0, 180.0);
        Pose2 spot = a.collectStart(0);
        List<double[]> road = a.roadTo(beside, 0, spot);
        assertEquals(2, road.size());
        assertEquals("straight out: same y", beside.y, road.get(0)[1], 1e-9);
        assertEquals("out to the spot's depth", spot.x, road.get(0)[0], 1e-6);
    }
}
