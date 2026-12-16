package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.List;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.vision.ClusterView;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * The autonomous volley at a route pose: the camera only TURNS the robot (servoMove false), the route decides where it stands.
 * Today's robot report: the flywheel spun but the feeder never ran. One camera frame's range above 43 in refused the whole volley.
 */
public class TurnOnlyVolleyTest {
    private static final AutoShootController.State DONE = AutoShootController.State.DONE;
    private static final AutoShootController.State FAULT = AutoShootController.State.FAULT;

    /** Range (in) at the anchor start: 54.156 aim point - (8.639 front + 5.381 ball exit). */
    private static final double ANCHOR_RANGE_IN = 40.14;

    /** The anchor start (RED): front edge on the audience wall, in line with the HIVE, facing the wall (model range 40.14 in). */
    private static Pose2 anchor() {
        return Pose2.ofDegrees(FieldGeometry.RED_HIVE_AXIS_X_IN, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90.0);
    }

    /** The controller set up as the route runner sets it up for a volley at a route pose. */
    private static void asTheRouteRunner(AutoShootController.Config c, Pose2 standPose) {
        c.cameraOnly = false;
        c.servoMove = false;
        c.standPose = standPose;
        c.headingTrimMaxDeg = Math.min(c.headingTrimMaxDeg, c.servoLeashTurnDeg);
        c.maxUnseenFlips = 0;
    }

    /** A RED world at the anchor, set up as an autonomous volley there, with the real robot's delays. */
    private static ShootWorld autoAtTheAnchor(double cameraRangeBiasIn) {
        return autoNearTheAnchor(cameraRangeBiasIn, 0.0, 0.0, 0.0);
    }

    /** As {@link #autoAtTheAnchor}, but the robot starts {@code dx}, {@code dy} (in) off the anchor and turned {@code offDeg}. */
    private static ShootWorld autoNearTheAnchor(double cameraRangeBiasIn, double dx, double dy, double offDeg) {
        Pose2 a = anchor();
        ShootWorld s = new ShootWorld(Alliance.RED, new Pose2(a.x + dx, a.y + dy, a.heading + Math.toRadians(offDeg)), false);
        asTheRouteRunner(s.ctrlCfg, anchor());
        s.cameraRangeBiasIn = cameraRangeBiasIn;
        s.cameraLatencySec = 0.08;
        s.commandDelayTicks = 1;
        s.step();
        return s;
    }

    /**
     * Situation: an autonomous volley at the anchor; the camera reads every range 7 in too long along its line of sight (about 47 in,
     * past the 43 in end of the shot table) or 7 in too short (about 33 in). Expected: the range is frozen from the route's geometry
     * (about 40 in), not the camera; the camera's own range is kept for the log; DONE with 4 balls in the UP cell.
     */
    @Test
    public void anAutoVolleyFreezesTheRoutesRangeNotOneCameraFrame() {
        for (double bias : new double[]{7.0, -7.0}) {
            ShootWorld s = autoAtTheAnchor(bias);
            s.held = true;
            double frozen = Double.NaN;
            double camera = Double.NaN;
            while (s.t < 15.0 && s.controller.state() != DONE && s.controller.state() != FAULT) {
                s.step();
                if (Double.isNaN(frozen) && s.controller.state() == AutoShootController.State.FEED) {
                    frozen = s.controller.shotRangeAtFeed();
                    camera = s.controller.cameraRangeAtFeed();
                }
            }
            String what = "camera range error " + bias + " in";
            assertEquals(what + ": " + s.last.message, DONE, s.controller.state());
            assertEquals(what, 4, s.shotsIntoUpCell);
            assertEquals(what + ": frozen range", ANCHOR_RANGE_IN, frozen, 1.0);
            assertEquals(what + ": the camera's range is kept for the log", ANCHOR_RANGE_IN + bias, camera, 2.0);
            if (bias > 0) {
                assertTrue(what + ": the camera range " + camera + " in is past the shot table", camera > s.table.maxRange());
            }
        }
    }

    /**
     * Situation: camera-only TeleOp (BioBuzzRobot on robot day), the camera reads 2 in long. Expected: TeleOp still freezes the CAMERA
     * range (it drove until the camera said the wanted range).
     */
    @Test
    public void theTeleOpStillFreezesTheCameraRange() {
        Pose2 start = Pose2.ofDegrees(AutoAimSettings.Positioning.DEFAULT_START_X_IN, AutoAimSettings.Positioning.DEFAULT_START_Y_IN,
                AutoAimSettings.Positioning.DEFAULT_START_HEADING_DEG + 5.0);
        ShootWorld s = new ShootWorld(Alliance.RED, start, false);
        s.ctrlCfg.cameraOnly = true;
        s.cameraRangeBiasIn = 2.0;
        s.step();
        s.held = true;
        double frozen = Double.NaN;
        double camera = Double.NaN;
        while (s.t < 15.0 && s.controller.state() != DONE && s.controller.state() != FAULT) {
            s.step();
            if (Double.isNaN(frozen) && s.controller.state() == AutoShootController.State.FEED) {
                frozen = s.controller.shotRangeAtFeed();
                camera = s.controller.cameraRangeAtFeed();
            }
        }
        assertEquals(s.last.message, DONE, s.controller.state());
        assertEquals("TeleOp: frozen = the camera's range", camera, frozen, 1e-9);
    }

    /**
     * Situation: an autonomous volley at the anchor, but the shot table only covers 30-35 in, so the route's 40 in is outside it.
     * Expected (fail-closed): the gate refuses OUT_OF_RANGE, the feeder never runs, and the volley stops with SPINUP_TIMEOUT naming it.
     */
    @Test
    public void aFrozenRouteRangeOutsideTheShotTableStillRefuses() {
        ShootWorld s = new ShootWorld(Alliance.RED, anchor(), false);
        asTheRouteRunner(s.ctrlCfg, anchor());
        ShotTable shortTable = new ShotTable(new double[][]{{30.0, 1250.0}, {35.0, 1300.0}});
        // The planner keeps its normal band (40 in is a fine route pose); only the controller's shot table is short.
        AutoShootController c = new AutoShootController(s.alliance, s.field, new ScoringPlanner(s.field, s.plannerCfg), shortTable,
                s.tracker, s.ctrlCfg);
        boolean everFed = false;
        boolean refusedOutOfRange = false;
        for (int i = 0; i < 600 && c.state() != DONE && c.state() != FAULT; i++) {
            AutoShootController.Outputs out = step(s, c, i > 0);
            everFed |= out.feederOn;
            refusedOutOfRange |= out.refusal == AutoShootController.Refusal.OUT_OF_RANGE;
        }
        assertEquals(FAULT, c.state());
        assertEquals(AutoShootController.Fault.SPINUP_TIMEOUT, c.fault());
        assertTrue(c.faultText(), c.faultText().contains("OUT_OF_RANGE"));
        assertTrue("the gate said OUT_OF_RANGE", refusedOutOfRange);
        assertTrue("never fed", !everFed);
        assertEquals(0, s.shotsFired);
    }

    /**
     * Situation: an autonomous volley at the anchor, the robot set down 12 deg off, so the camera turns it. While it turns it is pushed
     * 2.2 in off the route pose, then 2 in more. Expected: the camera keeps turning at 2.2 in (no hand-over at ALIGN_POS_TOL_IN 1.5 in:
     * hysteresis); past 2.5 x the tolerance the pose hold takes over (no camera steering), and it still ends DONE with 4 balls.
     */
    @Test
    public void aSmallPushDoesNotTakeTheTurnFromTheCameraButABigOneDoes() {
        Pose2 crooked = new Pose2(anchor().x, anchor().y, anchor().heading + Math.toRadians(12.0));
        ShootWorld s = new ShootWorld(Alliance.RED, crooked, false);
        asTheRouteRunner(s.ctrlCfg, anchor());
        s.step();
        s.held = true;
        while (s.t < 3.0 && !(s.controller.state() == AutoShootController.State.ALIGN
                && s.last.driveMode == AutoShootController.DriveMode.ROBOT)) {
            s.step();
        }
        assertEquals("the camera turns", AutoShootController.DriveMode.ROBOT, s.last.driveMode);
        double tol = AutoAimSettings.AutoShoot.ALIGN_POS_TOL_IN;
        s.x += tol + 0.7;
        s.teleported();
        for (int i = 0; i < 3; i++) {
            s.step();
            assertEquals("still aligning", AutoShootController.State.ALIGN, s.controller.state());
            assertEquals("pushed " + (tol + 0.7) + " in: the camera keeps the turn", AutoShootController.DriveMode.ROBOT, s.last.driveMode);
        }
        s.x += 2.0;
        s.teleported();
        s.step();
        assertEquals("pushed past 2.5 x the tolerance: the pose hold takes over", AutoShootController.DriveMode.HOLD, s.last.driveMode);
        s.run(15.0, DONE, FAULT);
        assertEquals(s.last.message, DONE, s.controller.state());
        assertEquals(4, s.shotsIntoUpCell);
    }

    /**
     * Situation: an autonomous volley at the anchor, set down 6 deg off either way. Once the camera turns, the robot is pushed 2 to
     * 3.5 in sideways (still under 2.5 x ALIGN_POS_TOL_IN, so the camera keeps the turn).
     * Expected: it never feeds from there with a heading aimed from the wrong spot: DONE with 4 balls in the UP cell, no bad shot, and
     * the aim error while the feeder runs stays inside ALIGN_HEADING_TOL_DEG x DEADBAND_EXIT_RATIO (3.2 deg).
     */
    @Test
    public void aRobotPushedOffTheSpotWhileTheCameraTurnsStillFeedsAimed() {
        double limit = AutoAimSettings.AutoShoot.ALIGN_HEADING_TOL_DEG * BioBuzzConstants.CameraServo.DEADBAND_EXIT_RATIO;
        for (double startDeg : new double[]{6.0, -6.0}) {
            for (double push : new double[]{2.0, 2.5, 3.0, 3.5}) {
                String what = "start " + startDeg + " deg, pushed " + push + " in";
                ShootWorld s = autoNearTheAnchor(0.0, 0.0, 0.0, startDeg);
                s.held = true;
                while (s.t < 3.0 && !(s.controller.state() == AutoShootController.State.ALIGN
                        && s.last.driveMode == AutoShootController.DriveMode.ROBOT)) {
                    s.step();
                }
                assertEquals(what + ": the camera turns", AutoShootController.DriveMode.ROBOT, s.last.driveMode);
                s.x += push;
                s.teleported();
                double worstAim = 0.0;
                while (s.t < 15.0 && s.controller.state() != DONE && s.controller.state() != FAULT) {
                    s.step();
                    if (s.last.feederOn) {
                        worstAim = Math.max(worstAim, Math.abs(s.last.aimErrorDeg));
                    }
                }
                assertEquals(what + ": " + s.last.message, DONE, s.controller.state());
                assertEquals(what, 4, s.shotsIntoUpCell);
                assertEquals(what, 0, s.badShots);
                assertTrue(what + ": aim while feeding " + worstAim + " deg", worstAim <= limit);
            }
        }
    }

    /**
     * Situation: an autonomous volley, the robot set down 1.4 in sideways off the anchor (inside ALIGN_POS_TOL_IN, so the camera turns
     * from there) and 6 deg off, both ways. FEED holds the planned spot.
     * Expected: the hold heading is turned for the planned spot, so the aim stays good after the move back: DONE with 4 balls, never a
     * SPINUP_TIMEOUT.
     */
    @Test
    public void aRobotSetDownBesideTheSpotFeedsAfterTheMoveBack() {
        for (double dx : new double[]{1.4, -1.4}) {
            for (double startDeg : new double[]{6.0, -6.0}) {
                String what = dx + " in sideways, " + startDeg + " deg off";
                ShootWorld s = autoNearTheAnchor(0.0, dx, 0.0, startDeg);
                s.held = true;
                s.run(15.0, DONE, FAULT);
                assertEquals(what + ": " + s.last.message, DONE, s.controller.state());
                assertEquals(what, 4, s.shotsIntoUpCell);
                assertEquals(what, 0, s.badShots);
            }
        }
    }

    /**
     * Situation: an autonomous volley, the robot 1.4 in sideways off the anchor and 3.5 deg off, and it cannot turn at all (heavy
     * stiction), so ALIGN times out with the aim at 3.5 deg (inside the 4 deg shot tolerance). FEED then moves it back onto the spot.
     * Expected: the hold heading keeps the 3.5 deg aim after the move (not 3.5 deg plus the change from the move): DONE with 4 balls.
     */
    @Test
    public void aTimeOutHandOverNearTheShotToleranceStillFeedsFromTheSpot() {
        for (double dx : new double[]{1.4, -1.4}) {
            for (double startDeg : new double[]{3.5, -3.5}) {
                String what = dx + " in sideways, " + startDeg + " deg off, no turning";
                ShootWorld s = autoNearTheAnchor(0.0, dx, 0.0, 0.0);
                turnToAimError(s, startDeg);
                s.minTurnRateRadS = 100.0;           // the camera's turn power never moves this robot
                s.held = true;
                s.run(15.0, DONE, FAULT);
                assertEquals(what + ": " + s.last.message, DONE, s.controller.state());
                assertEquals(what, 4, s.shotsIntoUpCell);
            }
        }
    }

    /**
     * Situation: ALIGN_HEADING_TOL_DEG set above SHOT_HEADING_TOL_DEG in the Kinetic app (5 vs 4), an autonomous volley at the anchor
     * set down 4.6 deg off (between the two) or 12 deg off. Expected: the turn does not stop until inside the shot tolerance (both bands
     * are capped there), so FEED can open the gate: DONE with 4 balls.
     */
    @Test
    public void anAlignToleranceAboveTheShotToleranceStillFeeds() {
        for (double startDeg : new double[]{4.6, -4.6, 12.0, -12.0}) {
            ShootWorld s = autoNearTheAnchor(0.0, 0.0, 0.0, startDeg);
            s.ctrlCfg.alignHeadingTolDeg = s.ctrlCfg.shotHeadingTolDeg + 1.0;
            s.held = true;
            s.run(15.0, DONE, FAULT);
            assertEquals(startDeg + " deg: " + s.last.message, DONE, s.controller.state());
            assertEquals(4, s.shotsIntoUpCell);
        }
    }

    /**
     * Situation: an autonomous volley, the robot set down 8 deg off and unable to turn until 3.3 s into ALIGN (after the 3 s time-out,
     * inside the 1 s grace). One camera frame is lost at 3.2 s.
     * Expected: the lost frame does not end ALIGN (no ALIGN_TIMEOUT, no feed on the odometry aim); the camera aims once the robot can
     * turn, and the volley ends DONE with 4 balls.
     */
    @Test
    public void oneLostFrameInsideTheTimeOutGraceDoesNotEndTheAlignment() {
        ShootWorld s = autoNearTheAnchor(0.0, 0.0, 0.0, 8.0);
        s.minTurnRateRadS = 100.0;
        s.held = true;
        double alignAt = Double.NaN;
        boolean lost = false;
        while (s.t < 15.0 && s.controller.state() != DONE && s.controller.state() != FAULT) {
            double since = Double.isNaN(alignAt) ? 0.0 : s.t + ShootWorld.DT - alignAt;
            s.cameraAlive = !(since >= 3.2 && !lost);
            boolean thisLoopLost = !s.cameraAlive;
            if (since >= 3.3) {
                s.minTurnRateRadS = 0.0;
            }
            s.step();
            if (thisLoopLost) {
                lost = true;
                s.cameraAlive = true;
                assertEquals("the lost frame keeps ALIGN: " + s.last.message, AutoShootController.State.ALIGN, s.controller.state());
            }
            if (Double.isNaN(alignAt) && s.controller.state() == AutoShootController.State.ALIGN) {
                alignAt = s.t;
            }
        }
        assertTrue("a frame was lost", lost);
        assertEquals(s.last.message, DONE, s.controller.state());
        assertEquals(4, s.shotsIntoUpCell);
    }

    /**
     * Situation: an autonomous volley, the robot set down 1.4 in off the anchor along the range line (toward the HIVE), no camera error.
     * Expected: the volley uses the route's 40.14 in, and the camera's range is compared with the odometry range from the SAME spot
     * (within 1 in), so a good camera never looks 1.4 in off.
     */
    @Test
    public void theCameraRangeIsComparedWithTheOdometryRangeFromTheSameSpot() {
        ShootWorld s = autoNearTheAnchor(0.0, 0.0, 1.4, 5.0);
        s.held = true;
        double frozen = Double.NaN;
        double camera = Double.NaN;
        double odometry = Double.NaN;
        while (s.t < 15.0 && s.controller.state() != DONE && s.controller.state() != FAULT) {
            s.step();
            if (Double.isNaN(frozen) && s.controller.state() == AutoShootController.State.FEED) {
                frozen = s.controller.shotRangeAtFeed();
                camera = s.controller.cameraRangeAtFeed();
                odometry = s.controller.odometryRangeAtFeed();
            }
        }
        assertEquals(s.last.message, DONE, s.controller.state());
        assertEquals("the route's range", ANCHOR_RANGE_IN, frozen, 1.0);
        assertEquals("camera vs odometry from the same spot", odometry, camera, 1.0);
    }

    /** Turns the robot in place (before the press) until its true aim error at the UP cell is {@code deg} (counter-clockwise +). */
    private static void turnToAimError(ShootWorld s, double deg) {
        CellSpec cell = s.field.cell(s.alliance, s.trueUp);
        for (int i = 0; i < 5; i++) {
            double now = Math.toDegrees(ShotGeometry.aimError(s.pose(), BioBuzzConstants.Robot.LAUNCH_POINT_FORWARD_IN,
                    BioBuzzConstants.Robot.LAUNCH_POINT_LEFT_IN, cell.originX, cell.originY));
            s.heading = Angles.normalize(s.heading + Math.toRadians(now - deg));
        }
        s.teleported();
    }

    /** One 20 ms tick of ShootWorld, but with controller {@code c} in place of the world's own. */
    private static AutoShootController.Outputs step(ShootWorld s, AutoShootController c, boolean held) {
        s.t += ShootWorld.DT;
        s.landBalls();
        VisionFrame frame = s.makeFrame();
        List<ClusterView> views = s.analyzer.analyze(s.alliance, s.heading, frame.tags);
        s.tracker.update(s.t, frame, views, s.robotSide());
        AutoShootController.Inputs in = new AutoShootController.Inputs();
        in.nowSec = s.t;
        in.shootHeld = held;
        in.pose = s.pose();
        in.speedInS = Math.hypot(s.vx, s.vy);
        in.omegaRadS = s.omega;
        in.poseTrusted = true;
        in.flywheelTps = s.flyV;
        in.frame = frame;
        in.views = views;
        AutoShootController.Outputs out = c.update(in);
        s.applyDrive(out);
        s.applyFlywheelAndFeeder(out);
        return out;
    }
}
