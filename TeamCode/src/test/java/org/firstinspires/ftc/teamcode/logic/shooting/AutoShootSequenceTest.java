package org.firstinspires.ftc.teamcode.logic.shooting;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * Closed-loop tests of the hold-to-shoot sequence: the REAL {@link AutoShootController} runs every 20 ms tick against a simulated world.
 * Simple world (perfect odometry, no collisions): a pass proves the logic, not the robot. G417: only into an UP cell; G407: max 4 POLLEN.
 */
public class AutoShootSequenceTest {
    /** Tile C1 start (x = 58 in): facing the audience wall (-90 deg), FRONT edge on it (center of rotation 8.639 in from the wall). */
    private static Pose2 c1Start() {
        return Pose2.ofDegrees(58.0, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90);
    }

    /** Tile B1 start (x = 35 in): front edge on the audience wall, facing it. */
    private static Pose2 b1Start() {
        return Pose2.ofDegrees(35.0, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90);
    }

    /** A RED robot at the C1 start (58, 8.639) facing the audience wall; the HIVE is in its match-start state (red audience cell UP). */
    private static ShootWorld redAtC1() {
        return new ShootWorld(Alliance.RED, c1Start());
    }

    /** The two end states the tests wait for: DONE = volley finished, FAULT = stopped for a stated reason. */
    private static final AutoShootController.State DONE = AutoShootController.State.DONE;
    private static final AutoShootController.State FAULT = AutoShootController.State.FAULT;

    /**
     * Situation: RED robot at the C1 start, healthy camera, 4 balls; button held up to 25 simulated s.
     * Expected: DONE, 4 shots all into the UP cell (G417), none badly aimed, feeder below speed at most 0.12 s per ball, under 14 s.
     */
    @Test
    public void redFromC1ShootsAllFourWithoutEverFeedingBelowSpeed() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(25, DONE, FAULT);
        assertEquals("ended in " + s.controller.state() + " " + s.last.message, DONE, s.controller.state());
        assertEquals(4, s.controller.shotsFired());
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.shotsAtDownCell);
        assertEquals(0, s.badShots);
        // After each ball the speed dips and the gate closes within a couple of loops.
        assertTrue("feeder ran below speed for " + s.feederBelowSpeedSec + " s", s.feederBelowSpeedSec <= 0.12 * 4);
        // The flywheel spins up during the drive and align, before the first feed.
        assertTrue("the flywheel was spun up during the drive, before feeding", s.flyAtFirstFeed > 0.9 * s.last.flywheelTargetTps || s.flyAtFirstFeed > 1000);
        assertTrue(s.visited.contains(AutoShootController.State.ALIGN));
        assertTrue(s.visited.contains(AutoShootController.State.FEED));
        // 14 s is generous; it only catches a sequence that dawdles.
        assertTrue("took " + s.t + " s", s.t < 14.0);
        assertEquals(0, s.balls);
    }

    /**
     * Situation: RED robot at the B1 start (35, 8.639), about 23 in from the HIVE axis, so it must drive sideways first.
     * Expected: DONE, 4 balls into the UP cell, none badly aimed.
     */
    @Test
    public void redFromB1DrivesToTheCellAxisAndShootsAllFour() {
        ShootWorld s = new ShootWorld(Alliance.RED, b1Start());
        s.held = true;
        s.run(25, DONE, FAULT);
        assertEquals(DONE, s.controller.state());
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.badShots);
    }

    /**
     * Situation: the red C1 run, and a BLUE robot at the half-turn image of the C1 start.
     * Expected: blue also ends DONE with 4 balls in the UP cell, within 0.5 in of the half-turn image of where red finished.
     */
    @Test
    public void blueGetsTheMirroredResult() {
        ShootWorld red = redAtC1();
        red.held = true;
        red.run(25, DONE, FAULT);
        ShootWorld blue = new ShootWorld(Alliance.BLUE, Alliance.BLUE.fromRed(c1Start(), FieldGeometry.SIZE_IN));
        blue.held = true;
        blue.run(25, DONE, FAULT);
        assertEquals(DONE, blue.controller.state());
        assertEquals(4, blue.shotsIntoUpCell);
        // Where blue should end: red's final pose turned half a turn about the field center.
        Pose2 expected = Alliance.BLUE.fromRed(red.pose(), FieldGeometry.SIZE_IN);
        assertEquals(expected.x, blue.x, 0.5);
        assertEquals(expected.y, blue.y, 0.5);
    }

    /**
     * Situation: all four combos of alliance (RED, BLUE) and truly-UP cell (AUDIENCE, REAR), each from its C1 position, belief = truth.
     * Expected: every one ends DONE with 4 good shots, none at a DOWN cell, none badly aimed.
     */
    @Test
    public void everyAllianceSideAndStartingCornerWorks() {
        for (Alliance a : Alliance.values()) {
            for (Side up : Side.values()) {
                ShootWorld s = new ShootWorld(a, a.fromRed(c1Start(), FieldGeometry.SIZE_IN), false);
                // Make this cell really UP and make the robot believe it (not yet camera-confirmed).
                s.trueUp = up;
                s.tracker.reset(up, false);
                s.step();
                s.held = true;
                s.run(40, DONE, FAULT);
                assertEquals(a + " " + up + ": " + s.last.message, DONE, s.controller.state());
                assertEquals(a + " " + up, 4, s.shotsIntoUpCell);
                assertEquals(a + " " + up, 0, s.shotsAtDownCell);
                assertEquals(a + " " + up, 0, s.badShots);
            }
        }
    }

    /**
     * Situation: the HIVE tips after every 2 balls that land in its UP cell; start at C1, button held up to 60 s.
     * Expected: DONE with 4 shots, all into an UP cell, at most 1 toward the just-tipped cell, robot ends on the far side (G417, G409).
     */
    @Test
    public void aTipMidVolleyPausesTheFeederRetargetsTheOtherSideAndFinishesTheRemainingShots() {
        ShootWorld s = redAtC1();
        // Tip after every 2 good balls (the real HIVE needs about 8; 2 keeps the test short).
        s.tipAfterHits = 2;
        s.held = true;
        s.run(60, DONE, FAULT);
        assertEquals("ended in " + s.controller.state() + " " + s.last.message, DONE, s.controller.state());
        assertEquals(4, s.controller.shotsFired());
        assertEquals("all four reached an UP cell", 4, s.shotsIntoUpCell);
        assertTrue("at most one ball may have gone toward the cell that just tipped, got " + s.shotsAtDownCell,
                s.shotsAtDownCell <= 1);
        assertEquals("two balls tipped it to REAR, two more tipped it back", Side.AUDIENCE, s.trueUp);
        assertTrue("the tracker noticed the first tip", s.tracker.changeCount() >= 1);
        // y above 91 in is past the HIVE frame (it ends at 90.1 in): the robot ended on the rear side.
        assertTrue("finished on the far side of the HIVE: y=" + s.y, s.y > 91.0);
    }

    /**
     * Situation: the HIVE was really tipped earlier (REAR is UP) but the robot believes AUDIENCE; button held up to 60 s.
     * Expected: DONE with 4 good shots into the UP cell, none at a DOWN cell (G417), and the tracker now believes REAR.
     */
    @Test
    public void aWrongBeliefIsCorrectedWithoutFiringAtTheDownCell() {
        ShootWorld s = new ShootWorld(Alliance.RED, c1Start(), false);
        s.trueUp = Side.REAR;                      // the HIVE was tipped earlier; the robot still believes AUDIENCE
        s.ctrlCfg.maxUnseenFlips = 1;              // the default is 0 (stop at once); this test needs the one flip
        s.step();                                  // one loop with the button up
        s.held = true;
        s.run(60, DONE, FAULT);
        assertEquals("ended in " + s.controller.state() + " " + s.last.message, DONE, s.controller.state());
        assertEquals(0, s.shotsAtDownCell);
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(Side.REAR, s.tracker.upSide());
    }

    /**
     * Situation: the camera is healthy but never sees a tag (dropoutRate 1.0), from either side of the HIVE.
     * Expected: FAULT with reason HIVE_NOT_VISIBLE and no ball fired (G417): with the default MAX_UNSEEN_FLIPS = 0 it stops at once.
     */
    @Test
    public void ifNeitherSideShowsTags_theSequenceStopsInsteadOfFiringBlind() {
        ShootWorld s = new ShootWorld(Alliance.RED, c1Start(), false);
        s.dropoutRate = 1.0;                       // healthy camera, never sees a tag
        s.step();                                  // one loop with the button up
        s.held = true;
        s.run(60, DONE, FAULT);
        assertEquals(FAULT, s.controller.state());
        assertEquals(AutoShootController.Fault.HIVE_NOT_VISIBLE, s.controller.fault());
        assertEquals(0, s.shotsFired);
    }

    /**
     * Situation: TeleOp (default settings), camera healthy but blind; the button is held.
     * Expected: while it waits the status line says "camera sees no tags"; the final fault text says it too.
     */
    @Test
    public void aBlindCameraIsNamedOnTheStatusLineAndInTheFaultText() {
        ShootWorld s = new ShootWorld(Alliance.RED, c1Start(), false);
        s.dropoutRate = 1.0;
        s.step();
        s.held = true;
        boolean sawTheNote = false;
        while (s.t < 60 && s.controller.state() != FAULT && s.controller.state() != DONE) {
            s.step();
            sawTheNote |= s.last.message.contains("camera sees no tags");
        }
        assertTrue("the waiting line names the blind camera", sawTheNote);
        assertEquals(FAULT, s.controller.state());
        assertEquals("Stopped: camera sees no tags", s.last.message);
        // the code name stays in the fault text (hub log)
        assertTrue(s.controller.faultText(), s.controller.faultText().contains("HIVE_NOT_VISIBLE") && s.controller.faultText().contains("camera sees no tags"));
    }

    /**
     * Situation: AUTO first volley (trustStartBeliefIfBlind on), camera healthy but blind, the match-start belief is right.
     * Expected: it waits HIVE_UNSEEN_FLIP_SEC, does NOT flip its belief, then shoots all 4 into the UP cell like the no-camera case.
     */
    @Test
    public void aBlindCameraOnTheFirstAutoVolleyWaitsThenShootsTheStartCellWithoutFlipping() {
        ShootWorld s = new ShootWorld(Alliance.RED, c1Start(), false);
        s.ctrlCfg.trustStartBeliefIfBlind = true;
        s.ctrlCfg.maxUnseenFlips = 0;
        s.dropoutRate = 1.0;
        s.step();
        s.held = true;
        s.run(40, DONE, FAULT);
        assertEquals(s.last.message, DONE, s.controller.state());
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.shotsAtDownCell);
        assertEquals("the belief was never flipped", 0, s.tracker.changeCount());
        assertEquals(Side.AUDIENCE, s.tracker.upSide());
        assertTrue("it waited for the tags first: first feed at " + s.firstFeedAt, s.firstFeedAt >= AutoAimSettings.AutoShoot.HIVE_UNSEEN_FLIP_SEC);
    }

    /**
     * Situation: same, but the belief was already changed once (not the match-start belief) and the camera is blind.
     * Expected: no shot (the trust only covers the match-start belief): FAULT HIVE_NOT_VISIBLE, nothing fired.
     */
    @Test
    public void theBlindTrustDoesNotApplyOnceTheBeliefHasChanged() {
        ShootWorld s = new ShootWorld(Alliance.RED, c1Start(), false);
        s.ctrlCfg.trustStartBeliefIfBlind = true;
        s.ctrlCfg.maxUnseenFlips = 0;
        s.dropoutRate = 1.0;
        s.tracker.flipBecauseUnseen();             // belief is REAR now, changeCount 1
        s.trueUp = Side.REAR;
        s.step();
        s.held = true;
        s.run(40, DONE, FAULT);
        assertEquals(FAULT, s.controller.state());
        assertEquals(AutoShootController.Fault.HIVE_NOT_VISIBLE, s.controller.fault());
        assertEquals(0, s.shotsFired);
    }

    /**
     * Situation: camera blind, maxUnseenFlips 0 and the blind trust off (TeleOp or a later volley).
     * Expected: FAULT HIVE_NOT_VISIBLE after the unseen wait, no flip of the belief, nothing fired.
     */
    @Test
    public void withZeroFlipsAllowedABlindCameraFaultsAtOnceAndNeverFlipsTheBelief() {
        ShootWorld s = new ShootWorld(Alliance.RED, c1Start(), false);
        s.ctrlCfg.maxUnseenFlips = 0;
        s.dropoutRate = 1.0;
        s.step();
        s.held = true;
        s.run(40, DONE, FAULT);
        assertEquals(FAULT, s.controller.state());
        assertEquals(AutoShootController.Fault.HIVE_NOT_VISIBLE, s.controller.fault());
        assertEquals(0, s.tracker.changeCount());
        assertEquals(0, s.shotsFired);
    }

    /**
     * Situation: no camera at all; the robot's belief (match-start state) is right.
     * Expected: DONE with 4 good shots, going on its belief and the driver's toggle button.
     */
    @Test
    public void withNoCameraAtAllItShootsFromItsBeliefAndTheDriversWord() {
        ShootWorld s = redAtC1();
        s.cameraAlive = false;
        s.held = true;
        s.run(30, DONE, FAULT);
        assertEquals(DONE, s.controller.state());
        assertEquals(4, s.shotsIntoUpCell);
    }

    /**
     * Situation: the camera sees the UP cell, the robot reaches FEED, then the camera stops delivering images (a stalled link).
     * Expected: the feeder stops and stays off, no ball fires once paused (G417): it cannot tell whether the HIVE is tipping.
     */
    @Test
    public void ifTheCameraStopsAfterItSawTheUpCellTheFeederPausesInsteadOfFiringBlind() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(30, AutoShootController.State.FEED, FAULT);
        assertEquals("reached FEED: " + s.last.message, AutoShootController.State.FEED, s.controller.state());

        double diedAt = s.t;
        s.cameraDeadFrom = diedAt;                 // from this tick on no image arrives
        s.run(0.6);                                // the pause threshold is 0.15 s; allow a ball already moving
        int firedWhenPaused = s.shotsFired;
        assertEquals(AutoShootController.Refusal.TAGS_LOST, s.last.refusal);
        while (s.t < diedAt + 6.0 && s.controller.state() != FAULT && s.controller.state() != DONE) {
            s.step();
            assertFalse("the feeder must stay off while the camera is dead (t=" + s.t + ")", s.last.feederOn);
        }
        assertEquals("no ball may be fired while the camera is dead", firedWhenPaused, s.shotsFired);
        assertEquals(0, s.shotsAtDownCell);
    }

    /**
     * Situation: the button is held 1 s (sequence under way), then released.
     * Expected: next loop IDLE, drive mode MANUAL, feeder off, flywheel target 0.
     */
    @Test
    public void releasingTheButtonStopsEverythingInTheSameLoop() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(1.0);
        assertTrue(s.controller.state() != AutoShootController.State.IDLE);
        s.held = false;
        s.step();
        assertEquals(AutoShootController.State.IDLE, s.last.state);
        assertEquals(AutoShootController.DriveMode.MANUAL, s.last.driveMode);
        assertFalse(s.last.feederOn);
        // Exactly 0: assumes the idle flywheel speed FLYWHEEL_IDLE_TPS is 0 ("stop completely").
        assertEquals(0.0, s.last.flywheelTargetTps, 0.0);
    }

    /**
     * Situation: hold until FEED, run 1.2 s more (partway through the volley), then release.
     * Expected: next loop the feeder is off and the state is IDLE.
     */
    @Test
    public void releasingDuringTheFeedStopsTheFeederImmediately() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(25, AutoShootController.State.FEED);
        // Feed for 1.2 s: partway through the volley.
        s.run(1.2);
        s.held = false;
        s.step();
        assertFalse(s.last.feederOn);
        assertEquals(AutoShootController.State.IDLE, s.last.state);
    }

    /**
     * Situation: the robot drives itself; after 0.3 s the driver pushes the translation stick hard (0.9).
     * Expected: within 0.5 s FAULT with reason DRIVER_OVERRIDE; next loop MANUAL drive and feeder off.
     */
    @Test
    public void aHardStickPushCancelsTheAutomaticDrive() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(0.3);
        // 0.9 is above DRIVER_OVERRIDE_STICK and must be held for DRIVER_OVERRIDE_SEC; 0.5 s is plenty.
        s.stick = 0.9;
        s.run(0.5, FAULT);
        assertEquals(FAULT, s.controller.state());
        assertEquals(AutoShootController.Fault.DRIVER_OVERRIDE, s.controller.fault());
        s.step();
        assertEquals(AutoShootController.DriveMode.MANUAL, s.last.driveMode);
        assertFalse(s.last.feederOn);
    }

    /**
     * Situation: the flywheel only reaches half the commanded speed (flyMaxFrac 0.5), like a weak battery.
     * Expected: FAULT with reason SPINUP_TIMEOUT, feeder never on, no ball fired.
     */
    @Test
    public void aFlywheelThatNeverReachesSpeedFaultsWithoutFeeding() {
        ShootWorld s = redAtC1();
        s.flyMaxFrac = 0.5;
        s.held = true;
        s.run(30, DONE, FAULT);
        assertEquals(FAULT, s.controller.state());
        assertEquals(AutoShootController.Fault.SPINUP_TIMEOUT, s.controller.fault());
        assertTrue(Double.isNaN(s.firstFeedAt));
        assertEquals(0, s.shotsFired);
        // The final line names the gate refusal that kept the feeder off: here the flywheel.
        assertEquals("Stopped: shot never ready (flywheel speeding up)", s.last.message);
        assertEquals("SPINUP_TIMEOUT (gate: FLYWHEEL_NOT_AT_SPEED)", s.controller.faultText());
    }

    /**
     * Situation (review): the flywheel sits steady at 93 % of the target: inside the at-speed window (6 % below, less 20 tps) but under
     * the shot counter's dip line (5 % below, less 20 tps). Before, the feeder was held off for good and the sequence stopped on
     * SPINUP_TIMEOUT with all 4 POLLEN still in the robot. Expected: the counter arms in the at-speed window, so all 4 are fed and every
     * one is counted (none leaves uncounted).
     */
    @Test
    public void aFlywheelUnderTheDipLineStillFeedsAndCountsEveryBall() {
        ShootWorld s = redAtC1();
        s.flyMaxFrac = 0.93;
        s.held = true;
        s.run(30, DONE, FAULT);
        assertEquals(s.last.message, DONE, s.controller.state());
        assertEquals(4, s.shotsFired);
        assertEquals("every ball that left was counted", s.shotsFired, s.controller.shotsFired());
    }

    /**
     * Situation (review): a healthy flywheel fires one ball, then (battery sag) only recovers to 92.7 % of the target: at speed, under
     * the dip line. Before, the feeder was held off and the volley sat until its time limit: "Done: 1 shot(s)" with 3 POLLEN still in.
     * Expected: all 4 are fed and counted.
     */
    @Test
    public void aFlywheelThatSagsUnderTheDipLineAfterOneBallStillFiresTheRest() {
        ShootWorld s = redAtC1();
        s.held = true;
        while (s.t < 30 && s.shotsFired < 1 && s.controller.state() != FAULT) {
            s.step();
        }
        assertEquals(1, s.shotsFired);
        s.flyMaxFrac = 0.927;
        s.run(30, DONE, FAULT);
        assertEquals(s.last.message, DONE, s.controller.state());
        assertEquals(4, s.shotsFired);
        assertEquals(s.shotsFired, s.controller.shotsFired());
    }

    /**
     * Situation (review): SHOT_DIP_FRAC tuned down to 0.03 (Kinetic accepts it) and the flywheel steady at 95 % of the target, inside
     * the 6 % at-speed window. Before, it was never fed (SPINUP_TIMEOUT, 0 fired). Expected: all 4 fed and counted.
     */
    @Test
    public void aSmallDipFractionDoesNotStopAnAtSpeedFlywheelFromFeeding() {
        double saved = BioBuzzConstants.Shooter.SHOT_DIP_FRAC;
        try {
            BioBuzzConstants.Shooter.SHOT_DIP_FRAC = 0.03;
            ShootWorld s = redAtC1();
            s.flyMaxFrac = 0.95;
            s.held = true;
            s.run(30, DONE, FAULT);
            assertEquals(s.last.message, DONE, s.controller.state());
            assertEquals(4, s.shotsFired);
            assertEquals(s.shotsFired, s.controller.shotsFired());
        } finally {
            BioBuzzConstants.Shooter.SHOT_DIP_FRAC = saved;
        }
    }

    /**
     * Situation: the shot gate never opens because the heading limit is impossible (negative), the flywheel is fine.
     * Expected: FAULT SPINUP_TIMEOUT, and the final line says the real reason: (not aimed yet), not the flywheel.
     */
    @Test
    public void aSpinupTimeoutNamesTheRefusalThatKeptTheFeederOff() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.shotHeadingTolDeg = -1.0;
        s.held = true;
        s.run(30, DONE, FAULT);
        assertEquals(FAULT, s.controller.state());
        assertEquals(AutoShootController.Fault.SPINUP_TIMEOUT, s.controller.fault());
        assertEquals(0, s.shotsFired);
        assertEquals("Stopped: shot never ready (not aimed yet)", s.last.message);
        assertEquals("SPINUP_TIMEOUT (gate: HEADING_ERROR)", s.controller.faultText());
    }

    /**
     * Situation: only 2 balls in the hopper (a volley can hold 4).
     * Expected: DONE with exactly 2 shots: with no new flywheel dip for a while, the robot decides the hopper is empty.
     */
    @Test
    public void anEmptyHopperEndsTheVolleyWithTheShotsThatWereFired() {
        ShootWorld s = redAtC1();
        s.balls = 2;
        s.held = true;
        s.run(30, DONE, FAULT);
        assertEquals(DONE, s.controller.state());
        assertEquals(2, s.controller.shotsFired());
    }

    /**
     * Situation: 4 balls, a heavy flywheel that recovers slowly after each ball (time constant 1.0 s), so the feeder waits
     * longer than EMPTY_AFTER_LAST_SHOT_SEC between balls.
     * Expected: all 4 fired: the wait with the feeder off is not "hopper empty" (that counts feeder run time only).
     */
    @Test
    public void aSlowFlywheelRecoveryDoesNotEndTheVolleyEarly() {
        ShootWorld s = redAtC1();
        s.flyTauSec = 1.0;
        s.held = true;
        s.run(30, DONE, FAULT);
        assertEquals(DONE, s.controller.state());
        assertEquals(4, s.controller.shotsFired());
        assertEquals(4, s.shotsFired);
    }

    /**
     * Situation: odometry has no trustworthy pose (poseTrusted false), button held.
     * Expected: within 0.5 s FAULT with reason NO_POSE and the robot has not moved.
     */
    @Test
    public void withoutATrustedPoseNothingMoves() {
        ShootWorld s = redAtC1();
        s.poseTrusted = false;
        s.held = true;
        s.run(0.5, FAULT);
        assertEquals(FAULT, s.controller.state());
        assertEquals(AutoShootController.Fault.NO_POSE, s.controller.fault());
        // The robot never moved: x is still the start x.
        assertEquals(58.0, s.x, 1e-9);
    }

    /**
     * Situation: a volley ends in DONE with the button still held; later it is released, the hopper refilled and the button pressed again.
     * Expected: no restart while held; the new press fires 4 more (8 in total) into the UP cell. One press = at most 4 POLLEN (G407).
     */
    @Test
    public void aFinishedVolleyDoesNotRestartUntilTheButtonIsReleasedAndPressedAgain() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(25, DONE, FAULT);
        assertEquals(DONE, s.controller.state());
        int shots = s.shotsFired;
        // Keep holding for 2 more seconds: nothing may restart.
        s.run(2.0);
        assertEquals(DONE, s.controller.state());
        assertEquals(shots, s.shotsFired);
        s.held = false;
        s.step();
        assertEquals(AutoShootController.State.IDLE, s.controller.state());
        s.balls = 4;
        s.held = true;
        s.run(25, DONE, FAULT);
        assertEquals(DONE, s.controller.state());
        assertEquals(8, s.shotsFired);
        assertEquals(8, s.shotsIntoUpCell);
    }

    /**
     * Situation: the shoot button is already held when the OpMode starts; later it is released and pressed again.
     * Expected: for the first second IDLE and the robot stays put (x stays 58); after the new press: DONE with 4 good shots.
     */
    @Test
    public void aButtonAlreadyHeldWhenTheOpModeStartsDoesNotAutoStartUntilReleasedAndPressedAgain() {
        ShootWorld s = new ShootWorld(Alliance.RED, c1Start(), false);
        s.held = true;                              // the driver was holding it through INIT
        s.run(1.0);
        assertEquals(AutoShootController.State.IDLE, s.controller.state());
        // The robot has not moved.
        assertEquals(58.0, s.x, 1e-9);
        s.held = false;
        s.run(0.1);
        s.held = true;
        s.run(25, DONE, FAULT);
        assertEquals(DONE, s.controller.state());
        assertEquals(4, s.shotsIntoUpCell);
    }

    /**
     * Situation: imperfect camera: 0.4 in of random noise on every tag position, 1 frame in 5 with no tags.
     * Expected: DONE with 4 good shots, none badly aimed.
     */
    @Test
    public void visionNoiseAndFrameDropoutsDoNotBreakTheVolley() {
        ShootWorld s = redAtC1();
        s.visionNoiseIn = 0.4;
        s.dropoutRate = 0.2;
        s.held = true;
        s.run(40, DONE, FAULT);
        assertEquals("ended in " + s.controller.state() + " " + s.last.message, DONE, s.controller.state());
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.badShots);
    }

    /**
     * Situation: the robot is at the scoring pose, about to feed.
     * Expected: the commanded flywheel target is within 25 tps of the shot table's speed for the true range to the aim point.
     */
    @Test
    public void theFlywheelTargetComesFromTheShotTableForTheActualRange() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.run(25, AutoShootController.State.FEED);
        CellSpec cell = s.field.cell(Alliance.RED, Side.AUDIENCE);
        double range = ShotGeometry.rangeTo(s.pose(), s.plannerCfg.launchForwardIn, s.plannerCfg.launchLeftIn,
                cell.originX, cell.originY);
        // 25 tps is loose: the controller uses the camera's range, this test the true pose (about 3 to 4 in of range, 6 to 8 tps per inch).
        assertEquals(s.table.velocityAt(range), s.last.flywheelTargetTps, 25.0);
    }

    /**
     * Runs the first volley (4 balls, the 3rd tips the HIVE) with a 0.5 s ball flight and a cell swing of {@code swingSec} seconds.
     * Ends at DONE, or when the controller has seen the tip and leaves FEED to plan the drive to the OTHER cell.
     */
    private static ShootWorld volleyWithAFlightAndASwing(double swingSec) {
        ShootWorld s = redAtC1();
        s.tipAfterHits = 3;
        s.flightSec = BioBuzzConstants.Auto.BALL_FLIGHT_SEC;
        s.swingSec = swingSec;
        s.feedSecPerBall = 0.7;
        s.held = true;
        boolean fed = false;
        while (s.t < 30.0) {
            s.step();
            AutoShootController.State state = s.controller.state();
            fed |= state == AutoShootController.State.FEED;
            if (state == DONE || state == FAULT || (fed && (state == AutoShootController.State.PLAN || state == AutoShootController.State.APPROACH))) {
                break;
            }
        }
        return s;
    }

    /**
     * Situation: first volley (4 balls, 3rd tips the HIVE) at a slow cell (reached in 0.5 s, swings 1.2 s) and a fast cell (swings 0.2 s).
     * Expected: slow: 4th ball goes into the swinging cell (4 fired, hopper empty); fast: feeder stops before the 4th (3 fired, 1 kept).
     */
    @Test
    public void theSpareBallIsLaunchedIntoTheSwingingCellUnlessTheHiveSwingsFast() {
        ShootWorld slow = volleyWithAFlightAndASwing(1.2);
        assertEquals("ended in " + slow.controller.state() + " " + (slow.last == null ? "" : slow.last.message), DONE, slow.controller.state());
        assertEquals("the 3 balls that tip it landed in the UP cell", 3, slow.shotsIntoUpCell);
        assertEquals("the 4th went into the cell while it was swinging down", 1, slow.shotsIntoSwingingCell);
        assertEquals(4, slow.shotsFired);
        assertEquals("the hopper is empty: the spare is spent", 0, slow.balls);
        assertEquals("no ball at a cell that was already down", 0, slow.shotsAtDownCell);

        ShootWorld fast = volleyWithAFlightAndASwing(0.2);
        assertEquals(3, fast.shotsIntoUpCell);
        assertEquals("the feeder stopped before the 4th ball", 0, fast.shotsIntoSwingingCell);
        assertEquals(3, fast.shotsFired);
        assertEquals("the spare is kept", 1, fast.balls);
        assertEquals(0, fast.shotsAtDownCell);
    }

    /**
     * Situation: same volley, but the ball lands the instant it leaves, the HIVE flips at once and each ball feeds in 0.45 s.
     * Expected: DONE, no ball into a swinging cell, at most one toward the just-tipped cell.
     */
    @Test
    public void withoutAFlightOrASwingTheTipIsInstantAsBefore() {
        ShootWorld s = redAtC1();
        s.tipAfterHits = 3;
        s.held = true;
        s.run(30, DONE, FAULT);
        assertEquals(DONE, s.controller.state());
        assertEquals(0, s.shotsIntoSwingingCell);
        assertTrue("at most one ball toward the cell that just tipped, got " + s.shotsAtDownCell, s.shotsAtDownCell <= 1);
    }

    /**
     * Situation: AUTO gives a route pose whose ball exit is 30.5 in from the aim point (under the 31.5 in band), then one at 35 in.
     * Expected: 30.5 in: the planner picks a spot inside the band; 35 in: the route's own spot is kept.
     */
    @Test
    public void aRoutePoseUnderTheRangeBandLetsThePlannerPick() {
        for (double r : new double[]{30.5, 35.0}) {
            ShootWorld probe = new ShootWorld(Alliance.RED, c1Start());
            CellSpec cell = probe.field.cell(Alliance.RED, Side.AUDIENCE);
            // Ball exit r inches straight out from the aim point, the back pointed at it.
            Pose2 stand = ShotGeometry.poseForLaunchPoint(cell.originX + r * Math.cos(cell.facingHeading),
                    cell.originY + r * Math.sin(cell.facingHeading), cell.originX, cell.originY,
                    probe.plannerCfg.launchForwardIn, probe.plannerCfg.launchLeftIn);
            ShootWorld s = new ShootWorld(Alliance.RED, stand);
            s.ctrlCfg.standPose = stand;
            s.held = true;
            s.step();
            ScoringPlanner.Solution sol = s.controller.solution();
            boolean kept = sol.pose.distanceTo(stand) < 1e-6;
            assertTrue(r + " in: range " + sol.rangeIn + " is in the band",
                    sol.rangeIn >= s.plannerCfg.rangeMinIn - 1e-6 && sol.rangeIn <= s.plannerCfg.rangeMaxIn + 1e-6);
            assertEquals(r + " in: route spot kept only inside the band", r > s.plannerCfg.rangeMinIn, kept);
        }
    }

    /** FEED, the state TeleOp stays in while RT is held (feedUntilRelease). */
    private static final AutoShootController.State FEED = AutoShootController.State.FEED;

    /**
     * Situation: TeleOp (feedUntilRelease), only 2 balls, RT held 20 s: far past the hopper-empty time and the volley time limit.
     * Expected: still FEED with the feeder on (no timeout), 2 shots; letting go of RT stops the feeder at once (IDLE).
     */
    @Test
    public void teleOpKeepsFeedingUntilReleaseWithAnEmptyHopper() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.feedUntilRelease = true;
        s.balls = 2;
        s.held = true;
        s.run(20, DONE, FAULT);
        assertEquals(s.last.message, FEED, s.controller.state());
        assertTrue("feeder still on", s.last.feederOn);
        assertEquals(2, s.shotsFired);
        s.held = false;
        s.step();
        assertEquals(AutoShootController.State.IDLE, s.controller.state());
        assertFalse(s.last.feederOn);
    }

    /**
     * Situation: TeleOp (feedUntilRelease), 4 balls, RT held 25 s.
     * Expected: all 4 fired, still FEED (no DONE), exactly one DONE buzz when the 4th is counted, and the screen says to let go.
     */
    @Test
    public void teleOpBuzzesOnceAtFourShotsAndKeepsFeeding() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.feedUntilRelease = true;
        s.held = true;
        int doneCues = 0;
        while (s.t < 25 && s.controller.state() != FAULT) {
            s.step();
            if (s.last.cue == AutoShootController.Cue.DONE) {
                doneCues++;
            }
        }
        assertEquals(s.last.message, FEED, s.controller.state());
        assertEquals(4, s.shotsFired);
        assertEquals(4, s.controller.shotsFired());
        assertEquals(1, doneCues);
        assertTrue(s.last.message, s.last.message.contains("4 counted: let go when empty"));
    }

    /**
     * Situation: TeleOp (feedUntilRelease), the flywheel only reaches half speed, RT held 30 s (past SPINUP_TIMEOUT_SEC).
     * Expected: no SPINUP_TIMEOUT fault: it keeps waiting in FEED with the feeder off and says why.
     */
    @Test
    public void teleOpWaitsForTheFlywheelInsteadOfTimingOut() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.feedUntilRelease = true;
        s.flyMaxFrac = 0.5;
        s.held = true;
        s.run(30, DONE, FAULT);
        assertEquals(s.last.message, FEED, s.controller.state());
        assertFalse(s.last.feederOn);
        assertEquals(0, s.shotsFired);
        assertEquals("Waiting: flywheel speeding up", s.last.message);
    }

    /** The gate's still limits used by these tests: speed (in/s), turn rate (deg/s), time (s); never above the feeder's limits. */
    private static double stillSpeed() {
        return Math.min(BioBuzzConstants.Gate.STILL_SPEED_IN_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_SPEED_IN_S);
    }

    private static double stillTurn() {
        return Math.min(BioBuzzConstants.Gate.STILL_TURN_DEG_PER_SEC, AutoAimSettings.AutoShoot.SHOT_MAX_OMEGA_DEG_S);
    }

    /** True if the robot's speed and turn rate (what the controller reads on the next step) are inside the gate's still limits. */
    private static boolean stillNow(ShootWorld s) {
        return Math.hypot(s.vx, s.vy) <= stillSpeed() && Math.toDegrees(Math.abs(s.omega)) <= stillTurn();
    }

    /**
     * Situation: RED robot at the C1 start, RT held through a full volley, then let go.
     * Expected: the gate opens only in ALIGN or FEED, and only after the robot was inside the still limits for Gate.STILL_SEC; the
     * feeder first runs at least Gate.OPEN_SEC after the LAST opening, with the flywheel at speed; DONE closes it; letting go closes
     * it at once.
     */
    @Test
    public void theGateOpensOnlyWhileStillAndTheFeederWaitsForIt() {
        ShootWorld s = redAtC1();
        s.held = true;
        double stillSince = Double.NaN;
        boolean wasOpen = false;
        double lastOpenedAt = Double.NaN;
        double firstFeedAt = Double.NaN;
        while (s.t < 25 && s.controller.state() != DONE && s.controller.state() != FAULT) {
            boolean still = stillNow(s);
            s.step();
            stillSince = !still ? Double.NaN : Double.isNaN(stillSince) ? s.t : stillSince;
            if (s.last.gateOpen) {
                assertTrue("the gate opens only in ALIGN or FEED: " + s.last.state,
                        s.last.state == AutoShootController.State.ALIGN || s.last.state == FEED);
                if (!wasOpen) {
                    lastOpenedAt = s.t;
                    assertTrue("opens only after standing still for STILL_SEC (t = " + s.t + ")",
                            !Double.isNaN(stillSince) && s.t - stillSince >= BioBuzzConstants.Gate.STILL_SEC - 1e-9);
                }
            }
            if (s.last.feederOn && Double.isNaN(firstFeedAt)) {
                firstFeedAt = s.t;
                assertTrue("the feeder never runs with the gate closed", s.last.gateOpen);
                assertTrue("the feeder runs only at speed", s.last.flywheelAtSpeed);
                assertTrue("the first feed waits OPEN_SEC after the last opening",
                        firstFeedAt - lastOpenedAt >= BioBuzzConstants.Gate.OPEN_SEC - 1e-9);
            }
            wasOpen = s.last.gateOpen;
        }
        assertEquals(s.last.message, DONE, s.controller.state());
        assertFalse("DONE closes the gate", s.last.gateOpen);
        assertFalse(Double.isNaN(firstFeedAt));
        assertEquals(4, s.shotsIntoUpCell);

        ShootWorld t = redAtC1();
        t.ctrlCfg.feedUntilRelease = true;
        t.held = true;
        t.step();
        while (t.t < 25 && !t.last.feederOn) {
            t.step();
        }
        assertTrue(t.last.gateOpen);
        t.held = false;
        t.step();
        assertFalse("let go: the gate closes", t.last.gateOpen);
        assertFalse(t.last.feederOn);
    }

    /**
     * Situation: TeleOp RT held from C1; once the robot reaches its shot spot (ALIGN or FEED) it keeps moving for 1.5 s (pushed
     * back and forth at 6 in/s, as when the driver or another robot moves it), then stops.
     * Expected: while it moves the gate stays closed and the feeder off; the gate opens only Gate.STILL_SEC or more after the push
     * ends, and the first POLLEN goes at least Gate.OPEN_SEC after that opening.
     */
    @Test
    public void aTeleOpShotWaitsWhileTheRobotStillMoves() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.feedUntilRelease = true;
        s.held = true;
        while (s.t < 25 && s.controller.state() != AutoShootController.State.ALIGN && s.controller.state() != FEED) {
            s.step();
        }
        double pushEnd = s.t + 1.5;
        int tick = 0;
        while (s.t < pushEnd) {
            s.vx = (tick++ / 10) % 2 == 0 ? 6.0 : -6.0;    // in/s, back and forth so it stays near its spot
            s.step();
            assertFalse("moving: the gate stays closed (t = " + s.t + ")", s.last.gateOpen);
            assertFalse("moving: no feed", s.last.feederOn);
        }
        double openedAt = Double.NaN;
        double firstFeedAt = Double.NaN;
        while (s.t < pushEnd + 10 && Double.isNaN(firstFeedAt)) {
            s.step();
            if (s.last.gateOpen && Double.isNaN(openedAt)) {
                openedAt = s.t;
            }
            if (s.last.feederOn) {
                firstFeedAt = s.t;
            }
        }
        assertFalse("it shoots once it stands still", Double.isNaN(firstFeedAt));
        assertTrue("opens STILL_SEC after the push at the earliest", openedAt - pushEnd >= BioBuzzConstants.Gate.STILL_SEC - 1e-9);
        assertTrue("the feeder waits OPEN_SEC", firstFeedAt - openedAt >= BioBuzzConstants.Gate.OPEN_SEC - 1e-9);
    }

    /**
     * Situation: RT held from C1; the gate has opened early (before the flywheel is at speed, no POLLEN fed yet), then the robot is
     * pushed for 0.1 s (6 in/s).
     * Expected: the gate closes at once; when it opens again the feeder waits the whole Gate.OPEN_SEC from that new opening.
     */
    @Test
    public void aPushBeforeTheFirstPollenClosesTheGateAndTheOpeningStartsOver() {
        ShootWorld s = redAtC1();
        s.held = true;
        s.step();
        while (s.t < 25 && !s.last.gateOpen) {
            s.step();
        }
        assertTrue("the gate opened early", s.last.gateOpen);
        assertFalse("no POLLEN fed yet", s.last.feederOn);
        assertEquals(0, s.shotsFired);
        for (int i = 0; i < 5; i++) {
            s.vx = 6.0;
            s.step();
            assertFalse("pushed before the first POLLEN: closed", s.last.gateOpen);
            assertFalse(s.last.feederOn);
        }
        double reopenedAt = Double.NaN;
        double firstFeedAt = Double.NaN;
        double end = s.t + 15;
        while (s.t < end && Double.isNaN(firstFeedAt)) {
            s.step();
            if (s.last.gateOpen && Double.isNaN(reopenedAt)) {
                reopenedAt = s.t;
            }
            if (!s.last.gateOpen) {
                reopenedAt = Double.NaN;            // closed again: the next opening counts
            }
            if (s.last.feederOn) {
                firstFeedAt = s.t;
            }
        }
        assertFalse(Double.isNaN(firstFeedAt));
        assertTrue("the feeder waits OPEN_SEC after the new opening", firstFeedAt - reopenedAt >= BioBuzzConstants.Gate.OPEN_SEC - 1e-9);
    }

    /**
     * Situation: RT held from C1; the gate opened early in ALIGN, then one loop with no trusted speed (a Pinpoint fault).
     * Expected: the gate closes at once (aiming with no speed reading: the old rule, closed until FEED is at speed); the feeder still
     * waits Gate.OPEN_SEC after the next opening; the volley still fires 4.
     */
    @Test
    public void anOdometryFaultWhileAimingClosesAnEarlyGate() {
        assertOneBadLoopWhileAimingClosesAnEarlyGate(false);
    }

    /**
     * Situation: as above, but the bad loop has no speed reading at all (NaN speed and turn rate) while the odometry says it works.
     * Expected: the same: closed at once, the feeder waits Gate.OPEN_SEC after the next opening, 4 fired.
     */
    @Test
    public void noSpeedReadingWhileAimingClosesAnEarlyGate() {
        assertOneBadLoopWhileAimingClosesAnEarlyGate(true);
    }

    /** One loop with no trusted speed in ALIGN after an early opening: {@code nan} = NaN speeds, else motionKnown false. */
    private static void assertOneBadLoopWhileAimingClosesAnEarlyGate(boolean nan) {
        ShootWorld s = redAtC1();
        s.held = true;
        s.step();
        while (s.t < 25 && !(s.last.gateOpen && s.last.state == AutoShootController.State.ALIGN)) {
            s.step();
        }
        assertTrue("the gate opened early in ALIGN", s.last.gateOpen && s.last.state == AutoShootController.State.ALIGN);
        s.motionKnown = nan;
        s.speedUnknown = nan;
        s.step();
        s.motionKnown = true;
        s.speedUnknown = false;
        if (s.last.state == AutoShootController.State.ALIGN) {
            assertFalse("no speed reading while aiming: closed", s.last.gateOpen);
        }
        double reopenedAt = Double.NaN;
        double firstFeedAt = Double.NaN;
        while (s.t < 25 && s.controller.state() != DONE && s.controller.state() != FAULT) {
            s.step();
            if (!s.last.gateOpen) {
                reopenedAt = Double.NaN;
            } else if (Double.isNaN(reopenedAt)) {
                reopenedAt = s.t;
            }
            if (s.last.feederOn && Double.isNaN(firstFeedAt)) {
                firstFeedAt = s.t;
                assertTrue("the feeder waits OPEN_SEC after the opening", firstFeedAt - reopenedAt >= BioBuzzConstants.Gate.OPEN_SEC - 1e-9);
            }
        }
        assertEquals(s.last.message, DONE, s.controller.state());
        assertEquals(4, s.shotsIntoUpCell);
    }

    /**
     * Situation: RED from C1, RT held: the flywheel spins up during the approach and the aim, so it may be at speed when FEED starts.
     * Expected: the gate holds the first POLLEN back no longer than the auto plan counts for it: the first feed comes by
     * max(FEED start + TimingModel.gateWaitSeconds(fully pre-spun), the first at-speed loop) plus 2 loops (each gate timer fires on
     * the first loop past it).
     */
    @Test
    public void theGateNeverHoldsTheFirstPollenLongerThanThePlanCounts() {
        ShootWorld s = redAtC1();
        s.held = true;
        double feedStart = Double.NaN;
        double atSpeedAt = Double.NaN;
        double firstFeedAt = Double.NaN;
        while (s.t < 25 && Double.isNaN(firstFeedAt) && s.controller.state() != FAULT) {
            s.step();
            if (s.last.state == FEED && Double.isNaN(feedStart)) {
                feedStart = s.t;
            }
            if (s.last.state == FEED && s.last.flywheelAtSpeed && Double.isNaN(atSpeedAt)) {
                atSpeedAt = s.t;
            }
            if (s.last.feederOn) {
                firstFeedAt = s.t;
            }
        }
        assertFalse(Double.isNaN(firstFeedAt));
        double planWait = new TimingModel().gateWaitSeconds(1e9);
        double latest = Math.max(feedStart + planWait, atSpeedAt) + 2 * ShootWorld.DT + 1e-9;
        assertTrue("first feed " + firstFeedAt + " s, FEED start " + feedStart + " s, at speed " + atSpeedAt + " s, plan gate wait "
                + planWait + " s", firstFeedAt <= latest);
    }

    /** The heading (rad) that points the shooter of the TRUE pose this many degrees off the UP cell's aim point. */
    private static double headingOffAim(ShootWorld s, double offDeg) {
        CellSpec cell = s.field.cell(s.alliance, s.trueUp);
        return ShotGeometry.aimHeading(s.pose(), s.plannerCfg.launchForwardIn, s.plannerCfg.launchLeftIn, cell.originX, cell.originY)
                + Math.toRadians(offDeg);
    }

    /** Holds the robot still, turned {@code offDeg} off the aim (as a pinning robot would), for {@code seconds}; counts ARRIVED cues. */
    private static int pinOffAim(ShootWorld s, double offDeg, double seconds) {
        int arrived = 0;
        double end = s.t + seconds;
        while (s.t < end - 1e-9) {
            s.heading = headingOffAim(s, offDeg);
            s.vx = 0.0;
            s.vy = 0.0;
            s.omega = 0.0;
            s.step();
            if (s.last.cue == AutoShootController.Cue.ARRIVED) {
                arrived++;
            }
        }
        return arrived;
    }

    /**
     * Situation: TeleOp (feedUntilRelease), RT held; after 2 balls the robot is held 6 deg off the aim (bumped and pinned) for 0.5 s
     * (past REAIM_SEC, 0.3 s, plus the camera delay and the last ball's flywheel dip).
     * Expected: it goes back to ALIGN to aim again, but mid-volley: the gate stays open (no arm swinging into a POLLEN), the feeder
     * is off, and no ARRIVED buzz. Let go, it aims again and fires the other 2, all good.
     */
    @Test
    public void aTeleOpReaimKeepsTheGateOpenAndGivesNoArrivedBuzz() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.feedUntilRelease = true;
        s.held = true;
        while (s.t < 25 && s.shotsFired < 2) {
            s.step();
        }
        assertEquals(s.last.message, FEED, s.controller.state());
        assertTrue("the gate is open mid-volley", s.last.gateOpen);
        int arrived = pinOffAim(s, 6.0, 0.5);
        assertEquals("aim lost 0.5 s: aims again. " + s.last.message, AutoShootController.State.ALIGN, s.controller.state());
        assertTrue("re-aim: the gate stays open", s.last.gateOpen);
        assertFalse("re-aim: feeder off", s.last.feederOn);
        assertEquals("re-aim: no ARRIVED buzz", 0, arrived);
        s.run(10, FAULT);
        assertEquals(4, s.shotsFired);
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.badShots);
        assertEquals(s.last.message, FEED, s.controller.state());
    }

    /**
     * Situation: TeleOp (feedUntilRelease), RT held; after 2 balls the robot is pinned 6 deg off the aim for 4 s (past the 0.3 s
     * re-aim and the 3 s ALIGN_TIMEOUT_SEC).
     * Expected: no FAULT (no manual drive, no flywheel brake while RT is held): it keeps aiming with the flywheel at shot speed.
     * Let go, it aims again and fires the other 2, all good.
     */
    @Test
    public void aPinnedTeleOpReaimWaitsInsteadOfFaulting() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.feedUntilRelease = true;
        s.held = true;
        while (s.t < 25 && s.shotsFired < 2) {
            s.step();
        }
        assertEquals(s.last.message, FEED, s.controller.state());
        pinOffAim(s, 6.0, 4.0);
        assertFalse("pinned: no fault. " + s.last.message, s.visited.contains(FAULT));
        assertTrue("still shooting: " + s.controller.state(),
                s.controller.state() == AutoShootController.State.ALIGN || s.controller.state() == FEED);
        assertTrue("the flywheel keeps its shot speed", s.last.flywheelTargetTps > 0.9 * s.table.velocityAt(39.0));
        s.run(10, FAULT);
        assertEquals(4, s.shotsFired);
        assertEquals(4, s.shotsIntoUpCell);
        assertEquals(0, s.badShots);
    }

    /**
     * Runs to DONE or FAULT (up to {@code seconds}); returns the seconds the feeder was on. The ending loop counts its 20 ms in the
     * controller but shows the feeder off, so this is one loop (ShootWorld.DT) under the controller's own feeder time.
     */
    private static double feederSecondsToTheEnd(ShootWorld s, double seconds) {
        double on = 0.0;
        double end = s.t + seconds;
        while (s.t < end && s.controller.state() != DONE && s.controller.state() != FAULT) {
            s.step();
            if (s.last.feederOn) {
                on += ShootWorld.DT;
            }
        }
        return on;
    }

    /**
     * Situation: AUTO volley (HYBRID count), an empty robot (an empty FLOWER collect): the feeder runs and no dip ever comes.
     * Expected: DONE and "ended empty" after EMPTY_AFTER_LAST_SHOT_SEC + 0.5 s (FIRST_BALL_EXTRA_SEC) of feeder time: 1.7 s, not before.
     */
    @Test
    public void anEmptyRobotEndsTheVolleyAfterTheFirstBallWait() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.countMode = BioBuzzConstants.Shooter.ShotCountMode.HYBRID;
        s.balls = 0;
        s.held = true;
        double on = feederSecondsToTheEnd(s, 25);
        double wait = s.ctrlCfg.emptyAfterLastShotSec + 0.5;
        assertEquals(s.last.message, DONE, s.controller.state());
        assertTrue("ended empty", s.controller.endedEmpty());
        assertEquals(0, s.shotsFired);
        assertTrue("feeder ran " + on + " s, wait " + wait + " s",
                on >= wait - ShootWorld.DT - 1e-9 && on <= wait + ShootWorld.DT + 1e-9);
    }

    /**
     * Situation: AUTO volley (HYBRID count), one slow first POLLEN: it leaves after 1.6 s of feeder time (just inside the 1.7 s wait).
     * Expected: that ball counts and the volley goes on: it ends empty EMPTY_AFTER_LAST_SHOT_SEC (1.2 s) of feeder time after that
     * ball, with 1 shot counted.
     */
    @Test
    public void aSlowFirstBallJustInsideTheWaitStillCounts() {
        ShootWorld s = redAtC1();
        s.ctrlCfg.countMode = BioBuzzConstants.Shooter.ShotCountMode.HYBRID;
        s.balls = 1;
        s.feedSecPerBall = 1.6;
        s.held = true;
        double on = feederSecondsToTheEnd(s, 25);
        double expected = 1.6 + s.ctrlCfg.emptyAfterLastShotSec;
        assertEquals(s.last.message, DONE, s.controller.state());
        assertEquals(1, s.shotsFired);
        assertEquals(1, s.controller.shotsFired());
        assertTrue("ended empty", s.controller.endedEmpty());
        assertTrue("feeder ran " + on + " s, expected about " + expected + " s",
                on >= expected - ShootWorld.DT - 1e-9 && on <= expected + 2 * ShootWorld.DT + 1e-9);
    }
}
