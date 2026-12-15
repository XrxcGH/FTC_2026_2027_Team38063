package org.firstinspires.ftc.teamcode.logic.robotcheck;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Pattern;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.DriveKind;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.StepId;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.Verdict;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Tests the guided robot check ({@link RobotCheck}, {@link RobotCheckJudge}, {@link RobotCheckConfig}) with no robot.
 * {@code Run} is the pretend operator. Edge = button down; lockout = presses ignored after a screen change; tick = 20 ms.
 */
public class RobotCheckTest {
    /** One tick of the pretend clock, in seconds. */
    private static final double DT = 0.02;

    // =============================================================================== the pretend operator

    /** Presses buttons, moves time, sets readings and records what the check showed and commanded. */
    private static final class Run {
        final RobotCheckConfig cfg;
        final RobotCheck check;
        final RobotCheck.Inputs in = new RobotCheck.Inputs();
        double t;
        RobotCheck.Outputs last;
        /** Every line ever shown (checked for jargon). */
        final List<String> everyLine = new ArrayList<String>();
        /** Time (s) of the last yes press; a motor may only run soon after it. */
        double lastYesPress = -1000.0;
        /** If true, the camera frame counter grows by one every tick. */
        boolean autoFrames;
        /** Largest motor power ever commanded. */
        double maxPower;

        Run() {
            this(RobotCheckConfig.fromConstants());
        }

        Run(RobotCheckConfig cfg) {
            this.cfg = cfg;
            this.check = new RobotCheck(cfg);
            this.in.poseAvailable = true;
            this.in.batteryVolts = 12.8;
            this.in.visionConnected = true;
            tick();
        }

        RobotCheck.Outputs tick() {
            t += DT;
            in.nowSec = t;
            if (autoFrames) {
                in.visionFrames++;
            }
            last = check.update(in);
            everyLine.addAll(last.lines);
            RobotCheck.Commands c = last.commands;
            double biggest = Math.max(Math.max(Math.abs(c.wheelPower), Math.abs(c.intakeMotorPower)), Math.abs(c.feederPower));
            maxPower = Math.max(maxPower, biggest);
            assertTrue("a power above the limit: " + biggest, biggest <= cfg.powerLimit + 1e-9);
            if (c.anyOn()) {
                // Fail safe: a motor may only run shortly after a yes press.
                assertTrue("a motor ran without a press, at t=" + t, t - lastYesPress < 6.0);
            }
            return last;
        }

        void wait(double seconds) {
            int n = (int) Math.ceil(seconds / DT) + 1;
            for (int i = 0; i < n; i++) {
                tick();
            }
        }

        /** Holds a button for two ticks, then releases it (one edge). */
        void press(Button b) {
            if (b == cfg.yes) {
                lastYesPress = t + DT;
            }
            in.buttons.add(b);
            tick();
            tick();
            in.buttons.remove(b);
            tick();
        }

        /** Waits out the lockout, then presses. */
        void go(Button b) {
            wait(cfg.lockoutSec + 0.05);
            press(b);
        }

        void yes() {
            go(cfg.yes);
        }

        void no() {
            go(cfg.no);
        }

        void skip() {
            go(cfg.skip);
        }

        void repeat() {
            go(cfg.repeat);
        }

        StepId step() {
            return check.currentStep();
        }

        /** Confirms safety, then skips steps until the target step shows. */
        void toStep(StepId target) {
            yes();
            int guard = 0;
            while (step() != target && guard++ < 20) {
                if (shows("Result: ")) {
                    yes();          // already finished (e.g. missing device): go on
                } else {
                    skip();
                }
            }
            assertEquals(target, step());
        }

        String text() {
            StringBuilder sb = new StringBuilder();
            for (String s : last.lines) {
                sb.append(s).append("\n");
            }
            return sb.toString();
        }

        boolean shows(String fragment) {
            return text().contains(fragment);
        }

        Verdict verdict(StepId id) {
            return check.verdict(id);
        }
    }

    private static void assertShows(Run r, String fragment) {
        assertTrue("expected the screen to show '" + fragment + "' but it shows:\n" + r.text(), r.shows(fragment));
    }

    private static void assertNotShows(Run r, String fragment) {
        assertFalse("the screen must not show '" + fragment + "' but it shows:\n" + r.text(), r.shows(fragment));
    }

    private static void assertContains(String what, String text, String fragment) {
        assertTrue(what + " should contain '" + fragment + "' but is: " + text, text.contains(fragment));
    }

    // ===================================================================================== helpers for steps

    private static TagObservation tag(int id) {
        return TagObservation.withPosition(id, 5.0, -2.0, 1.0, 0.0, 30.0, 0.0, 50.0);
    }

    private static VisionFrame frame(VisionFrame.Status status, double now, TagObservation... tags) {
        return new VisionFrame(status, true, 0.02, now, Arrays.asList(tags));
    }

    /** Starts one trial, waits {@code seconds}, then answers yes or no. */
    private static void trial(Run r, double seconds, boolean answerYes) {
        r.yes();
        r.wait(seconds);
        if (answerYes) {
            r.yes();
        } else {
            r.no();
        }
    }

    private static void passWheels(Run r) {
        for (int i = 0; i < 4; i++) {
            trial(r, r.cfg.driveSec, true);
        }
    }

    private static void passIntake(Run r) {
        trial(r, r.cfg.intakeSec, true);
    }

    /** Opens and closes the gate arm and answers yes. */
    private static void passGate(Run r) {
        trial(r, r.cfg.gateOpenSec + r.cfg.gateHoldSec + r.cfg.gateClosedSec, true);
    }

    /** Swings the shovel out, holds it, stows it and answers yes. */
    private static void passShovel(Run r) {
        trial(r, r.cfg.shovelExtendSec + r.cfg.shovelHoldSec + r.cfg.shovelStowedSec, true);
    }

    private static void passFlywheel(Run r) {
        r.yes();
        r.in.flywheelTps = r.cfg.flywheelTargetTps;
        r.wait(0.5);
    }

    private static void passLimelight(Run r) {
        r.autoFrames = true;
        r.in.frame = frame(VisionFrame.Status.OK, r.t);
        r.yes();
        r.wait(r.cfg.limelightCheckSec + 0.2);
        r.in.frame = frame(VisionFrame.Status.OK, r.t, tag(34));
        r.tick();
    }

    private static void passGamepad(Run r) {
        r.yes();
        for (Button b : r.cfg.gamepadButtons) {
            r.wait(0.1);
            r.press(b);
        }
        r.wait(0.1);
        r.in.leftTrigger = true;
        r.tick();
        r.in.leftTrigger = false;
        r.tick();
        r.in.rightTrigger = true;
        r.tick();
        r.in.rightTrigger = false;
        r.tick();
    }

    /** Pushes the robot, turns it and answers: a clean Pinpoint pass. */
    private static void passPinpoint(Run r) {
        r.in.poseXIn = 0.0;
        r.in.poseYIn = 0.0;
        r.in.poseHeadingRad = 0.0;
        r.yes();
        r.in.poseXIn = r.cfg.pushDistanceIn;
        r.yes();
        r.in.poseHeadingRad = Math.toRadians(r.cfg.turnDeg);
        r.yes();
    }

    /** A clean run of every step; ends at the summary. */
    private static Run passingRun() {
        Run r = new Run();
        r.yes();                                  // safety -> battery
        r.yes();                                  // read the battery
        r.yes();                                  // next
        r.yes();                                  // check the names
        r.yes();                                  // next -> wheels
        passWheels(r);
        r.yes();                                  // next -> Pinpoint
        passPinpoint(r);
        r.yes();                                  // next -> intake
        passIntake(r);
        r.yes();                                  // next -> flywheel
        passFlywheel(r);
        r.yes();                                  // next -> feeder
        trial(r, r.cfg.feederForwardSec + r.cfg.feederReverseSec, true);
        r.yes();                                  // next -> gate arm
        passGate(r);
        r.yes();                                  // next -> shovel
        passShovel(r);
        r.yes();                                  // next -> Limelight
        passLimelight(r);
        r.yes();                                  // next -> gamepad
        passGamepad(r);
        r.yes();                                  // next -> summary
        return r;
    }

    // ============================================================================ the safety screen and buttons

    /** Situation: the check just started. Expected: the safety screen (step 0 of 12) shows the four rules; no motor runs. */
    @Test
    public void startsOnTheSafetyScreenWithEverythingOff() {
        Run r = new Run();
        assertEquals(StepId.SAFETY, r.step());
        assertEquals("Step 0 of 12: Safety first", r.last.title);
        assertShows(r, "Put the robot on blocks");
        assertShows(r, "POLLEN");
        assertShows(r, "STOP");
        assertShows(r, "Press A to start the check.");
        assertFalse(r.last.commands.anyOn());
    }

    /** Situation: skip, then no, on the safety screen. Expected: it stays; only yes moves on (PASS). */
    @Test
    public void theSafetyStepCannotBeSkippedAndNoJustWaits() {
        Run r = new Run();
        r.skip();
        assertEquals(StepId.SAFETY, r.step());
        assertShows(r, "The safety step cannot be skipped.");
        r.no();
        assertEquals(StepId.SAFETY, r.step());
        assertShows(r, "take your time");
        assertEquals(Verdict.NOT_RUN, r.verdict(StepId.SAFETY));
        r.yes();
        assertEquals(StepId.BATTERY, r.step());
        assertEquals(Verdict.PASS, r.verdict(StepId.SAFETY));
    }

    /** Situation: yes is held for a whole second. Expected: the check moves to the battery screen once and stops there. */
    @Test
    public void aHeldButtonActsOnlyOnce() {
        Run r = new Run();
        r.wait(r.cfg.lockoutSec + 0.05);
        r.in.buttons.add(r.cfg.yes);
        r.wait(1.0);
        assertEquals(StepId.BATTERY, r.step());
        assertEquals(Verdict.NOT_RUN, r.verdict(StepId.BATTERY));
    }

    /**
     * Situation: a double click of yes after the safety screen.
     * Expected: the first press is ignored, the second reads the battery.
     */
    @Test
    public void aPressRightAfterAScreenChangeIsIgnored() {
        Run r = new Run();
        r.yes();
        r.press(r.cfg.yes);
        assertEquals(Verdict.NOT_RUN, r.verdict(StepId.BATTERY));
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.BATTERY));
    }

    // ===================================================================================== 1. battery

    /**
     * Situation: voltages at and around the pass and fail limits.
     * Expected: PASS at or above the pass voltage, WARN down to the fail voltage, FAIL below.
     */
    @Test
    public void batteryPassWarnAndFail() {
        RobotCheckConfig c = RobotCheckConfig.fromConstants();
        RobotCheckJudge j = new RobotCheckJudge(c);
        assertEquals(Verdict.PASS, j.battery(13.0).verdict);
        assertEquals(Verdict.PASS, j.battery(c.batteryPassVolts).verdict);
        assertEquals(Verdict.WARN, j.battery(c.batteryPassVolts - 0.01).verdict);
        assertEquals(Verdict.WARN, j.battery(c.batteryFailVolts).verdict);
        assertEquals(Verdict.FAIL, j.battery(c.batteryFailVolts - 0.01).verdict);
        assertContains("pass text", j.battery(13.0).detail, "13.0 volts");
        assertEquals("", j.battery(13.0).advice);
        assertContains("warn advice", j.battery(12.0).advice, "fully charged battery");
        assertContains("fail advice", j.battery(10.5).advice, "fully charged battery now");
    }

    /** Situation: no battery voltage is reported (NaN, then 0). Expected: WARN saying the voltage could not be read. */
    @Test
    public void aBatteryThatCannotBeReadIsAWarning() {
        RobotCheckJudge j = new RobotCheckJudge(RobotCheckConfig.fromConstants());
        RobotCheckJudge.Judgement nan = j.battery(Double.NaN);
        assertEquals(Verdict.WARN, nan.verdict);
        assertContains("detail", nan.detail, "did not report a battery voltage");
        assertContains("advice", nan.advice, "plugged in and charged");
        assertEquals(Verdict.WARN, j.battery(0.0).verdict);
    }

    /** Situation: 12.8 V, then repeat with a weak battery. Expected: PASS, then FAIL with advice; the robot never moves. */
    @Test
    public void theBatteryStepFlowsFromReadyToResultAndCanBeRepeated() {
        Run r = new Run();
        r.yes();
        assertEquals("Step 1 of 12: Battery", r.last.title);
        assertShows(r, "The robot will not move.");
        assertShows(r, "Press A to read it, or Y to skip this step.");
        r.yes();
        assertShows(r, "Result: PASS.");
        assertShows(r, "12.8 volts");
        assertShows(r, "Press A for the next step, or X to do this step again.");
        r.in.batteryVolts = 10.0;
        r.repeat();
        assertShows(r, "Press A to read it");
        r.yes();
        assertShows(r, "Result: FAIL.");
        assertShows(r, "What to do: Put in a fully charged battery now");
        assertEquals(Verdict.FAIL, r.verdict(StepId.BATTERY));
    }

    /** Situation: the battery step is skipped. Expected: SKIPPED with 'run again' advice; the check moves on. */
    @Test
    public void skippingTheBatteryStepRecordsSkipped() {
        Run r = new Run();
        r.yes();
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.BATTERY));
        assertContains("advice", r.check.advice(StepId.BATTERY), "Run this check again");
        assertEquals(StepId.HARDWARE_NAMES, r.step());
    }

    // ============================================================================ 2. hardware names

    /** Situation: every device is in the robot configuration. Expected: PASS saying all 12 names were found. */
    @Test
    public void allNamesFoundIsAPass() {
        Run r = new Run();
        r.toStep(StepId.HARDWARE_NAMES);
        r.yes();
        assertShows(r, "Result: PASS.");
        assertShows(r, "All 12 names from HardwareNames");
    }

    /**
     * Situation: the feeder servo is missing.
     * Expected: FAIL: no device called 'feeder'; open Driver Station > Configure Robot.
     */
    @Test
    public void aMissingFeederIsAFailWithPlainAdvice() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.FEEDER);
        r.toStep(StepId.HARDWARE_NAMES);
        r.yes();
        assertEquals(Verdict.FAIL, r.verdict(StepId.HARDWARE_NAMES));
        assertShows(r, "The robot configuration has no device called 'feeder'");
        assertShows(r, "the feeder servo");
        assertShows(r, "continuous-rotation servo");
        assertShows(r, "Driver Station > Configure Robot");
        assertContains("advice", r.check.advice(StepId.HARDWARE_NAMES), "'feeder'");
        assertContains("advice", r.check.advice(StepId.HARDWARE_NAMES), "same spelling and capital letters");
    }

    /**
     * Situation: IMU missing, Limelight missing, two required devices missing.
     * Expected: WARN, WARN, FAIL (the IMU and camera are optional). The IMU WARN says Manual TeleOp loses field-centric drive.
     */
    @Test
    public void missingOptionalDevicesWarnAndMissingRequiredOnesFail() {
        RobotCheckJudge j = new RobotCheckJudge(RobotCheckConfig.fromConstants());
        RobotCheckJudge.Judgement noImu = j.names(12, Arrays.asList(RobotCheckDevice.IMU));
        assertEquals(Verdict.WARN, noImu.verdict);
        assertContains("detail", noImu.detail, "Manual TeleOp field-centric drive");
        assertContains("advice", noImu.advice, "Manual TeleOp drives robot-centric only");
        assertContains("advice", noImu.advice, "README, \"Robot configuration\"");   // the README section that says how to add it
        assertEquals(Verdict.WARN, j.names(12, Arrays.asList(RobotCheckDevice.LIMELIGHT)).verdict);
        assertEquals(Verdict.WARN, j.names(12, Arrays.asList(RobotCheckDevice.SHOVEL)).verdict);
        RobotCheckJudge.Judgement two = j.names(12, Arrays.asList(RobotCheckDevice.FLYWHEEL, RobotCheckDevice.LIMELIGHT));
        assertEquals(Verdict.FAIL, two.verdict);
        assertContains("detail", two.detail, "'flywheel'");
        assertContains("detail", two.detail, "'limelight'");
        assertContains("advice", two.advice, "'flywheel', 'limelight'");
        assertFalse("only a missing imu adds the robot-centric note", two.advice.contains("robot-centric"));
    }

    // ========================================================================================= 3. wheels

    /**
     * Situation: a normal Pedro wheel step, yes for each wheel.
     * Expected: one wheel per A press (gentle, 0.6 s), in order front-left, back-left, front-right, back-right; four yes = PASS.
     */
    @Test
    public void eachWheelSpinsAloneInOrderAndStopsByItself() {
        Run r = new Run();
        r.toStep(StepId.DRIVE_WHEELS);
        assertEquals("Step 3 of 12: Drive wheels", r.last.title);
        assertShows(r, "Drive in use: Pedro with the Pinpoint");
        assertShows(r, "Next: the front-left wheel (the wheel at the FRONT on the robot's LEFT side)");
        r.wait(2.0);
        assertFalse("no motor before a press", r.last.commands.anyOn());
        int[] order = {0, 1, 2, 3};
        for (int wheel : order) {
            assertShows(r, "Next: the " + RobotCheckText.wheel(wheel) + " wheel");
            r.wait(r.cfg.lockoutSec + 0.05);
            r.press(r.cfg.yes);
            assertEquals(wheel, r.last.commands.wheel);
            assertEquals(r.cfg.drivePower, r.last.commands.wheelPower, 1e-9);
            assertFalse("the gate arm stays closed", r.last.commands.gateOpen);
            assertShows(r, "Spinning the " + RobotCheckText.wheel(wheel) + " wheel now");
            r.wait(r.cfg.driveSec + 0.1);
            assertEquals(RobotCheck.NO_WHEEL, r.last.commands.wheel);
            assertFalse(r.last.commands.anyOn());
            assertShows(r, "Did the " + RobotCheckText.wheel(wheel) + " wheel turn FORWARD");
            r.yes();
        }
        assertShows(r, "Result: PASS.");
        assertShows(r, "All 4 wheels turned forward.");
        assertFalse(r.last.commands.anyOn());
    }

    /**
     * Situation: the backup drive is in use (Pedro could not start).
     * Expected: the wheel gets NEGATIVE power (that drive goes forward with negative power).
     */
    @Test
    public void theBackupDriveIsTestedWithNegativePower() {
        Run r = new Run();
        r.in.driveKind = DriveKind.LEGACY;
        r.in.driveNote = "no Pinpoint";
        r.toStep(StepId.DRIVE_WHEELS);
        assertShows(r, "BACKUP drive (MecanumDrive), because Pedro could not start (no Pinpoint).");
        r.yes();
        assertEquals(0, r.last.commands.wheel);
        assertEquals(-r.cfg.drivePower, r.last.commands.wheelPower, 1e-9);
    }

    /** Situation: the backup drive is used, no reason given. Expected: the text still reads well (no empty brackets). */
    @Test
    public void theBackupDriveNoteWorksWithoutAReason() {
        Run r = new Run();
        r.in.driveKind = DriveKind.LEGACY;
        r.toStep(StepId.DRIVE_WHEELS);
        assertShows(r, "BACKUP drive (MecanumDrive), because Pedro could not start.");
    }

    /**
     * Situation: a wheel is answered no (Pedro, backup drive, then two wheels).
     * Expected: FAIL; the advice names the file and direction setting to flip (Pedro advice also names Manual TeleOp's copy).
     */
    @Test
    public void aWheelAnsweredNoTellsWhichDirectionToFlipAndWhere() {
        Run pedro = new Run();
        pedro.toStep(StepId.DRIVE_WHEELS);
        trial(pedro, pedro.cfg.driveSec, false);
        for (int i = 0; i < 3; i++) {
            trial(pedro, pedro.cfg.driveSec, true);
        }
        assertEquals(Verdict.FAIL, pedro.verdict(StepId.DRIVE_WHEELS));
        assertShows(pedro, "These wheels did not turn forward: front-left.");
        String advice = pedro.check.advice(StepId.DRIVE_WHEELS);
        assertContains("advice", advice, "pedro/Constants.java");
        assertContains("advice", advice, "drivetrainConfig");
        assertContains("advice", advice, "c.frontLeftDirection");
        assertContains("advice", advice, "FORWARD becomes REVERSE");
        assertContains("advice", advice, "DIFFERENT wheel");
        // Manual TeleOp has its own copy of the directions: the advice must name it too.
        assertContains("advice", advice, "configureMotors()");
        assertContains("advice", advice, "frontLeftMotor.setDirection");

        Run legacy = new Run();
        legacy.in.driveKind = DriveKind.LEGACY;
        legacy.toStep(StepId.DRIVE_WHEELS);
        for (int i = 0; i < 3; i++) {
            trial(legacy, legacy.cfg.driveSec, true);
        }
        trial(legacy, legacy.cfg.driveSec, false);
        String legacyAdvice = legacy.check.advice(StepId.DRIVE_WHEELS);
        assertContains("advice", legacyAdvice, "subsystems/MecanumDrive.java");
        assertContains("advice", legacyAdvice, "backRightMotor.setDirection");
        assertContains("advice", legacyAdvice, "configureMotors()");
        // The two copies must stay opposite: the backup-drive advice names Pedro's copy too.
        assertContains("advice", legacyAdvice, "pedro/Constants.java");
        assertContains("advice", legacyAdvice, "c.backRightDirection");

        Run two = new Run();
        two.toStep(StepId.DRIVE_WHEELS);
        trial(two, two.cfg.driveSec, false);
        trial(two, two.cfg.driveSec, true);
        trial(two, two.cfg.driveSec, true);
        trial(two, two.cfg.driveSec, false);
        assertShows(two, "front-left, back-right");
        assertContains("advice", two.check.advice(StepId.DRIVE_WHEELS), "c.frontLeftDirection");
        assertContains("advice", two.check.advice(StepId.DRIVE_WHEELS), "c.backRightDirection");
    }

    /**
     * Situation: repeat is pressed after a wheel spun.
     * Expected: the same wheel's ready screen returns; no motor runs until A is pressed.
     */
    @Test
    public void aWheelCanBeSpunAgain() {
        Run r = new Run();
        r.toStep(StepId.DRIVE_WHEELS);
        r.yes();
        r.wait(r.cfg.driveSec + 0.1);
        r.repeat();
        assertShows(r, "Next: the front-left wheel");
        r.wait(1.0);
        assertFalse(r.last.commands.anyOn());
        r.yes();
        assertEquals(0, r.last.commands.wheel);
    }

    /** Situation: no is pressed while a wheel spins. Expected: the wheel stops at once and the question shows. */
    @Test
    public void noStopsARunningWheelAtOnce() {
        Run r = new Run();
        r.toStep(StepId.DRIVE_WHEELS);
        r.yes();
        r.wait(0.1);
        assertTrue(r.last.commands.anyOn());
        r.press(r.cfg.no);
        assertFalse(r.last.commands.anyOn());
        assertShows(r, "Did the front-left wheel turn FORWARD");
    }

    /** Situation: skip from the ready screen, and from a question. Expected: SKIPPED both times; no motor runs. */
    @Test
    public void theWheelStepCanBeSkipped() {
        Run r = new Run();
        r.toStep(StepId.DRIVE_WHEELS);
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.DRIVE_WHEELS));
        assertEquals(StepId.PINPOINT, r.step());

        Run q = new Run();
        q.toStep(StepId.DRIVE_WHEELS);
        q.yes();
        q.wait(q.cfg.driveSec + 0.1);
        q.skip();
        assertEquals(Verdict.SKIPPED, q.verdict(StepId.DRIVE_WHEELS));
        assertFalse(q.last.commands.anyOn());
    }

    /**
     * Situation: a wheel motor is missing from the configuration.
     * Expected: FAIL at once, no motor runs, fix the name first.
     */
    @Test
    public void aMissingWheelMotorFailsTheWheelStepWithoutRunningAnything() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.FRONT_RIGHT_MOTOR);
        r.toStep(StepId.DRIVE_WHEELS);
        assertEquals(Verdict.FAIL, r.verdict(StepId.DRIVE_WHEELS));
        assertShows(r, "'frontRight'");
        assertShows(r, "Configure Robot");
        r.wait(1.0);
        assertFalse(r.last.commands.anyOn());
    }

    /** Situation: the test power is set far above the limit. Expected: the commanded power never exceeds the limit. */
    @Test
    public void commandsAreClampedToThePowerLimit() {
        RobotCheckConfig c = RobotCheckConfig.fromConstants();
        c.drivePower = 5.0;
        Run r = new Run(c);
        r.toStep(StepId.DRIVE_WHEELS);
        r.yes();
        assertEquals(c.powerLimit, r.last.commands.wheelPower, 1e-9);
        assertTrue(r.maxPower <= c.powerLimit + 1e-9);
    }

    // ======================================================================================= 4. Pinpoint

    private static Run pinpointRun() {
        Run r = new Run();
        r.toStep(StepId.PINPOINT);
        return r;
    }

    /**
     * Situation: pushed 12 inches forward, then a quarter turn counter-clockwise.
     * Expected: PASS; the live pose and distances show; no motor runs.
     */
    @Test
    public void pinpointPassesAForwardPushAndAQuarterTurn() {
        Run r = pinpointRun();
        assertShows(r, "OFF the blocks");
        r.in.poseXIn = 5.0;
        r.in.poseYIn = 1.0;
        r.yes();
        r.in.poseXIn = 11.0;
        r.in.poseYIn = 1.0;
        r.tick();
        assertShows(r, "Pose now: x 11.0 inches, y 1.0 inches, heading 0 degrees.");
        assertShows(r, "So far: forward 6.0 inches, sideways 0.0 inches");
        r.in.poseXIn = 17.0;
        r.yes();
        assertShows(r, "Part 2 of 2");
        r.in.poseHeadingRad = Math.toRadians(40.0);
        r.tick();
        assertShows(r, "turned 40 degrees");
        r.in.poseHeadingRad = Math.toRadians(88.0);
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.PINPOINT));
        assertShows(r, "Push: the Pinpoint says the robot moved 12.0 inches forward");
        assertShows(r, "Turn: the heading changed by 88 degrees");
        assertFalse(r.last.commands.anyOn());
        assertEquals(0.0, r.maxPower, 1e-9);
    }

    /**
     * Situation: a forward push facing +y (90 degrees); a turn from 170 to -100 degrees (across the +/-180 degree seam).
     * Expected: both PASS: no axis is hard-coded and a wrapped heading is not a huge turn.
     */
    @Test
    public void pinpointDoesNotCareWhichAxisIsForwardOrWhereTheHeadingWraps() {
        Run r = pinpointRun();
        r.in.poseHeadingRad = Math.toRadians(90.0);
        r.yes();
        r.in.poseYIn = 12.0;
        r.yes();
        r.in.poseHeadingRad = Math.toRadians(180.0);
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.PINPOINT));

        Run w = pinpointRun();
        w.in.poseHeadingRad = Math.toRadians(170.0);
        w.yes();
        w.in.poseXIn = 12.0 * Math.cos(Math.toRadians(170.0));
        w.in.poseYIn = 12.0 * Math.sin(Math.toRadians(170.0));
        w.yes();
        w.in.poseHeadingRad = Math.toRadians(-100.0);
        w.yes();
        assertEquals(Verdict.PASS, w.verdict(StepId.PINPOINT));
    }

    /**
     * Situation: pushes of different size and direction.
     * Expected: 9 and 15 inches PASS; backward, sideways, 24 and 0.2 inches FAIL with advice; a crooked push WARNs.
     */
    @Test
    public void pinpointPushOutcomesAndAdvice() {
        RobotCheckJudge j = new RobotCheckJudge(RobotCheckConfig.fromConstants());
        assertEquals(Verdict.PASS, j.pinpointPush(9.0, 0.0).verdict);
        assertEquals(Verdict.PASS, j.pinpointPush(15.0, 1.0).verdict);
        assertEquals(Verdict.FAIL, j.pinpointPush(8.9, 0.0).verdict);
        RobotCheckJudge.Judgement back = j.pinpointPush(-12.0, 0.5);
        assertEquals(Verdict.FAIL, back.verdict);
        assertContains("advice", back.advice, "c.xPodDirection");
        assertContains("advice", back.advice, "pedro/Constants.java");
        assertContains("advice", back.advice, "localizerConfig");
        RobotCheckJudge.Judgement side = j.pinpointPush(0.5, 12.0);
        assertEquals(Verdict.FAIL, side.verdict);
        assertContains("advice", side.advice, "X port");
        assertContains("advice", side.advice, "Y port");
        RobotCheckJudge.Judgement right = j.pinpointPush(0.5, -12.0);
        assertContains("advice", right.advice, "SIDEWAYS");
        RobotCheckJudge.Judgement far = j.pinpointPush(24.0, 0.0);
        assertEquals(Verdict.FAIL, far.verdict);
        assertContains("advice", far.advice, "podType");
        assertContains("advice", far.advice, "ruler");
        RobotCheckJudge.Judgement still = j.pinpointPush(0.2, 0.2);
        assertEquals(Verdict.FAIL, still.verdict);
        assertContains("advice", still.advice, "Nothing changed");
        assertContains("advice", still.advice, "OFF the blocks");
        RobotCheckJudge.Judgement crooked = j.pinpointPush(12.0, 5.0);
        assertEquals(Verdict.WARN, crooked.verdict);
        assertContains("advice", crooked.advice, "strafe (Y) pod");
        assertContains("detail", crooked.detail, "12.0 inches forward");
    }

    /**
     * Situation: quarter turns of different size and direction.
     * Expected: 90 degrees (and the 75 / 105 degree edges) PASS; -90, 2, 45 degrees FAIL with advice; 5 inches of drift WARNs.
     */
    @Test
    public void pinpointTurnOutcomesAndAdvice() {
        RobotCheckJudge j = new RobotCheckJudge(RobotCheckConfig.fromConstants());
        assertEquals(Verdict.PASS, j.pinpointTurn(90.0, 0.0).verdict);
        assertEquals(Verdict.PASS, j.pinpointTurn(75.0, 0.0).verdict);
        assertEquals(Verdict.PASS, j.pinpointTurn(105.0, 0.0).verdict);
        assertEquals(Verdict.FAIL, j.pinpointTurn(74.0, 0.0).verdict);
        RobotCheckJudge.Judgement wrong = j.pinpointTurn(-90.0, 0.0);
        assertEquals(Verdict.FAIL, wrong.verdict);
        assertContains("advice", wrong.advice, "wrong way");
        assertContains("advice", wrong.advice, "counter-clockwise");
        RobotCheckJudge.Judgement none = j.pinpointTurn(2.0, 0.0);
        assertEquals(Verdict.FAIL, none.verdict);
        assertContains("advice", none.advice, "did not change");
        RobotCheckJudge.Judgement amount = j.pinpointTurn(45.0, 0.0);
        assertEquals(Verdict.FAIL, amount.verdict);
        assertContains("advice", amount.advice, "quarter turn");
        RobotCheckJudge.Judgement drift = j.pinpointTurn(90.0, 5.0);
        assertEquals(Verdict.WARN, drift.verdict);
        assertContains("advice", drift.advice, "xPodOffset");
        assertContains("advice", drift.advice, "yPodOffset");
    }

    /**
     * Situation: the pods count backward on the push; the turn is fine.
     * Expected: FAIL with the push advice (the worst part wins).
     */
    @Test
    public void pinpointWorstPartWins() {
        Run r = pinpointRun();
        r.yes();
        r.in.poseXIn = -12.0;
        r.yes();
        r.in.poseHeadingRad = Math.toRadians(90.0);
        r.yes();
        assertEquals(Verdict.FAIL, r.verdict(StepId.PINPOINT));
        assertContains("advice", r.check.advice(StepId.PINPOINT), "c.xPodDirection");
        assertShows(r, "Turn: the heading changed by 90 degrees");
    }

    /**
     * Situation: the problem button in part 1, and in part 2 after a good push.
     * Expected: FAIL both times; part 2 keeps the push PASS line.
     */
    @Test
    public void reportingAProblemFailsThePinpointStep() {
        Run r = pinpointRun();
        r.yes();
        r.no();
        assertEquals(Verdict.FAIL, r.verdict(StepId.PINPOINT));
        assertShows(r, "You reported that the pose did not follow the push.");

        Run s = pinpointRun();
        s.yes();
        s.in.poseXIn = 12.0;
        s.yes();
        s.no();
        assertEquals(Verdict.FAIL, s.verdict(StepId.PINPOINT));
        assertShows(s, "Push: the Pinpoint says the robot moved 12.0 inches forward");
        assertShows(s, "You reported that the heading did not follow the turn.");
    }

    /**
     * Situation: each Pinpoint fault when the step starts.
     * Expected: FAIL at once with advice naming the pod or port; READY is not a fault.
     */
    @Test
    public void pinpointFaultsFailImmediatelyWithTheRightAdvice() {
        String[][] cases = {
                {"FAULT_X_POD_NOT_DETECTED", "X port"},
                {"FAULT_Y_POD_NOT_DETECTED", "Y port"},
                {"FAULT_NO_PODS_DETECTED", "both odometry pod cables"},
                {"FAULT_IMU_RUNAWAY", "keep it still"},
                {"FAULT_BAD_READ", "Pinpoint's cable"}};
        for (String[] c : cases) {
            Run r = pinpointRun();
            r.in.pinpointStatus = c[0];
            r.yes();
            assertEquals(c[0], Verdict.FAIL, r.verdict(StepId.PINPOINT));
            assertShows(r, "it says " + c[0]);
            assertContains(c[0], r.check.advice(StepId.PINPOINT), c[1]);
        }
        Run ok = pinpointRun();
        ok.in.pinpointStatus = "READY";
        ok.yes();
        assertNotShows(ok, "Result:");
        assertShows(ok, "Pinpoint status: READY.");
    }

    /**
     * Situation: Pedro cannot start the Pinpoint; the 'pinpoint' name is missing.
     * Expected: FAIL at once; the first shows the reason, the second the name.
     */
    @Test
    public void pinpointThatCannotStartOrIsMissingFails() {
        Run r = pinpointRun();
        r.in.poseAvailable = false;
        r.in.poseProblem = "no device";
        r.yes();
        assertEquals(Verdict.FAIL, r.verdict(StepId.PINPOINT));
        assertShows(r, "Pedro could not start the Pinpoint (no device)");
        assertContains("advice", r.check.advice(StepId.PINPOINT), "named 'pinpoint'");

        Run m = new Run();
        m.in.present.remove(RobotCheckDevice.PINPOINT);
        m.toStep(StepId.PINPOINT);
        m.yes();
        assertEquals(Verdict.FAIL, m.verdict(StepId.PINPOINT));
        assertShows(m, "'pinpoint'");
    }

    /**
     * Situation: the pose disappears while the robot is pushed.
     * Expected: yes FAILs the step ("could not start the Pinpoint"); no made-up numbers.
     */
    @Test
    public void aPoseThatDisappearsMidStepFails() {
        Run r = pinpointRun();
        r.yes();
        r.in.poseAvailable = false;
        r.in.poseProblem = "";
        r.tick();
        assertShows(r, "No pose: the Pinpoint did not start.");
        r.yes();
        assertEquals(Verdict.FAIL, r.verdict(StepId.PINPOINT));
        assertShows(r, "Pedro could not start the Pinpoint, so the robot does not know where it is.");
    }

    /** Situation: skip from the start and from the waiting screen. Expected: SKIPPED both times. */
    @Test
    public void pinpointCanBeSkipped() {
        Run r = pinpointRun();
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.PINPOINT));
        Run s = pinpointRun();
        s.yes();
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.PINPOINT));
    }

    // ========================================================================================== 5. intake

    /**
     * Situation: the intake roller is answered yes.
     * Expected: only the roller runs (no corner servos any more: passive wedges); PASS.
     */
    @Test
    public void theIntakeRollerRunsAlone() {
        Run r = new Run();
        r.toStep(StepId.INTAKE);
        assertEquals("Step 5 of 12: Intake", r.last.title);
        assertShows(r, "front roller motor");
        assertNotShows(r, "corner");
        r.wait(1.0);
        assertFalse(r.last.commands.anyOn());

        r.yes();
        assertEquals(r.cfg.intakeMotorPower, r.last.commands.intakeMotorPower, 1e-9);
        assertFalse("the gate arm stays closed", r.last.commands.gateOpen);
        assertFalse("the shovel stays stowed", r.last.commands.shovelExtended);
        r.wait(r.cfg.intakeSec + 0.1);
        assertFalse(r.last.commands.anyOn());
        assertShows(r, "Did the front roller motor");
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.INTAKE));
        assertShows(r, "The front roller pulled inward.");
    }

    /**
     * Situation: the roller is answered no.
     * Expected: FAIL; the advice names its cable, 'intakeMotor' and the direction line for Intake.java.
     */
    @Test
    public void theIntakeRollerAnsweredNoGivesItsAdvice() {
        Run r = new Run();
        r.toStep(StepId.INTAKE);
        trial(r, r.cfg.intakeSec, false);
        assertEquals(Verdict.FAIL, r.verdict(StepId.INTAKE));
        assertContains("advice", r.check.advice(StepId.INTAKE), "Intake.java");
        assertContains("advice", r.check.advice(StepId.INTAKE), "intakeMotor");
        assertContains("advice", r.check.advice(StepId.INTAKE), "did not pull inward");
        assertContains("advice", r.check.advice(StepId.INTAKE), "intakeMotor.setDirection(DcMotor.Direction.REVERSE)");
        // configure(): the method this check runs too, so the fix is what the check tests.
        assertContains("advice", r.check.advice(StepId.INTAKE), "at the end of configure()");
    }

    /**
     * Situation: the intake motor is missing.
     * Expected: the step fails at once (not tested), nothing runs.
     */
    @Test
    public void aMissingIntakeMotorIsReportedNotRun() {
        Run all = new Run();
        all.in.present.remove(RobotCheckDevice.INTAKE_MOTOR);
        all.toStep(StepId.INTAKE);
        assertEquals(Verdict.FAIL, all.verdict(StepId.INTAKE));
        assertShows(all, "not tested: 'intakeMotor' is missing");
        all.wait(1.0);
        assertFalse(all.last.commands.anyOn());
    }

    /** Situation: the intake step is skipped from the first screen. Expected: SKIPPED; nothing runs. */
    @Test
    public void intakeCanBeSkipped() {
        Run r = new Run();
        r.toStep(StepId.INTAKE);
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.INTAKE));
        assertFalse(r.last.commands.anyOn());
    }

    // ======================================================================================== 6. flywheel

    /**
     * Situation: the speed climbs to the target.
     * Expected: nothing runs before the press; at speed long enough = PASS, then the command is zero.
     */
    @Test
    public void flywheelPassesWhenItReachesTheWindowAndThenStops() {
        Run r = new Run();
        r.toStep(StepId.FLYWHEEL);
        assertEquals("Step 6 of 12: Flywheel", r.last.title);
        double target = r.cfg.flywheelTargetTps;   // the shoot speed (changes with the flywheel), ticks/s
        assertShows(r, String.format(java.util.Locale.ROOT, "spins up to %.0f ticks per second", target));
        java.util.regex.Matcher w = Pattern.compile("([0-9]+) to ([0-9]+) ticks per second").matcher(r.text());
        assertTrue("the pass window is shown: " + r.text(), w.find());
        assertTrue("the window is around the target", Double.parseDouble(w.group(1)) < target - 10.0 && Double.parseDouble(w.group(2)) > target);
        r.wait(1.0);
        assertEquals(0.0, r.last.commands.flywheelTps, 1e-9);
        r.yes();
        assertEquals(target, r.last.commands.flywheelTps, 1e-9);
        r.in.flywheelTps = 600.0;
        r.wait(0.3);
        assertShows(r, "Speed now: 600 ticks per second.");
        assertEquals(target, r.last.commands.flywheelTps, 1e-9);
        assertFalse("the gate arm stays closed", r.last.commands.gateOpen);
        r.in.flywheelTps = target - 10.0;
        r.wait(0.3);
        assertEquals(Verdict.PASS, r.verdict(StepId.FLYWHEEL));
        assertEquals(0.0, r.last.commands.flywheelTps, 1e-9);
        assertShows(r, String.format(java.util.Locale.ROOT, "The flywheel reached %.0f ticks per second", target - 10.0));
    }

    /**
     * Situation: the speed touches the at-speed window for one tick.
     * Expected: no PASS: it must stay in the window, as in the TeleOp.
     */
    @Test
    public void flywheelSpeedOnlyPassingThroughTheWindowDoesNotPass() {
        Run r = new Run();
        r.toStep(StepId.FLYWHEEL);
        r.yes();
        r.in.flywheelTps = 1150.0;
        r.tick();
        r.in.flywheelTps = 500.0;
        r.wait(0.5);
        assertEquals(Verdict.NOT_RUN, r.verdict(StepId.FLYWHEEL));
    }

    /**
     * Situation: at the timeout the flywheel is too slow, not turning, or turning backward.
     * Expected: FAIL with matching advice (PIDF and battery; cable and name; direction); command zero.
     */
    @Test
    public void flywheelFailuresGiveTheRightAdviceAndAlwaysStop() {
        Run slow = new Run();
        slow.toStep(StepId.FLYWHEEL);
        slow.yes();
        slow.in.flywheelTps = 800.0;
        slow.wait(slow.cfg.flywheelTimeoutSec + 0.2);
        assertEquals(Verdict.FAIL, slow.verdict(StepId.FLYWHEEL));
        assertShows(slow, "too slow");
        assertContains("advice", slow.check.advice(StepId.FLYWHEEL), "FLYWHEEL_PIDF_P");
        assertContains("advice", slow.check.advice(StepId.FLYWHEEL), "battery");
        assertEquals(0.0, slow.last.commands.flywheelTps, 1e-9);

        Run still = new Run();
        still.toStep(StepId.FLYWHEEL);
        still.yes();
        still.in.flywheelTps = 0.0;
        still.wait(still.cfg.flywheelTimeoutSec + 0.2);
        assertEquals(Verdict.FAIL, still.verdict(StepId.FLYWHEEL));
        assertShows(still, "did not turn");
        assertContains("advice", still.check.advice(StepId.FLYWHEEL), "motor's cable");
        assertContains("advice", still.check.advice(StepId.FLYWHEEL), "'flywheel'");
        // A loose encoder cable reads 0 while the wheel spins fast: the advice names that cable too.
        assertContains("advice", still.check.advice(StepId.FLYWHEEL), "4-pin encoder cable");
        assertEquals(0.0, still.last.commands.flywheelTps, 1e-9);

        Run back = new Run();
        back.toStep(StepId.FLYWHEEL);
        back.yes();
        back.in.flywheelTps = -900.0;
        back.wait(back.cfg.flywheelTimeoutSec + 0.2);
        assertEquals(Verdict.FAIL, back.verdict(StepId.FLYWHEEL));
        assertShows(back, "WRONG WAY");
        assertContains("advice", back.check.advice(StepId.FLYWHEEL), "Launcher.java");
        assertContains("advice", back.check.advice(StepId.FLYWHEEL), "setDirection");
        assertEquals(0.0, back.last.commands.flywheelTps, 1e-9);
    }

    /** Situation: no is pressed while the flywheel climbs. Expected: it stops at once and the step FAILs. */
    @Test
    public void flywheelCanBeStoppedEarly() {
        Run r = new Run();
        r.toStep(StepId.FLYWHEEL);
        r.yes();
        r.in.flywheelTps = 400.0;
        r.wait(0.5);
        r.press(r.cfg.no);
        assertEquals(0.0, r.last.commands.flywheelTps, 1e-9);
        assertEquals(Verdict.FAIL, r.verdict(StepId.FLYWHEEL));
        assertShows(r, "You stopped the flywheel before it reached speed");
    }

    /**
     * Situation: the flywheel or feeder is missing; separately, skip.
     * Expected: FAIL and nothing spins (the shooter needs both names); SKIPPED.
     */
    @Test
    public void flywheelStepNeedsBothShooterNamesAndCanBeSkipped() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.FEEDER);
        r.toStep(StepId.FLYWHEEL);
        r.yes();
        assertEquals(Verdict.FAIL, r.verdict(StepId.FLYWHEEL));
        assertShows(r, "'feeder'");
        assertEquals(0.0, r.last.commands.flywheelTps, 1e-9);

        Run s = new Run();
        s.toStep(StepId.FLYWHEEL);
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.FLYWHEEL));
    }

    // ========================================================================================= 7. feeder

    /**
     * Situation: the feeder step runs.
     * Expected: forward (positive power), then backward (negative power), then it stops and asks.
     */
    @Test
    public void feederRunsForwardThenBackwardThenStops() {
        Run r = new Run();
        r.toStep(StepId.FEEDER);
        assertEquals("Step 7 of 12: Feeder", r.last.title);
        r.wait(1.0);
        assertFalse(r.last.commands.anyOn());
        r.yes();
        r.wait(0.5);
        assertEquals(r.cfg.feederPower, r.last.commands.feederPower, 1e-9);
        assertFalse("the gate arm stays closed", r.last.commands.gateOpen);
        assertShows(r, "turning FORWARD");
        r.wait(r.cfg.feederForwardSec - 0.4);
        assertEquals(-r.cfg.feederPower, r.last.commands.feederPower, 1e-9);
        assertFalse("the gate arm stays closed", r.last.commands.gateOpen);
        assertShows(r, "turning BACKWARD");
        r.wait(r.cfg.feederReverseSec + 0.1);
        assertFalse(r.last.commands.anyOn());
        assertShows(r, "Did the feeder turn forward");
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.FEEDER));
    }

    /**
     * Situation: answer no, with FEEDER_INVERTED false, then true.
     * Expected: FAIL; the advice says to flip Shooter.FEEDER_INVERTED (and to check cable and servo type).
     */
    @Test
    public void feederNoSaysWhichConstantToFlip() {
        for (boolean inverted : new boolean[]{false, true}) {
            RobotCheckConfig c = RobotCheckConfig.fromConstants();
            c.feederInverted = inverted;
            Run r = new Run(c);
            r.toStep(StepId.FEEDER);
            trial(r, c.feederForwardSec + c.feederReverseSec, false);
            assertEquals(Verdict.FAIL, r.verdict(StepId.FEEDER));
            assertContains("advice", r.check.advice(StepId.FEEDER), "FEEDER_INVERTED from " + inverted + " to " + !inverted);
            assertContains("advice", r.check.advice(StepId.FEEDER), "continuous-rotation servo");
        }
    }

    /** Situation: the feeder is missing; in another run the step is skipped. Expected: FAIL without running; SKIPPED. */
    @Test
    public void feederMissingFailsAndFeederCanBeSkipped() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.FEEDER);
        r.toStep(StepId.FEEDER);
        assertEquals(Verdict.FAIL, r.verdict(StepId.FEEDER));
        r.wait(1.0);
        assertFalse(r.last.commands.anyOn());

        Run s = new Run();
        s.toStep(StepId.FEEDER);
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.FEEDER));
    }

    // ======================================================================================== 8. gate arm

    /**
     * Situation: the gate step runs.
     * Expected: nothing moves before A; then the arm opens (swinging, then fully open after Gate.OPEN_SEC), stays open, closes,
     * and the step asks. No motor or other servo runs.
     */
    @Test
    public void gateOpensThenClosesThenAsks() {
        Run r = new Run();
        r.toStep(StepId.GATE);
        assertEquals("Step 8 of 12: Gate arm", r.last.title);
        assertShows(r, "OPEN (60 degrees up from straight left)");
        assertShows(r, "CLOSED (20 degrees up from straight left)");
        assertShows(r, "Keep fingers away from the arm");
        r.wait(1.0);
        assertFalse(r.last.commands.anyOn());
        r.yes();
        assertTrue(r.last.commands.gateOpen);
        assertShows(r, "swinging OPEN");
        r.wait(r.cfg.gateOpenSec);
        assertTrue(r.last.commands.gateOpen);
        assertShows(r, "The gate arm is OPEN");
        r.wait(r.cfg.gateHoldSec);
        assertFalse(r.last.commands.gateOpen);
        assertShows(r, "CLOSED again");
        r.wait(r.cfg.gateClosedSec);
        assertFalse(r.last.commands.anyOn());
        assertShows(r, "Did the gate arm swing OPEN and then back CLOSED?");
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.GATE));
        assertEquals(0.0, r.maxPower, 1e-9);
    }

    /** Situation: the arm is open and NO is pressed. Expected: it closes at once and the step asks. */
    @Test
    public void noClosesTheGateAtOnce() {
        Run r = new Run();
        r.toStep(StepId.GATE);
        r.yes();
        r.wait(0.1);
        assertTrue(r.last.commands.gateOpen);
        r.press(r.cfg.no);
        assertFalse(r.last.commands.gateOpen);
        assertShows(r, "Did the gate arm swing OPEN");
    }

    /** Situation: answer no. Expected: FAIL; the advice names the cable, the 'gate' Servo, Gate Servo Setup and the Gate settings. */
    @Test
    public void gateNoGivesSetupAdvice() {
        Run r = new Run();
        r.toStep(StepId.GATE);
        trial(r, r.cfg.gateOpenSec + r.cfg.gateHoldSec + r.cfg.gateClosedSec, false);
        assertEquals(Verdict.FAIL, r.verdict(StepId.GATE));
        String advice = r.check.advice(StepId.GATE);
        assertContains("advice", advice, "servo port 4");
        assertContains("advice", advice, "'gate' is a Servo");
        assertContains("advice", advice, "Gate Servo Setup");
        assertContains("advice", advice, "LEFT_IS_LOWER_POSITION");
    }

    /**
     * Situation: the gate servo is missing; in another run the step is skipped.
     * Expected: names step WARN (optional, like INIT); gate step WARN without moving anything; SKIPPED.
     */
    @Test
    public void gateMissingWarnsAndGateCanBeSkipped() {
        Run n = new Run();
        n.in.present.remove(RobotCheckDevice.GATE);
        n.toStep(StepId.HARDWARE_NAMES);
        n.yes();
        assertEquals(Verdict.WARN, n.verdict(StepId.HARDWARE_NAMES));
        assertShows(n, "no device called 'gate'");
        assertShows(n, "servo (a normal Servo, not continuous rotation)");

        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.GATE);
        r.toStep(StepId.GATE);
        assertEquals(Verdict.WARN, r.verdict(StepId.GATE));
        assertContains("advice", r.check.advice(StepId.GATE), "servo port 4");
        r.wait(1.0);
        assertFalse(r.last.commands.anyOn());

        Run s = new Run();
        s.toStep(StepId.GATE);
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.GATE));
        assertEquals(StepId.SHOVEL, s.step());
    }

    // ========================================================================================== 9. shovel

    /**
     * Situation: the shovel step runs.
     * Expected: nothing moves before A; then the shovel swings out, holds out for the hold time (it must not flop), stows, and
     * the step asks "did it swing FORWARD and hold?". No motor runs.
     */
    @Test
    public void shovelSwingsOutHoldsThenStowsThenAsks() {
        Run r = new Run();
        r.toStep(StepId.SHOVEL);
        assertEquals("Step 9 of 12: Shovel", r.last.title);
        assertShows(r, "FORWARD and down over the front");
        assertShows(r, "Keep fingers away from it");
        r.wait(1.0);
        assertFalse(r.last.commands.anyOn());
        r.yes();
        assertTrue(r.last.commands.shovelExtended);
        assertShows(r, "swinging OUT");
        r.wait(r.cfg.shovelExtendSec);
        assertTrue(r.last.commands.shovelExtended);
        assertShows(r, "OUT and holding");
        r.wait(r.cfg.shovelHoldSec);
        assertFalse(r.last.commands.shovelExtended);
        assertShows(r, "STOWED again");
        r.wait(r.cfg.shovelStowedSec);
        assertFalse(r.last.commands.anyOn());
        assertShows(r, "Did the shovel swing FORWARD over the front, hold out firmly, then swing back STOWED?");
        r.yes();
        assertEquals(Verdict.PASS, r.verdict(StepId.SHOVEL));
        assertEquals(0.0, r.maxPower, 1e-9);
    }

    /** Situation: the shovel is out and NO is pressed. Expected: it stows at once and the step asks. */
    @Test
    public void noStowsTheShovelAtOnce() {
        Run r = new Run();
        r.toStep(StepId.SHOVEL);
        r.yes();
        r.wait(0.1);
        assertTrue(r.last.commands.shovelExtended);
        r.press(r.cfg.no);
        assertFalse(r.last.commands.shovelExtended);
        assertShows(r, "Did the shovel swing FORWARD");
    }

    /** Situation: answer no. Expected: FAIL; the advice names the port, the 'shovel' Servo, servo mode, Shovel Servo Setup and its settings. */
    @Test
    public void shovelNoGivesSetupAdvice() {
        Run r = new Run();
        r.toStep(StepId.SHOVEL);
        trial(r, r.cfg.shovelExtendSec + r.cfg.shovelHoldSec + r.cfg.shovelStowedSec, false);
        assertEquals(Verdict.FAIL, r.verdict(StepId.SHOVEL));
        String advice = r.check.advice(StepId.SHOVEL);
        assertContains("advice", advice, "servo port 3");
        assertContains("advice", advice, "'shovel' is a Servo");
        assertContains("advice", advice, "\"S\" (servo mode)");
        assertContains("advice", advice, "Shovel Servo Setup");
        assertContains("advice", advice, "FORWARD_IS_HIGHER_POSITION");
        assertContains("advice", advice, "EXTENDED_DEG");
    }

    /**
     * Situation: the shovel servo is missing; in another run the step is skipped.
     * Expected: names step WARN (optional, like INIT); shovel step WARN without moving anything; SKIPPED goes on to the Limelight.
     */
    @Test
    public void shovelMissingWarnsAndShovelCanBeSkipped() {
        Run n = new Run();
        n.in.present.remove(RobotCheckDevice.SHOVEL);
        n.toStep(StepId.HARDWARE_NAMES);
        n.yes();
        assertEquals(Verdict.WARN, n.verdict(StepId.HARDWARE_NAMES));
        assertShows(n, "no device called 'shovel'");

        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.SHOVEL);
        r.toStep(StepId.SHOVEL);
        assertEquals(Verdict.WARN, r.verdict(StepId.SHOVEL));
        assertContains("advice", r.check.advice(StepId.SHOVEL), "servo port 3");
        r.wait(1.0);
        assertFalse(r.last.commands.anyOn());

        Run s = new Run();
        s.toStep(StepId.SHOVEL);
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.SHOVEL));
        assertEquals(StepId.LIMELIGHT, s.step());
    }

    // ====================================================================================== 10. Limelight

    private static Run limelightRun() {
        Run r = new Run();
        r.toStep(StepId.LIMELIGHT);
        r.autoFrames = true;
        r.in.frame = frame(VisionFrame.Status.OK, r.t);
        return r;
    }

    /**
     * Situation: a HIVE tag (id 34) is held in front of the camera.
     * Expected: PASS showing id, tx and ty with units; no motor runs.
     */
    @Test
    public void limelightPassesWhenAHiveTagIsSeen() {
        Run r = limelightRun();
        assertEquals("Step 10 of 12: Limelight camera", r.last.title);
        r.yes();
        assertShows(r, "Checking the camera");
        r.wait(r.cfg.limelightCheckSec + 0.2);
        assertShows(r, "Now hold a HIVE tag (number 30 to 45)");
        assertShows(r, "The camera sees no tag yet.");
        r.in.frame = frame(VisionFrame.Status.OK, r.t, tag(34));
        r.tick();
        assertEquals(Verdict.PASS, r.verdict(StepId.LIMELIGHT));
        assertShows(r, "Saw HIVE tag number 34");
        assertShows(r, "tx = 5.0 degrees");
        assertShows(r, "ty = -2.0 degrees");
        assertFalse(r.last.commands.anyOn());
    }

    /**
     * Situation: ids 30 and 45 (edges), then 29 and 46 (just outside).
     * Expected: 30 and 45 PASS; 29 and 46 fail, naming the tag and the range.
     */
    @Test
    public void onlyHiveTagIdsCount() {
        for (int id : new int[]{30, 45}) {
            Run r = limelightRun();
            r.yes();
            r.wait(r.cfg.limelightCheckSec + 0.2);
            r.in.frame = frame(VisionFrame.Status.OK, r.t, tag(id));
            r.tick();
            assertEquals("id " + id, Verdict.PASS, r.verdict(StepId.LIMELIGHT));
        }
        for (int id : new int[]{29, 46}) {
            Run r = limelightRun();
            r.yes();
            r.wait(r.cfg.limelightCheckSec + 0.2);
            r.in.frame = frame(VisionFrame.Status.OK, r.t, tag(id));
            r.wait(r.cfg.limelightTagTimeoutSec + 0.5);
            assertEquals("id " + id, Verdict.FAIL, r.verdict(StepId.LIMELIGHT));
            assertShows(r, "tag number " + id + ", which is not a HIVE tag (HIVE tags are 30 to 45)");
            assertContains("advice", r.check.advice(StepId.LIMELIGHT), "ID filter");
        }
    }

    /** Situation: the tag has no 3D distance (Full 3D is off). Expected: WARN telling the student to turn on Full 3D. */
    @Test
    public void aTagWithoutDistanceIsAWarning() {
        Run r = limelightRun();
        r.yes();
        r.wait(r.cfg.limelightCheckSec + 0.2);
        r.in.frame = frame(VisionFrame.Status.OK, r.t, TagObservation.bearingOnly(34, 1.0, 2.0, 1.0, 0.0));
        r.tick();
        assertEquals(Verdict.WARN, r.verdict(StepId.LIMELIGHT));
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "Full 3D");
    }

    /**
     * Situation: no tag is shown; and the problem button is pressed.
     * Expected: FAIL both times; the advice lists marker size, ID filter and exposure.
     */
    @Test
    public void noTagFailsWithCameraAdvice() {
        Run r = limelightRun();
        r.yes();
        r.wait(r.cfg.limelightCheckSec + 0.2);
        r.wait(r.cfg.limelightTagTimeoutSec + 0.5);
        assertEquals(Verdict.FAIL, r.verdict(StepId.LIMELIGHT));
        assertShows(r, "did not see any tag in 20 seconds.");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "marker size 82.55 millimeters");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "exposure");

        Run g = limelightRun();
        g.yes();
        g.wait(g.cfg.limelightCheckSec + 0.2);
        g.no();
        assertEquals(Verdict.FAIL, g.verdict(StepId.LIMELIGHT));
        assertShows(g, "you pressed the problem button");
    }

    /**
     * Situation: the Limelight is missing from the configuration; or the hub cannot reach it.
     * Expected: WARN both times, no crash (the first: the robot still works; the second: check the USB cable).
     */
    @Test
    public void aMissingLimelightIsAWarningNotACrash() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.LIMELIGHT);
        r.in.visionConnected = false;
        r.toStep(StepId.LIMELIGHT);
        r.yes();
        assertEquals(Verdict.WARN, r.verdict(StepId.LIMELIGHT));
        assertShows(r, "The robot configuration has no Limelight called 'limelight'");
        assertShows(r, "still drives and shoots without it");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "Configure Robot");
        r.yes();
        assertEquals(StepId.GAMEPAD, r.step());

        Run c = new Run();
        c.in.visionConnected = false;
        c.toStep(StepId.LIMELIGHT);
        c.yes();
        c.wait(c.cfg.limelightCheckSec + 0.2);
        assertEquals(Verdict.WARN, c.verdict(StepId.LIMELIGHT));
        assertShows(c, "Control Hub cannot reach it");
        assertContains("advice", c.check.advice(StepId.LIMELIGHT), "USB-C cable");
    }

    /**
     * Situation: a connected camera sends no new pictures (status OK, then NO_RESULT).
     * Expected: FAIL with the picture count; NO_RESULT advice: wait 20 seconds after switching on.
     */
    @Test
    public void aCameraWithNoNewPicturesFails() {
        Run r = new Run();
        r.toStep(StepId.LIMELIGHT);
        r.in.frame = frame(VisionFrame.Status.OK, r.t);
        r.yes();
        r.wait(r.cfg.limelightCheckSec + 0.2);
        assertEquals(Verdict.FAIL, r.verdict(StepId.LIMELIGHT));
        assertShows(r, "only 0 new pictures arrived in 1.0 seconds (at least 3 are needed)");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "USB cable");

        Run n = new Run();
        n.toStep(StepId.LIMELIGHT);
        n.in.frame = frame(VisionFrame.Status.NO_RESULT, n.t);
        n.yes();
        n.wait(n.cfg.limelightCheckSec + 0.2);
        assertContains("advice", n.check.advice(StepId.LIMELIGHT), "20 seconds");
    }

    /**
     * Situation: the wrong pipeline; stale pictures.
     * Expected: FAIL; the first points at the Limelight web page, the second says the pictures are too old.
     */
    @Test
    public void aWrongPipelineOrStalePicturesFail() {
        Run r = limelightRun();
        r.in.frame = frame(VisionFrame.Status.WRONG_PIPELINE, r.t);
        r.yes();
        r.wait(r.cfg.limelightCheckSec + 0.2);
        assertEquals(Verdict.FAIL, r.verdict(StepId.LIMELIGHT));
        assertShows(r, "not running pipeline 0");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "http://limelight.local:5801");
        assertContains("advice", r.check.advice(StepId.LIMELIGHT), "still starting");

        Run s = limelightRun();
        s.in.frame = frame(VisionFrame.Status.STALE, s.t);
        s.yes();
        s.wait(s.cfg.limelightCheckSec + 0.2);
        assertEquals(Verdict.FAIL, s.verdict(StepId.LIMELIGHT));
        assertShows(s, "too old or frozen (status STALE)");

        Run f = limelightRun();
        f.in.frame = frame(VisionFrame.Status.STALLED, f.t);
        f.yes();
        f.wait(f.cfg.limelightCheckSec + 0.2);
        assertShows(f, "too old or frozen (status STALLED)");
    }

    /** Situation: skip from the start and from the waiting screen. Expected: SKIPPED both times. */
    @Test
    public void limelightCanBeSkipped() {
        Run r = limelightRun();
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.LIMELIGHT));
        Run s = limelightRun();
        s.yes();
        s.skip();
        assertEquals(Verdict.SKIPPED, s.verdict(StepId.LIMELIGHT));
    }

    // ======================================================================================= 11. gamepad

    /**
     * Situation: every button and both triggers are pressed once.
     * Expected: the screen shows what is pressed and the count; the last one gives PASS ("All 14 controls").
     */
    @Test
    public void gamepadPassesWhenEveryControlWasSeen() {
        Run r = new Run();
        r.toStep(StepId.GAMEPAD);
        assertEquals("Step 11 of 12: Gamepad", r.last.title);
        r.in.gamepadType = "SONY_PS4";
        r.yes();
        assertShows(r, "SEEN 0 of 14.");
        r.in.buttons.add(Button.X);
        r.in.leftTrigger = true;
        r.tick();
        assertShows(r, "Pressing now: X, left trigger (LT).");
        assertShows(r, "SEEN 2 of 14.");
        assertShows(r, "this controller is: SONY_PS4");
        r.in.buttons.clear();
        r.in.leftTrigger = false;
        r.tick();
        passGamepadRest(r);
        assertEquals(Verdict.PASS, r.verdict(StepId.GAMEPAD));
        assertShows(r, "All 14 controls");
    }

    /** Presses everything except X and the left trigger (already seen). */
    private static void passGamepadRest(Run r) {
        for (Button b : r.cfg.gamepadButtons) {
            if (b != Button.X) {
                r.wait(0.1);
                r.press(b);
            }
        }
        r.wait(0.1);
        r.in.rightTrigger = true;
        r.tick();
        r.in.rightTrigger = false;
        r.tick();
    }

    /**
     * Situation: skip, no, yes and repeat are pressed in the gamepad step.
     * Expected: they are only marked as seen; the step stays.
     */
    @Test
    public void inTheGamepadStepTheAnswerButtonsOnlyGetTested() {
        Run r = new Run();
        r.toStep(StepId.GAMEPAD);
        r.yes();
        r.go(r.cfg.skip);
        r.go(r.cfg.no);
        r.go(r.cfg.repeat);
        assertEquals(StepId.GAMEPAD, r.step());
        assertEquals(Verdict.NOT_RUN, r.verdict(StepId.GAMEPAD));
        assertShows(r, "SEEN 3 of 14.");
    }

    /**
     * Situation: the start button is still held; the student finishes early.
     * Expected: the starting press is not counted; FAIL lists the missing controls in words, with advice.
     */
    @Test
    public void finishingEarlyListsTheControlsThatWereNotSeen() {
        Run r = new Run();
        r.toStep(StepId.GAMEPAD);
        r.wait(r.cfg.lockoutSec + 0.05);
        r.in.buttons.add(r.cfg.yes);
        r.wait(0.5);
        r.in.buttons.remove(r.cfg.yes);
        r.tick();
        r.press(Button.DPAD_UP);
        r.go(r.cfg.gamepadFinish);
        assertEquals(Verdict.FAIL, r.verdict(StepId.GAMEPAD));
        String detail = r.check.detail(StepId.GAMEPAD);
        assertContains("detail", detail, "These controls were not seen:");
        assertContains("detail", detail, "B");
        assertContains("detail", detail, "left bumper (LB)");
        assertContains("detail", detail, "right trigger (RT)");
        assertContains("detail", detail, "A");
        assertFalse(detail.contains("D-pad up"));
        assertContains("advice", r.check.advice(StepId.GAMEPAD), "Menu (Start) and A");
    }

    /** Situation: nothing is pressed for the whole gamepad time. Expected: the step ends by itself with FAIL. */
    @Test
    public void theGamepadStepEndsByItselfAfterItsTime() {
        Run r = new Run();
        r.toStep(StepId.GAMEPAD);
        r.yes();
        r.wait(r.cfg.gamepadTimeoutSec + 0.5);
        assertEquals(Verdict.FAIL, r.verdict(StepId.GAMEPAD));
    }

    /** Situation: the gamepad step is skipped from its start screen. Expected: SKIPPED. */
    @Test
    public void gamepadCanBeSkipped() {
        Run r = new Run();
        r.toStep(StepId.GAMEPAD);
        r.skip();
        assertEquals(Verdict.SKIPPED, r.verdict(StepId.GAMEPAD));
        assertEquals(StepId.SUMMARY, r.step());
    }

    // ======================================================================================= 12. summary

    /**
     * Situation: every step passes.
     * Expected: twelve PASS and "All clear: you can run the TeleOp" until STOP; allClear() and finished() are true.
     */
    @Test
    public void aCleanRunEndsWithAllClear() {
        Run r = passingRun();
        assertEquals(StepId.SUMMARY, r.step());
        assertEquals("Step 12 of 12: Summary", r.last.title);
        assertTrue(r.last.finished);
        assertShows(r, "RESULT: 12 PASS, 0 WARN, 0 FAIL, 0 SKIPPED.");
        assertShows(r, "PASS  Safety first");
        assertShows(r, "PASS  Gamepad");
        assertShows(r, "All clear: you can run the TeleOp");
        assertShows(r, "stays until you press STOP");
        assertNotShows(r, "To do:");
        assertTrue(r.check.allClear());
        assertEquals(Verdict.PASS, r.verdict(StepId.GAMEPAD));
        assertFalse(r.last.commands.anyOn());
    }

    /**
     * Situation: the front-left wheel fails.
     * Expected: 1 FAIL, NOT READY, the failing step first with a "To do:" line; no all-clear.
     */
    @Test
    public void aFailureMeansNoAllClearAndShowsWhatToFix() {
        Run r = new Run();
        r.yes();
        r.yes();
        r.yes();
        r.yes();
        r.yes();
        trial(r, r.cfg.driveSec, false);
        for (int i = 0; i < 3; i++) {
            trial(r, r.cfg.driveSec, true);
        }
        r.yes();
        while (r.step() != StepId.SUMMARY) {
            r.skip();
        }
        assertShows(r, "1 FAIL");
        assertShows(r, "FAIL  Drive wheels");
        assertShows(r, "To do: The front-left wheel did not turn forward");
        assertShows(r, "NOT READY: fix every FAIL below");
        assertNotShows(r, "All clear");
        assertFalse(r.check.allClear());
    }

    /**
     * Situation: everything passes except a missing Limelight.
     * Expected: all-clear still shows (a warning is not a failure); each warning has a "To do:" line.
     */
    @Test
    public void aWarningDoesNotStopAllClearButIsShown() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.LIMELIGHT);
        r.in.visionConnected = false;
        r.yes();
        r.yes();
        r.yes();
        r.yes();
        r.yes();
        passWheels(r);
        r.yes();
        passPinpoint(r);
        r.yes();
        passIntake(r);
        r.yes();
        passFlywheel(r);
        r.yes();
        trial(r, r.cfg.feederForwardSec + r.cfg.feederReverseSec, true);
        r.yes();
        passGate(r);
        r.yes();
        passShovel(r);
        r.yes();
        r.yes();
        r.yes();
        passGamepad(r);
        r.yes();
        assertEquals(StepId.SUMMARY, r.step());
        assertShows(r, "10 PASS, 2 WARN, 0 FAIL, 0 SKIPPED");
        assertShows(r, "WARN  Hardware names");
        assertShows(r, "WARN  Limelight camera");
        assertShows(r, "To do: To use the camera");
        assertShows(r, "All clear: you can run the TeleOp");
        assertShows(r, "Warnings are not failures");
        assertTrue(r.check.allClear());
    }

    /**
     * Situation: every step after safety is skipped.
     * Expected: eleven SKIPPED, no all-clear, "NOT FULLY CHECKED".
     */
    @Test
    public void skippedStepsAreNotAllClear() {
        Run r = new Run();
        r.toStep(StepId.SUMMARY);
        assertShows(r, "11 SKIPPED");
        assertShows(r, "NOT FULLY CHECKED: you skipped 11 step(s)");
        assertNotShows(r, "All clear");
        assertFalse(r.check.allClear());
    }

    /** Situation: all buttons are pressed and a long time passes. Expected: the summary does not change; no motor runs. */
    @Test
    public void theSummaryStaysUntilStop() {
        Run r = passingRun();
        List<String> before = new ArrayList<String>(r.last.lines);
        for (Button b : Button.values()) {
            if (b != r.cfg.scrollUp && b != r.cfg.scrollDown) {
                r.go(b);
            }
        }
        r.wait(30.0);
        assertEquals(StepId.SUMMARY, r.step());
        assertEquals(before, r.last.lines);
        assertFalse(r.last.commands.anyOn());
    }

    /**
     * Situation: a summary longer than one page.
     * Expected: one page with "Lines a to b of n"; scroll-down and scroll-up move the list and stop at the ends.
     */
    @Test
    public void aLongSummaryCanBeScrolled() {
        Run r = new Run();
        r.in.present.remove(RobotCheckDevice.FEEDER);
        r.in.present.remove(RobotCheckDevice.FLYWHEEL);
        r.in.present.remove(RobotCheckDevice.INTAKE_MOTOR);
        r.in.present.remove(RobotCheckDevice.PINPOINT);
        r.in.present.remove(RobotCheckDevice.FRONT_LEFT_MOTOR);
        r.toStep(StepId.SUMMARY);
        int perPage = r.cfg.summaryLinesPerPage;
        assertEquals(perPage, r.last.lines.size());
        assertTrue(r.last.lines.get(perPage - 1).startsWith("Lines 1 to " + (perPage - 1) + " of "));
        String firstBefore = r.last.lines.get(0);
        r.go(r.cfg.scrollDown);
        assertNotEquals(firstBefore, r.last.lines.get(0));
        for (int i = 0; i < 40; i++) {
            r.go(r.cfg.scrollDown);
        }
        assertShows(r, "Run this check again and do this step before a match.");
        assertNotShows(r, "RESULT:");
        for (int i = 0; i < 60; i++) {
            r.go(r.cfg.scrollUp);
        }
        assertEquals(firstBefore, r.last.lines.get(0));
    }

    // ====================================================================================== text and safety

    /** Situation: all lines of a clean run and a failing run. Expected: no bare "tps" or "rpm"; no blank or untrimmed line. */
    @Test
    public void screensNeverUseTheBareAbbreviationTps() {
        Pattern jargon = Pattern.compile("\\b(tps|rpm)\\b", Pattern.CASE_INSENSITIVE);
        List<Run> runs = new ArrayList<Run>();
        runs.add(passingRun());
        Run bad = new Run();
        bad.in.present.remove(RobotCheckDevice.LIMELIGHT);
        bad.in.visionConnected = false;
        bad.toStep(StepId.FLYWHEEL);
        bad.yes();
        bad.in.flywheelTps = 300.0;
        bad.wait(bad.cfg.flywheelTimeoutSec + 0.5);
        bad.yes();
        trial(bad, bad.cfg.feederForwardSec + bad.cfg.feederReverseSec, false);
        runs.add(bad);
        for (Run r : runs) {
            assertTrue(r.everyLine.size() > 100);
            for (String line : r.everyLine) {
                assertFalse("jargon in: " + line, jargon.matcher(line).find());
                assertEquals("untrimmed line: '" + line + "'", line.trim(), line);
                assertFalse(line.isEmpty());
            }
        }
    }

    /**
     * Situation: a whole clean run, watched every tick.
     * Expected: no motor without a press or above the power limit; top power = highest test power.
     */
    @Test
    public void aWholeRunNeverMovesAMotorWithoutAPressOrAboveTheLimit() {
        Run r = passingRun();
        double top = Math.max(Math.max(r.cfg.drivePower, r.cfg.intakeMotorPower), r.cfg.feederPower);
        assertEquals(top, r.maxPower, 1e-9);
        assertTrue(r.maxPower <= r.cfg.powerLimit);
    }

    /**
     * Situation: the ready, question and result screens of a motor step.
     * Expected: no motor is commanded; only a run started by a press may turn one.
     */
    @Test
    public void motorsAreOnlyCommandedWhileARunIsInProgress() {
        Run r = new Run();
        r.toStep(StepId.DRIVE_WHEELS);
        r.wait(1.0);
        assertFalse(r.last.commands.anyOn());
        r.yes();
        assertTrue(r.last.commands.anyOn());
        r.wait(r.cfg.driveSec + 0.1);
        assertFalse(r.last.commands.anyOn());
        r.wait(5.0);
        assertFalse(r.last.commands.anyOn());
    }

    // =========================================================================== wheel and roller encoders

    /**
     * Situation: encoder peaks around ENCODER_SILENT_TPS (ticks/s), and NaN (not read).
     * Expected: silent only below the limit; NaN is never silent (nothing to judge).
     */
    @Test
    public void anEncoderIsSilentOnlyBelowTheLimit() {
        RobotCheckConfig c = RobotCheckConfig.fromConstants();
        RobotCheckJudge j = new RobotCheckJudge(c);
        assertTrue(j.encoderSilent(0.0));
        assertTrue(j.encoderSilent(c.encoderSilentTps - 0.1));
        assertFalse(j.encoderSilent(c.encoderSilentTps));
        assertFalse(j.encoderSilent(500.0));
        assertFalse(j.encoderSilent(Double.NaN));
    }

    /**
     * Situation: a PASS and a FAIL, each with one silent encoder; then a PASS with none.
     * Expected: FAIL naming the motor, "will run away in Manual TeleOp", other advice kept; no silent encoder = unchanged.
     */
    @Test
    public void aSilentEncoderTurnsTheStepIntoAFail() {
        RobotCheckJudge j = new RobotCheckJudge(RobotCheckConfig.fromConstants());
        String name = RobotCheckDevice.FRONT_RIGHT_MOTOR.configName;
        RobotCheckJudge.Judgement pass = j.wheels(new boolean[]{true, true, true, true}, DriveKind.PEDRO);
        RobotCheckJudge.Judgement out = j.withSilentEncoders(pass, Arrays.asList(RobotCheckDevice.FRONT_RIGHT_MOTOR));
        assertEquals(Verdict.FAIL, out.verdict);
        assertContains("advice", out.advice, "Encoder cable of '" + name + "' not reporting; it will run away in Manual TeleOp");
        assertContains("detail", out.detail, "'" + name + "'");
        assertNotEquals(pass.detail, out.detail);

        RobotCheckJudge.Judgement bad = j.wheels(new boolean[]{false, true, true, true}, DriveKind.PEDRO);
        RobotCheckJudge.Judgement both = j.withSilentEncoders(bad, Arrays.asList(RobotCheckDevice.FRONT_RIGHT_MOTOR));
        assertEquals(Verdict.FAIL, both.verdict);
        assertContains("advice", both.advice, "not reporting");
        assertContains("advice", both.advice, "c.frontLeftDirection");
        assertContains("detail", both.detail, "front-left");

        assertTrue(pass == j.withSilentEncoders(pass, new ArrayList<RobotCheckDevice>()));
    }

    /**
     * Situation: the wheel test with each encoder reading 500 ticks/s, except the front-right one at 0 (a loose cable).
     * Expected: FAIL naming the front-right motor's encoder; with all four reading, PASS.
     */
    @Test
    public void theWheelTestFailsAWheelWhoseEncoderStaysAtZero() {
        Run r = new Run();
        Arrays.fill(r.in.wheelTps, 500.0);
        r.in.wheelTps[2] = 0.0;
        r.toStep(StepId.DRIVE_WHEELS);
        passWheels(r);
        assertEquals(Verdict.FAIL, r.verdict(StepId.DRIVE_WHEELS));
        assertContains("advice", r.check.advice(StepId.DRIVE_WHEELS),
                "Encoder cable of '" + RobotCheckDevice.FRONT_RIGHT_MOTOR.configName + "' not reporting");
        assertFalse(r.check.advice(StepId.DRIVE_WHEELS).contains(RobotCheckDevice.FRONT_LEFT_MOTOR.configName + "'"));

        Run good = new Run();
        Arrays.fill(good.in.wheelTps, -500.0);
        good.toStep(StepId.DRIVE_WHEELS);
        passWheels(good);
        assertEquals(Verdict.PASS, good.verdict(StepId.DRIVE_WHEELS));
    }

    /**
     * Situation: a wheel with a silent encoder answered no (it did not turn forward), or stopped before ENCODER_CHECK_AFTER_SEC.
     * Expected: no encoder advice for it (a motor that did not run gives no encoder speed anyway).
     */
    @Test
    public void aWheelThatDidNotRunIsNotJudgedOnItsEncoder() {
        Run r = new Run();
        Arrays.fill(r.in.wheelTps, 0.0);
        r.toStep(StepId.DRIVE_WHEELS);
        trial(r, r.cfg.driveSec, false);
        for (int i = 0; i < 3; i++) {
            // Stopped at once with the no button: the encoder was never read.
            r.yes();
            r.press(r.cfg.no);
            r.yes();
        }
        assertEquals(Verdict.FAIL, r.verdict(StepId.DRIVE_WHEELS));
        assertFalse(r.check.advice(StepId.DRIVE_WHEELS), r.check.advice(StepId.DRIVE_WHEELS).contains("not reporting"));
    }

    /** Situation: the intake roller turns but its encoder reads 0; the servos have no encoder. Expected: FAIL naming the roller. */
    @Test
    public void theIntakeTestFailsARollerWhoseEncoderStaysAtZero() {
        Run r = new Run();
        r.in.intakeMotorTps = 0.0;
        r.toStep(StepId.INTAKE);
        passIntake(r);
        assertEquals(Verdict.FAIL, r.verdict(StepId.INTAKE));
        String advice = r.check.advice(StepId.INTAKE);
        assertContains("advice", advice, "Encoder cable of '" + RobotCheckDevice.INTAKE_MOTOR.configName + "' not reporting");
        assertContains("advice", advice, "run away in Manual TeleOp");

        Run good = new Run();
        good.in.intakeMotorTps = 300.0;
        good.toStep(StepId.INTAKE);
        passIntake(good);
        assertEquals(Verdict.PASS, good.verdict(StepId.INTAKE));
    }

    // ================================================================================ the constants

    /** Situation: the real RobotCheck constants are checked. Expected: no problems (the OpMode refuses to start on one). */
    @Test
    public void theShippedConstantsAreValid() {
        assertEquals(new ArrayList<String>(), RobotCheckConfig.fromConstants().problems());
    }

    /**
     * Situation: the settings are made worse one way at a time.
     * Expected: each fault is reported (clashing buttons, power over the limit, wrong voltage order, ...).
     */
    @Test
    public void badConstantsAreReported() {
        RobotCheckConfig c = RobotCheckConfig.fromConstants();
        c.no = c.yes;
        assertContains("problems", c.problems().toString(), "four different buttons");

        c = RobotCheckConfig.fromConstants();
        c.gamepadFinish = Button.A;
        assertContains("problems", c.problems().toString(), "GAMEPAD_FINISH_BUTTON");

        c = RobotCheckConfig.fromConstants();
        c.gamepadButtons = new Button[]{Button.A, Button.RIGHT_STICK_BUTTON};
        assertContains("problems", c.problems().toString(), "also in GAMEPAD_BUTTONS_TO_CHECK");

        c = RobotCheckConfig.fromConstants();
        c.drivePower = c.powerLimit + 0.1;
        assertContains("problems", c.problems().toString(), "POWER_LIMIT");

        c = RobotCheckConfig.fromConstants();
        c.batteryFailVolts = c.batteryPassVolts + 1.0;
        assertContains("problems", c.problems().toString(), "BATTERY_FAIL_VOLTS");

        c = RobotCheckConfig.fromConstants();
        c.pushToleranceIn = c.pushDistanceIn + 1.0;
        assertContains("problems", c.problems().toString(), "PINPOINT_PUSH_");

        c = RobotCheckConfig.fromConstants();
        c.turnToleranceDeg = c.turnDeg;
        assertContains("problems", c.problems().toString(), "PINPOINT_TURN_");

        c = RobotCheckConfig.fromConstants();
        c.shovelHoldSec = 0.0;
        assertContains("problems", c.problems().toString(), "every time (seconds)");

        c = RobotCheckConfig.fromConstants();
        c.tagIdMin = 50;
        assertContains("problems", c.problems().toString(), "HIVE_TAG_ID_MIN");

        c = RobotCheckConfig.fromConstants();
        c.summaryLinesPerPage = 1;
        assertContains("problems", c.problems().toString(), "SUMMARY_LINES_PER_PAGE");

        c = RobotCheckConfig.fromConstants();
        c.scrollUp = null;
        assertContains("problems", c.problems().toString(), "a button is missing");

        c = RobotCheckConfig.fromConstants();
        c.scrollDown = c.scrollUp;
        assertContains("problems", c.problems().toString(), "SCROLL_UP_BUTTON and SCROLL_DOWN_BUTTON");

        c = RobotCheckConfig.fromConstants();
        c.gamepadButtons = new Button[0];
        assertContains("problems", c.problems().toString(), "GAMEPAD_BUTTONS_TO_CHECK is empty");

        c = RobotCheckConfig.fromConstants();
        c.lockoutSec = -1.0;
        assertContains("problems", c.problems().toString(), "BUTTON_LOCKOUT_SEC");

        c = RobotCheckConfig.fromConstants();
        c.powerLimit = 0.0;
        assertContains("problems", c.problems().toString(), "POWER_LIMIT must be above 0");

        c = RobotCheckConfig.fromConstants();
        c.driveSec = 0.0;
        assertContains("problems", c.problems().toString(), "every time (seconds)");

        c = RobotCheckConfig.fromConstants();
        c.flywheelTargetTps = c.flywheelNotTurningTps;
        assertContains("problems", c.problems().toString(), "flywheel target");

        c = RobotCheckConfig.fromConstants();
        c.limelightMinNewFrames = 0;
        assertContains("problems", c.problems().toString(), "LIMELIGHT_MIN_NEW_FRAMES");

        c = RobotCheckConfig.fromConstants();
        c.encoderSilentTps = 0.0;
        assertContains("problems", c.problems().toString(), "ENCODER_SILENT_TPS");

        c = RobotCheckConfig.fromConstants();
        c.encoderCheckAfterSec = c.driveSec;
        assertContains("problems", c.problems().toString(), "ENCODER_CHECK_AFTER_SEC");
    }

    /** Situation: the real constants are read. Expected: A = yes, B = no, Y = skip; HIVE tags are 30 to 45. */
    @Test
    public void theButtonAndTagConventionsAreTheDocumentedOnes() {
        RobotCheckConfig c = RobotCheckConfig.fromConstants();
        assertEquals(Button.A, c.yes);
        assertEquals(Button.B, c.no);
        assertEquals(Button.Y, c.skip);
        assertEquals(30, c.tagIdMin);
        assertEquals(45, c.tagIdMax);
        Set<Button> checked = EnumSet.noneOf(Button.class);
        checked.addAll(Arrays.asList(c.gamepadButtons));
        assertTrue(checked.containsAll(EnumSet.of(Button.A, Button.B, Button.X, Button.Y, Button.DPAD_UP,
                Button.DPAD_DOWN, Button.DPAD_LEFT, Button.DPAD_RIGHT, Button.BACK, Button.START, Button.LEFT_BUMPER,
                Button.RIGHT_BUMPER)));
    }
}
