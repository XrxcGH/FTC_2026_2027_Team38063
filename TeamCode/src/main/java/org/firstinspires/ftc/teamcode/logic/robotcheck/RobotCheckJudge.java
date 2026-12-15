package org.firstinspires.ftc.teamcode.logic.robotcheck;

import static org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckText.f0;
import static org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckText.f1;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.DriveKind;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck.Verdict;
import org.firstinspires.ftc.teamcode.logic.shooting.FlywheelReady;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Every PASS / WARN / FAIL decision of the Robot Check, with plain advice. {@link RobotCheck} decides WHEN; this class decides WHAT
 * a reading or answer means, and returns a {@link Judgement}. Thresholds: {@link RobotCheckConfig}. Numbers shown to students carry a unit.
 */
public final class RobotCheckJudge {

    /** The outcome of one step: verdict, what was seen, and the one thing to do (empty advice = PASS). */
    public static final class Judgement {
        public final Verdict verdict;
        /** What was seen, in plain words (may be several lines). */
        public final String detail;
        /** The one thing to do. Empty for a PASS. */
        public final String advice;

        public Judgement(Verdict verdict, String detail, String advice) {
            this.verdict = verdict;
            this.detail = detail;
            this.advice = advice;
        }

        @Override
        public String toString() {
            return verdict + ": " + detail + (advice.isEmpty() ? "" : "  -> " + advice);
        }
    }

    // Advice used in more than one place.
    private static final String PINPOINT_NO_POSE_ADVICE = "Check that the Pinpoint has power (its light is on) and its cable is plugged in,"
            + " that both pods touch the floor (the robot must be OFF the blocks), and the name '" + RobotCheckDevice.PINPOINT.configName
            + "' in Configure Robot.";
    private static final String PINPOINT_NO_TURN_ADVICE = "Check the Pinpoint's cable and keep the robot still for a second after INIT"
            + " so its gyro can start, then repeat";
    private static final String LIMELIGHT_RESTART_ADVICE = "Check the USB cable, switch the Limelight off and on again, and open its web"
            + " page to see if it is running.";

    private final RobotCheckConfig cfg;
    // Gives the lowest and highest speeds that count as at speed (same window as the TeleOp).
    private final FlywheelReady window;

    public RobotCheckJudge(RobotCheckConfig cfg) {
        this.cfg = cfg;
        this.window = new FlywheelReady(cfg.atSpeedBelowFrac, cfg.atSpeedAboveFrac, cfg.atSpeedFloorTps,
                cfg.atSpeedRiseSec, cfg.atSpeedFallSec);
    }

    private static Judgement pass(String detail) {
        return new Judgement(Verdict.PASS, detail, "");
    }

    private static Judgement warn(String detail, String advice) {
        return new Judgement(Verdict.WARN, detail, advice);
    }

    private static Judgement fail(String detail, String advice) {
        return new Judgement(Verdict.FAIL, detail, advice);
    }

    public Judgement skipped() {
        return new Judgement(Verdict.SKIPPED, "You skipped this step.",
                "Run this check again and do this step before a match.");
    }

    /** The safety step has no measurement: pressing the yes button is the confirmation. */
    public Judgement safetyConfirmed() {
        return pass("You confirmed the robot was on blocks and everyone was clear.");
    }

    /** Step 1: PASS at or above the pass voltage, FAIL below the fail voltage, WARN in between (or if no voltage was read). */
    public Judgement battery(double volts) {
        if (Double.isNaN(volts) || volts <= 0) {
            return warn("The Control Hub did not report a battery voltage.",
                    "Check that the battery is plugged in and charged, then press " + cfg.repeat.label()
                            + " to read it again.");
        }
        String reading = "Battery: " + f1(volts) + " volts";
        if (volts >= cfg.batteryPassVolts) {
            return pass(reading + " (good: at least " + f1(cfg.batteryPassVolts) + " volts).");
        }
        if (volts >= cfg.batteryFailVolts) {
            return warn(reading + " (a little low: good is at least " + f1(cfg.batteryPassVolts) + " volts).",
                    "Swap in a fully charged battery before you test the shooter: a weak battery makes the flywheel slow.");
        }
        return fail(reading + " (too low: it must be at least " + f1(cfg.batteryFailVolts) + " volts).",
                "Put in a fully charged battery now, then run this check again. A very low battery makes the motors weak"
                        + " and the robot may restart.");
    }

    /** Step 2: FAIL if a needed device is missing, WARN if only optional ones (IMU, gate, shovel, Limelight), PASS if none. */
    public Judgement names(int total, List<RobotCheckDevice> missing) {
        if (missing.isEmpty()) {
            return pass("All " + total + " names from HardwareNames are in the robot configuration.");
        }
        List<String> lines = new ArrayList<String>();
        List<String> names = new ArrayList<String>();
        boolean anyRequired = false;
        for (RobotCheckDevice d : missing) {
            lines.add("The robot configuration has no device called '" + d.configName + "': " + d.description
                    + ". Device type needed: " + d.kind.words + ".");
            names.add("'" + d.configName + "'");
            anyRequired |= d.required;
        }
        String advice = "Open the Driver Station > Configure Robot and add or rename: " + RobotCheckText.join(names, ", ")
                + ". The name must have exactly the same spelling and capital letters. Then Save and Activate."
                + " (Or change the name in HardwareNames.)";
        if (missing.contains(RobotCheckDevice.IMU)) {
            advice += " Without '" + RobotCheckDevice.IMU.configName + "', Manual TeleOp drives robot-centric only: add it now"
                    + " (README, \"Robot configuration\").";
        }
        String detail = RobotCheckText.join(lines, "\n");
        return anyRequired ? fail(detail, advice) : warn(detail, advice);
    }

    /** A step that cannot run because a device it needs is missing from the robot configuration. */
    public Judgement deviceMissing(List<RobotCheckDevice> missing) {
        List<String> names = new ArrayList<String>();
        for (RobotCheckDevice d : missing) {
            names.add("'" + d.configName + "' (" + d.description + ")");
        }
        return fail("This step cannot run: the robot configuration has no device called " + RobotCheckText.join(names, " and ") + ".",
                "Fix the missing name first (step 2: Driver Station > Configure Robot), then run this step again.");
    }

    /**
     * Step 3: the student's four answers. {@code turnedForward} is per wheel (front-left, back-left, front-right, back-right);
     * {@code kind} is the drive the TeleOp really uses (Pedro or the backup MecanumDrive).
     */
    public Judgement wheels(boolean[] turnedForward, DriveKind kind) {
        List<String> bad = new ArrayList<String>();
        List<String> advice = new ArrayList<String>();
        for (int i = 0; i < turnedForward.length; i++) {
            if (!turnedForward[i]) {
                bad.add(RobotCheckText.wheel(i));
                advice.add(wheelAdvice(i, kind));
            }
        }
        if (bad.isEmpty()) {
            return pass("All " + turnedForward.length + " wheels turned forward.");
        }
        return fail("These wheels did not turn forward: " + RobotCheckText.join(bad, ", ") + ".",
                RobotCheckText.join(advice, " "));
    }

    private String wheelAdvice(int wheel, DriveKind kind) {
        String name = RobotCheckText.wheel(wheel);
        String other = " If a DIFFERENT wheel moved, two motor names or two cables are swapped: check the " + name
                + " motor's name (HardwareNames) and its port.";
        if (kind == DriveKind.PEDRO) {
            return "The " + name + " wheel did not turn forward. Open pedro/Constants.java, find drivetrainConfig and change "
                    + RobotCheckText.wheelPedroSetting(wheel) + " to the other value (FORWARD becomes REVERSE, or REVERSE becomes FORWARD)."
                    + " Manual TeleOp has its own copy: in subsystems/MecanumDrive.java, configureMotors(), flip "
                    + RobotCheckText.wheelLegacySetting(wheel) + ".setDirection(...) too (it is the opposite value)."
                    + other;
        }
        return "The " + name + " wheel did not turn forward. Open subsystems/MecanumDrive.java, find configureMotors() and change "
                + RobotCheckText.wheelLegacySetting(wheel) + ".setDirection(...) to the other value (FORWARD becomes REVERSE, or REVERSE"
                + " becomes FORWARD). BioBuzzRobot and the autos have their own copy: in pedro/Constants.java, drivetrainConfig, flip "
                + RobotCheckText.wheelPedroSetting(wheel) + " too (it is the opposite value)."
                + other;
    }

    /** The Pinpoint (or Pedro) could not be started at all: FAIL. */
    public Judgement pinpointUnavailable(String reason) {
        String why = reason == null || reason.isEmpty() ? "" : " (" + reason + ")";
        return fail("Pedro could not start the Pinpoint" + why + ", so the robot does not know where it is.",
                "Check the Pinpoint's cable (and that the Control Hub I2C port matches the robot configuration) and that the"
                        + " Pinpoint is named '" + RobotCheckDevice.PINPOINT.configName + "' there, then run the check again.");
    }

    /** FAIL that explains a Pinpoint fault; null if the status is not a fault. */
    public Judgement pinpointFault(String status) {
        if (status == null || !status.startsWith("FAULT")) {
            return null;
        }
        String what;
        String advice;
        if (status.contains("NO_PODS")) {
            what = "cannot see either tracking pod";
            advice = "Plug in both odometry pod cables (the forward pod into the X port, the strafe pod into the Y port).";
        } else if (status.contains("X_POD")) {
            what = "cannot see the forward (X) pod";
            advice = "Check the forward pod's cable in the Pinpoint's X port.";
        } else if (status.contains("Y_POD")) {
            what = "cannot see the strafe (Y) pod";
            advice = "Check the strafe pod's cable in the Pinpoint's Y port.";
        } else if (status.contains("IMU")) {
            what = "has a gyro fault";
            advice = "Switch the robot off and on again and keep it still for a few seconds while it starts.";
        } else {
            what = "reported a bad read";
            advice = "Check the Pinpoint's cable and its connector, then switch the robot off and on again.";
        }
        return fail("The Pinpoint " + what + " (it says " + status + ").", advice);
    }

    /**
     * Part 1 of the Pinpoint step: the robot was pushed forward by hand. {@code forwardIn} and {@code sidewaysIn} are measured along the
     * robot's own forward and left directions (in; negative = backward / right).
     */
    public Judgement pinpointPush(double forwardIn, double sidewaysIn) {
        double want = cfg.pushDistanceIn;
        double tol = cfg.pushToleranceIn;
        String seen = "Push: the Pinpoint says the robot moved " + f1(forwardIn) + " inches forward (negative means backward) and "
                + f1(sidewaysIn) + " inches to the left (negative means right); you pushed about " + f1(want) + " inches forward.";
        if (Math.hypot(forwardIn, sidewaysIn) < cfg.noMovementIn) {
            return fail(seen, "Nothing changed. " + PINPOINT_NO_POSE_ADVICE);
        }
        if (Math.abs(forwardIn - want) <= tol) {
            if (Math.abs(sidewaysIn) <= cfg.pushSidewaysMaxIn) {
                return pass(seen);
            }
            return warn(seen, "The robot also moved sideways. Push it straight forward again (press " + cfg.repeat.label()
                    + "). If it keeps happening, check the strafe (Y) pod: its direction and offset in pedro/Constants.java, localizerConfig.");
        }
        if (Math.abs(forwardIn + want) <= tol) {
            return fail(seen, "The Pinpoint thinks the robot went BACKWARD. Open pedro/Constants.java, find localizerConfig and change"
                    + " c.xPodDirection to the other value (FORWARD becomes REVERSED, or REVERSED becomes FORWARD).");
        }
        if (Math.abs(sidewaysIn) > Math.abs(forwardIn) && Math.abs(Math.abs(sidewaysIn) - want) <= tol) {
            return fail(seen, "The Pinpoint saw SIDEWAYS movement for a forward push. Check that the forward pod is in the Pinpoint's X"
                    + " port and the strafe pod in its Y port, and that the Pinpoint's X arrow points to the front of the robot"
                    + " (pedro/Constants.java, localizerConfig: xPodDirection, yPodDirection).");
        }
        return fail(seen, "The distance is wrong. If you really pushed about " + f1(want) + " inches, check podType (the kind of pod fitted)"
                + " and the offsets in pedro/Constants.java, localizerConfig, or run the Pinpoint Tuner. Not sure how far you pushed?"
                + " Press " + cfg.repeat.label() + " and push along a ruler.");
    }

    /**
     * Part 2 of the Pinpoint step: the robot was turned by hand a quarter turn counter-clockwise. {@code headingChangeDeg} in deg
     * (counter-clockwise positive); {@code driftIn} = how far the position moved (in), which should stay small.
     */
    public Judgement pinpointTurn(double headingChangeDeg, double driftIn) {
        double want = cfg.turnDeg;
        double tol = cfg.turnToleranceDeg;
        String seen = "Turn: the heading changed by " + f0(headingChangeDeg) + " degrees (counter-clockwise is positive); you turned about "
                + f0(want) + " degrees. The position moved " + f1(driftIn) + " inches while turning.";
        if (Math.abs(headingChangeDeg) < cfg.noTurnDeg) {
            return fail(seen, "The heading did not change. " + PINPOINT_NO_TURN_ADVICE
                    + " (press " + cfg.repeat.label() + ").");
        }
        if (Math.abs(headingChangeDeg - want) <= tol) {
            if (driftIn > cfg.turnDriftWarnIn) {
                return warn(seen, "The position slid while you turned the robot. Turn it again on the spot (press "
                        + cfg.repeat.label() + "). If it still slides, the pod offsets are wrong: in"
                        + " pedro/Constants.java, localizerConfig, check xPodOffset and yPodOffset or run the Pinpoint Tuner.");
            }
            return pass(seen);
        }
        if (Math.abs(headingChangeDeg + want) <= tol) {
            return fail(seen, "The heading went the wrong way. Make sure you turned the robot counter-clockwise (the front swings to the"
                    + " LEFT). If you did, check that the Pinpoint is mounted flat with its label facing up.");
        }
        return fail(seen, "The heading does not match a quarter turn. Turn the robot again to exactly a quarter turn (press "
                + cfg.repeat.label() + "). If it still disagrees, ask a mentor to check the Pinpoint's gyro.");
    }

    /** The student pressed the 'problem' button during one part of the Pinpoint step. */
    public Judgement pinpointProblemReported(int part) {
        if (part == 0) {
            return fail("You reported that the pose did not follow the push.", PINPOINT_NO_POSE_ADVICE);
        }
        return fail("You reported that the heading did not follow the turn.", PINPOINT_NO_TURN_ADVICE + ".");
    }

    /** Puts the push and the turn together: the worst verdict wins, both pieces of advice are kept. */
    public Judgement pinpointBoth(Judgement push, Judgement turn) {
        Verdict worst = worse(push.verdict, turn.verdict);
        List<String> advice = new ArrayList<String>();
        if (!push.advice.isEmpty()) {
            advice.add(push.advice);
        }
        if (!turn.advice.isEmpty()) {
            advice.add(turn.advice);
        }
        return new Judgement(worst, push.detail + "\n" + turn.detail, RobotCheckText.join(advice, " "));
    }

    private static Verdict worse(Verdict a, Verdict b) {
        return rank(a) >= rank(b) ? a : b;
    }

    private static int rank(Verdict v) {
        switch (v) {
            case FAIL:
                return 3;
            case WARN:
                return 2;
            case PASS:
                return 1;
            default:
                return 0;
        }
    }

    /** Plain name of intake part {@code part} (0 = the roller, the only part: passive wedges sit in the corners). */
    public static String intakePartName(int part) {
        return "front roller motor (the big roller across the front)";
    }

    public static RobotCheckDevice intakePartDevice(int part) {
        return RobotCheckDevice.INTAKE_MOTOR;
    }

    private String intakeAdvice(int part) {
        RobotCheckDevice d = intakePartDevice(part);
        return "Did it not move at all? Check its cable and that '" + d.configName + "' is in Configure Robot."
                + " Did it push POLLEN OUT instead of in? Open subsystems/Intake.java and add"
                + " intakeMotor.setDirection(DcMotor.Direction.REVERSE); at the end of configure().";
    }

    /** Step 5: answers for the intake parts (the roller). {@code tested[i]} is false if part i could not run (device missing; counts as a FAIL). */
    public Judgement intake(boolean[] pulledInward, boolean[] tested) {
        List<String> bad = new ArrayList<String>();
        List<String> advice = new ArrayList<String>();
        for (int i = 0; i < pulledInward.length; i++) {
            if (!tested[i]) {
                String name = intakePartDevice(i).configName;
                bad.add("the " + intakePartName(i) + " (not tested: '" + name + "' is missing)");
                advice.add("Fix the missing name '" + name + "' first (step 2: Configure Robot).");
            } else if (!pulledInward[i]) {
                bad.add("the " + intakePartName(i));
                advice.add("The " + intakePartName(i) + " did not pull inward. " + intakeAdvice(i));
            }
        }
        if (bad.isEmpty()) {
            return pass("The front roller pulled inward.");
        }
        return fail("These did not pull inward: " + RobotCheckText.join(bad, "; ") + ".", RobotCheckText.join(advice, " "));
    }

    /** True if a motor's fastest encoder speed (ticks/s) while it had power stayed under ENCODER_SILENT_TPS. NaN (not read) = false. */
    public boolean encoderSilent(double peakTps) {
        return !Double.isNaN(peakTps) && peakTps < cfg.encoderSilentTps;
    }

    /**
     * Steps 3 and 5: a motor that turned but whose encoder stayed silent makes {@code j} a FAIL (in speed control the hub sees 0 speed
     * and gives that motor full power). {@code silent} empty = {@code j} unchanged.
     */
    public Judgement withSilentEncoders(Judgement j, List<RobotCheckDevice> silent) {
        if (silent.isEmpty()) {
            return j;
        }
        List<String> seen = new ArrayList<String>();
        List<String> advice = new ArrayList<String>();
        for (RobotCheckDevice d : silent) {
            seen.add("The encoder of '" + d.configName + "' (" + d.description + ") read under " + f0(cfg.encoderSilentTps)
                    + " ticks per second while the motor turned.");
            advice.add("Encoder cable of '" + d.configName + "' not reporting; it will run away in Manual TeleOp. Push its encoder"
                    + " cable (the small 4-pin cable) firmly into the matching encoder port on the hub, then repeat (press "
                    + cfg.repeat.label() + ").");
        }
        String detail = (j.verdict == Verdict.PASS ? "" : j.detail + "\n") + RobotCheckText.join(seen, "\n");
        String more = j.advice.isEmpty() ? "" : " " + j.advice;
        return fail(detail, RobotCheckText.join(advice, " ") + more);
    }

    /** Slowest speed that counts as "at speed" for the check's target (ticks/s). */
    public double flywheelLowerTps() {
        return window.lowerBound(cfg.flywheelTargetTps);
    }

    /** Fastest speed that counts as "at speed" (ticks/s). */
    public double flywheelUpperTps() {
        return window.upperBound(cfg.flywheelTargetTps);
    }

    /**
     * Step 6: did the flywheel get within the at-speed window? Speeds are in ticks/s ({@code lowestTps} negative = turned backward);
     * {@code reached} = inside the window long enough; {@code stoppedEarly} = the student stopped the run.
     */
    public Judgement flywheel(boolean reached, double lastTps, double peakTps, double lowestTps, boolean stoppedEarly) {
        String goal = "goal: between " + f0(flywheelLowerTps()) + " and " + f0(flywheelUpperTps()) + " ticks per second";
        if (reached) {
            return pass("The flywheel reached " + f0(lastTps) + " ticks per second (" + goal + ").");
        }
        if (stoppedEarly) {
            return fail("You stopped the flywheel before it reached speed (it was at " + f0(lastTps) + " ticks per second; " + goal + ").",
                    "Run this step again (press " + cfg.repeat.label() + ") and let it run until it reaches speed.");
        }
        double notTurning = cfg.flywheelNotTurningTps;
        if (peakTps < notTurning && -lowestTps < notTurning) {
            return fail("The flywheel did not turn (its fastest speed was " + f0(peakTps) + " ticks per second; " + goal + ").",
                    "Check the flywheel motor's cable and port, that it is named '" + RobotCheckDevice.FLYWHEEL.configName
                            + "' in Configure Robot, and that nothing blocks the wheel. If the wheel DID spin (fast), its encoder"
                            + " is not reporting: push the flywheel's 4-pin encoder cable firmly into the matching encoder port on the hub.");
        }
        if (lowestTps <= -notTurning && -lowestTps > peakTps) {
            return fail("The flywheel turned the WRONG WAY (it reached " + f0(lowestTps) + " ticks per second; " + goal + ").",
                    "Reverse the flywheel motor: open subsystems/Launcher.java and add"
                            + " flywheel.setDirection(DcMotor.Direction.REVERSE); in init().");
        }
        return fail("The flywheel was too slow: it reached only " + f0(peakTps) + " ticks per second in "
                        + f1(cfg.flywheelTimeoutSec) + " seconds (" + goal + ").",
                "Check the battery voltage (step 1), the motor cable and direction, and the speed controller settings"
                        + " BioBuzzConstants.Shooter.FLYWHEEL_PIDF_P and FLYWHEEL_PIDF_F.");
    }

    /** Step 7: the student's answer to "did the feeder turn forward and then back?". */
    public Judgement feeder(boolean turnedRightWay) {
        if (turnedRightWay) {
            return pass("The feeder turned forward (toward the flywheel) and then back.");
        }
        return fail("The feeder did not turn the right way.",
                "Did it not move at all? Check its cable and that '" + RobotCheckDevice.FEEDER.configName + "' is a continuous-rotation"
                        + " servo in Configure Robot. Did it turn the wrong way? In BioBuzzConstants.Shooter change FEEDER_INVERTED from "
                        + cfg.feederInverted + " to " + !cfg.feederInverted + ".");
    }

    /** Step 8: the student's answer to "did the gate arm swing open and then back closed?". */
    public Judgement gate(boolean openedAndClosed) {
        if (openedAndClosed) {
            return pass("The gate arm swung open and then back closed.");
        }
        return fail("The gate arm did not swing open and back closed.",
                "Did it not move at all? Check its cable (Control Hub servo port 4) and that '" + RobotCheckDevice.GATE.configName
                        + "' is a Servo in Configure Robot. Did it go to the wrong places? Run \"Gate Servo Setup\" (group AutoShoot)"
                        + " and check BioBuzzConstants.Gate: LEFT_IS_LOWER_POSITION, CLOSED_FROM_MIDDLE_DEG and OPEN_FROM_MIDDLE_DEG.");
    }

    /** The gate servo is not in the robot configuration. WARN, like INIT: the robot still shoots without it. */
    public Judgement gateMissing() {
        return warn("The robot configuration has no servo called '" + RobotCheckDevice.GATE.configName
                        + "'. The robot still shoots without it, but the arm is not moved.",
                "Driver Station > Configure Robot: add a Servo named exactly '" + RobotCheckDevice.GATE.configName
                        + "' on Control Hub servo port 4 (HardwareNames.GATE), then run this step again.");
    }

    /** Step 9: the student's answer to "did the shovel swing forward, hold out, then swing back stowed?". */
    public Judgement shovel(boolean outHeldAndStowed) {
        if (outHeldAndStowed) {
            return pass("The shovel swung out forward over the front, held firmly and swung back stowed.");
        }
        return fail("The shovel did not swing out forward, hold and swing back stowed.",
                "Did it not move at all? Check its cable (Control Hub servo port 3), that '" + RobotCheckDevice.SHOVEL.configName
                        + "' is a Servo in Configure Robot, and that the servo's programmer switch is on \"S\" (servo mode)."
                        + " Did it swing back over the robot instead, or to the wrong places? Run \"Shovel Servo Setup\" (group AutoShoot) and check"
                        + " BioBuzzConstants.Shovel: FORWARD_IS_HIGHER_POSITION, STOP_SERVO_DEG, STOWED_DEG and EXTENDED_DEG."
                        + " Did it flop when pushed? The servo is not powered: check the cable and the hub's servo power.");
    }

    /** The shovel servo is not in the robot configuration. WARN, like INIT: the robot still runs without it. */
    public Judgement shovelMissing() {
        return warn("The robot configuration has no servo called '" + RobotCheckDevice.SHOVEL.configName
                        + "'. The robot still runs without it, but there is no FLOWER collect.",
                "Driver Station > Configure Robot: add a Servo named exactly '" + RobotCheckDevice.SHOVEL.configName
                        + "' on Control Hub servo port 3 (HardwareNames.SHOVEL), then run this step again.");
    }

    /** The Limelight is not in the robot configuration, or the hub cannot reach it. WARN: the robot works without it. */
    public Judgement limelightMissing(boolean inConfiguration) {
        if (!inConfiguration) {
            return warn("The robot configuration has no Limelight called '" + RobotCheckDevice.LIMELIGHT.configName
                            + "'. The robot still drives and shoots without it, but it cannot see the HIVE tags.",
                    "To use the camera: Driver Station > Configure Robot, add the Limelight 3A as a USB device named exactly '"
                            + RobotCheckDevice.LIMELIGHT.configName + "' (HardwareNames.LIMELIGHT).");
        }
        return warn("The Limelight is in the robot configuration but the Control Hub cannot reach it. The robot still drives and"
                        + " shoots without it, but it cannot see the HIVE tags.",
                "Check the USB-C cable from the Limelight to the Control Hub's blue USB 3 port, and wait about 20 seconds after"
                        + " switching on, then repeat (press " + cfg.repeat.label() + ").");
    }

    /** First half of the Limelight step: are pictures arriving on the right pipeline? Null if all is well, else the verdict. */
    public Judgement limelightLink(boolean connected, int newFrames, VisionFrame.Status status) {
        if (!connected || status == VisionFrame.Status.NOT_CONNECTED) {
            return limelightMissing(true);
        }
        if (newFrames < cfg.limelightMinNewFrames) {
            String advice = status == VisionFrame.Status.NO_RESULT
                    ? "The camera has not sent any result yet. Wait about 20 seconds after switching on and press "
                    + cfg.repeat.label() + "; if it never does, open the Limelight web page and check that pipeline "
                    + cfg.pipelineIndex + " exists."
                    : LIMELIGHT_RESTART_ADVICE;
            return fail("The camera is connected but only " + newFrames + " new pictures arrived in " + f1(cfg.limelightCheckSec)
                    + " seconds (at least " + cfg.limelightMinNewFrames + " are needed).", advice);
        }
        if (status == VisionFrame.Status.WRONG_PIPELINE) {
            return fail("The Limelight is not running pipeline " + cfg.pipelineIndex + " (the AprilTag pipeline).",
                    "If the camera was still starting (about 20 seconds after switching on), press STOP and run the check again:"
                            + " it picks the pipeline again during INIT. If not, open the Limelight web page (http://limelight.local:5801)"
                            + " and make sure pipeline " + cfg.pipelineIndex + " is the AprilTag pipeline (HardwareNames.PIPELINE_INDEX).");
        }
        if (status == VisionFrame.Status.STALE || status == VisionFrame.Status.STALLED) {
            return fail("The camera pictures are too old or frozen (status " + status + ").", LIMELIGHT_RESTART_ADVICE);
        }
        return null;
    }

    /** A HIVE tag was seen: PASS (WARN if it has no distance because 'Full 3D' is off). */
    public Judgement limelightTag(TagObservation tag) {
        String seen = "Saw HIVE tag number " + tag.id + ": tx = " + f1(tag.txDeg) + " degrees (positive means right of the picture's middle), ty = "
                + f1(tag.tyDeg) + " degrees (positive means above the middle).";
        if (!tag.hasPosition) {
            return warn(seen + " But there is no distance for it.",
                    "In the Limelight web page turn on 'Full 3D' (Advanced tab) so the robot can measure how far away the tags are.");
        }
        return pass(seen);
    }

    /**
     * No HIVE tag was found. {@code otherTagId} is a seen tag that is not a HIVE tag (-1 if none); {@code gaveUp} is true if the student
     * pressed the problem button, false if time ran out.
     */
    public Judgement limelightNoTag(int otherTagId, boolean gaveUp) {
        String range = cfg.tagIdMin + " to " + cfg.tagIdMax;
        if (otherTagId >= 0) {
            return fail("The camera saw tag number " + otherTagId + ", which is not a HIVE tag (HIVE tags are " + range + ").",
                    "Hold a HIVE tag (" + range + "), or fix the ID filter on the Limelight web page so it allows " + range + ".");
        }
        String when = gaveUp ? " (you pressed the problem button)." : " in " + f0(cfg.limelightTagTimeoutSec) + " seconds.";
        return fail("The camera did not see any tag" + when,
                "Hold the tag flat, facing the lens (the camera looks out the BACK of the robot), about an arm's length away, in good light."
                        + " If it still sees nothing, check the pipeline on the Limelight web page: marker size 82.55 millimeters, ID filter "
                        + range + ", family 36h11, and the exposure.");
    }

    /** Step 11: PASS if every control was seen; otherwise FAIL naming the missing ones. */
    public Judgement gamepad(List<String> notSeen, int total) {
        if (notSeen.isEmpty()) {
            return pass("All " + total + " controls (buttons and triggers) were seen.");
        }
        return fail("These controls were not seen: " + RobotCheckText.join(notSeen, ", ") + ".",
                "Press each of those once (press " + cfg.repeat.label() + " to try again). If one never shows up, the gamepad may be in the"
                        + " wrong mode or the wrong gamepad is paired: on the Driver Station press Menu (Start) and A on the gamepad again.");
    }
}
