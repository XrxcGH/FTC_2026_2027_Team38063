package org.firstinspires.ftc.teamcode.logic.robotcheck;

import static org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckText.f0;
import static org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckText.f1;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckJudge.Judgement;
import org.firstinspires.ftc.teamcode.logic.shooting.BallGate;
import org.firstinspires.ftc.teamcode.logic.shooting.FlywheelReady;
import org.firstinspires.ftc.teamcode.logic.vision.TagObservation;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * The guided robot check (steps 0 safety to 11 summary). The OpMode passes readings to {@link #update} and applies the motor commands.
 * Fail safe: motors run only while a step runs (NO button stops it); power is clamped to
 * {@code DiagnosticsSettings.RobotCheck.POWER_LIMIT}.
 */
public final class RobotCheck {

    /** A step's outcome: PASS, WARN (works, look at it), FAIL (fix it) or SKIPPED. */
    public enum Verdict {
        NOT_RUN, PASS, WARN, FAIL, SKIPPED
    }

    /** Which drive the check moves: Pedro with the Pinpoint, or MecanumDrive if Pedro failed (LEGACY). */
    public enum DriveKind {
        PEDRO, LEGACY
    }

    /** The steps, in the order shown. */
    public enum StepId {
        SAFETY("Safety first"),
        BATTERY("Battery"),
        HARDWARE_NAMES("Hardware names"),
        DRIVE_WHEELS("Drive wheels"),
        PINPOINT("Pinpoint odometry"),
        INTAKE("Intake"),
        FLYWHEEL("Flywheel"),
        FEEDER("Feeder"),
        GATE("Gate arm"),
        SHOVEL("Shovel"),
        LIMELIGHT("Limelight camera"),
        GAMEPAD("Gamepad"),
        SUMMARY("Summary");

        public final String title;

        StepId(String title) {
            this.title = title;
        }
    }

    /** "No wheel is being driven" in {@link Commands#wheel}. */
    public static final int NO_WHEEL = -1;

    /** Everything the OpMode measures, refreshed every loop. */
    public static final class Inputs {
        /** Clock (s), counting up from any start. */
        public double nowSec;
        public final Set<Button> buttons = EnumSet.noneOf(Button.class);
        /** The two triggers: true while pulled past their threshold. */
        public boolean leftTrigger;
        public boolean rightTrigger;
        /** Controller type the Driver Station reports (display only), e.g. SONY_PS4. */
        public String gamepadType = "";

        /** Devices found in the robot configuration (starts as all of them). */
        public final Set<RobotCheckDevice> present = EnumSet.allOf(RobotCheckDevice.class);
        /** The drive the TeleOp would use and, for the backup drive, why Pedro could not start. */
        public DriveKind driveKind = DriveKind.PEDRO;
        public String driveNote = "";

        /** Battery voltage (V), or NaN if it could not be read. */
        public double batteryVolts = Double.NaN;

        /** False if Pedro / the Pinpoint could not start; {@link #poseProblem} says why. */
        public boolean poseAvailable;
        public String poseProblem = "";
        /** The pose: x and y in inches, heading in radians (counter-clockwise positive). */
        public double poseXIn;
        public double poseYIn;
        public double poseHeadingRad;
        /** The Pinpoint's status name (e.g. READY or FAULT_X_POD_NOT_DETECTED); empty if unknown. */
        public String pinpointStatus = "";

        /** Measured flywheel speed (ticks/s). */
        public double flywheelTps;
        /** Encoder speed of each wheel motor (ticks/s, same order as the wheel tests) and of the intake roller; NaN = not read. */
        public final double[] wheelTps = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        public double intakeMotorTps = Double.NaN;

        /** Whether the hub can reach the Limelight, camera pictures received in total, and the latest result. */
        public boolean visionConnected;
        public int visionFrames;
        /** The latest camera result; null if there is no camera object. */
        public VisionFrame frame;
    }

    /** What the hardware must do now (all zero when no test runs). The OpMode applies ALL of these every loop. */
    public static final class Commands {
        /** Wheel to spin (0 front-left, 1 back-left, 2 front-right, 3 back-right) or {@link #NO_WHEEL}. */
        public int wheel = NO_WHEEL;
        /** Wheel power, -1 to 1, already signed for the drive in use (the backup drive goes forward with negative power). */
        public double wheelPower;
        public double intakeMotorPower;
        /** Flywheel target speed (ticks/s); 0 = stopped. */
        public double flywheelTps;
        /** Feeder servo power; positive = forward (toward the flywheel). */
        public double feederPower;
        /** True = gate arm OPEN; false = CLOSED (its INIT and safe place). */
        public boolean gateOpen;
        /** True = shovel OUT (forward and down over the front); false = STOWED (its INIT and safe place). */
        public boolean shovelExtended;

        public boolean anyOn() {
            return wheel != NO_WHEEL || intakeMotorPower != 0.0 || flywheelTps != 0.0 || feederPower != 0.0 || gateOpen
                    || shovelExtended;
        }

        private static double clamp(double v, double limit) {
            return Math.max(-limit, Math.min(limit, v));
        }

        void limit(double powerLimit) {
            wheelPower = clamp(wheelPower, powerLimit);
            intakeMotorPower = clamp(intakeMotorPower, powerLimit);
            feederPower = clamp(feederPower, powerLimit);
        }
    }

    /** What to show and what to do after one {@link #update}. */
    public static final class Outputs {
        public final StepId step;
        /** For example "Step 3 of 12: Drive wheels". */
        public final String title;
        /** Text for the Driver Station, one short plain sentence per line. */
        public final List<String> lines;
        public final Commands commands;
        public final boolean finished;

        Outputs(StepId step, String title, List<String> lines, Commands commands, boolean finished) {
            this.step = step;
            this.title = title;
            this.lines = Collections.unmodifiableList(lines);
            this.commands = commands;
            this.finished = finished;
        }
    }

    private enum Phase {
        READY, RUNNING, ASKING, WAITING, RESULT
    }

    /** Button presses of this update (up to down), after the lockout (presses just after a screen change are ignored). */
    private static final class Edges {
        boolean yes;
        boolean no;
        // The no button pressed while a motor runs stops it at once, so the lockout does not apply.
        boolean stop;
        boolean skip;
        boolean repeat;
        boolean finish;
        boolean up;
        boolean down;
    }

    /** Where each wheel is, for the "which wheel is next" sentence (seen from behind the robot, looking forward). */
    private static final String[] WHEEL_PLACE = {
            "the wheel at the FRONT on the robot's LEFT side", "the wheel at the BACK on the robot's LEFT side",
            "the wheel at the FRONT on the robot's RIGHT side", "the wheel at the BACK on the robot's RIGHT side"};

    private static final int WHEEL_COUNT = 4;
    private static final int INTAKE_PARTS = 1;

    private final RobotCheckConfig cfg;
    private final RobotCheckJudge judge;
    private final FlywheelReady flywheelReady;
    // Gate step: the shooting logic's own gate (opens at once, fully open after Gate.OPEN_SEC).
    private final BallGate gateArm;

    private StepId step = StepId.SAFETY;
    private Phase phase = Phase.READY;
    // Which wheel or intake part is being tested; and which part of a step (push or turn, check or tag wait).
    private int trial;
    private int part;
    private boolean started;
    // Clock when the screen last changed (for the lockout), and when the current run or wait began.
    private double screenSince;
    private double runStart;
    private final Judgement[] results = new Judgement[StepId.values().length];
    private final boolean[] answers = new boolean[WHEEL_COUNT];
    private final boolean[] tested = new boolean[WHEEL_COUNT];
    // Fastest encoder speed (ticks/s) of each wheel or intake part while it had power; NaN = not read.
    private final double[] encoderPeakTps = new double[WHEEL_COUNT];
    private String notice = "";

    private final Set<Button> prevButtons = EnumSet.noneOf(Button.class);
    private boolean prevLeftTrigger;
    private boolean prevRightTrigger;
    private DriveKind driveKind = DriveKind.PEDRO;
    private String driveNote = "";

    // Pinpoint step: pose when the current part began, and the verdict of part 1.
    private double baseX;
    private double baseY;
    private double baseHeading;
    private Judgement pushJudgement;
    // Flywheel step.
    private double flyLast;
    private double flyPeak;
    private double flyLowest;
    // Limelight step.
    private int framesAtStart;
    private int wrongTagId = -1;
    // Gamepad step.
    private final Set<Button> seen = EnumSet.noneOf(Button.class);
    private boolean seenLeftTrigger;
    private boolean seenRightTrigger;
    // Summary.
    private int scroll;

    /** A check with the real values from the config/ settings files. */
    public RobotCheck() {
        this(RobotCheckConfig.fromConstants());
    }

    /** A check with the given settings (tests use this to try other numbers). */
    public RobotCheck(RobotCheckConfig cfg) {
        this.cfg = cfg;
        this.judge = new RobotCheckJudge(cfg);
        this.flywheelReady = new FlywheelReady(cfg.atSpeedBelowFrac, cfg.atSpeedAboveFrac, cfg.atSpeedFloorTps,
                cfg.atSpeedRiseSec, cfg.atSpeedFallSec);
        this.gateArm = new BallGate(cfg.gateOpenSec);
        Arrays.fill(tested, true);
    }

    public StepId currentStep() {
        return step;
    }

    /** The verdict of a step, or NOT_RUN if it has no result yet. */
    public Verdict verdict(StepId id) {
        Judgement j = results[id.ordinal()];
        return j == null ? Verdict.NOT_RUN : j.verdict;
    }

    /** What was seen in a step ("" if it has no result yet). */
    public String detail(StepId id) {
        Judgement j = results[id.ordinal()];
        return j == null ? "" : j.detail;
    }

    /** The one thing to do about a step ("" for a PASS or no result yet). */
    public String advice(StepId id) {
        Judgement j = results[id.ordinal()];
        return j == null ? "" : j.advice;
    }

    public boolean finished() {
        return step == StepId.SUMMARY;
    }

    /** How many of the real steps (0 to 10) have this verdict. */
    public int count(Verdict v) {
        int n = 0;
        for (StepId id : StepId.values()) {
            if (id != StepId.SUMMARY && verdict(id) == v) {
                n++;
            }
        }
        return n;
    }

    /** True if the summary is showing and no step failed and none was skipped (warnings do not stop it). */
    public boolean allClear() {
        return finished() && count(Verdict.FAIL) == 0 && count(Verdict.SKIPPED) == 0 && count(Verdict.NOT_RUN) == 0;
    }

    /** Call once per loop with the newest readings; show {@link Outputs#lines} and apply {@link Outputs#commands}. */
    public Outputs update(Inputs in) {
        double now = in.nowSec;
        if (!started) {
            started = true;
            screenSince = now;
        }
        driveKind = in.driveKind;
        driveNote = in.driveNote == null ? "" : in.driveNote;
        Edges e = readEdges(in, now);
        tick(in, e, now);
        prevButtons.clear();
        prevButtons.addAll(in.buttons);
        prevLeftTrigger = in.leftTrigger;
        prevRightTrigger = in.rightTrigger;

        Commands c = commandsNow(now);
        c.limit(cfg.powerLimit);
        int last = StepId.SUMMARY.ordinal();
        String title = "Step " + step.ordinal() + " of " + last + ": " + step.title;
        return new Outputs(step, title, screen(in, now), c, finished());
    }

    private boolean rising(Inputs in, Button b) {
        return in.buttons.contains(b) && !prevButtons.contains(b);
    }

    private Edges readEdges(Inputs in, double now) {
        Edges e = new Edges();
        e.stop = rising(in, cfg.no);
        // Lockout: presses right after a screen change are ignored, so a double click cannot start a motor.
        if (now - screenSince < cfg.lockoutSec) {
            return e;
        }
        e.yes = rising(in, cfg.yes);
        e.no = rising(in, cfg.no);
        e.skip = rising(in, cfg.skip);
        e.repeat = rising(in, cfg.repeat);
        e.finish = rising(in, cfg.gamepadFinish);
        e.up = rising(in, cfg.scrollUp);
        e.down = rising(in, cfg.scrollDown);
        return e;
    }

    private void goTo(Phase p, double now) {
        phase = p;
        screenSince = now;
    }

    private void finish(Judgement j, double now) {
        results[step.ordinal()] = j;
        goTo(Phase.RESULT, now);
    }

    private void tick(Inputs in, Edges e, double now) {
        switch (step) {
            case SAFETY:
                tickSafety(in, e, now);
                break;
            case BATTERY:
            case HARDWARE_NAMES:
                tickInstant(in, e, now);
                break;
            case DRIVE_WHEELS:
            case INTAKE:
            case FEEDER:
            case GATE:
            case SHOVEL:
                tickTrials(in, e, now);
                break;
            case PINPOINT:
                tickPinpoint(in, e, now);
                break;
            case FLYWHEEL:
                tickFlywheel(in, e, now);
                break;
            case LIMELIGHT:
                tickLimelight(in, e, now);
                break;
            case GAMEPAD:
                tickGamepad(in, e, now);
                break;
            default:
                tickSummary(e);
                break;
        }
    }

    private void enterStep(Inputs in, double now, StepId next) {
        step = next;
        phase = Phase.READY;
        screenSince = now;
        trial = 0;
        part = 0;
        notice = "";
        scroll = 0;
        pushJudgement = null;
        results[next.ordinal()] = null;
        Arrays.fill(answers, false);
        Arrays.fill(tested, true);
        Arrays.fill(encoderPeakTps, Double.NaN);
        switch (next) {
            case DRIVE_WHEELS:
            case FEEDER: {
                List<RobotCheckDevice> m = next == StepId.FEEDER
                        ? missing(in, RobotCheckDevice.FEEDER) : missing(in, RobotCheckDevice.WHEELS);
                if (!m.isEmpty()) {
                    finish(judge.deviceMissing(m), now);
                }
                break;
            }
            case INTAKE:
                skipMissingIntakeParts(in);
                if (trial >= INTAKE_PARTS) {
                    finish(judge.intake(answers, tested), now);
                }
                break;
            case GATE:
                if (!in.present.contains(RobotCheckDevice.GATE)) {
                    finish(judge.gateMissing(), now);
                }
                break;
            case SHOVEL:
                if (!in.present.contains(RobotCheckDevice.SHOVEL)) {
                    finish(judge.shovelMissing(), now);
                }
                break;
            case SUMMARY:
                phase = Phase.RESULT;
                break;
            default:
                break;
        }
    }

    private void nextStep(Inputs in, double now) {
        enterStep(in, now, StepId.values()[step.ordinal() + 1]);
    }

    private void skipStep(Inputs in, double now) {
        results[step.ordinal()] = judge.skipped();
        nextStep(in, now);
    }

    private static List<RobotCheckDevice> missing(Inputs in, RobotCheckDevice... wanted) {
        List<RobotCheckDevice> out = new ArrayList<RobotCheckDevice>();
        for (RobotCheckDevice d : wanted) {
            if (!in.present.contains(d)) {
                out.add(d);
            }
        }
        return out;
    }

    /** Handles the result screen: yes goes on, repeat does the step again. */
    private void tickResult(Inputs in, Edges e, double now) {
        if (e.yes) {
            nextStep(in, now);
        } else if (e.repeat) {
            enterStep(in, now, step);
        }
    }

    private void tickSafety(Inputs in, Edges e, double now) {
        if (e.yes) {
            results[step.ordinal()] = judge.safetyConfirmed();
            nextStep(in, now);
        } else if (e.skip) {
            notice = "The safety step cannot be skipped.";
        } else if (e.no) {
            notice = "OK, take your time. Press " + cfg.yes.label() + " when the robot is on blocks and everyone is clear.";
        }
    }

    /** Steps with no motor and an instant answer: battery and hardware names. */
    private void tickInstant(Inputs in, Edges e, double now) {
        if (phase == Phase.RESULT) {
            tickResult(in, e, now);
            return;
        }
        if (e.skip) {
            skipStep(in, now);
        } else if (e.yes) {
            if (step == StepId.BATTERY) {
                finish(judge.battery(in.batteryVolts), now);
            } else {
                List<RobotCheckDevice> m = missing(in, RobotCheckDevice.values());
                finish(judge.names(RobotCheckDevice.values().length, m), now);
            }
        }
    }

    private int trialCount() {
        switch (step) {
            case DRIVE_WHEELS:
                return WHEEL_COUNT;
            case INTAKE:
                return INTAKE_PARTS;
            default:
                return 1;
        }
    }

    private double runSeconds() {
        switch (step) {
            case DRIVE_WHEELS:
                return cfg.driveSec;
            case INTAKE:
                return cfg.intakeSec;
            case GATE:
                return gateOpenPhaseSec() + cfg.gateClosedSec;
            case SHOVEL:
                return shovelOutPhaseSec() + cfg.shovelStowedSec;
            default:
                return cfg.feederForwardSec + cfg.feederReverseSec;
        }
    }

    /** Gate step: time (s) from the start until the arm closes again: its opening time, then the hold fully open. */
    private double gateOpenPhaseSec() {
        return cfg.gateOpenSec + cfg.gateHoldSec;
    }

    /** Shovel step: time (s) from the start until it is stowed again: its swing out, then the hold fully out. */
    private double shovelOutPhaseSec() {
        return cfg.shovelExtendSec + cfg.shovelHoldSec;
    }

    /** Intake parts whose device is missing cannot be tested: they are marked "not tested" and skipped. */
    private void skipMissingIntakeParts(Inputs in) {
        while (trial < INTAKE_PARTS && !in.present.contains(RobotCheckJudge.intakePartDevice(trial))) {
            tested[trial] = false;
            trial++;
        }
    }

    /** Wheels, the intake roller, the feeder, the gate arm and the shovel: ready, run, ask, then the next one. */
    private void tickTrials(Inputs in, Edges e, double now) {
        switch (phase) {
            case READY:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.yes) {
                    runStart = now;
                    encoderPeakTps[trial] = Double.NaN;
                    goTo(Phase.RUNNING, now);
                }
                break;
            case RUNNING:
                // Watch the encoder once the motor had time to start.
                double tps = encoderTps(in);
                if (now - runStart >= cfg.encoderCheckAfterSec && !Double.isNaN(tps)) {
                    double peak = encoderPeakTps[trial];
                    encoderPeakTps[trial] = Double.isNaN(peak) ? Math.abs(tps) : Math.max(peak, Math.abs(tps));
                }
                // The no button stops the motor at once; otherwise it runs for its fixed time.
                if (e.stop || now - runStart >= runSeconds()) {
                    goTo(Phase.ASKING, now);
                }
                break;
            case ASKING:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.repeat) {
                    goTo(Phase.READY, now);
                } else if (e.yes || e.no) {
                    answers[trial] = e.yes;
                    trial++;
                    if (step == StepId.INTAKE) {
                        skipMissingIntakeParts(in);
                    }
                    if (trial >= trialCount()) {
                        finish(trialsVerdict(), now);
                    } else {
                        goTo(Phase.READY, now);
                    }
                }
                break;
            default:
                tickResult(in, e, now);
                break;
        }
    }

    private Judgement trialsVerdict() {
        switch (step) {
            case DRIVE_WHEELS:
                return judge.withSilentEncoders(judge.wheels(Arrays.copyOf(answers, WHEEL_COUNT), driveKind), silentEncoders());
            case INTAKE:
                return judge.withSilentEncoders(judge.intake(Arrays.copyOf(answers, INTAKE_PARTS), Arrays.copyOf(tested, INTAKE_PARTS)),
                        silentEncoders());
            case GATE:
                return judge.gate(answers[0]);
            case SHOVEL:
                return judge.shovel(answers[0]);
            default:
                return judge.feeder(answers[0]);
        }
    }

    /** Encoder speed (ticks/s) of the motor under test now: a wheel or the intake roller; NaN for a servo. */
    private double encoderTps(Inputs in) {
        if (step == StepId.DRIVE_WHEELS) {
            return in.wheelTps[trial];
        }
        return step == StepId.INTAKE && trial == 0 ? in.intakeMotorTps : Double.NaN;
    }

    /** Motors the student saw turn but whose encoder stayed near 0 (a motor that did not move gives no encoder speed anyway). */
    private List<RobotCheckDevice> silentEncoders() {
        List<RobotCheckDevice> out = new ArrayList<RobotCheckDevice>();
        for (int i = 0; i < trialCount(); i++) {
            if (answers[i] && judge.encoderSilent(encoderPeakTps[i])) {
                out.add(step == StepId.INTAKE ? RobotCheckJudge.intakePartDevice(i) : RobotCheckDevice.WHEELS[i]);
            }
        }
        return out;
    }

    /** Forward distance (in) moved since the baseline pose; {@code leftSince} is the same to the left. */
    private double forwardSince(Inputs in) {
        double dx = in.poseXIn - baseX;
        double dy = in.poseYIn - baseY;
        return dx * Math.cos(baseHeading) + dy * Math.sin(baseHeading);
    }

    private double leftSince(Inputs in) {
        double dx = in.poseXIn - baseX;
        double dy = in.poseYIn - baseY;
        return -dx * Math.sin(baseHeading) + dy * Math.cos(baseHeading);
    }

    /** Straight-line distance (in) moved since the baseline pose. */
    private double movedSince(Inputs in) {
        return Math.hypot(in.poseXIn - baseX, in.poseYIn - baseY);
    }

    private double turnedDegSince(Inputs in) {
        return Math.toDegrees(Angles.error(baseHeading, in.poseHeadingRad));
    }

    private void takeBaseline(Inputs in) {
        baseX = in.poseXIn;
        baseY = in.poseYIn;
        baseHeading = in.poseHeadingRad;
    }

    private void tickPinpoint(Inputs in, Edges e, double now) {
        switch (phase) {
            case READY:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.yes) {
                    Judgement fault = pinpointBlocked(in);
                    if (fault != null) {
                        finish(fault, now);
                    } else {
                        takeBaseline(in);
                        part = 0;
                        goTo(Phase.WAITING, now);
                    }
                }
                break;
            case WAITING:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.no) {
                    Judgement problem = judge.pinpointProblemReported(part);
                    finish(part == 0 ? problem : judge.pinpointBoth(pushJudgement, problem), now);
                } else if (e.yes) {
                    if (!in.poseAvailable) {
                        finish(judge.pinpointUnavailable(in.poseProblem), now);
                    } else if (part == 0) {
                        pushJudgement = judge.pinpointPush(forwardSince(in), leftSince(in));
                        part = 1;
                        takeBaseline(in);
                        goTo(Phase.WAITING, now);
                    } else {
                        Judgement turn = judge.pinpointTurn(turnedDegSince(in), movedSince(in));
                        finish(judge.pinpointBoth(pushJudgement, turn), now);
                    }
                }
                break;
            default:
                tickResult(in, e, now);
                break;
        }
    }

    /** A reason the Pinpoint step cannot even start (missing, did not start, or reports a fault), or null if it can. */
    private Judgement pinpointBlocked(Inputs in) {
        List<RobotCheckDevice> m = missing(in, RobotCheckDevice.PINPOINT);
        if (!m.isEmpty()) {
            return judge.deviceMissing(m);
        }
        if (!in.poseAvailable) {
            return judge.pinpointUnavailable(in.poseProblem);
        }
        return judge.pinpointFault(in.pinpointStatus);
    }

    private void tickFlywheel(Inputs in, Edges e, double now) {
        switch (phase) {
            case READY:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.yes) {
                    // Launcher starts the flywheel and the feeder together, so both names are needed.
                    List<RobotCheckDevice> m = missing(in, RobotCheckDevice.FLYWHEEL, RobotCheckDevice.FEEDER);
                    if (!m.isEmpty()) {
                        finish(judge.deviceMissing(m), now);
                    } else {
                        runStart = now;
                        flyLast = 0.0;
                        flyPeak = 0.0;
                        flyLowest = 0.0;
                        flywheelReady.reset();
                        goTo(Phase.RUNNING, now);
                    }
                }
                break;
            case RUNNING: {
                flyLast = in.flywheelTps;
                flyPeak = Math.max(flyPeak, flyLast);
                flyLowest = Math.min(flyLowest, flyLast);
                // The same "at speed" rule the TeleOp uses: inside the window for a short time, not just passing through.
                boolean atSpeed = flywheelReady.update(now, true, cfg.flywheelTargetTps, flyLast);
                if (atSpeed) {
                    finish(judge.flywheel(true, flyLast, flyPeak, flyLowest, false), now);
                } else if (e.stop) {
                    finish(judge.flywheel(false, flyLast, flyPeak, flyLowest, true), now);
                } else if (now - runStart >= cfg.flywheelTimeoutSec) {
                    finish(judge.flywheel(false, flyLast, flyPeak, flyLowest, false), now);
                }
                break;
            }
            default:
                tickResult(in, e, now);
                break;
        }
    }

    /** The first HIVE tag in the frame, or null. */
    private TagObservation hiveTag(Inputs in) {
        if (in.frame == null) {
            return null;
        }
        for (TagObservation t : in.frame.tags) {
            if (t.id >= cfg.tagIdMin && t.id <= cfg.tagIdMax) {
                return t;
            }
        }
        return null;
    }

    private void tickLimelight(Inputs in, Edges e, double now) {
        switch (phase) {
            case READY:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.yes) {
                    if (!in.present.contains(RobotCheckDevice.LIMELIGHT)) {
                        finish(judge.limelightMissing(false), now);
                    } else {
                        framesAtStart = in.visionFrames;
                        wrongTagId = -1;
                        part = 0;
                        runStart = now;
                        goTo(Phase.WAITING, now);
                    }
                }
                break;
            case WAITING:
                if (e.skip) {
                    skipStep(in, now);
                } else if (part == 0) {
                    // First half: watch the camera for a moment (are pictures arriving on the right pipeline?).
                    if (now - runStart >= cfg.limelightCheckSec) {
                        VisionFrame.Status status = in.frame == null ? VisionFrame.Status.NOT_CONNECTED : in.frame.status;
                        Judgement link = judge.limelightLink(in.visionConnected, in.visionFrames - framesAtStart, status);
                        if (link != null) {
                            finish(link, now);
                        } else {
                            part = 1;
                            runStart = now;
                        }
                    }
                } else {
                    // Second half: wait for the student to hold a HIVE tag in front of the camera.
                    TagObservation tag = hiveTag(in);
                    if (tag != null) {
                        finish(judge.limelightTag(tag), now);
                    } else {
                        noteOtherTag(in);
                        if (e.no) {
                            finish(judge.limelightNoTag(wrongTagId, true), now);
                        } else if (now - runStart >= cfg.limelightTagTimeoutSec) {
                            finish(judge.limelightNoTag(wrongTagId, false), now);
                        }
                    }
                }
                break;
            default:
                tickResult(in, e, now);
                break;
        }
    }

    /** Remembers the id of a tag that is not a HIVE tag, so the advice can name it. */
    private void noteOtherTag(Inputs in) {
        if (in.frame != null && !in.frame.tags.isEmpty()) {
            wrongTagId = in.frame.tags.get(0).id;
        }
    }

    private int gamepadTotal() {
        return cfg.gamepadButtons.length + 2;
    }

    private List<String> gamepadNotSeen() {
        List<String> out = new ArrayList<String>();
        for (Button b : cfg.gamepadButtons) {
            if (!seen.contains(b)) {
                out.add(b.label());
            }
        }
        if (!seenLeftTrigger) {
            out.add("left trigger (LT)");
        }
        if (!seenRightTrigger) {
            out.add("right trigger (RT)");
        }
        return out;
    }

    private void tickGamepad(Inputs in, Edges e, double now) {
        switch (phase) {
            case READY:
                if (e.skip) {
                    skipStep(in, now);
                } else if (e.yes) {
                    seen.clear();
                    seenLeftTrigger = false;
                    seenRightTrigger = false;
                    runStart = now;
                    goTo(Phase.WAITING, now);
                }
                break;
            case WAITING: {
                // Only NEW presses count. No lockout: every button, even yes / no / skip / repeat, is being tested and must not act.
                for (Button b : cfg.gamepadButtons) {
                    if (rising(in, b)) {
                        seen.add(b);
                    }
                }
                seenLeftTrigger |= in.leftTrigger && !prevLeftTrigger;
                seenRightTrigger |= in.rightTrigger && !prevRightTrigger;
                List<String> notSeen = gamepadNotSeen();
                if (notSeen.isEmpty() || e.finish || now - runStart >= cfg.gamepadTimeoutSec) {
                    finish(judge.gamepad(notSeen, gamepadTotal()), now);
                }
                break;
            }
            default:
                tickResult(in, e, now);
                break;
        }
    }

    private void tickSummary(Edges e) {
        if (e.down) {
            scroll++;
        }
        if (e.up) {
            scroll--;
        }
    }

    private Commands commandsNow(double now) {
        Commands c = new Commands();
        if (phase != Phase.RUNNING) {
            gateArm.close();                      // no step runs: the arm goes back CLOSED
            return c;
        }
        switch (step) {
            case DRIVE_WHEELS:
                c.wheel = trial;
                // Pedro drives forward with positive power; the backup MecanumDrive with negative power.
                c.wheelPower = (driveKind == DriveKind.PEDRO ? 1.0 : -1.0) * cfg.drivePower;
                break;
            case INTAKE:
                c.intakeMotorPower = cfg.intakeMotorPower;
                break;
            case FEEDER:
                c.feederPower = now - runStart < cfg.feederForwardSec ? cfg.feederPower : -cfg.feederPower;
                break;
            case GATE:
                // Open as for a shot (ready at once), hold it open, then close it for the rest of the run.
                gateArm.update(now, now - runStart < gateOpenPhaseSec(), true);
                c.gateOpen = gateArm.commandedOpen();
                break;
            case SHOVEL:
                // Out, held fully out, then stowed for the rest of the run.
                c.shovelExtended = now - runStart < shovelOutPhaseSec();
                break;
            case FLYWHEEL:
                c.flywheelTps = cfg.flywheelTargetTps;
                break;
            default:
                break;
        }
        return c;
    }

    private List<String> screen(Inputs in, double now) {
        List<String> l = new ArrayList<String>();
        if (!notice.isEmpty()) {
            l.add(notice);
        }
        if (step == StepId.SUMMARY) {
            summary(l);
            return l;
        }
        switch (phase) {
            case READY:
                ready(l);
                break;
            case RUNNING:
                running(l, now);
                break;
            case ASKING:
                asking(l);
                break;
            case WAITING:
                waiting(l, in, now);
                break;
            default:
                result(l);
                break;
        }
        return l;
    }

    private static String b(Button button) {
        return button.label();
    }

    private String startOrSkip(String what) {
        return "Press " + b(cfg.yes) + " " + what + ", or " + b(cfg.skip) + " to skip this step.";
    }

    private String driveInUse() {
        if (driveKind == DriveKind.PEDRO) {
            return "Drive in use: Pedro with the Pinpoint (the same as the TeleOp).";
        }
        return "Drive in use: the BACKUP drive (MecanumDrive), because Pedro could not start"
                + (driveNote.isEmpty() ? "." : " (" + driveNote + ").");
    }

    private void ready(List<String> l) {
        switch (step) {
            case SAFETY:
                l.add("1. Put the robot on blocks so all 4 wheels hang in the air.");
                l.add("2. Keep hands, hair and loose clothes away from the wheels, the front roller, the shovel, the back flywheel and the gate arm.");
                l.add("3. Take every POLLEN (ball) out of the robot.");
                l.add("4. One person watches the robot, ready to press STOP on the Driver Station.");
                l.add("Motors only turn after you press a button, and every test is short and gentle.");
                l.add("Press " + b(cfg.yes) + " to start the check.");
                break;
            case BATTERY:
                l.add("This reads the robot battery voltage, in volts.");
                l.add("The robot will not move.");
                l.add(startOrSkip("to read it"));
                break;
            case HARDWARE_NAMES:
                l.add("This checks that every device name the code uses (HardwareNames) is in the robot"
                        + " configuration on the Driver Station.");
                l.add("The robot will not move.");
                l.add(startOrSkip("to check the names"));
                break;
            case DRIVE_WHEELS:
                if (trial == 0) {
                    l.add("FRONT is the end with the intake roller. BACK is the end with the flywheel and the camera.");
                    l.add("The robot must be on blocks: all 4 wheels in the air.");
                    l.add(driveInUse());
                    l.add("Each wheel spins gently forward for " + f1(cfg.driveSec) + " seconds, one at a time. You say if it turned"
                            + " forward (the top of the wheel moved toward the FRONT). Its encoder (speed sensor) is checked too.");
                }
                l.add("Next: the " + RobotCheckText.wheel(trial) + " wheel (" + WHEEL_PLACE[trial] + ").");
                l.add(startOrSkip("to spin it"));
                break;
            case INTAKE:
                if (trial == 0) {
                    l.add("FRONT is the end with the intake roller.");
                    l.add("The front roller motor spins gently for " + f1(cfg.intakeSec) + " seconds.");
                    l.add("You say if it pulled POLLEN (a ball) INWARD, toward the inside of the robot. Keep fingers away from the roller.");
                }
                l.add("Next: the " + RobotCheckJudge.intakePartName(trial) + ".");
                l.add(startOrSkip("to spin it"));
                break;
            case FLYWHEEL:
                l.add("The flywheel is the fast wheel at the BACK that throws a POLLEN.");
                l.add("It spins up to " + f0(cfg.flywheelTargetTps) + " ticks per second (its speed, counted by its encoder) for at most "
                        + f1(cfg.flywheelTimeoutSec) + " seconds, then stops.");
                l.add("Keep hands, hair and loose objects away from the back of the robot, and take out any POLLEN.");
                l.add("It passes if it reaches " + f0(judge.flywheelLowerTps()) + " to " + f0(judge.flywheelUpperTps()) + " ticks per second.");
                l.add(startOrSkip("to spin it"));
                break;
            case FEEDER:
                l.add("The feeder is the servo at the BACK that pushes a POLLEN into the flywheel.");
                l.add("It turns forward (toward the flywheel) for " + f1(cfg.feederForwardSec) + " seconds, then backward for "
                        + f1(cfg.feederReverseSec) + " seconds, gently. Keep fingers away from it.");
                l.add("You say if it turned the right way.");
                l.add(startOrSkip("to run it"));
                break;
            case GATE:
                l.add("The gate is the arm at the BACK between the feeder and the flywheel. It holds a POLLEN back until the robot is ready to shoot (standing still, flywheel at speed).");
                l.add("It swings OPEN (" + f0(cfg.gateOpenAboveLeftDeg) + " degrees up from straight left), stays open for "
                        + f1(cfg.gateHoldSec) + " seconds, then swings back CLOSED (" + f0(cfg.gateClosedAboveLeftDeg)
                        + " degrees up from straight left).");
                l.add("Keep fingers away from the arm. You say if it opened and closed.");
                l.add(startOrSkip("to move it"));
                break;
            case SHOVEL:
                l.add("The shovel is the arm at the FRONT that scoops a FLOWER's POLLEN into the intake. It rests STOWED, just off its hard stop.");
                l.add("It swings OUT FORWARD and down over the front (" + f0(cfg.shovelExtendedDeg) + " degrees from the stop), HOLDS there for "
                        + f1(cfg.shovelHoldSec) + " seconds, then swings back STOWED.");
                l.add("Keep fingers away from it. Push it gently while it is out: it must hold firmly, not flop. You say if it did.");
                l.add(startOrSkip("to move it"));
                break;
            case PINPOINT:
                l.add("The Pinpoint works out where the robot is (its pose) from two small tracking wheels and a gyro.");
                l.add("Take the robot OFF the blocks and put it on the floor with room in front of it. The motors will not move:"
                        + " you move the robot by hand.");
                l.add("Part 1: push it straight forward about " + f0(cfg.pushDistanceIn) + " inches (a ruler, or half a floor tile).");
                l.add("Part 2: turn it on the spot a quarter turn (" + f0(cfg.turnDeg) + " degrees) counter-clockwise: the front swings to the left.");
                l.add(startOrSkip("to start"));
                break;
            case LIMELIGHT:
                l.add("The Limelight is the smart camera that finds AprilTags (black-and-white squares with a number).");
                l.add("First the camera is watched for " + f1(cfg.limelightCheckSec) + " seconds: is it connected, are new pictures"
                        + " arriving, is pipeline " + cfg.pipelineIndex + " (the AprilTag settings) running?");
                l.add("Then you hold a HIVE tag (number " + cfg.tagIdMin + " to " + cfg.tagIdMax + ") flat in front of the camera,"
                        + " which faces the BACK of the robot, about an arm's length away.");
                l.add("The robot will not move.");
                l.add(startOrSkip("to start"));
                break;
            case GAMEPAD:
                l.add("This shows which gamepad buttons the robot sees, so you can check them against the labels on the controller.");
                l.add("Press every button and both triggers once. Each one is marked SEEN. When all are seen the step passes by itself.");
                l.add("To finish early press the " + b(cfg.gamepadFinish) + ". The robot will not move.");
                l.add(startOrSkip("to start"));
                break;
            default:
                break;
        }
    }

    private void running(List<String> l, double now) {
        double elapsed = now - runStart;
        String stop = "Press " + b(cfg.no) + " to stop it at once.";
        switch (step) {
            case DRIVE_WHEELS:
                l.add("Spinning the " + RobotCheckText.wheel(trial) + " wheel now (" + f1(elapsed) + " of " + f1(cfg.driveSec) + " seconds).");
                l.add("Watch it: does the top of the wheel move toward the FRONT?");
                l.add(stop);
                break;
            case INTAKE:
                l.add("Spinning the " + RobotCheckJudge.intakePartName(trial) + " now (" + f1(elapsed) + " of " + f1(cfg.intakeSec) + " seconds).");
                l.add("Watch it: does it pull inward, toward the inside of the robot?");
                l.add(stop);
                break;
            case FEEDER:
                l.add(elapsed < cfg.feederForwardSec
                        ? "The feeder is turning FORWARD (toward the flywheel)."
                        : "The feeder is turning BACKWARD.");
                l.add(stop);
                break;
            case GATE:
                if (!gateArm.commandedOpen()) {
                    l.add("The gate arm is CLOSED again (" + f0(cfg.gateClosedAboveLeftDeg) + " degrees up from straight left).");
                } else if (gateArm.fullyOpen()) {
                    l.add("The gate arm is OPEN (" + f0(cfg.gateOpenAboveLeftDeg) + " degrees up from straight left).");
                } else {
                    l.add("The gate arm is swinging OPEN.");
                }
                l.add(stop);
                break;
            case SHOVEL:
                if (elapsed >= shovelOutPhaseSec()) {
                    l.add("The shovel is STOWED again.");
                } else if (elapsed >= cfg.shovelExtendSec) {
                    l.add("The shovel is OUT and holding (" + f1(elapsed - cfg.shovelExtendSec) + " of " + f1(cfg.shovelHoldSec)
                            + " seconds). It must not flop.");
                } else {
                    l.add("The shovel is swinging OUT FORWARD over the front.");
                }
                l.add(stop);
                break;
            case FLYWHEEL:
                l.add("The flywheel is spinning up. Speed now: " + f0(flyLast) + " ticks per second.");
                l.add("Goal: between " + f0(judge.flywheelLowerTps()) + " and " + f0(judge.flywheelUpperTps()) + " ticks per second.");
                l.add("Time: " + f1(elapsed) + " of " + f1(cfg.flywheelTimeoutSec) + " seconds.");
                l.add(stop);
                break;
            default:
                break;
        }
    }

    private void asking(List<String> l) {
        switch (step) {
            case DRIVE_WHEELS:
                l.add("Did the " + RobotCheckText.wheel(trial) + " wheel turn FORWARD (the top of the wheel moved toward the FRONT of the robot)?");
                break;
            case INTAKE:
                l.add("Did the " + RobotCheckJudge.intakePartName(trial) + " pull INWARD, toward the inside of the robot?");
                break;
            case GATE:
                l.add("Did the gate arm swing OPEN and then back CLOSED?");
                break;
            case SHOVEL:
                l.add("Did the shovel swing FORWARD over the front, hold out firmly, then swing back STOWED?");
                break;
            default:
                l.add("Did the feeder turn forward (pushing toward the flywheel) and then turn back?");
                break;
        }
        l.add(b(cfg.yes) + " = yes.   " + b(cfg.no) + " = no (or you did not see it).");
        l.add(b(cfg.repeat) + " = do it again.   " + b(cfg.skip) + " = skip this step.");
    }

    private void waiting(List<String> l, Inputs in, double now) {
        switch (step) {
            case PINPOINT:
                waitingPinpoint(l, in);
                break;
            case LIMELIGHT:
                waitingLimelight(l, in, now);
                break;
            default:
                waitingGamepad(l, in, now);
                break;
        }
    }

    private void waitingPinpoint(List<String> l, Inputs in) {
        if (in.poseAvailable) {
            l.add("Pose now: x " + f1(in.poseXIn) + " inches, y " + f1(in.poseYIn) + " inches, heading "
                    + f0(Math.toDegrees(in.poseHeadingRad)) + " degrees.");
        } else {
            l.add("No pose: the Pinpoint did not start" + (in.poseProblem == null || in.poseProblem.isEmpty() ? "." : " (" + in.poseProblem + ")."));
        }
        if (in.pinpointStatus != null && !in.pinpointStatus.isEmpty()) {
            l.add("Pinpoint status: " + in.pinpointStatus + ".");
        }
        if (part == 0) {
            l.add("Part 1 of 2: push the robot straight forward about " + f0(cfg.pushDistanceIn) + " inches.");
            l.add("So far: forward " + f1(forwardSince(in)) + " inches, sideways " + f1(leftSince(in)) + " inches (left is positive).");
        } else {
            l.add("Part 2 of 2: turn the robot on the spot a quarter turn (" + f0(cfg.turnDeg) + " degrees) counter-clockwise.");
            l.add("So far: turned " + f0(turnedDegSince(in)) + " degrees (counter-clockwise is positive), position moved "
                    + f1(movedSince(in)) + " inches.");
        }
        l.add("Let go of the robot, then press " + b(cfg.yes) + ".");
        l.add(b(cfg.no) + " = nothing changes / a problem.   " + b(cfg.skip) + " = skip this step.");
    }

    private void waitingLimelight(List<String> l, Inputs in, double now) {
        if (part == 0) {
            l.add("Checking the camera for " + f1(cfg.limelightCheckSec) + " seconds...");
            l.add("Connected: " + (in.visionConnected ? "yes" : "no") + ".   New pictures so far: " + (in.visionFrames - framesAtStart) + ".");
            l.add(b(cfg.skip) + " = skip this step.");
            return;
        }
        l.add("The camera is connected, sending pictures, and running pipeline " + cfg.pipelineIndex + ".");
        l.add("Now hold a HIVE tag (number " + cfg.tagIdMin + " to " + cfg.tagIdMax + ") flat in front of the camera, about an arm's length away.");
        if (in.frame != null && !in.frame.tags.isEmpty()) {
            TagObservation t = in.frame.tags.get(0);
            l.add("The camera sees tag " + t.id + ": tx " + f1(t.txDeg) + " degrees, ty " + f1(t.tyDeg) + " degrees.");
        } else {
            l.add("The camera sees no tag yet.");
        }
        l.add("Time left: " + f0(Math.max(0.0, cfg.limelightTagTimeoutSec - (now - runStart))) + " seconds.");
        l.add(b(cfg.no) + " = I cannot get it to see a tag.   " + b(cfg.skip) + " = skip this step.");
    }

    private void waitingGamepad(List<String> l, Inputs in, double now) {
        List<String> holding = new ArrayList<String>();
        for (Button x : in.buttons) {
            holding.add(b(x));
        }
        if (in.leftTrigger) {
            holding.add("left trigger (LT)");
        }
        if (in.rightTrigger) {
            holding.add("right trigger (RT)");
        }
        l.add("Pressing now: " + (holding.isEmpty() ? "nothing" : RobotCheckText.join(holding, ", ")) + ".");
        List<String> notSeen = gamepadNotSeen();
        l.add("SEEN " + (gamepadTotal() - notSeen.size()) + " of " + gamepadTotal() + ".");
        l.add("NOT YET: " + (notSeen.isEmpty() ? "none" : RobotCheckText.join(notSeen, ", ")) + ".");
        if (in.gamepadType != null && !in.gamepadType.isEmpty()) {
            l.add("The Driver Station says this controller is: " + in.gamepadType + ".");
        }
        l.add("Press the " + b(cfg.gamepadFinish) + " to finish early. Time left: "
                + f0(Math.max(0.0, cfg.gamepadTimeoutSec - (now - runStart))) + " seconds.");
    }

    private void result(List<String> l) {
        Judgement j = results[step.ordinal()];
        l.add("Result: " + j.verdict + ".");
        l.addAll(RobotCheckText.lines(j.detail));
        if (!j.advice.isEmpty()) {
            l.add("What to do: " + j.advice);
        }
        StepId next = StepId.values()[step.ordinal() + 1];
        l.add("Press " + b(cfg.yes) + " for " + (next == StepId.SUMMARY ? "the summary" : "the next step")
                + ", or " + b(cfg.repeat) + " to do this step again.");
    }

    private static String firstLine(String text) {
        List<String> lines = RobotCheckText.lines(text);
        return lines.isEmpty() ? "" : lines.get(0);
    }

    /** The whole summary before it is cut into pages: counts, the verdict, the steps that need attention, then the passes. */
    private List<String> summaryAll() {
        List<String> all = new ArrayList<String>();
        all.add("RESULT: " + count(Verdict.PASS) + " PASS, " + count(Verdict.WARN) + " WARN, " + count(Verdict.FAIL) + " FAIL, "
                + count(Verdict.SKIPPED) + " SKIPPED. This list stays until you press STOP.");
        if (count(Verdict.FAIL) > 0) {
            all.add("NOT READY: fix every FAIL below, then run this check again.");
        } else if (count(Verdict.SKIPPED) > 0 || count(Verdict.NOT_RUN) > 0) {
            all.add("NOT FULLY CHECKED: you skipped " + (count(Verdict.SKIPPED) + count(Verdict.NOT_RUN))
                    + " step(s). Run this check again without skipping before a match.");
        } else {
            all.add("All clear: you can run the TeleOp");
            if (count(Verdict.WARN) > 0) {
                all.add("Warnings are not failures, but read them first.");
            }
        }
        // Problems first (the team must act on them), each with its one thing to do; passes last.
        Verdict[] order = {Verdict.FAIL, Verdict.WARN, Verdict.SKIPPED, Verdict.NOT_RUN, Verdict.PASS};
        for (Verdict wanted : order) {
            for (StepId id : StepId.values()) {
                if (id == StepId.SUMMARY || verdict(id) != wanted) {
                    continue;
                }
                all.add((wanted == Verdict.NOT_RUN ? "NOT RUN" : wanted.name()) + "  " + id.title + " - " + firstLine(detail(id)));
                if (wanted != Verdict.PASS && !advice(id).isEmpty()) {
                    all.add("    To do: " + advice(id));
                }
            }
        }
        return all;
    }

    private void summary(List<String> l) {
        List<String> all = summaryAll();
        int perPage = cfg.summaryLinesPerPage;
        if (all.size() <= perPage) {
            scroll = 0;
            l.addAll(all);
            return;
        }
        // Too long for one screen: show a window of it, one line left for the "more" hint.
        int window = perPage - 1;
        scroll = Math.max(0, Math.min(scroll, all.size() - window));
        l.addAll(all.subList(scroll, scroll + window));
        l.add("Lines " + (scroll + 1) + " to " + (scroll + window) + " of " + all.size() + ": " + b(cfg.scrollDown) + " for more, "
                + b(cfg.scrollUp) + " to go back.");
    }
}
