package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import java.util.ArrayList;
import java.util.List;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.hardware.LimelightVision;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheck;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckConfig;
import org.firstinspires.ftc.teamcode.logic.robotcheck.RobotCheckDevice;
import org.firstinspires.ftc.teamcode.logic.vision.CameraModel;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * "00 Robot Check": run it first on the real robot (robot on blocks). It tests each part step by step and ends with a PASS / FAIL list.
 * SAFETY: nothing moves until A (continue); tests are short and low power; B stops all motors at once. Y = skip a step, X = redo it.
 */
@TeleOp(name = "00 Robot Check", group = "1 Start here")
public class RobotCheckOpMode extends OpMode {
    // The settings (DiagnosticsSettings.RobotCheck) and any problems found in them.
    private RobotCheckConfig cfg;
    private List<String> configProblems = new ArrayList<String>();
    // The logic, and the readings we hand it every loop.
    private RobotCheck check;
    private final RobotCheck.Inputs in = new RobotCheck.Inputs();

    // ---- drive and odometry
    // The four wheel motors: front-left, back-left, front-right, back-right (null = not in the configuration).
    private final DcMotor[] wheels = new DcMotor[RobotCheckDevice.WHEELS.length];
    // Which drive the TeleOp would use, and why Pedro could not start (empty if it did).
    private RobotCheck.DriveKind driveKind = RobotCheck.DriveKind.PEDRO;
    private String driveNote = "";
    // Reads the Pinpoint through Pedro's settings (pedro/Constants.java); null if it could not be created.
    private PinpointLocalizer localizer;
    // The Pinpoint itself, only to read its status (e.g. "FAULT_X_POD_NOT_DETECTED").
    private GoBildaPinpointDriver pinpoint;

    // ---- mechanisms
    private DcMotor intakeMotor;
    // The real shooter class: sets up the flywheel speed control and the feeder direction; null if the flywheel or feeder is missing.
    private Launcher launcher;
    private CRServo feederServo;
    // Moves the gate arm with the Launcher's own open / close positions (Gate settings); null if there is no gate servo.
    private Launcher gateMover;
    // The FLOWER shovel, the real class (held STOWED from INIT, Shovel settings); does nothing if there is no shovel servo.
    private final Shovel shovel = new Shovel();

    // ---- camera
    private LimelightVision vision;

    // System.nanoTime() (ns) at PLAY.
    private long startNanos;
    // Set if the loop threw an error: the text shown until STOP.
    private String faultText;

    // ------------------------------------------------------------------------------------------ INIT

    /** INIT: finds every device (a missing one is not an error), sets the parts up, leaves everything off. */
    @Override
    public void init() {
        DashboardHooks.tab(DashboardHooks.TAB_HEALTH);   // Kinetic laptop: open our "Health" tab
        cfg = RobotCheckConfig.fromConstants();
        configProblems = cfg.problems();
        check = new RobotCheck(cfg);

        // Bulk caching, as in the TeleOp: the hub sends all its readings in one batch.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // Which named devices are in the robot configuration? tryGet answers null instead of throwing.
        in.present.clear();
        for (RobotCheckDevice d : RobotCheckDevice.values()) {
            if (isInConfiguration(d)) {
                in.present.add(d);
            }
        }

        // Each part is set up on its own, so one problem never stops the others from being checked.
        setUpDrive();
        setUpMechanisms();
        setUpCamera();
        stopEverything();
    }

    /** True if the robot configuration has a device of the right type with this name. */
    private boolean isInConfiguration(RobotCheckDevice d) {
        try {
            switch (d.kind) {
                case MOTOR:
                    return hardwareMap.tryGet(DcMotor.class, d.configName) != null;
                case CONTINUOUS_SERVO:
                    return hardwareMap.tryGet(CRServo.class, d.configName) != null;
                case SERVO:
                    return hardwareMap.tryGet(Servo.class, d.configName) != null;
                case ODOMETRY_COMPUTER:
                    return hardwareMap.tryGet(GoBildaPinpointDriver.class, d.configName) != null;
                case IMU:
                    return hardwareMap.tryGet(IMU.class, d.configName) != null;
                default:
                    return hardwareMap.tryGet(Limelight3A.class, d.configName) != null;
            }
        } catch (RuntimeException e) {
            return false;
        }
    }

    /** Picks the drive like BioBuzzRobot (Pedro, else the backup MecanumDrive) and gives the wheels that drive's directions. */
    private void setUpDrive() {
        try {
            // Pedro builds its Pinpoint localizer from pedro/Constants.java (pod directions and offsets); it does not move the wheels.
            localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
            driveKind = RobotCheck.DriveKind.PEDRO;
        } catch (RuntimeException e) {
            localizer = null;
            driveKind = RobotCheck.DriveKind.LEGACY;
            driveNote = String.valueOf(e.getMessage());
        }
        try {
            pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);
        } catch (RuntimeException e) {
            pinpoint = null;
        }

        if (driveKind == RobotCheck.DriveKind.LEGACY) {
            // The backup drive sets its own motor directions in init(); calling it gives the wheels those.
            try {
                new MecanumDrive().init(hardwareMap);
            } catch (RuntimeException ignored) {
                // A missing motor or IMU: the check reports it in plain words.
            }
        }
        for (int i = 0; i < wheels.length; i++) {
            try {
                wheels[i] = hardwareMap.tryGet(DcMotor.class, RobotCheckDevice.WHEELS[i].configName);
            } catch (RuntimeException e) {
                wheels[i] = null;
            }
            if (wheels[i] != null) {
                // Brake at zero power, so a wheel stops at once at the end of its test.
                wheels[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                if (driveKind == RobotCheck.DriveKind.PEDRO) {
                    // Power is a plain fraction of full power; the direction is the one in pedro/Constants.java.
                    wheels[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
            }
        }
        if (driveKind == RobotCheck.DriveKind.PEDRO) {
            setWheelDirection(0, Constants.drivetrainConfig.frontLeftDirection.get());
            setWheelDirection(1, Constants.drivetrainConfig.backLeftDirection.get());
            setWheelDirection(2, Constants.drivetrainConfig.frontRightDirection.get());
            setWheelDirection(3, Constants.drivetrainConfig.backRightDirection.get());
        }
    }

    private void setWheelDirection(int wheel, DcMotor.Direction direction) {
        if (wheels[wheel] != null) {
            wheels[wheel].setDirection(direction);
        }
    }

    /** Sets up the shooter and the gate arm with the real Launcher class, the shovel with the real Shovel class, and finds the intake motor. */
    private void setUpMechanisms() {
        if (in.present.contains(RobotCheckDevice.FLYWHEEL) && in.present.contains(RobotCheckDevice.FEEDER)) {
            try {
                launcher = new Launcher();
                launcher.init(hardwareMap);
            } catch (RuntimeException e) {
                launcher = null;
            }
        }
        feederServo = tryServo(RobotCheckDevice.FEEDER);
        if (launcher == null && feederServo != null) {
            // Launcher.init normally sets this; without it, set it here so the feeder test still turns the right way.
            feederServo.setDirection(BioBuzzConstants.Shooter.FEEDER_INVERTED
                    ? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);
        }
        try {
            intakeMotor = hardwareMap.tryGet(DcMotor.class, RobotCheckDevice.INTAKE_MOTOR.configName);
        } catch (RuntimeException e) {
            intakeMotor = null;
        }
        if (intakeMotor != null) {
            // Set up by the real Intake class, so a direction set in Intake.java is the one this check tests.
            new Intake().configure(intakeMotor);
        }
        setUpGate();
        try {
            shovel.configure(hardwareMap.tryGet(Servo.class, RobotCheckDevice.SHOVEL.configName));   // STOWED, held
        } catch (RuntimeException e) {
            shovel.configure(null);
        }
    }

    /** The gate arm: the Launcher already has it (closed at INIT); without a Launcher, one that only sets up the gate. */
    private void setUpGate() {
        if (!in.present.contains(RobotCheckDevice.GATE)) {
            return;
        }
        if (launcher != null && launcher.hasGate()) {
            gateMover = launcher;
            return;
        }
        try {
            Launcher gateOnly = new Launcher();
            gateOnly.configureGate(hardwareMap.tryGet(Servo.class, RobotCheckDevice.GATE.configName));   // closes it
            gateMover = gateOnly.hasGate() ? gateOnly : null;
        } catch (RuntimeException e) {
            gateMover = null;
        }
    }

    private CRServo tryServo(RobotCheckDevice d) {
        try {
            return hardwareMap.tryGet(CRServo.class, d.configName);
        } catch (RuntimeException e) {
            return null;
        }
    }

    /** Starts the Limelight like the TeleOp (AprilTag pipeline, polling). A missing camera is fine. */
    private void setUpCamera() {
        if (!in.present.contains(RobotCheckDevice.LIMELIGHT)) {
            return;
        }
        try {
            vision = new LimelightVision(hardwareMap, CameraModel.fromConstants());
            vision.start();
        } catch (RuntimeException e) {
            vision = null;
        }
    }

    /** INIT loop: tells the team what to do first. */
    @Override
    public void init_loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms) and the tab resend
        if (vision != null) {
            // Ask again for the AprilTag pipeline: the first ask fails while the Limelight is still starting (about 20 s).
            vision.maintainPipeline();
        }
        telemetry.addLine("00 ROBOT CHECK: a guided check of every robot part.");
        telemetry.addLine("1. Connect gamepad 1: press Menu (Start) and A on it. Gamepad 1 is now: " + gamepad1.type + ".");
        telemetry.addLine("2. Put the robot on blocks so all its wheels hang in the air.");
        telemetry.addLine("3. Press PLAY (the triangle) on the Driver Station. The first screen is the safety check.");
        telemetry.addLine("Drive in use: " + (driveKind == RobotCheck.DriveKind.PEDRO
                ? "Pedro with the Pinpoint (the same as BioBuzzRobot)." : "the BACKUP drive (Pedro could not start)."));
        for (String problem : configProblems) {
            telemetry.addLine("SETTINGS PROBLEM: " + problem);
        }
    }

    /** PLAY: starts the clock. Nothing moves yet. */
    @Override
    public void start() {
        startNanos = System.nanoTime();
        stopEverything();
    }

    // ------------------------------------------------------------------------------------------ LOOP

    /** PLAY loop: read the hardware, ask the logic, apply the motor commands, show the text. */
    @Override
    public void loop() {
        DashboardHooks.loopTick();            // laptop dashboard loop time (ms) and the tab resend
        boolean completed = false;
        try {
            if (!configProblems.isEmpty()) {
                // A typo in DiagnosticsSettings.RobotCheck: run nothing, say what it is.
                stopEverything();
                for (String problem : configProblems) {
                    telemetry.addLine("SETTINGS PROBLEM: " + problem);
                }
                telemetry.addLine("Fix it in DiagnosticsSettings.RobotCheck, or Revert it on Kinetic if it was saved there,"
                        + " then run the check again.");
            } else if (faultText != null) {
                showFault();
            } else {
                double now = (System.nanoTime() - startNanos) / 1.0e9;
                readHardware(now);
                RobotCheck.Outputs out = check.update(in);
                applyCommands(out.commands);
                telemetry.addLine(out.title);
                for (String line : out.lines) {
                    telemetry.addLine(line);
                }
            }
            completed = true;
        } catch (RuntimeException e) {
            // Anything unexpected: every motor off first, then say what happened.
            stopEverything();
            faultText = e.getClass().getSimpleName() + ": " + e.getMessage();
            showFault();
            completed = true;
        } finally {
            if (!completed) {
                stopEverything();
            }
        }
    }

    private void showFault() {
        stopEverything();
        telemetry.addLine("The check stopped because of an error. Every motor is off.");
        telemetry.addLine(faultText);
        telemetry.addLine("Press STOP on the Driver Station. Tell a mentor what this message says.");
    }

    /** Copies the gamepad and every sensor reading into the logic's inputs. */
    private void readHardware(double now) {
        in.nowSec = now;
        in.buttons.clear();
        for (Button b : Button.values()) {
            if (GamepadButtons.pressed(gamepad1, b)) {
                in.buttons.add(b);
            }
        }
        in.leftTrigger = gamepad1.left_trigger > BioBuzzConstants.Driving.TRIGGER_THRESHOLD;
        in.rightTrigger = gamepad1.right_trigger > BioBuzzConstants.Driving.TRIGGER_THRESHOLD;
        in.gamepadType = String.valueOf(gamepad1.type);

        in.driveKind = driveKind;
        in.driveNote = driveNote;
        in.batteryVolts = readBatteryVolts();
        readPose();
        in.flywheelTps = launcher != null ? launcher.velocity() : 0.0;
        for (int i = 0; i < wheels.length; i++) {
            in.wheelTps[i] = encoderTps(wheels[i]);
        }
        in.intakeMotorTps = encoderTps(intakeMotor);

        if (vision != null) {
            in.visionConnected = vision.connected();
            in.frame = vision.read(now);
            in.visionFrames = vision.framesSeen();
        } else {
            in.visionConnected = false;
            in.frame = null;
            in.visionFrames = 0;
        }
    }

    /** A motor's encoder speed (ticks/s); NaN if it is missing or cannot be read. */
    private static double encoderTps(DcMotor motor) {
        try {
            return motor instanceof DcMotorEx ? ((DcMotorEx) motor).getVelocity() : Double.NaN;
        } catch (RuntimeException e) {
            return Double.NaN;
        }
    }

    /** The lowest hub voltage, in volts (NaN if none can be read): the lowest is the one that matters. */
    private double readBatteryVolts() {
        double lowest = Double.NaN;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double volts = sensor.getVoltage();
            if (volts > 0.0 && (Double.isNaN(lowest) || volts < lowest)) {
                lowest = volts;
            }
        }
        return lowest;
    }

    /** Reads the Pinpoint pose through Pedro's localizer: x and y in inches, heading in radians. */
    private void readPose() {
        in.poseAvailable = false;
        if (localizer == null) {
            in.poseProblem = driveNote;
            return;
        }
        try {
            localizer.update();
            Pose pose = localizer.pose();
            in.poseXIn = pose.x();
            in.poseYIn = pose.y();
            in.poseHeadingRad = pose.heading();
            in.poseAvailable = true;
            in.poseProblem = "";
        } catch (RuntimeException e) {
            in.poseProblem = String.valueOf(e.getMessage());
        }
        in.pinpointStatus = "";
        if (pinpoint != null) {
            try {
                GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
                in.pinpointStatus = status == null ? "" : status.name();
            } catch (RuntimeException ignored) {
                // status stays ""
            }
        }
    }

    /** Applies EVERY command every loop, so a zero really switches that part off. */
    private void applyCommands(RobotCheck.Commands c) {
        for (int i = 0; i < wheels.length; i++) {
            if (wheels[i] != null) {
                wheels[i].setPower(c.wheel == i ? c.wheelPower : 0.0);
            }
        }
        if (intakeMotor != null) {
            intakeMotor.setPower(c.intakeMotorPower);
        }
        if (launcher != null) {
            launcher.setTargetVelocity(c.flywheelTps);
        }
        if (feederServo != null) {
            feederServo.setPower(c.feederPower);
        }
        if (gateMover != null) {
            gateMover.setGateOpen(c.gateOpen);
        }
        shovel.setExtended(c.shovelExtended);
    }

    // ------------------------------------------------------------------------------------------ STOP

    /** STOP: everything off, camera stopped. */
    @Override
    public void stop() {
        stopEverything();
        if (vision != null) {
            vision.stop();
        }
    }

    /**
     * Switches off every motor and servo, closes the gate arm and stows the shovel (still held), each on its own so one problem never
     * leaves another running. Never throws.
     */
    private void stopEverything() {
        for (DcMotor wheel : wheels) {
            switchOff(wheel);
        }
        switchOff(intakeMotor);
        try {
            if (launcher != null) {
                launcher.stop();
            }
        } catch (RuntimeException ignored) {
            // keep switching the others off
        }
        switchOff(feederServo);
        try {
            if (gateMover != null) {
                gateMover.setGateOpen(false);   // CLOSED, as at INIT
            }
        } catch (RuntimeException ignored) {
            // keep switching the others off
        }
        try {
            shovel.stow();                      // STOWED, as at INIT
        } catch (RuntimeException ignored) {
            // nothing else left to switch off
        }
    }

    /** Sets one motor or servo to zero power; a missing one or an error is skipped. */
    private static void switchOff(DcMotorSimple device) {
        try {
            if (device != null) {
                device.setPower(0.0);
            }
        } catch (RuntimeException ignored) {
            // keep switching the others off
        }
    }
}
