package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.kinetic.Kinetic;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.ConstantsCheck;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.hardware.GamepadButtons;
import org.firstinspires.ftc.teamcode.logic.driving.ImuReadGuard;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.shooting.ManualRules;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * "Manual TeleOp": simple BACKUP OpMode (the competition TeleOp is BioBuzzRobot). The driver aims and shoots by hand (no odometry, camera or auto-shoot). Field-centric drive.
 * Left stick drives, right stick turns, right trigger = SHOOT, right bumper = INTAKE, left trigger = shovel out + INTAKE. All buttons:
 * {@code Controls}.
 */
@TeleOp(name = "Manual TeleOp", group = "3 Backup")
public class ManualTeleOp extends OpMode {
    private MecanumDrive drive;
    private ManualMechanisms mechanisms;
    // The FLOWER shovel: held STOWED from INIT, out while the shovel button is held (does nothing if the servo is missing).
    private Shovel shovel;
    // Whole constants check, shown on the screen at INIT only.
    private ConstantsCheck.Report fullReport;
    // Warnings of the Manual TeleOp check (for example the RT feed gate): this OpMode still runs, shown at INIT.
    private List<String> manualWarnings;

    // Flywheel shooting speed (ticks/s); Controls.SPEED_UP/DOWN/RESET_BUTTON change it.
    private double shootTps = normalShootTps();
    // True = field-centric drive, false = robot-centric.
    private boolean fieldCentric = BioBuzzConstants.Driving.FIELD_CENTRIC_START;
    // Gyro heading (rad), read once per loop.
    private double headingRad;
    // Pitch and roll (rad) from the same IMU read; near zero on a level floor.
    private double pitchRad;
    private double rollRad;
    // False if the IMU did not start: field-centric drive is off and the screen says so.
    private boolean imuOk = true;
    // Last good heading and failed reads (a failed read keeps the last good heading). Too many in a row = IMU LOST: robot-centric.
    // Enough good reads in a row end IMU LOST (see readOrientation).
    private final ImuReadGuard imuGuard = new ImuReadGuard(BioBuzzConstants.Driving.IMU_LOST_AFTER_FAILED_READS,
            BioBuzzConstants.Driving.IMU_BACK_AFTER_GOOD_READS, Math.toRadians(BioBuzzConstants.Driving.IMU_BACK_MAX_JUMP_DEG));
    // Drive mode just before IMU LOST: true = it goes back to field-centric when the IMU comes back without a jump.
    private boolean fieldCentricBeforeLoss;
    // getRuntime time (s) when the heading reset button was first held; NaN = not held. Done = fired for this hold.
    private double headingResetHeldSince = Double.NaN;
    private boolean headingResetDone;
    // True once the button zeroed the heading this run; the screen warns until then (field-centric only).
    private boolean headingZeroed;
    // One per button and gamepad, so a press counts once.
    private final ButtonPress modeOn1 = new ButtonPress();
    private final ButtonPress fasterOn1 = new ButtonPress();
    private final ButtonPress fasterOn2 = new ButtonPress();
    private final ButtonPress slowerOn1 = new ButtonPress();
    private final ButtonPress slowerOn2 = new ButtonPress();
    private final ButtonPress normalOn1 = new ButtonPress();
    private final ButtonPress normalOn2 = new ButtonPress();

    // True if the gate servo is not in the robot configuration (INIT warns).
    private boolean gateMissing;

    /** INIT: checks the constants and finds the hardware. */
    @Override
    public void init() {
        // Fail early with a message that names the wrong setting.
        ConstantsCheck.Report manual = ConstantsCheck.runManual();
        if (!manual.ok()) {
            throw new IllegalStateException("The manual-control settings (BioBuzzConstants, Controls) have errors: " + manual.errors);
        }
        manualWarnings = manual.warnings;
        // The other constants are checked for the screen only.
        fullReport = ConstantsCheck.run();
        // run() repeats the Manual checks (as warnings, BioBuzzRobot stops on them); they show once, as Manual warnings.
        fullReport.errors.removeAll(manualWarnings);
        fullReport.warnings.removeAll(manualWarnings);
        // Bulk caching: the hub sends all readings in one batch.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        Launcher launcher = new Launcher();
        launcher.init(hardwareMap);
        Intake intake = new Intake();
        intake.init(hardwareMap);
        shovel = new Shovel();
        shovel.init(hardwareMap);              // STOWED and held from INIT on
        mechanisms = new ManualMechanisms(launcher, intake);
        gateMissing = !launcher.hasGate();
        // Kept local until init() works, so stop() never meets a half-built drive.
        MecanumDrive mecanum = new MecanumDrive();
        mecanum.init(hardwareMap);
        drive = mecanum;
        imuOk = mecanum.imuOk();
        if (!imuOk) {
            fieldCentric = false;          // without the IMU only robot-centric drive can work
        }
        // Laptop dashboard status line: sent once here, never built every loop.
        if (!imuOk) {
            DashboardHooks.status("warn", "No IMU: robot-centric only");
        } else if (!manualWarnings.isEmpty()) {
            DashboardHooks.status("warn", manualWarnings.size() + " Manual TeleOp warnings: see DS");
        } else if (!fullReport.errors.isEmpty()) {
            DashboardHooks.status("error", fullReport.errors.size() + " constant errors: see DS");
        } else if (!fullReport.warnings.isEmpty()) {
            DashboardHooks.status("warn", fullReport.warnings.size() + " constant warnings: see DS");
        } else {
            DashboardHooks.status("ok", "Ready");
        }
    }

    /** While waiting for PLAY: shows the checks and the buttons. */
    @Override
    public void init_loop() {
        DashboardHooks.loopTick();             // laptop dashboard loop time (ms)
        telemetry.addLine("Manual TeleOp ready. Press PLAY.");
        if (gateMissing) {
            telemetry.addLine("NO GATE SERVO: add a \"Servo\" named \"" + HardwareNames.GATE + "\" on Control Hub servo port 4 (shooting still works).");
        }
        if (!shovel.present()) {
            telemetry.addLine("NO SHOVEL SERVO: add a \"Servo\" named \"" + HardwareNames.SHOVEL + "\" on Control Hub servo port 3 (driving and shooting still work).");
        }
        if (kineticLinkOn()) {
            telemetry.addLine(DiagnosticsSettings.KINETIC_LINK_ON_LINE);
        }
        if (!manualWarnings.isEmpty()) {
            telemetry.addData("Manual TeleOp WARNINGS (it still runs)", manualWarnings);
        }
        if (!fullReport.warnings.isEmpty()) {
            telemetry.addData("Constants WARNINGS", fullReport.warnings);
        }
        if (!fullReport.errors.isEmpty()) {
            telemetry.addData("Other constants problems (not used by this OpMode)", fullReport.errors);
        }
        telemetry.addData("Placeholders still to measure", fullReport.placeholders.size() + ": " + fullReport.placeholders);
        // Before PLAY: hold the heading reset button while the robot faces forward.
        readOrientation();
        handleHeadingReset();
        sendHeading();
        showOrientation();
        showButtons();
    }

    /** PLAY: a button already held now does not count as a press until it is let go. */
    @Override
    public void start() {
        modeOn1.pressed(GamepadButtons.pressed(gamepad1, Controls.DRIVE_MODE_BUTTON));
        pressedOnEither(fasterOn1, fasterOn2, Controls.SPEED_UP_BUTTON);
        pressedOnEither(slowerOn1, slowerOn2, Controls.SPEED_DOWN_BUTTON);
        pressedOnEither(normalOn1, normalOn2, Controls.SPEED_RESET_BUTTON);
    }

    /** After PLAY, many times a second: read the sticks and buttons, drive, shoot. */
    @Override
    public void loop() {
        DashboardHooks.loopTick();             // laptop dashboard loop time (ms)
        boolean slow = pressedAny(Controls.SLOW_MODE_BUTTON);
        double scale = slow ? BioBuzzConstants.Driving.SLOW_MODE_SCALE : 1.0;
        readOrientation();
        handleHeadingReset();
        sendHeading();
        // Mode button: field-centric or robot-centric. One buzz = field-centric, two blips = robot-centric. No IMU = robot-centric only.
        if (modeOn1.pressed(GamepadButtons.pressed(gamepad1, Controls.DRIVE_MODE_BUTTON))) {
            if (!imuOk || imuGuard.lost()) {
                gamepad1.rumble(Controls.RUMBLE_FAULT_MS);          // refused: no IMU or IMU lost
            } else {
                fieldCentric = !fieldCentric;
                if (fieldCentric) {
                    gamepad1.rumble(Controls.RUMBLE_STARTED_MS);
                } else {
                    gamepad1.rumbleBlips(Controls.RUMBLE_DONE_BLIPS);
                }
            }
        }
        if (fieldCentric) {
            // The sticks mean field directions (see MecanumDriveFieldCentricTest).
            drive.driveFieldCentricFromSticks(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, scale, headingRad);
        } else {
            drive.driveRobotCentricFromSticks(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, scale);
        }

        // Shooting speed: each press on either gamepad counts once.
        boolean faster = pressedOnEither(fasterOn1, fasterOn2, Controls.SPEED_UP_BUTTON);
        boolean slower = pressedOnEither(slowerOn1, slowerOn2, Controls.SPEED_DOWN_BUTTON);
        boolean normal = pressedOnEither(normalOn1, normalOn2, Controls.SPEED_RESET_BUTTON);
        if (faster) {
            shootTps = trimmedShootTps(1);
        }
        if (slower) {
            shootTps = trimmedShootTps(-1);
        }
        if (normal) {
            shootTps = normalShootTps();
        }

        // Shovel button held: the shovel is out and the intake runs (jam and reverse buttons still win over the intake).
        boolean shovelOut = pressedAny(Controls.SHOVEL_BUTTON);
        shovel.setExtended(shovelOut);
        // Shooter and intake (rules in ManualMechanisms).
        mechanisms.update(gamepad1, gamepad2, shootTps, shovelOut, Controls.MANUAL_SHOOT_BUTTON);

        report(slow);
    }

    /** STOP: everything off, the flywheel brakes, the shovel stows. */
    @Override
    public void stop() {
        if (shovel != null) {
            shovel.stow();
        }
        if (mechanisms != null) {
            mechanisms.stop();
        }
        if (drive != null) {
            drive.drive(0.0, 0.0, 0.0);
        }
    }

    /**
     * Hold the heading reset button ({@code Driving.HEADING_RESET_HOLD_SEC}) while the robot faces forward to zero the heading.
     * Two blips confirm.
     */
    private void handleHeadingReset() {
        if (!imuOk) {
            return;
        }
        if (!GamepadButtons.pressed(gamepad1, Controls.HEADING_RESET_BUTTON)) {
            headingResetHeldSince = Double.NaN;
            headingResetDone = false;
            return;
        }
        double now = getRuntime();
        if (Double.isNaN(headingResetHeldSince)) {
            headingResetHeldSince = now;
        }
        if (!headingResetDone && now - headingResetHeldSince >= BioBuzzConstants.Driving.HEADING_RESET_HOLD_SEC) {
            drive.resetHeading();
            headingRad = 0.0;
            imuGuard.zeroed();
            headingResetDone = true;
            headingZeroed = true;
            gamepad1.rumbleBlips(Controls.RUMBLE_DONE_BLIPS);
        }
    }

    /**
     * Reads heading, pitch and roll (rad) from the IMU. A failed read (throws, or NaN) keeps the last good heading.
     * Too many failed reads in a row: IMU LOST, drive switches to robot-centric with a long rumble.
     * Enough good reads in a row: the IMU is back (see the end of this method).
     */
    private void readOrientation() {
        double[] o;
        try {
            o = drive.orientationRad();
        } catch (RuntimeException e) {
            o = null;
        }
        boolean wasLost = imuGuard.lost();
        boolean good = imuGuard.read(o == null ? Double.NaN : o[0]);
        headingRad = imuGuard.headingRad();
        if (good) {
            pitchRad = o[1];
            rollRad = o[2];
        } else if (imuGuard.failures() == 1) {
            DashboardHooks.status("warn", "IMU read failed: heading kept at the last good value");   // once, on the first failure
        }
        if (imuOk && !wasLost && imuGuard.lost()) {
            fieldCentricBeforeLoss = fieldCentric;
            fieldCentric = false;          // a frozen heading would drive the wrong way
            gamepad1.rumble(Controls.RUMBLE_FAULT_MS);
            DashboardHooks.status("warn", "IMU LOST: robot-centric only");
        }
        // IMU back: the mode button works again. Back to field-centric only if it was on and the heading did not jump.
        if (imuOk && imuGuard.justBack()) {
            if (imuGuard.backToFieldCentric(fieldCentricBeforeLoss)) {
                fieldCentric = true;
                gamepad1.rumble(Controls.RUMBLE_STARTED_MS);
                DashboardHooks.status("ok", "IMU back: field-centric again");
            } else if (imuGuard.jumped()) {
                gamepad1.rumble(Controls.RUMBLE_FAULT_MS);
                DashboardHooks.status("warn", "IMU back, heading jumped: zero it");
            } else {
                DashboardHooks.status("ok", "IMU back: field-centric allowed");
            }
        }
    }

    /** The IMU heading (from the driver's zero) on the laptop dashboard. Nothing without an IMU. */
    private void sendHeading() {
        if (imuOk) {
            DashboardHooks.heading(headingRad);
        }
    }

    /** True while Kinetic competition mode is OFF (the laptop link is on). False if Kinetic cannot answer. */
    private static boolean kineticLinkOn() {
        try {
            return !Kinetic.isCompetitionMode();
        } catch (Throwable ignored) {
            return false;
        }
    }

    /** Shows the heading, pitch and roll lines and the IMU warnings. */
    private void showOrientation() {
        telemetry.addData("Heading / pitch / roll (deg)", String.format("%.0f / %.0f / %.0f   (turning left makes the heading bigger)",
                Math.toDegrees(headingRad), Math.toDegrees(pitchRad), Math.toDegrees(rollRad)));
        if (!imuOk) {
            telemetry.addLine("IMU FAILED: field-centric drive is OFF. The robot drives robot-centric only. Tell a mentor.");
        }
        String zeroWarning = HeadingStatus.warning(imuOk, fieldCentric, headingZeroed,
                Controls.HEADING_RESET_BUTTON, BioBuzzConstants.Driving.HEADING_RESET_HOLD_SEC);
        if (zeroWarning != null) {
            telemetry.addLine(zeroWarning);
        }
        if (imuOk && imuGuard.lost()) {
            telemetry.addLine("IMU LOST: robot-centric drive only until the IMU answers again. Tell a mentor.");
        } else if (imuOk && imuGuard.jumped()) {
            telemetry.addLine("IMU came back: hold " + Controls.HEADING_RESET_BUTTON.label() + " to zero, then "
                    + Controls.DRIVE_MODE_BUTTON.label());
        }
        if (imuGuard.failures() > 0) {
            telemetry.addData("IMU read failures", imuGuard.failures());
        }
    }

    private boolean pressedAny(Button b) {
        return GamepadButtons.pressed(gamepad1, b) || GamepadButtons.pressed(gamepad2, b);
    }

    /** True on a new press of {@code b} on either gamepad. Both edge trackers update every call (plain |, not ||). */
    private boolean pressedOnEither(ButtonPress on1, ButtonPress on2, Button b) {
        return on1.pressed(GamepadButtons.pressed(gamepad1, b)) | on2.pressed(GamepadButtons.pressed(gamepad2, b));
    }

    /** The normal shooting speed (ticks/s): MANUAL_TARGET_TPS kept between MANUAL_SPEED_MIN_TPS and MANUAL_SPEED_MAX_TPS. */
    private static double normalShootTps() {
        return ManualRules.normalShootSpeed(BioBuzzConstants.Shooter.MANUAL_TARGET_TPS,
                BioBuzzConstants.Shooter.MANUAL_SPEED_MIN_TPS, BioBuzzConstants.Shooter.MANUAL_SPEED_MAX_TPS);
    }

    /** The shooting speed one step faster (+1) or slower (-1), kept between MANUAL_SPEED_MIN_TPS and MANUAL_SPEED_MAX_TPS. */
    private double trimmedShootTps(int direction) {
        return ManualRules.trimShootSpeed(shootTps, direction, BioBuzzConstants.Shooter.MANUAL_SPEED_STEP_TPS,
                BioBuzzConstants.Shooter.MANUAL_SPEED_MIN_TPS, BioBuzzConstants.Shooter.MANUAL_SPEED_MAX_TPS);
    }

    /** The Driver Station screen while driving: shooter state and shooting speed. */
    private void report(boolean slow) {
        String doing;
        if (mechanisms.unjammingIndexer() || mechanisms.unjammingShooter()) {
            doing = "CLEARING A JAM: " + (mechanisms.unjammingIndexer() ? "indexer BACKWARD (slow)  " : "")
                    + (mechanisms.unjammingShooter() ? "shooter wheel BACKWARD (slow)" : "");
        } else if (mechanisms.shooting()) {
            doing = mechanisms.feeding() ? "SHOOTING (feeding)" : "SHOOTING: wheel spinning up";
        } else if (mechanisms.intaking()) {
            doing = "INTAKE";
        } else {
            doing = "idle";
        }
        if (mechanisms.reversingRoller()) {
            doing += "   REVERSING: intake roller";
        }
        if (shovel.extended()) {
            doing += "   SHOVEL OUT";
        }
        telemetry.addData("Now", doing);
        telemetry.addData("Shoot speed", String.format("%.0f ticks per second  (flywheel now %.0f, feeds above %.0f)", shootTps,
                mechanisms.flywheelTps(), ManualMechanisms.feedAboveTps(shootTps)));
        telemetry.addData("Drive", (fieldCentric ? "FIELD-CENTRIC" : "robot-centric") + (slow ? ", SLOW MODE" : ""));
        showOrientation();
        showButtons();
    }

    // Button names come from the settings, so the text stays right if a button is changed.
    private void showButtons() {
        telemetry.addLine("RIGHT TRIGGER (hold) = SHOOT   " + Controls.INTAKE_BUTTON.label() + " (hold) = INTAKE   "
                + Controls.SLOW_MODE_BUTTON.label() + " (hold) = slow drive");
        telemetry.addLine(Controls.SPEED_UP_BUTTON.label() + " / "
                + Controls.SPEED_DOWN_BUTTON.label() + " = shoot speed faster / slower   "
                + Controls.SPEED_RESET_BUTTON.label() + " = normal speed");
        telemetry.addLine(Controls.DRIVE_MODE_BUTTON.label() + " = switch field-centric / robot-centric   "
                + Controls.HEADING_RESET_BUTTON.label() + " (hold) = robot faces forward NOW (zero the heading)");
        telemetry.addLine("Reverse (hold): " + Controls.UNJAM_INDEXER_BUTTON.label()
                + " = indexer   " + Controls.UNJAM_SHOOTER_BUTTON.label()
                + " = shooter wheel   " + Controls.REVERSE_INTAKE_BUTTON.label() + " = intake roller");
        telemetry.addLine(Controls.SHOVEL_BUTTON.label() + " (hold) = shovel out + INTAKE at a FLOWER. Come EMPTY: at most 4 balls under control (G407).");
    }
}
