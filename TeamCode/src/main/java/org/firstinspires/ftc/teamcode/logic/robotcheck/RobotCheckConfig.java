package org.firstinspires.ftc.teamcode.logic.robotcheck;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Button;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.HardwareNames;

/**
 * Every number and button the Robot Check uses, copied from the config/ settings files so a test can use other values.
 * Speeds are in ticks/s (encoder counts per second); a fraction is 0 to 1. The robot always uses {@link #fromConstants()}.
 */
public final class RobotCheckConfig {
    // ---- buttons
    /** Yes / continue. */
    public Button yes;
    /** No / there is a problem (also stops a running motor at once). */
    public Button no;
    /** Skip the step (never the safety step). */
    public Button skip;
    /** Do this part again. */
    public Button repeat;
    /** Finishes the gamepad step early. */
    public Button gamepadFinish;
    /** Summary scroll buttons. */
    public Button scrollUp;
    public Button scrollDown;
    /** Buttons the gamepad step asks to press once (the two triggers are always checked too). */
    public Button[] gamepadButtons;
    /** Presses closer than this to a screen change are ignored (s). */
    public double lockoutSec;

    // ---- safety
    /** No power in any command may exceed this fraction (0 to 1). */
    public double powerLimit;

    // ---- battery (volts)
    public double batteryPassVolts;
    public double batteryFailVolts;

    // ---- drive wheels
    public double drivePower;
    public double driveSec;

    // ---- wheel and intake roller encoders (ticks per second, seconds)
    public double encoderSilentTps;
    public double encoderCheckAfterSec;

    // ---- Pinpoint (inches, degrees)
    public double pushDistanceIn;
    public double pushToleranceIn;
    public double pushSidewaysMaxIn;
    public double noMovementIn;
    public double turnDeg;
    public double turnToleranceDeg;
    public double noTurnDeg;
    public double turnDriftWarnIn;

    // ---- intake roller
    public double intakeMotorPower;
    public double intakeSec;

    // ---- flywheel (ticks per second; fractions of the target)
    public double flywheelTargetTps;
    public double flywheelTimeoutSec;
    public double flywheelNotTurningTps;
    public double atSpeedBelowFrac;
    public double atSpeedAboveFrac;
    public double atSpeedFloorTps;
    public double atSpeedRiseSec;
    public double atSpeedFallSec;

    // ---- feeder
    public double feederPower;
    public double feederForwardSec;
    public double feederReverseSec;
    /** Current {@code Shooter.FEEDER_INVERTED}, so the advice can say what to change it to. */
    public boolean feederInverted;

    // ---- gate arm (s; deg up from straight left)
    /** Time the arm needs to swing fully open ({@code Gate.OPEN_SEC}): the shooting logic waits this long too. */
    public double gateOpenSec;
    /** Time it stays fully open, then time it stays closed before the question. */
    public double gateHoldSec;
    public double gateClosedSec;
    /** Where the arm should be, for the screen: OPEN and CLOSED, in deg up from straight left. */
    public double gateOpenAboveLeftDeg;
    public double gateClosedAboveLeftDeg;

    // ---- shovel (s; deg from the hard stop)
    /** Time the shovel needs to swing fully out ({@code Shovel.EXTEND_SEC}). */
    public double shovelExtendSec;
    /** Time it stays fully out (it must hold), then time it stays stowed before the question. */
    public double shovelHoldSec;
    public double shovelStowedSec;
    /** Where the shovel should be when out, for the screen: deg from the hard stop toward the robot's right. */
    public double shovelExtendedDeg;

    // ---- Limelight
    public double limelightCheckSec;
    public int limelightMinNewFrames;
    public double limelightTagTimeoutSec;
    public int pipelineIndex;
    public int tagIdMin;
    public int tagIdMax;

    // ---- gamepad and summary
    public double gamepadTimeoutSec;
    public int summaryLinesPerPage;

    /** A Config with the real values from the config/ settings files. */
    public static RobotCheckConfig fromConstants() {
        RobotCheckConfig c = new RobotCheckConfig();
        c.yes = Controls.ROBOT_CHECK_YES_BUTTON;
        c.no = Controls.ROBOT_CHECK_NO_BUTTON;
        c.skip = Controls.ROBOT_CHECK_SKIP_BUTTON;
        c.repeat = Controls.ROBOT_CHECK_REPEAT_BUTTON;
        c.gamepadFinish = Controls.ROBOT_CHECK_GAMEPAD_FINISH_BUTTON;
        c.scrollUp = Controls.ROBOT_CHECK_SCROLL_UP_BUTTON;
        c.scrollDown = Controls.ROBOT_CHECK_SCROLL_DOWN_BUTTON;
        c.gamepadButtons = Controls.GAMEPAD_BUTTONS_TO_CHECK.clone();
        c.lockoutSec = DiagnosticsSettings.RobotCheck.BUTTON_LOCKOUT_SEC;
        c.powerLimit = DiagnosticsSettings.RobotCheck.POWER_LIMIT;
        c.batteryPassVolts = DiagnosticsSettings.RobotCheck.BATTERY_PASS_VOLTS;
        c.batteryFailVolts = DiagnosticsSettings.RobotCheck.BATTERY_FAIL_VOLTS;
        c.drivePower = DiagnosticsSettings.RobotCheck.DRIVE_TEST_POWER;
        c.driveSec = DiagnosticsSettings.RobotCheck.DRIVE_TEST_SEC;
        c.encoderSilentTps = DiagnosticsSettings.RobotCheck.ENCODER_SILENT_TPS;
        c.encoderCheckAfterSec = DiagnosticsSettings.RobotCheck.ENCODER_CHECK_AFTER_SEC;
        c.pushDistanceIn = DiagnosticsSettings.RobotCheck.PINPOINT_PUSH_DISTANCE_IN;
        c.pushToleranceIn = DiagnosticsSettings.RobotCheck.PINPOINT_PUSH_TOLERANCE_IN;
        c.pushSidewaysMaxIn = DiagnosticsSettings.RobotCheck.PINPOINT_PUSH_SIDEWAYS_MAX_IN;
        c.noMovementIn = DiagnosticsSettings.RobotCheck.PINPOINT_NO_MOVEMENT_IN;
        c.turnDeg = DiagnosticsSettings.RobotCheck.PINPOINT_TURN_DEG;
        c.turnToleranceDeg = DiagnosticsSettings.RobotCheck.PINPOINT_TURN_TOLERANCE_DEG;
        c.noTurnDeg = DiagnosticsSettings.RobotCheck.PINPOINT_NO_TURN_DEG;
        c.turnDriftWarnIn = DiagnosticsSettings.RobotCheck.PINPOINT_TURN_DRIFT_WARN_IN;
        c.intakeMotorPower = DiagnosticsSettings.RobotCheck.INTAKE_MOTOR_POWER;
        c.intakeSec = DiagnosticsSettings.RobotCheck.INTAKE_RUN_SEC;
        c.flywheelTargetTps = BioBuzzConstants.Shooter.MANUAL_TARGET_TPS;
        c.flywheelTimeoutSec = AutoAimSettings.AutoShoot.SPINUP_TIMEOUT_SEC;
        c.flywheelNotTurningTps = DiagnosticsSettings.RobotCheck.FLYWHEEL_NOT_TURNING_TPS;
        c.atSpeedBelowFrac = BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC;
        c.atSpeedAboveFrac = BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC;
        c.atSpeedFloorTps = BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS;
        c.atSpeedRiseSec = BioBuzzConstants.Shooter.AT_SPEED_RISE_SEC;
        c.atSpeedFallSec = BioBuzzConstants.Shooter.AT_SPEED_FALL_SEC;
        c.feederPower = DiagnosticsSettings.RobotCheck.FEEDER_TEST_POWER;
        c.feederForwardSec = DiagnosticsSettings.RobotCheck.FEEDER_FORWARD_SEC;
        c.feederReverseSec = DiagnosticsSettings.RobotCheck.FEEDER_REVERSE_SEC;
        c.feederInverted = BioBuzzConstants.Shooter.FEEDER_INVERTED;
        c.gateOpenSec = Math.max(0.0, BioBuzzConstants.Gate.OPEN_SEC);
        c.gateHoldSec = DiagnosticsSettings.RobotCheck.GATE_OPEN_HOLD_SEC;
        c.gateClosedSec = DiagnosticsSettings.RobotCheck.GATE_CLOSED_SEC;
        c.gateOpenAboveLeftDeg = BioBuzzConstants.Gate.openAboveLeftDeg();
        c.gateClosedAboveLeftDeg = BioBuzzConstants.Gate.closedAboveLeftDeg();
        c.shovelExtendSec = Math.max(0.0, BioBuzzConstants.Shovel.EXTEND_SEC);
        c.shovelHoldSec = DiagnosticsSettings.RobotCheck.SHOVEL_HOLD_SEC;
        c.shovelStowedSec = DiagnosticsSettings.RobotCheck.SHOVEL_STOWED_SEC;
        c.shovelExtendedDeg = BioBuzzConstants.Shovel.EXTENDED_DEG;
        c.limelightCheckSec = DiagnosticsSettings.RobotCheck.LIMELIGHT_CHECK_SEC;
        c.limelightMinNewFrames = DiagnosticsSettings.RobotCheck.LIMELIGHT_MIN_NEW_FRAMES;
        c.limelightTagTimeoutSec = DiagnosticsSettings.RobotCheck.LIMELIGHT_TAG_TIMEOUT_SEC;
        c.pipelineIndex = HardwareNames.PIPELINE_INDEX;
        c.tagIdMin = DiagnosticsSettings.RobotCheck.HIVE_TAG_ID_MIN;
        c.tagIdMax = DiagnosticsSettings.RobotCheck.HIVE_TAG_ID_MAX;
        c.gamepadTimeoutSec = DiagnosticsSettings.RobotCheck.GAMEPAD_TIMEOUT_SEC;
        c.summaryLinesPerPage = DiagnosticsSettings.RobotCheck.SUMMARY_LINES_PER_PAGE;
        return c;
    }

    /** One plain message per value that cannot work (empty list = fine); the OpMode then refuses to start the check. */
    public List<String> problems() {
        List<String> p = new ArrayList<String>();
        if (yes == null || no == null || skip == null || repeat == null || gamepadFinish == null
                || scrollUp == null || scrollDown == null || gamepadButtons == null) {
            p.add("RobotCheck: a button is missing in Controls (the ROBOT_CHECK_ buttons).");
            return p;
        }
        // The four answer buttons must differ, or one press would mean two things.
        Set<Button> answers = EnumSet.noneOf(Button.class);
        answers.add(yes);
        answers.add(no);
        answers.add(skip);
        answers.add(repeat);
        if (answers.size() != 4) {
            p.add("RobotCheck: YES_BUTTON, NO_BUTTON, SKIP_BUTTON and REPEAT_BUTTON must be four different buttons.");
        }
        if (answers.contains(gamepadFinish)) {
            p.add("RobotCheck: GAMEPAD_FINISH_BUTTON must not be the same as the yes / no / skip / repeat buttons.");
        }
        if (scrollUp == scrollDown) {
            p.add("RobotCheck: SCROLL_UP_BUTTON and SCROLL_DOWN_BUTTON must be different buttons.");
        }
        if (gamepadButtons.length == 0) {
            p.add("RobotCheck: GAMEPAD_BUTTONS_TO_CHECK is empty.");
        }
        for (Button b : gamepadButtons) {
            if (b == gamepadFinish) {
                p.add("RobotCheck: GAMEPAD_FINISH_BUTTON is also in GAMEPAD_BUTTONS_TO_CHECK, so the step could never ask for it.");
            }
        }
        if (lockoutSec < 0) {
            p.add("RobotCheck: BUTTON_LOCKOUT_SEC cannot be negative.");
        }
        if (powerLimit <= 0 || powerLimit > 1.0) {
            p.add("RobotCheck: POWER_LIMIT must be above 0 and at most 1.");
        }
        double[] powers = {drivePower, intakeMotorPower, feederPower};
        for (double power : powers) {
            if (power <= 0 || power > powerLimit) {
                p.add("RobotCheck: every test power (DRIVE_TEST_POWER, INTAKE_MOTOR_POWER, FEEDER_TEST_POWER)"
                        + " must be above 0 and not above POWER_LIMIT.");
                break;
            }
        }
        if (driveSec <= 0 || intakeSec <= 0 || feederForwardSec <= 0 || feederReverseSec <= 0
                || gateHoldSec <= 0 || gateClosedSec <= 0 || shovelHoldSec <= 0 || shovelStowedSec <= 0 || limelightCheckSec <= 0 || limelightTagTimeoutSec <= 0 || flywheelTimeoutSec <= 0
                || gamepadTimeoutSec <= 0) {
            p.add("RobotCheck: every time (seconds) must be above 0.");
        }
        if (!(encoderSilentTps > 0) || !(encoderCheckAfterSec >= 0) || encoderCheckAfterSec >= driveSec
                || encoderCheckAfterSec >= intakeSec) {
            p.add("RobotCheck: ENCODER_SILENT_TPS must be above 0, and ENCODER_CHECK_AFTER_SEC at least 0 and below DRIVE_TEST_SEC"
                    + " and INTAKE_RUN_SEC.");
        }
        if (batteryPassVolts <= 0 || batteryFailVolts <= 0 || batteryFailVolts >= batteryPassVolts) {
            p.add("RobotCheck: BATTERY_FAIL_VOLTS must be above 0 and below BATTERY_PASS_VOLTS.");
        }
        if (pushDistanceIn <= 0 || pushToleranceIn <= 0 || pushToleranceIn >= pushDistanceIn
                || pushSidewaysMaxIn <= 0 || noMovementIn <= 0 || noMovementIn >= pushDistanceIn - pushToleranceIn) {
            p.add("RobotCheck: the PINPOINT_PUSH_* and PINPOINT_NO_MOVEMENT_IN distances must be positive, the tolerance"
                    + " smaller than the push, and the 'nothing moved' distance smaller than the smallest good push.");
        }
        if (turnDeg <= 0 || turnToleranceDeg <= 0 || turnToleranceDeg >= turnDeg
                || noTurnDeg <= 0 || noTurnDeg >= turnDeg - turnToleranceDeg || turnDriftWarnIn <= 0) {
            p.add("RobotCheck: the PINPOINT_TURN_* angles and distances must be positive, the tolerance smaller than the"
                    + " turn, and the 'no turn' angle smaller than the smallest good turn.");
        }
        if (flywheelTargetTps <= 0 || flywheelNotTurningTps <= 0 || flywheelNotTurningTps >= flywheelTargetTps) {
            p.add("RobotCheck: the flywheel target must be above 0 and above FLYWHEEL_NOT_TURNING_TPS.");
        }
        if (limelightMinNewFrames < 1) {
            p.add("RobotCheck: LIMELIGHT_MIN_NEW_FRAMES must be at least 1.");
        }
        if (tagIdMin > tagIdMax) {
            p.add("RobotCheck: HIVE_TAG_ID_MIN must not be above HIVE_TAG_ID_MAX.");
        }
        if (summaryLinesPerPage < 4) {
            p.add("RobotCheck: SUMMARY_LINES_PER_PAGE must be at least 4.");
        }
        return p;
    }
}
