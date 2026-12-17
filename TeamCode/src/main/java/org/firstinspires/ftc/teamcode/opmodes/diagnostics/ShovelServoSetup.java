package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import java.util.Locale;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;

/**
 * Measures the FLOWER shovel (servo "shovel", Control Hub servo port 3). No motors move.
 * The servo stays limp until the first button after PLAY.
 * A = STOWED, Y = EXTENDED, D-pad up / down = 1 deg, right / left = 10 deg (hold to repeat), LB = flip direction,
 * X = record ZERO (shovel just touching the hard stop), B = record EXTENDED (fully out).
 * The jog covers the servo's whole 300 deg both ways until ZERO is recorded, so a wrong direction or a wrong
 * STOP_SERVO_DEG can no longer pin the shovel against the hard stop. LB keeps the servo where it is.
 */
@TeleOp(name = "Shovel Servo Setup", group = "AutoShoot")
public class ShovelServoSetup extends OpMode {
    // D-pad steps (deg).
    private static final double SMALL_STEP_DEG = 1.0;
    private static final double BIG_STEP_DEG = 10.0;
    // Held D-pad right / left repeats every this long (s).
    private static final double REPEAT_SEC = 0.15;

    private Servo shovel;
    private final ButtonPress aPress = new ButtonPress();
    private final ButtonPress yPress = new ButtonPress();
    private final ButtonPress xPress = new ButtonPress();
    private final ButtonPress bPress = new ButtonPress();
    private final ButtonPress upPress = new ButtonPress();
    private final ButtonPress downPress = new ButtonPress();
    private final ButtonPress lbPress = new ButtonPress();
    // Last big step time (s).
    private double lastBigSec = -1.0;
    // Servo angle (deg, 0-300) counted from the servo's end that FORWARD_IS_HIGHER_POSITION calls 0; NaN = limp.
    private double servoDeg = Double.NaN;
    // Recorded hard stop and full extension (servo deg); NaN = not yet.
    private double zeroDeg = Double.NaN;
    private double extendedDeg = Double.NaN;
    // FORWARD_IS_HIGHER_POSITION at INIT: put back at STOP, so a flip here never changes the other OpModes
    private boolean forwardHigherAtInit;

    @Override
    public void init() {
        forwardHigherAtInit = BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION;
        shovel = hardwareMap.tryGet(Servo.class, HardwareNames.SHOVEL);
        if (shovel instanceof PwmControl) {
            // Position 0-1 = the servo's whole 300 deg.
            ((PwmControl) shovel).setPwmRange(new PwmControl.PwmRange(BioBuzzConstants.Shovel.PWM_MIN_US, BioBuzzConstants.Shovel.PWM_MAX_US));
        }
        show();
    }

    @Override
    public void init_loop() {
        show();
    }

    @Override
    public void loop() {
        if (aPress.pressed(gamepad1.a)) {
            servoDeg = zero() + BioBuzzConstants.Shovel.STOWED_DEG;
        }
        if (yPress.pressed(gamepad1.y)) {
            servoDeg = Double.isNaN(extendedDeg) ? zero() + BioBuzzConstants.Shovel.EXTENDED_DEG : extendedDeg;
        }
        if (upPress.pressed(gamepad1.dpad_up)) {
            jog(SMALL_STEP_DEG);
        }
        if (downPress.pressed(gamepad1.dpad_down)) {
            jog(-SMALL_STEP_DEG);
        }
        boolean big = gamepad1.dpad_right || gamepad1.dpad_left;
        if (!big) {
            lastBigSec = -1.0;
        } else if (lastBigSec < 0 || getRuntime() - lastBigSec >= REPEAT_SEC) {
            lastBigSec = getRuntime();
            jog(gamepad1.dpad_right ? BIG_STEP_DEG : -BIG_STEP_DEG);
        }
        if (lbPress.pressed(gamepad1.left_bumper)) {
            flip();
        }
        if (xPress.pressed(gamepad1.x) && !Double.isNaN(servoDeg)) {
            zeroDeg = servoDeg;
        }
        if (bPress.pressed(gamepad1.b) && !Double.isNaN(servoDeg)) {
            extendedDeg = servoDeg;
        }
        if (shovel != null && !Double.isNaN(servoDeg)) {
            shovel.setPosition(position(servoDeg));
        }
        show();
    }

    /** Hard stop (servo deg): the recorded ZERO, else STOP_SERVO_DEG. */
    private double zero() {
        return Double.isNaN(zeroDeg) ? BioBuzzConstants.Shovel.STOP_SERVO_DEG : zeroDeg;
    }

    /** Servo position (0-1) for a servo angle (deg). */
    private static double position(double deg) {
        double p = deg / BioBuzzConstants.Shovel.SERVO_RANGE_DEG;
        p = BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION ? p : 1.0 - p;
        return Math.max(0.0, Math.min(1.0, p));
    }

    /** One D-pad step (deg); starts from STOWED; never below a recorded ZERO. */
    private void jog(double deg) {
        double from = Double.isNaN(servoDeg) ? zero() + BioBuzzConstants.Shovel.STOWED_DEG : servoDeg;
        double min = Double.isNaN(zeroDeg) ? 0.0 : zeroDeg;
        servoDeg = Math.max(min, Math.min(BioBuzzConstants.Shovel.SERVO_RANGE_DEG, from + deg));
    }

    /** Flips which way is OUT, keeping the servo where it is; clears the recorded spots. */
    private void flip() {
        BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION = !BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION;
        if (!Double.isNaN(servoDeg)) {
            servoDeg = BioBuzzConstants.Shovel.SERVO_RANGE_DEG - servoDeg;
        }
        zeroDeg = Double.NaN;
        extendedDeg = Double.NaN;
    }

    private void show() {
        if (shovel == null) {
            telemetry.addLine("NO SERVO \"" + HardwareNames.SHOVEL + "\" (Control Hub port 3)");
        }
        telemetry.addData("Servo", Double.isNaN(servoDeg) ? "limp: press A" : num(servoDeg) + " deg, pos " + String.format(Locale.US, "%.3f", position(servoDeg)));
        telemetry.addData("ZERO (X)", Double.isNaN(zeroDeg) ? "-" : num(zeroDeg));
        telemetry.addData("EXTENDED (B)", Double.isNaN(extendedDeg) || Double.isNaN(zeroDeg) ? "-" : num(extendedDeg - zeroDeg) + " from ZERO");
        telemetry.addLine("Type in BioBuzzConstants.Shovel:");
        telemetry.addLine(" FORWARD_IS_HIGHER_POSITION = " + BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION);
        if (!Double.isNaN(zeroDeg)) {
            telemetry.addLine(" STOP_SERVO_DEG = " + num(zeroDeg));
        }
        if (!Double.isNaN(zeroDeg) && !Double.isNaN(extendedDeg)) {
            telemetry.addLine(" EXTENDED_DEG = " + num(extendedDeg - zeroDeg));
        }
        telemetry.addLine("D-pad jog, LB flip, X zero, B extended, A/Y test");
    }

    private static String num(double v) {
        return String.format(Locale.US, "%.0f", v);
    }

    /** Puts FORWARD_IS_HIGHER_POSITION back: a flip here is only a test (type the value into BioBuzzConstants to keep it). */
    @Override
    public void stop() {
        BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION = forwardHigherAtInit;
    }
}
