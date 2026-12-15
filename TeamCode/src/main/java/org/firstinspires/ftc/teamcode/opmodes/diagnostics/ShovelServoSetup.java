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
 * Measures the FLOWER shovel (servo "shovel", Control Hub servo port 3, goBILDA torque servo in servo mode "S"). No motors move.
 * The servo has no feedback wire, so the robot cannot read where the shovel is: you JOG it with the D-pad and RECORD the two spots.
 * Nothing is sent until the first button: the servo stays limp, so a wrong direction cannot swing it at INIT.
 * After PLAY: A = STOWED, Y = EXTENDED, D-pad up / down = 1 deg, right / left = 10 deg, X = record ZERO (the hard stop),
 * B = record EXTENDED. The screen shows the servo angle (from the servo's end on the hard-stop side), the angle from the hard stop,
 * the servo position and the pulse (us), the two recorded angles, and the BioBuzzConstants.Shovel lines to type in.
 * Measure: (1) direction, with the shovel arm OFF the servo (a wrong direction swings a mounted arm almost the whole 300 deg):
 * D-pad up must turn the servo the way the shovel swings OUT (forward and down over the front), else flip
 * Shovel.FORWARD_IS_HIGHER_POSITION; then mount the arm against
 * its hard stop; (2) press A, then jog until the shovel JUST touches the hard stop (step up until it just moves if the servo hums
 * against the stop, then 1 deg back down; step down until it just touches if it is off the stop) and press X; (3) jog out to full
 * extension and press B; (4) film A then Y in slow motion for Shovel.EXTEND_SEC.
 * Once ZERO is recorded the D-pad never goes below it, A and Y use the recorded spots, and a big step down stops at STOWED.
 */
@TeleOp(name = "Shovel Servo Setup", group = "AutoShoot")
public class ShovelServoSetup extends OpMode {
    // D-pad up / down step and D-pad right / left step (deg).
    private static final double SMALL_STEP_DEG = 1.0;
    private static final double BIG_STEP_DEG = 10.0;
    // The servo's end of travel on the hard-stop side (deg).
    private static final double SERVO_END_DEG = 0.0;

    private Servo shovel;
    private final ButtonPress aPress = new ButtonPress();
    private final ButtonPress yPress = new ButtonPress();
    private final ButtonPress xPress = new ButtonPress();
    private final ButtonPress bPress = new ButtonPress();
    private final ButtonPress upPress = new ButtonPress();
    private final ButtonPress downPress = new ButtonPress();
    private final ButtonPress rightPress = new ButtonPress();
    private final ButtonPress leftPress = new ButtonPress();
    // Servo angle (deg) from the servo's end on the hard-stop side, toward OUT (forward); NaN = nothing sent yet (the servo is limp).
    private double servoDeg = Double.NaN;
    // What the angle came from: "STOWED", "EXTENDED" or "jogged".
    private String where = "nothing sent yet";
    // The recorded hard stop and full extension (servo deg); NaN = not recorded yet.
    private double zeroDeg = Double.NaN;
    private double extendedDeg = Double.NaN;
    // The position last sent (NaN = none).
    private double sent = Double.NaN;

    @Override
    public void init() {
        shovel = hardwareMap.tryGet(Servo.class, HardwareNames.SHOVEL);
        if (shovel instanceof PwmControl) {
            // goBILDA range: position 0-1 = the servo's whole 300 deg.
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
            servoDeg = stowedDeg();
            where = "STOWED";
        }
        if (yPress.pressed(gamepad1.y)) {
            servoDeg = Double.isNaN(extendedDeg) ? zero() + BioBuzzConstants.Shovel.EXTENDED_DEG : extendedDeg;
            where = "EXTENDED";
        }
        step(upPress.pressed(gamepad1.dpad_up), SMALL_STEP_DEG);
        step(downPress.pressed(gamepad1.dpad_down), -SMALL_STEP_DEG);
        step(rightPress.pressed(gamepad1.dpad_right), BIG_STEP_DEG);
        step(leftPress.pressed(gamepad1.dpad_left), -BIG_STEP_DEG);
        // Record only an angle the servo was really sent.
        if (xPress.pressed(gamepad1.x) && !Double.isNaN(servoDeg)) {
            zeroDeg = servoDeg;
        }
        if (bPress.pressed(gamepad1.b) && !Double.isNaN(servoDeg)) {
            extendedDeg = servoDeg;
        }
        if (shovel != null && !Double.isNaN(servoDeg)) {
            double p = position(servoDeg);
            if (p != sent) {
                shovel.setPosition(p);
                sent = p;
            }
        }
        show();
    }

    /** The hard stop (servo deg): the recorded ZERO, else Shovel.STOP_SERVO_DEG. */
    private double zero() {
        return Double.isNaN(zeroDeg) ? BioBuzzConstants.Shovel.STOP_SERVO_DEG : zeroDeg;
    }

    /** STOWED (servo deg): STOWED_DEG off the hard stop. */
    private double stowedDeg() {
        return zero() + BioBuzzConstants.Shovel.STOWED_DEG;
    }

    /** Servo position (0-1) for a servo angle (deg) from the servo's end on the hard-stop side. */
    private static double position(double deg) {
        return BioBuzzConstants.Shovel.positionFromStop(deg - BioBuzzConstants.Shovel.STOP_SERVO_DEG);
    }

    /**
     * One D-pad step (deg), kept inside the servo's travel and, once ZERO is recorded, never below it. The first step starts from
     * STOWED. A big step down stops at STOWED, so below it (toward and into the hard stop) the angle only moves 1 deg at a time.
     */
    private void step(boolean pressed, double deg) {
        if (!pressed) {
            return;
        }
        double from = Double.isNaN(servoDeg) ? stowedDeg() : servoDeg;
        double to = from + deg;
        if (deg < -SMALL_STEP_DEG) {
            to = Math.max(to, Math.min(from, stowedDeg()));
        }
        double min = Double.isNaN(zeroDeg) ? SERVO_END_DEG : zeroDeg;
        servoDeg = Math.max(min, Math.min(BioBuzzConstants.Shovel.SERVO_RANGE_DEG, to));
        where = "jogged";
    }

    private void show() {
        if (shovel == null) {
            telemetry.addLine("NO SHOVEL SERVO: add a \"Servo\" named \"" + HardwareNames.SHOVEL + "\" on Control Hub servo port 3.");
        }
        if (Double.isNaN(servoDeg)) {
            telemetry.addLine("Nothing sent yet: the servo is limp. After PLAY press A (STOWED) first.");
        } else {
            double p = position(servoDeg);
            double us = BioBuzzConstants.Shovel.PWM_MIN_US + p * (BioBuzzConstants.Shovel.PWM_MAX_US - BioBuzzConstants.Shovel.PWM_MIN_US);
            telemetry.addData("Shovel", where);
            telemetry.addData("Servo angle", "%s deg from the servo's end (hard-stop side)", num(servoDeg));
            telemetry.addData("From the hard stop", "%s deg (toward OUT: forward over the front)", num(servoDeg - zero()));
            telemetry.addData("Servo position / pulse", String.format(Locale.US, "%.3f / %.0f us", p, us));
        }
        telemetry.addData("Recorded ZERO (X)", Double.isNaN(zeroDeg) ? "not yet" : num(zeroDeg) + " deg servo angle");
        telemetry.addData("Recorded EXTENDED (B)", Double.isNaN(extendedDeg) ? "not yet" : num(extendedDeg) + " deg servo angle");
        if (!Double.isNaN(zeroDeg)) {
            telemetry.addLine("Type into BioBuzzConstants.Shovel (word MEASURED, today's date):");
            telemetry.addLine("  STOP_SERVO_DEG = " + num(zeroDeg) + ";");
            if (!Double.isNaN(extendedDeg)) {
                telemetry.addLine("  EXTENDED_DEG = " + num(extendedDeg - zeroDeg) + ";");
            }
        }
        telemetry.addData("Settings now", "STOP_SERVO_DEG %s, STOWED_DEG %s, EXTENDED_DEG %s, FORWARD_IS_HIGHER_POSITION %s, EXTEND_SEC %s s",
                num(BioBuzzConstants.Shovel.STOP_SERVO_DEG), num(BioBuzzConstants.Shovel.STOWED_DEG),
                num(BioBuzzConstants.Shovel.EXTENDED_DEG), BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION,
                String.format(Locale.US, "%.2f", BioBuzzConstants.Shovel.EXTEND_SEC));
        telemetry.addLine("A = STOWED, Y = EXTENDED, D-pad up / down = 1 deg, right / left = 10 deg, X = record ZERO, B = record EXTENDED.");
        telemetry.addLine("1. Shovel arm OFF the servo: D-pad up turns it the way the shovel swings IN (back over the robot)? Flip Shovel.FORWARD_IS_HIGHER_POSITION (Kinetic, live). Then mount the arm on its hard stop.");
        telemetry.addLine("2. A, then jog until the shovel JUST touches the hard stop (servo hums: step up until it moves, 1 back down). Press X.");
        telemetry.addLine("3. Jog out to full extension. Press B. Type the two lines above into BioBuzzConstants.Shovel.");
        telemetry.addLine("4. Film A then Y in slow motion: frames until it stops / fps = Shovel.EXTEND_SEC.");
    }

    private static String num(double v) {
        return String.format(Locale.US, "%.0f", v);
    }
}
