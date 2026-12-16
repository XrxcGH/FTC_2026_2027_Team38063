package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import java.util.ArrayList;
import java.util.Collection;
import java.util.List;
import java.util.Locale;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Blinker;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;

/**
 * Checks the gate arm (servo "gate", Control Hub servo port 4). No motors move. INIT closes it (arm 20 deg up from straight LEFT).
 * After PLAY: A = open / close (open = 60 deg up from straight left), Y = middle (arm straight up). If CLOSED leans RIGHT, flip Gate.LEFT_IS_LOWER_POSITION.
 * Timing Gate.OPEN_SEC: the Control Hub light turns GREEN in the same loop OPEN is sent and RED when CLOSED is sent.
 * Film the light and the arm in slow motion and count the frames from the color change until the arm stops.
 * B = 3 open / close swings, 1 s apart, for the video.
 */
@TeleOp(name = "Gate Servo Setup", group = "AutoShoot")
public class GateServoSetup extends OpMode {
    // Light colors (ARGB): green = OPEN sent, red = CLOSED sent, blue = MIDDLE sent.
    private static final int GREEN = 0xFF00FF00;
    private static final int RED = 0xFFFF0000;
    private static final int BLUE = 0xFF0000FF;
    // B: number of open + close swings, and the time (s) between two commands.
    private static final int SWINGS = 3;
    private static final double SWING_STEP_SEC = 1.0;

    private Servo gate;
    private final List<LynxModule> hubs = new ArrayList<>();
    private final List<Collection<Blinker.Step>> hubPatterns = new ArrayList<>();
    private final ButtonPress aPress = new ButtonPress();
    private final ButtonPress yPress = new ButtonPress();
    private final ButtonPress bPress = new ButtonPress();
    private final ElapsedTime swingTimer = new ElapsedTime();
    // What the arm is sent to: "CLOSED", "OPEN" or "MIDDLE".
    private String where = "CLOSED";
    private String lightShown = "";
    // B swings left to send (each one is one command); 0 = not swinging.
    private int swingCommandsLeft;

    @Override
    public void init() {
        gate = hardwareMap.tryGet(Servo.class, HardwareNames.GATE);
        if (gate instanceof PwmControl) {
            // goBILDA range: position 0-1 = the servo's whole 300 deg.
            ((PwmControl) gate).setPwmRange(new PwmControl.PwmRange(BioBuzzConstants.Gate.PWM_MIN_US, BioBuzzConstants.Gate.PWM_MAX_US));
        }
        // The Control Hub light: kept so stop() can give back its normal blinking.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            if (hub.isParent()) {
                hubs.add(hub);
                hubPatterns.add(hub.getPattern());
            }
        }
        send();
    }

    @Override
    public void loop() {
        if (aPress.pressed(gamepad1.a)) {
            swingCommandsLeft = 0;
            where = where.equals("OPEN") ? "CLOSED" : "OPEN";
        }
        if (yPress.pressed(gamepad1.y)) {
            swingCommandsLeft = 0;
            where = "MIDDLE";
        }
        if (bPress.pressed(gamepad1.b)) {
            // Start CLOSED, then open, close, open ... one command every SWING_STEP_SEC.
            where = "CLOSED";
            swingCommandsLeft = 2 * SWINGS;
            swingTimer.reset();
        }
        if (swingCommandsLeft > 0 && swingTimer.seconds() >= SWING_STEP_SEC) {
            where = where.equals("OPEN") ? "CLOSED" : "OPEN";
            swingCommandsLeft--;
            swingTimer.reset();
        }
        send();
    }

    @Override
    public void stop() {
        // Give the hub light back its normal blinking.
        for (int i = 0; i < hubs.size(); i++) {
            try {
                hubs.get(i).setPattern(hubPatterns.get(i));
            } catch (RuntimeException ignored) {
                // the light is only a timing aid
            }
        }
    }

    // Sends the chosen position (every loop, so a Kinetic change shows at once), sets the light, and shows it.
    private void send() {
        double p = where.equals("OPEN") ? BioBuzzConstants.Gate.openPosition()
                : where.equals("MIDDLE") ? BioBuzzConstants.Gate.positionFromMiddle(0.0) : BioBuzzConstants.Gate.closedPosition();
        if (gate == null) {
            telemetry.addLine("NO SERVO \"" + HardwareNames.GATE + "\" (port 4)");
        } else {
            gate.setPosition(p);
        }
        // Change the light in the same loop as the command (only when it changes: each write is a hub message).
        if (!where.equals(lightShown)) {
            int color = where.equals("OPEN") ? GREEN : where.equals("MIDDLE") ? BLUE : RED;
            for (LynxModule hub : hubs) {
                try {
                    hub.setConstant(color);
                } catch (RuntimeException ignored) {
                    // the light is only a timing aid
                }
            }
            lightShown = where;
        }
        telemetry.addData("Arm", String.format(Locale.US, "%s  pos %.3f", where, p));
        // target angles (deg up from straight left)
        telemetry.addData("Want", "closed " + num(BioBuzzConstants.Gate.closedAboveLeftDeg()) + ", open "
                + num(BioBuzzConstants.Gate.openAboveLeftDeg()) + " deg up from left");
        telemetry.addLine("A open/close, Y middle, B swing video (light GREEN open, RED closed)");
        if (swingCommandsLeft > 0) {
            telemetry.addData("Swinging", "%d commands left", swingCommandsLeft);
        }
    }

    private static String num(double v) {
        return String.format(Locale.US, "%.0f", v);
    }
}
