package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.light.LightPattern;

/** The goBILDA RGB indicator light. Optional: if "light" is not in the robot configuration, nothing happens. */
public final class IndicatorLight {
    // null = not configured
    private final Servo servo;
    // Last position sent (NaN = none), so the servo is only written when it changes.
    private double sent = Double.NaN;
    // What the light shows now, for the Driver Station.
    private String meaning = "";

    public IndicatorLight(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(Servo.class, HardwareNames.LIGHT);
    }

    /** True if the light is in the robot configuration. */
    public boolean present() {
        return servo != null;
    }

    /** Shows the pattern at time {@code nowSec} (s, any clock): call every loop so flashing works. */
    public void show(LightPattern pattern, double nowSec) {
        meaning = pattern.meaning;
        ActionLog.change("light", meaning);
        if (servo == null) {
            return;
        }
        double p = pattern.positionAt(nowSec);
        if (p != sent) {
            servo.setPosition(p);
            sent = p;
        }
    }

    /** Words for the Driver Station line. */
    public String status() {
        return present() ? meaning : "not in the configuration (add a Servo named \"" + HardwareNames.LIGHT + "\")";
    }
}
