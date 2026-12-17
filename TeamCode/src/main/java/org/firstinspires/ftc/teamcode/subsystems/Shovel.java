package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;

/**
 * The FLOWER shovel: one goBILDA torque servo in servo mode ({@code BioBuzzConstants.Shovel}). STOWED (just off its hard stop) from
 * INIT, EXTENDED (swung FORWARD and down over the front) while asked. It always HOLDS: the servo is powered from INIT on, this class never
 * switches its pulses off, and putting the shovel out switches them back on if something else did. A position is sent only when it
 * changes. Missing from the robot configuration: nothing happens and the robot still runs (the INIT screen warns). It only commands.
 */
public class Shovel {
    // null = not in the robot configuration.
    private Servo servo;
    // True while the shovel is asked to be out.
    private boolean extended;
    // True while the extended shovel is lifted a little (a jog at the FLOWER's back wall).
    private boolean lifted;
    // The position last sent (NaN = none sent yet).
    private double sent = Double.NaN;

    /** Finds the "shovel" servo (a missing one is fine) and holds it STOWED. */
    public void init(HardwareMap hardwareMap) {
        init(hardwareMap, false);
    }

    /** As {@link #init(HardwareMap)}; {@code startOut} = AUTO left the shovel out in a FLOWER: hold it EXTENDED, never swing it up. */
    public void init(HardwareMap hardwareMap, boolean startOut) {
        configure(hardwareMap.tryGet(Servo.class, HardwareNames.SHOVEL), startOut);
    }

    /**
     * Sets up the servo (null = no shovel) and sends STOWED: the starting configuration. Uses the goBILDA pulse range
     * ({@code Shovel.PWM_MIN_US}-{@code PWM_MAX_US}) so position 0-1 covers the servo's whole 300 deg. Public for unit tests.
     */
    public void configure(Servo shovelServo) {
        configure(shovelServo, false);
    }

    /** As {@link #configure(Servo)}; {@code startOut} = send EXTENDED instead (the shovel was left out in a FLOWER). */
    public void configure(Servo shovelServo, boolean startOut) {
        servo = shovelServo;
        extended = startOut;
        lifted = false;
        sent = Double.NaN;
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(BioBuzzConstants.Shovel.PWM_MIN_US, BioBuzzConstants.Shovel.PWM_MAX_US));
        }
        if (startOut) {
            enablePwm();              // held out, never loose
        }
        apply();
    }

    /**
     * Out (true) or stowed (false). Call every loop: the angles may be changed live on Kinetic, and only a change is sent. Putting it
     * out switches the servo's pulses back on if they were off, so the shovel is never left loose.
     */
    public void setExtended(boolean out) {
        setExtended(out, false);
    }

    /** As {@link #setExtended(boolean)}; {@code lift} = out but lifted COLLECT_JOG_DEG (a jog at the FLOWER's back wall). */
    public void setExtended(boolean out, boolean lift) {
        if (out && !extended) {
            enablePwm();
        }
        extended = out;
        lifted = out && lift;
        ActionLog.change("shovel", !out ? "STOWED" : lifted ? "OUT, lifted (jog)" : "OUT");
        apply();
    }

    /** STOWED. The pulses stay on, so the shovel is held in. */
    public void stow() {
        setExtended(false);
    }

    /** True while the shovel is asked to be out. */
    public boolean extended() {
        return extended;
    }

    /** True if the shovel servo is in the robot configuration. */
    public boolean present() {
        return servo != null;
    }

    /** The servo position (0-1) asked for now. */
    public double position() {
        if (!extended) {
            return BioBuzzConstants.Shovel.stowedPosition();
        }
        return lifted ? BioBuzzConstants.Shovel.jogPosition() : BioBuzzConstants.Shovel.extendedPosition();
    }

    private void apply() {
        double wanted = position();
        if (servo == null || wanted == sent) {
            return;
        }
        sent = wanted;
        servo.setPosition(wanted);
    }

    /** Switches the pulses back on if they are off; the next position is sent again. */
    private void enablePwm() {
        if (!(servo instanceof PwmControl)) {
            return;
        }
        PwmControl pwm = (PwmControl) servo;
        if (!pwm.isPwmEnabled()) {
            pwm.setPwmEnable();
            sent = Double.NaN;
        }
    }
}
