package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/** INIT after AUTO left the shovel out in a FLOWER: {@link Shovel#configure(Servo, boolean)} holds it EXTENDED, never STOWED. */
public class ShovelStartOutTest {
    /** Positions the pretend servo was sent, in order; its pulses start OFF (the SDK switched them off when AUTO stopped). */
    private final List<Double> sent = new ArrayList<Double>();
    private boolean pwmOn = false;

    private Servo pretendServo() {
        return (Servo) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{Servo.class, PwmControl.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPosition":
                            sent.add((Double) args[0]);
                            return null;
                        case "setPwmEnable":
                            pwmOn = true;
                            return null;
                        case "isPwmEnabled":
                            return pwmOn;
                        default:
                            return method.getReturnType() == boolean.class ? Boolean.FALSE : null;
                    }
                });
    }

    /** Situation: INIT with the AUTO note. Expected: pulses on, only EXTENDED sent (never STOWED), and it stays out. */
    @Test
    public void startOutSendsOnlyExtended() {
        Shovel s = new Shovel();
        s.configure(pretendServo(), true);
        assertTrue(pwmOn);
        assertTrue(s.extended());
        assertEquals(1, sent.size());
        assertEquals(BioBuzzConstants.Shovel.extendedPosition(), sent.get(0), 1e-12);
        s.setExtended(true);
        assertFalse("nothing new while it stays out", sent.size() > 1);
        s.stow();
        assertEquals(BioBuzzConstants.Shovel.stowedPosition(), sent.get(sent.size() - 1), 1e-12);
    }

    /** Situation: INIT without the note. Expected: STOWED as before. */
    @Test
    public void normalStartIsStowed() {
        Shovel s = new Shovel();
        s.configure(pretendServo(), false);
        assertFalse(s.extended());
        assertEquals(BioBuzzConstants.Shovel.stowedPosition(), sent.get(sent.size() - 1), 1e-12);
    }
}
