package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.After;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;

/**
 * Tests the FLOWER shovel ({@link Shovel}) with a pretend servo that records every command, so it runs on a PC. The shovel must
 * always HOLD: powered from INIT at STOWED (just off the hard stop), out FORWARD over the front when asked, never switched off.
 */
public class ShovelTest {
    private static final double EPS = 1e-9;

    /** What the pretend servo was told, in order: "range 500.0-2500.0", "position 0.01", "enable", "disable". */
    private final List<String> log = new ArrayList<String>();
    /** The pretend servo's pulses: on or off. */
    private boolean pwmOn = true;

    private final boolean shippedRight = BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION;
    private final double shippedStop = BioBuzzConstants.Shovel.STOP_SERVO_DEG;

    @After
    public void restore() {
        BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION = shippedRight;
        BioBuzzConstants.Shovel.STOP_SERVO_DEG = shippedStop;
    }

    /** A pretend Servo that is also a PwmControl, like the hub's servos. */
    private Servo pretendServo() {
        return (Servo) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{Servo.class, PwmControl.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPosition":
                            log.add("position " + args[0]);
                            return null;
                        case "setPwmRange":
                            PwmControl.PwmRange r = (PwmControl.PwmRange) args[0];
                            log.add("range " + r.usPulseLower + "-" + r.usPulseUpper);
                            return null;
                        case "setPwmEnable":
                            pwmOn = true;
                            log.add("enable");
                            return null;
                        case "setPwmDisable":
                            pwmOn = false;
                            log.add("disable");
                            return null;
                        case "isPwmEnabled":
                            return pwmOn;
                        default:
                            return defaultFor(method.getReturnType());
                    }
                });
    }

    private static Object defaultFor(Class<?> type) {
        if (type == boolean.class) {
            return false;
        }
        if (type == double.class) {
            return 0.0;
        }
        if (type == int.class) {
            return 0;
        }
        return null;
    }

    private int count(String prefix) {
        int n = 0;
        for (String s : log) {
            if (s.startsWith(prefix)) {
                n++;
            }
        }
        return n;
    }

    private String last() {
        return log.isEmpty() ? "(nothing)" : log.get(log.size() - 1);
    }

    /**
     * Situation: INIT with a shovel servo.
     * Expected: the goBILDA pulse range 500-2500 us is set, then STOWED is sent at once (powered, so it holds), a few degrees off the
     * hard stop: not the stop itself, so the servo never stalls against it.
     */
    @Test
    public void initSetsTheRangeAndHoldsItStowedJustOffTheStop() {
        Shovel s = new Shovel();
        s.configure(pretendServo());
        assertEquals("range 500.0-2500.0", log.get(0));
        assertEquals("position " + BioBuzzConstants.Shovel.stowedPosition(), last());
        assertTrue(s.present());
        assertFalse(s.extended());
        double stop = BioBuzzConstants.Shovel.positionFromStop(0.0);
        double offStop = Math.abs(BioBuzzConstants.Shovel.stowedPosition() - stop) * BioBuzzConstants.Shovel.SERVO_RANGE_DEG;
        assertEquals(BioBuzzConstants.Shovel.STOWED_DEG, offStop, 1e-6);
        assertTrue("stowed is off the hard stop", offStop > 0.0);
        assertEquals("no pulses switched off", 0, count("disable"));
    }

    /**
     * Situation: the shipped angles (stop at the servo's end, out 135 deg, a higher position = out).
     * Expected: EXTENDED is 135/300 of the travel past the stop; STOWED 3/300.
     */
    @Test
    public void extendedIsTheExtendedAngleFromTheStop() {
        BioBuzzConstants.Shovel.STOP_SERVO_DEG = 0.0;
        BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION = true;
        assertEquals(BioBuzzConstants.Shovel.EXTENDED_DEG / 300.0, BioBuzzConstants.Shovel.extendedPosition(), EPS);
        assertEquals(BioBuzzConstants.Shovel.STOWED_DEG / 300.0, BioBuzzConstants.Shovel.stowedPosition(), EPS);
        BioBuzzConstants.Shovel.STOP_SERVO_DEG = 30.0;
        assertEquals((30.0 + BioBuzzConstants.Shovel.EXTENDED_DEG) / 300.0, BioBuzzConstants.Shovel.extendedPosition(), EPS);
    }

    /**
     * Situation: FORWARD_IS_HIGHER_POSITION flipped (the servo is mounted the other way).
     * Expected: the same angles from the other end: position 1 is the stop, and right is LOWER.
     */
    @Test
    public void theDirectionSwitchMirrorsThePositions() {
        BioBuzzConstants.Shovel.STOP_SERVO_DEG = 0.0;
        BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION = true;
        double rightHigher = BioBuzzConstants.Shovel.extendedPosition();
        assertTrue("out = higher than stowed", rightHigher > BioBuzzConstants.Shovel.stowedPosition());
        BioBuzzConstants.Shovel.FORWARD_IS_HIGHER_POSITION = false;
        assertEquals(1.0 - rightHigher, BioBuzzConstants.Shovel.extendedPosition(), EPS);
        assertTrue("out = lower than stowed", BioBuzzConstants.Shovel.extendedPosition() < BioBuzzConstants.Shovel.stowedPosition());
        assertEquals(1.0, BioBuzzConstants.Shovel.positionFromStop(0.0), EPS);
        assertEquals("never outside 0-1", 0.0, BioBuzzConstants.Shovel.positionFromStop(400.0), EPS);
    }

    /**
     * Situation: out, out, out (every loop), then stowed, stowed.
     * Expected: one position per change, nothing in between (no needless writes to the hub every loop).
     */
    /** Situation: the collect jogs the shovel at the back wall. Expected: lifted = COLLECT_JOG_DEG toward stowed; never lifted when stowed. */
    @Test
    public void aJogLiftsTheOutShovelSlightly() {
        Shovel s = new Shovel();
        s.configure(pretendServo());
        s.setExtended(true, true);
        assertEquals(BioBuzzConstants.Shovel.jogPosition(), s.position(), EPS);
        double lift = Math.abs(BioBuzzConstants.Shovel.jogPosition() - BioBuzzConstants.Shovel.extendedPosition())
                * BioBuzzConstants.Shovel.SERVO_RANGE_DEG;
        assertEquals(BioBuzzConstants.Shovel.COLLECT_JOG_DEG, lift, 1e-6);
        assertTrue("toward stowed", Math.abs(BioBuzzConstants.Shovel.jogPosition() - BioBuzzConstants.Shovel.stowedPosition())
                < Math.abs(BioBuzzConstants.Shovel.extendedPosition() - BioBuzzConstants.Shovel.stowedPosition()));
        s.setExtended(true, false);
        assertEquals(BioBuzzConstants.Shovel.extendedPosition(), s.position(), EPS);
        s.setExtended(false, true);
        assertEquals("stowed wins", BioBuzzConstants.Shovel.stowedPosition(), s.position(), EPS);
    }

    @Test
    public void aPositionIsSentOnlyWhenItChanges() {
        Shovel s = new Shovel();
        s.configure(pretendServo());
        log.clear();
        s.setExtended(true);
        s.setExtended(true);
        s.setExtended(true);
        assertEquals(1, count("position"));
        assertEquals("position " + BioBuzzConstants.Shovel.extendedPosition(), last());
        assertTrue(s.extended());
        s.setExtended(false);
        s.stow();
        assertEquals(2, count("position"));
        assertEquals("position " + BioBuzzConstants.Shovel.stowedPosition(), last());
        assertEquals(0, count("disable"));
    }

    /**
     * Situation: the angle is changed live (Kinetic) while the shovel is out.
     * Expected: the next loop sends the new position.
     */
    @Test
    public void aLiveAngleChangeIsSentOnTheNextLoop() {
        Shovel s = new Shovel();
        s.configure(pretendServo());
        s.setExtended(true);
        BioBuzzConstants.Shovel.STOP_SERVO_DEG = 10.0;
        s.setExtended(true);
        assertEquals("position " + BioBuzzConstants.Shovel.extendedPosition(), last());
    }

    /**
     * Situation: something switched the servo's pulses off (a limp servo cannot hold the shovel), then it is put out.
     * Expected: the pulses are switched back on BEFORE the position is sent, and the position is sent even though it was sent before.
     */
    @Test
    public void puttingItOutSwitchesThePulsesBackOn() {
        Shovel s = new Shovel();
        s.configure(pretendServo());
        s.setExtended(true);
        s.setExtended(false);
        pwmOn = false;
        log.clear();
        s.setExtended(true);
        assertEquals("enable", log.get(0));
        assertEquals("position " + BioBuzzConstants.Shovel.extendedPosition(), last());
        assertTrue(pwmOn);
        log.clear();
        s.setExtended(true);
        assertTrue("pulses on: nothing more to send", log.isEmpty());
    }

    /**
     * Situation: no "shovel" in the robot configuration.
     * Expected: every call is safe and does nothing; the robot still runs.
     */
    @Test
    public void aMissingServoIsSafe() {
        Shovel s = new Shovel();
        s.configure(null);
        s.setExtended(true);
        s.stow();
        assertFalse(s.present());
        assertFalse(s.extended());
        assertEquals(BioBuzzConstants.Shovel.stowedPosition(), s.position(), EPS);
    }
}
