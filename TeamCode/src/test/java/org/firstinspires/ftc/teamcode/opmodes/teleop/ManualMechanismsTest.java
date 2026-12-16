package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.logic.shooting.BallGate;
import org.firstinspires.ftc.teamcode.logic.shooting.ManualRules;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

/**
 * Tests what {@link ManualMechanisms} sends to the motors and servos for each manual decision; pretend devices record the commands.
 * Checks: nothing held = braked flywheel and stopped feeder, the feeder waits for flywheel speed, the roller turns the right way.
 */
public class ManualMechanismsTest {
    private final List<String> flywheelLog = new ArrayList<>();
    private final List<String> feederLog = new ArrayList<>();
    private final List<String> rollerLog = new ArrayList<>();
    private double pretendFlywheelSpeed;
    // Pretend clock (s) for the gate.
    private double clock;
    private ManualMechanisms mechanisms;

    @Before
    public void setUp() {
        Launcher launcher = new Launcher();
        launcher.configure(pretendFlywheel(), pretendServo(feederLog));
        Intake intake = new Intake();
        intake.configure(pretendRoller());
        // Gate that opens at once, so these tests see the feeder rules alone (the gate wait has its own test).
        mechanisms = new ManualMechanisms(launcher, intake, new BallGate(0.0), () -> clock);
        clearLogs();
    }

    /**
     * Situation: the driver was shooting, then lets go of everything.
     * Expected: the flywheel brakes; feeder and roller get zero power.
     */
    @Test
    public void releasingTheShootTriggerBrakesTheFlywheelAndStopsTheFeeder() {
        pretendFlywheelSpeed = 1500.0;
        mechanisms.apply(decide(true, false, false, false, false), 1200.0);
        clearLogs();

        mechanisms.apply(decide(false, false, false, false, false), 1200.0);

        assertEquals(Arrays.asList("power 0.0", "mode RUN_WITHOUT_ENCODER", "power 0.0"), flywheelLog);
        assertEquals("power 0.0", last(feederLog));
        assertEquals("power 0.0", last(rollerLog));
        assertFalse(mechanisms.shooting());
    }

    /**
     * Situation: BioBuzzRobot's pre-spin asks for 1125 ticks/s while nothing is held, then while only the intake is held, then a jam
     * button, then nothing, then the pre-spin ends (0).
     * Expected: the flywheel keeps 1125 with the feeder off (also while intaking); the jam button still reverses it; 0 brakes it.
     */
    @Test
    public void aPreSpinSpeedIsKeptWhileNothingShootsWithTheFeederOff() {
        pretendFlywheelSpeed = 1100.0;
        mechanisms.setIdleSpeed(1125.0);
        mechanisms.apply(decide(false, false, false, false, false), 1200.0);
        assertEquals("velocity 1125.0", last(flywheelLog));
        assertFalse("the feeder never runs", feederLog.contains("power " + BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER));
        assertFalse(mechanisms.shooting());
        assertFalse(mechanisms.feeding());

        mechanisms.apply(decide(false, true, false, false, false), 1200.0);
        assertEquals("no pause for intake", "velocity 1125.0", last(flywheelLog));
        assertFalse(mechanisms.feeding());
        assertFalse(feederLog.contains("power " + BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER));
        assertEquals("power 1.0", last(rollerLog));

        mechanisms.apply(decide(false, false, false, true, false), 1200.0);
        assertEquals("a jam button still wins", "power " + (-BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER), last(flywheelLog));

        mechanisms.apply(decide(false, false, false, false, false), 1200.0);
        assertEquals("jam let go: the pre-spin speed again", "velocity 1125.0", last(flywheelLog));
        mechanisms.setIdleSpeed(0.0);
        mechanisms.apply(decide(false, false, false, false, false), 1200.0);
        assertEquals("no pre-spin: the flywheel brakes", "power 0.0", last(flywheelLog));
    }

    /**
     * Situation: the shoot trigger is held while the flywheel is slow, then fast, at the normal speed and at a trimmed speed.
     * Expected: the feeder stays off until the flywheel passes the feed gate: about 877 at 1200, higher at 1600 (ticks/s).
     */
    @Test
    public void theFeederWaitsForTheFlywheelToBeFastEnough() {
        double feed = BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER;

        pretendFlywheelSpeed = 500.0;
        mechanisms.apply(decide(true, false, false, false, false), 1200.0);
        assertFalse("too slow to feed", mechanisms.feeding());
        assertFalse(feederLog.contains("power " + feed));
        assertEquals("velocity 1200.0", last(flywheelLog));

        pretendFlywheelSpeed = 1000.0;
        mechanisms.apply(decide(true, false, false, false, false), 1200.0);
        assertTrue("1000 is above the gate of about 877", mechanisms.feeding());
        assertEquals("power " + feed, last(feederLog));

        clearLogs();
        pretendFlywheelSpeed = 1000.0;
        mechanisms.apply(decide(true, false, false, false, false), 1600.0);
        assertFalse("1000 is far too slow for a shot at 1600", mechanisms.feeding());
        assertEquals("power 0.0", last(feederLog));

        pretendFlywheelSpeed = 1400.0;
        mechanisms.apply(decide(true, false, false, false, false), 1600.0);
        assertTrue("1400 is above the gate for 1600", mechanisms.feeding());
    }

    /**
     * Situation: shoot and the shooter jam button (B) are held; then the indexer jam button (Y) is held.
     * Expected: the flywheel runs backward at the unjam power, then the feeder at the reverse power; a jam button beats shooting.
     */
    @Test
    public void theJamButtonsReverseTheFlywheelAndTheFeeder() {
        mechanisms.apply(decide(true, false, false, true, false), 1200.0);
        assertEquals("power " + (-BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER), last(flywheelLog));
        assertEquals("power 0.0", last(feederLog));
        assertTrue(mechanisms.unjammingShooter());
        assertFalse("a jam button beats shooting", mechanisms.shooting());

        clearLogs();
        mechanisms.apply(decide(false, false, true, false, false), 1200.0);
        assertEquals("power " + (-BioBuzzConstants.Shooter.FEEDER_REVERSE_POWER), last(feederLog));
        assertTrue(mechanisms.unjammingIndexer());
    }

    /**
     * Situation: the intake button, then the intake reverse button.
     * Expected: pull-in = roller +1; reverse = negative roller power (ROLLER_REVERSE_POWER).
     */
    @Test
    public void theIntakeAndItsReverseTurnTheRightWay() {
        mechanisms.apply(decide(false, true, false, false, false), 1200.0);
        assertEquals("power 1.0", last(rollerLog));
        assertTrue(mechanisms.intaking());

        clearLogs();
        mechanisms.apply(decide(false, false, false, false, true), 1200.0);
        assertEquals("power " + (-BioBuzzConstants.IntakePower.ROLLER_REVERSE_POWER), last(rollerLog));
        assertTrue(mechanisms.reversingRoller());
        assertFalse(mechanisms.intaking());
    }

    /**
     * Situation: {@code clearStatus()} after a loop that was reversing.
     * Expected: the screen flags are cleared and no device gets a command.
     */
    @Test
    public void clearStatusTouchesNoHardware() {
        mechanisms.apply(decide(false, false, false, false, true), 1200.0);
        clearLogs();

        mechanisms.clearStatus();

        assertFalse(mechanisms.reversingRoller());
        assertTrue(flywheelLog.isEmpty() && feederLog.isEmpty() && rollerLog.isEmpty());
    }

    /**
     * Situation: hand shooting with a real gate (0.25 s to open) on the robot; the flywheel is first too slow, then fast enough.
     * Expected: the gate stays closed while too slow; it opens once fast enough, but the feeder waits 0.25 s for it; letting go closes it.
     */
    @Test
    public void theGateOpensAtSpeedAndTheFeederWaitsUntilItIsFullyOpen() {
        List<String> gateLog = new ArrayList<>();
        Launcher launcher = new Launcher();
        launcher.configure(pretendFlywheel(), pretendServo(feederLog));
        launcher.configureGate(pretendGate(gateLog));
        Intake intake = new Intake();
        intake.configure(pretendRoller());
        ManualMechanisms m = new ManualMechanisms(launcher, intake, new BallGate(0.25), () -> clock);
        String closed = "position " + BioBuzzConstants.Gate.closedPosition();
        String open = "position " + BioBuzzConstants.Gate.openPosition();
        assertEquals("closed at INIT", closed, last(gateLog));

        clock = 0.0;
        pretendFlywheelSpeed = 500.0;
        m.apply(decide(true, false, false, false, false), 1200.0);
        assertEquals("too slow: gate stays closed", closed, last(gateLog));
        assertFalse(m.feeding());

        clock = 0.1;
        pretendFlywheelSpeed = 1200.0;
        m.apply(decide(true, false, false, false, false), 1200.0);
        assertEquals("fast enough: gate opens", open, last(gateLog));
        assertFalse("the gate is still swinging open", m.feeding());

        clock = 0.3;
        m.apply(decide(true, false, false, false, false), 1200.0);
        assertFalse("0.2 s is not long enough", m.feeding());

        clock = 0.36;
        m.apply(decide(true, false, false, false, false), 1200.0);
        assertTrue("fully open after 0.25 s: feed", m.feeding());
        assertEquals("power " + BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER, last(feederLog));

        clock = 0.4;
        m.apply(decide(false, false, false, false, false), 1200.0);
        assertEquals("let go: gate closes", closed, last(gateLog));
        assertEquals("power 0.0", last(feederLog));
    }

    /** A hand shoot setup with a real gate: 0.25 s to open, still below 3 in/s and 15 deg/s for 0.1 s; its servo commands go to {@code gateLog}. */
    private ManualMechanisms stillGateMechanisms(List<String> gateLog) {
        Launcher launcher = new Launcher();
        launcher.configure(pretendFlywheel(), pretendServo(feederLog));
        launcher.configureGate(pretendGate(gateLog));
        Intake intake = new Intake();
        intake.configure(pretendRoller());
        return new ManualMechanisms(launcher, intake, new BallGate(0.25, 3.0, 15.0, 0.1), () -> clock);
    }

    /** Runs hand shoot loops every 0.02 s from {@code from} to {@code to} (s) with this motion (in/s, deg/s, drive command). */
    private void shootLoops(ManualMechanisms m, double from, double to, double speed, double turn, boolean drive) {
        for (clock = from; clock <= to + 1e-9; clock += 0.02) {
            m.apply(decide(true, false, false, false, false), 1200.0, speed, turn, drive);
        }
        clock -= 0.02;
    }

    /**
     * Situation: hand shoot (BioBuzzRobot, speed known) while the robot stands still and the flywheel is still slow, then fast.
     * Expected: the gate opens 0.1 s after the shot starts, before the flywheel is fast enough; the feeder waits until the gate is
     * fully open AND the flywheel is fast enough.
     */
    @Test
    public void theHandShootGateOpensEarlyWhileStillAndTheFeederStillWaitsForSpeed() {
        List<String> gateLog = new ArrayList<>();
        ManualMechanisms m = stillGateMechanisms(gateLog);
        String open = "position " + BioBuzzConstants.Gate.openPosition();
        pretendFlywheelSpeed = 500.0;
        shootLoops(m, 0.0, 0.08, 0.0, 0.0, false);
        assertFalse("still 0.08 s only", m.gateOpen());
        shootLoops(m, 0.1, 0.6, 0.0, 0.0, false);
        assertTrue("opens early, before the flywheel is fast enough", m.gateOpen());
        assertEquals(open, last(gateLog));
        assertFalse("too slow: no feed though the gate is open", m.feeding());
        pretendFlywheelSpeed = 1200.0;
        shootLoops(m, 0.62, 0.62, 0.0, 0.0, false);
        assertTrue("fully open and fast enough: feed", m.feeding());
    }

    /**
     * Situation: hand shoot while the robot moves (10 in/s), or is told to move (sticks), before the first POLLEN; then it stops.
     * Then, after the first POLLEN, the sticks move the robot. Expected: closed while moving (no feed though fast enough); once
     * still it opens and the feeder waits the full 0.25 s; after the first POLLEN a move does not close it.
     */
    @Test
    public void theHandShootGateWaitsWhileTheRobotMovesUntilTheFirstPollen() {
        boolean[] driveCommands = {false, true};
        for (boolean drive : driveCommands) {
            List<String> gateLog = new ArrayList<>();
            ManualMechanisms m = stillGateMechanisms(gateLog);
            pretendFlywheelSpeed = 1200.0;
            shootLoops(m, 0.0, 1.0, drive ? 0.0 : 10.0, 0.0, drive);
            assertFalse("moving: the gate stays closed", m.gateOpen());
            assertFalse("moving: no feed", m.feeding());
            shootLoops(m, 1.02, 1.12, 0.0, 0.0, false);
            assertTrue("still 0.1 s: open", m.gateOpen());
            assertFalse(m.feeding());
            shootLoops(m, 1.14, 1.34, 0.0, 0.0, false);
            assertFalse("0.24 s after opening: not yet", m.feeding());
            shootLoops(m, 1.36, 1.4, 0.0, 0.0, false);
            assertTrue("fully open: feed", m.feeding());
            shootLoops(m, 1.42, 2.0, 10.0, 20.0, true);
            assertTrue("after the first POLLEN a move does not close it", m.gateOpen());
            assertTrue(m.feeding());
        }
    }

    /**
     * Situation: hand shoot fed POLLEN, then RT auto-score took over (BioBuzzRobot calls clearStatus() each loop), then the hand
     * shoot button is used again at once. Expected: the hand shoot gate starts over closed: no feed until the robot was still 0.1 s
     * and the gate had 0.25 s to open again.
     */
    @Test
    public void clearStatusResetsTheHandShootGate() {
        List<String> gateLog = new ArrayList<>();
        ManualMechanisms m = stillGateMechanisms(gateLog);
        pretendFlywheelSpeed = 1200.0;
        shootLoops(m, 0.0, 0.5, 0.0, 0.0, false);
        assertTrue(m.feeding());
        for (clock = 0.52; clock <= 1.0; clock += 0.02) {
            m.clearStatus();
        }
        shootLoops(m, 1.0, 1.0, 0.0, 0.0, false);
        assertFalse("starts over closed", m.gateOpen());
        assertFalse("no feed into a closed gate", m.feeding());
        shootLoops(m, 1.02, 1.3, 0.0, 0.0, false);
        assertFalse("0.1 s still + less than 0.25 s open: not yet", m.feeding());
        shootLoops(m, 1.32, 1.4, 0.0, 0.0, false);
        assertTrue(m.feeding());
    }

    private Servo pretendGate(List<String> log) {
        return (Servo) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{Servo.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPosition")) {
                log.add("position " + args[0]);
            }
            return defaultFor(method.getReturnType());
        });
    }

    private static ManualRules.Decision decide(boolean shoot, boolean intake, boolean indexerJam, boolean shooterJam,
                                               boolean rollerReverse) {
        return ManualRules.decide(shoot, intake, indexerJam, shooterJam, rollerReverse);
    }

    private void clearLogs() {
        flywheelLog.clear();
        feederLog.clear();
        rollerLog.clear();
    }

    private static String last(List<String> log) {
        return log.isEmpty() ? "(nothing)" : log.get(log.size() - 1);
    }

    // ---- pretend devices: they write down the commands that matter ----

    private DcMotorEx pretendFlywheel() {
        return (DcMotorEx) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
            String name = method.getName();
            if (name.equals("setMode")) {
                flywheelLog.add("mode " + args[0]);
            } else if (name.equals("setPower")) {
                flywheelLog.add("power " + args[0]);
            } else if (name.equals("setVelocity") && args.length == 1) {
                flywheelLog.add("velocity " + args[0]);
            } else if (name.equals("getVelocity") && (args == null || args.length == 0)) {
                return pretendFlywheelSpeed;
            }
            return defaultFor(method.getReturnType());
        });
    }

    private DcMotor pretendRoller() {
        return (DcMotor) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{DcMotor.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) {
                rollerLog.add("power " + args[0]);
            }
            return defaultFor(method.getReturnType());
        });
    }

    private CRServo pretendServo(List<String> log) {
        return (CRServo) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{CRServo.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) {
                log.add("power " + args[0]);
            }
            return defaultFor(method.getReturnType());
        });
    }

    private static Object defaultFor(Class<?> type) {
        if (type == boolean.class) {
            return false;
        } else if (type == double.class) {
            return 0.0;
        } else if (type == int.class) {
            return 0;
        } else if (type == long.class) {
            return 0L;
        } else if (type == float.class) {
            return 0.0f;
        }
        return null;
    }
}
