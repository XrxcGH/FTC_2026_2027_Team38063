package org.firstinspires.ftc.teamcode.subsystems;

import java.util.Arrays;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;

/**
 * The launcher: a flywheel (closed-loop speed in ticks/s, "tps", positive = FORWARD, max near 2800), a feeder servo (power -1..1)
 * and the gate arm between them (closed at INIT; see {@code BioBuzzConstants.Gate}). It fires out the BACK. The angle is fixed, so flywheel speed sets the distance ({@code SHOT_TABLE}). It only commands and measures.
 */
public class Launcher {

    // The flywheel motor (DcMotorEx: the SDK motor type with velocity control).
    private DcMotorEx flywheel;
    // The feeder servo. Positive power pushes a POLLEN toward the flywheel (Shooter.FEEDER_INVERTED flips this).
    private CRServo feeder;

    // Last commanded flywheel speed, ticks per second (0 = off). Not the measured speed: see velocity().
    private double targetTps;
    // Last feeder power: positive = toward the flywheel, negative = backward, 0 = stopped.
    private double feederPower;
    // True while the flywheel runs slowly backward to clear a jam.
    private boolean flywheelReversing;
    // True while the flywheel is in plain power mode (RUN_WITHOUT_ENCODER). That is how it stops: zero power + BRAKE stops it fast.
    // The next forward speed request turns speed control back on.
    private boolean openLoop;
    // The gate servo arm (null = not in the robot configuration: the robot still runs, the INIT screen warns).
    private Servo gate;
    // True while the shooting logic wants the gate open.
    private boolean gateWanted;
    // The gate position last sent (NaN = none sent yet).
    private double gateSent = Double.NaN;
    // The flywheel gains last sent to the hub: P, I, D, F (NaN = none sent yet). Gains are re-sent only when one changes.
    private final double[] appliedPidf = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    /** Finds the flywheel and feeder (names in HardwareNames) and sets them up; leaves both stopped. Call once, from init(). */
    public void init(HardwareMap hardwareMap) {
        configure(hardwareMap.get(DcMotorEx.class, HardwareNames.FLYWHEEL),
                hardwareMap.get(CRServo.class, HardwareNames.FEEDER));
        configureGate(hardwareMap.tryGet(Servo.class, HardwareNames.GATE));
    }

    /**
     * Sets up the gate servo (null = no gate) and CLOSES it: the starting configuration. Uses the goBILDA pulse range
     * ({@code Gate.PWM_MIN_US}-{@code PWM_MAX_US}) so position 0-1 covers the servo's whole 300 deg. Public for unit tests.
     */
    public void configureGate(Servo gateServo) {
        gate = gateServo;
        gateWanted = false;
        gateSent = Double.NaN;
        if (gate instanceof PwmControl) {
            ((PwmControl) gate).setPwmRange(new PwmControl.PwmRange(BioBuzzConstants.Gate.PWM_MIN_US, BioBuzzConstants.Gate.PWM_MAX_US));
        }
        applyGate();
    }

    /** The rest of init(). Public so a unit test can pass pretend motors. */
    public void configure(DcMotorEx flywheelMotor, CRServo feederServo) {
        flywheel = flywheelMotor;
        // RUN_USING_ENCODER: closed loop, the controller holds the speed we ask for (setVelocity() needs it).
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // What the motor does when told to stop: BRAKE resists turning, FLOAT lets the flywheel coast down.
        flywheel.setZeroPowerBehavior(BioBuzzConstants.Shooter.FLYWHEEL_BRAKE_ON_STOP
                ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        // PIDF = the motor's speed controller: P reacts to the error, I fixes a steady error, D damps changes,
        // F is the base power a speed needs.
        Arrays.fill(appliedPidf, Double.NaN);
        applyPidfIfChanged();

        feeder = feederServo;
        // Direction is set ONCE; reversing uses the sign of the power.
        feeder.setDirection(BioBuzzConstants.Shooter.FEEDER_INVERTED
                ? CRServo.Direction.REVERSE : CRServo.Direction.FORWARD);
        feeder.setPower(0.0);
        targetTps = 0.0;
        feederPower = 0.0;
        flywheelReversing = false;
        openLoop = false;
        // Shooter/AtSpeed on the dashboard uses the AT_SPEED window as it is now, like the robot's own at-speed logic.
        DashboardHooks.resetAtSpeedWindow();
    }

    // ------------------------------------------------------------------------------------ flywheel

    /**
     * Sets the flywheel speed in ticks/s; zero or less STOPS it. Talks to the hub only when the target changes: safe every loop.
     * Stopping BRAKES the wheel (if {@code Shooter.FLYWHEEL_BRAKE_ON_STOP}): a coasting flywheel can throw out a loose POLLEN.
     */
    public void setTargetVelocity(double tps) {
        double wanted = Math.max(0.0, tps);
        if (wanted == targetTps) {
            return;
        }
        targetTps = wanted;
        ActionLog.change("flywheel", wanted > 0.0 ? String.format(java.util.Locale.ROOT, "%.0f tps", wanted) : "stop (brake)");
        if (wanted > 0.0) {
            flywheelReversing = false;
            if (openLoop) {
                flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                openLoop = false;
            }
            // Closed loop: hold this many ticks per second.
            flywheel.setVelocity(wanted);
        } else {
            stopFlywheelPower();
        }
    }

    // Zero power in plain power mode: brakes (or floats, if FLYWHEEL_BRAKE_ON_STOP is false). Power is zeroed before AND
    // after the mode change so no old speed command is applied.
    private void stopFlywheelPower() {
        flywheel.setPower(0.0);
        if (!openLoop) {
            flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            openLoop = true;
        }
        flywheel.setPower(0.0);
    }

    /**
     * Runs the flywheel slowly BACKWARD (true) to free a jammed POLLEN, or brakes to a stop (false). Never while shooting.
     * Power is {@code Shooter.FLYWHEEL_UNJAM_POWER}, no speed control. Safe to call every loop.
     */
    public void reverseFlywheel(boolean on) {
        try {
            reverseFlywheelPower(on);
        } finally {
            applyGate();
        }
    }

    private void reverseFlywheelPower(boolean on) {
        if (on) {
            if (!flywheelReversing) {
                // Forget the forward target and leave speed control: a speed controller would fight a plain reverse power.
                targetTps = 0.0;
                stopFlywheelPower();
                flywheelReversing = true;
                ActionLog.change("flywheel", "BACKWARD (unjam)");
            }
            flywheel.setPower(-BioBuzzConstants.Shooter.FLYWHEEL_UNJAM_POWER);
        } else if (flywheelReversing) {
            flywheel.setPower(0.0);      // plain power mode with zero power: brakes
            flywheelReversing = false;
            ActionLog.change("flywheel", "stop (brake)");
        }
    }

    /** True while the flywheel is run backward by hand. */
    public boolean flywheelReversing() {
        return flywheelReversing;
    }

    /** Last commanded flywheel speed, ticks per second (0 = stopped). Measured speed: velocity(). */
    public double targetVelocity() {
        return targetTps;
    }

    /**
     * Measured flywheel speed in ticks per second (a hub read: call once per loop). Also sends new PIDF gains if one was
     * changed live on the dashboard (no hub write when they did not change).
     */
    public double velocity() {
        applyPidfIfChanged();
        double v = flywheel.getVelocity();
        DashboardHooks.shooter(targetTps, v, feederPower > 0.0);   // laptop dashboard graph and shot count (no extra hub read)
        return v;
    }

    /**
     * Sends the 4 flywheel gains (FLYWHEEL_PIDF_P/I/D/F) to the hub if FLYWHEEL_APPLY_PIDF is on and one changed since the
     * last send. In a match nothing changes, so this sends nothing after INIT.
     */
    private void applyPidfIfChanged() {
        if (!BioBuzzConstants.Shooter.FLYWHEEL_APPLY_PIDF) {
            return;
        }
        double p = BioBuzzConstants.Shooter.FLYWHEEL_PIDF_P;
        double i = BioBuzzConstants.Shooter.FLYWHEEL_PIDF_I;
        double d = BioBuzzConstants.Shooter.FLYWHEEL_PIDF_D;
        double f = BioBuzzConstants.Shooter.FLYWHEEL_PIDF_F;
        if (same(p, appliedPidf[0]) && same(i, appliedPidf[1]) && same(d, appliedPidf[2]) && same(f, appliedPidf[3])) {
            return;
        }
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(p, i, d, f));
        appliedPidf[0] = p;
        appliedPidf[1] = i;
        appliedPidf[2] = d;
        appliedPidf[3] = f;
    }

    // Same number (NaN counts as equal to NaN, so a NaN gain is not re-sent every loop).
    private static boolean same(double a, double b) {
        return Double.compare(a, b) == 0;
    }

    // -------------------------------------------------------------------------------------- feeder

    /** Runs the feeder forward (pushes a POLLEN to the flywheel) at {@code Shooter.FEEDER_FORWARD_POWER}, or stops it. Safe every loop. */
    public void setFeederOn(boolean on) {
        setFeederForward(on ? BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER : 0.0);
    }

    /**
     * Feeds at {@code Shooter.FEEDER_FORWARD_POWER} if {@code feed}, else creeps forward at {@code Shooter.FEEDER_FLOWER_CREEP_POWER}
     * if {@code creep} (a FLOWER collect, gate closed), else stops. Safe every loop.
     */
    public void setFeeder(boolean feed, boolean creep) {
        setFeederForward(feed ? BioBuzzConstants.Shooter.FEEDER_FORWARD_POWER
                : creep ? BioBuzzConstants.Shooter.FEEDER_FLOWER_CREEP_POWER : 0.0);
    }

    private void setFeederForward(double wanted) {
        if (wanted == feederPower) {
            return;
        }
        ActionLog.change("feeder", wanted > 0.0 ? String.format(java.util.Locale.ROOT, "forward %.2f", wanted) : "off");
        feederPower = wanted;
        feeder.setPower(wanted);
        applyGate();          // a jam clear just ended: the gate may close again
    }

    /** Runs the feeder backward at {@code Shooter.FEEDER_REVERSE_POWER} to clear a jam. */
    public void feederReverse() {
        feederPower = -BioBuzzConstants.Shooter.FEEDER_REVERSE_POWER;
        ActionLog.change("feeder", String.format(java.util.Locale.ROOT, "BACKWARD %.2f (unjam)", -feederPower));
        feeder.setPower(feederPower);
        applyGate();
    }

    /** Stops the feeder. */
    public void feederStop() {
        feederPower = 0.0;
        ActionLog.change("feeder", "off");
        feeder.setPower(0.0);
        applyGate();
    }

    /** Stops the flywheel and the feeder and closes the gate. */
    public void stop() {
        gateWanted = false;
        reverseFlywheel(false);
        setTargetVelocity(0.0);
        feederStop();
    }

    // ---------------------------------------------------------------------------------------- gate

    /**
     * Opens (true) or closes (false) the gate arm. The shooting logic ({@code BallGate}) decides: open early while the robot
     * aims or spins up standing still (no speed reading: once the flywheel is at speed), closed when shooting ends. Safe every
     * loop (the hub hears only changes).
     */
    public void setGateOpen(boolean open) {
        gateWanted = open;
        applyGate();
    }

    /** True if the gate servo is in the robot configuration. */
    public boolean hasGate() {
        return gate != null;
    }

    /** True while the arm is sent to OPEN: shooting wants it, or a jam is being cleared (the POLLEN must pass back through). */
    public boolean gateOpen() {
        return gateWanted || flywheelReversing || feederPower < 0.0;
    }

    // Sends the open or closed position when it changes (also when Kinetic changes the angles).
    private void applyGate() {
        ActionLog.change("gate", gateOpen() ? "OPEN" : "closed");
        double wanted = gateOpen() ? BioBuzzConstants.Gate.openPosition() : BioBuzzConstants.Gate.closedPosition();
        if (gate == null || wanted == gateSent) {
            return;
        }
        gateSent = wanted;
        gate.setPosition(wanted);
    }
}
