package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.ActionLog;

/**
 * The intake roller: the motor at the FRONT that pulls POLLEN in (full speed, backward or off). Passive wedges sit in the corners.
 * It is off while auto-shooting: the robot may hold at most 4 POLLEN.
 */
public class Intake {
    // The roller motor. Direction is never set, so positive power is the motor's FORWARD direction.
    private DcMotor intakeMotor;

    /** Finds the roller motor in the robot configuration. Call once, from the OpMode's init(). */
    public void init(HardwareMap hardwareMap) {
        configure(hardwareMap.get(DcMotor.class, HardwareNames.INTAKE_MOTOR));
    }

    /** The rest of init(). Public so a unit test can pass a pretend motor. */
    public void configure(DcMotor motor) {
        intakeMotor = motor;
        // RUN_USING_ENCODER: the controller regulates speed, so power is a fraction (-1..1) of top speed.
        // A loose encoder cable makes the roller run away: Robot Check step 5 tests its encoder.
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /** Runs the roller at full power (1.0, pulls POLLEN in) until stopIntake(). */
    public void startIntake() {
        intakeMotor.setPower(1.0);
        ActionLog.change("intake", "IN (1.00)");
    }

    /** Runs the roller BACKWARD at the given power (0 to 1) to push a POLLEN out the front. */
    public void reverseIntake(double power) {
        intakeMotor.setPower(-Math.abs(power));
        ActionLog.change("intake", String.format(java.util.Locale.ROOT, "OUT (%.2f)", Math.abs(power)));
    }

    /** Stops the roller (power 0). */
    public void stopIntake() {
        intakeMotor.setPower(0);
        ActionLog.change("intake", "off");
    }
}
