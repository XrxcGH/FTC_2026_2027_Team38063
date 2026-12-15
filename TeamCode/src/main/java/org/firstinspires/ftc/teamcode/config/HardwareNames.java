// Change the device names ONLY when the Driver Station robot configuration changes. The Limelight TUNE / VERIFY values may be tuned.
package org.firstinspires.ftc.teamcode.config;

import com.kinetic.KineticTunable;

/**
 * Device names (they must match the Driver Station robot configuration exactly), the hub mounting and the Limelight setup.
 */
public final class HardwareNames {
    private HardwareNames() {
    }

    // Mecanum drive motors (pedro/Constants.java uses the same names).
    public static final String FRONT_LEFT_MOTOR = "frontLeft";
    public static final String BACK_LEFT_MOTOR = "backLeft";
    public static final String FRONT_RIGHT_MOTOR = "frontRight";
    public static final String BACK_RIGHT_MOTOR = "backRight";

    /** goBILDA Pinpoint odometry computer (I2C). */
    public static final String PINPOINT = "pinpoint";
    /** The Control Hub's built-in IMU (field-centric heading). */
    public static final String IMU = "imu";
    /** MEASURED (2026-12-02): which way the Control Hub's logo faces (seen from behind); if wrong, the heading is wrong. */
    public static final HubFacing HUB_LOGO_FACING = HubFacing.LEFT;
    /** VERIFY: which way its USB ports point (at right angles to the logo). Turn and tip the robot: Manual TeleOp's heading must follow. */
    public static final HubFacing HUB_USB_FACING = HubFacing.BACKWARD;

    // Launcher: one flywheel motor and one continuous-rotation feeder servo.
    public static final String FLYWHEEL = "flywheel";
    public static final String FEEDER = "feeder";
    /** The gate servo arm between the feeder and the flywheel (a "Servo" in the configuration, not a CR servo). */
    public static final String GATE = "gate";
    /** goBILDA RGB indicator light (a "Servo" in the configuration, Control Hub servo port 5). Optional: missing = no light. */
    public static final String LIGHT = "light";

    // Intake: one roller motor (passive wedges in the corners, no corner servos).
    public static final String INTAKE_MOTOR = "intakeMotor";
    /** The FLOWER shovel (a "Servo" in the configuration, Control Hub servo port 3). Optional: missing = no shovel, the robot still runs. */
    public static final String SHOVEL = "shovel";

    /** The Limelight 3A (USB). */
    public static final String LIMELIGHT = "limelight";
    /** FIXED by the setup checklist: the AprilTag pipeline index. */
    public static final int PIPELINE_INDEX = 0;
    /** TUNE: how often the hub polls the Limelight (1-250 Hz; read at start). */
    @KineticTunable(units = "Hz", min = 1, max = 250, whileRunning = false)  // read at INIT: Kinetic locks it while RUNNING
    public static int POLL_RATE_HZ = 50;
    /** VERIFY: the tag family text the Limelight reports for 36h11 tags. */
    public static String EXPECTED_TAG_FAMILY = "36H11C";
    /** TUNE: during INIT, ask again this often until the camera accepts the pipeline (s). */
    public static double PIPELINE_RETRY_SEC = 2.0;
}
