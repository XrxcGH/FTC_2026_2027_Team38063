package org.firstinspires.ftc.teamcode.logic.robotcheck;

import org.firstinspires.ftc.teamcode.config.HardwareNames;

/**
 * Every device name the robot code expects in the Driver Station robot configuration, with a plain description.
 * Names come from {@code HardwareNames} and must match exactly (a typo means "device not found").
 */
public enum RobotCheckDevice {
    FRONT_LEFT_MOTOR(HardwareNames.FRONT_LEFT_MOTOR, Kind.MOTOR, "the front-left wheel motor", true),
    BACK_LEFT_MOTOR(HardwareNames.BACK_LEFT_MOTOR, Kind.MOTOR, "the back-left wheel motor", true),
    FRONT_RIGHT_MOTOR(HardwareNames.FRONT_RIGHT_MOTOR, Kind.MOTOR, "the front-right wheel motor", true),
    BACK_RIGHT_MOTOR(HardwareNames.BACK_RIGHT_MOTOR, Kind.MOTOR, "the back-right wheel motor", true),
    PINPOINT(HardwareNames.PINPOINT, Kind.ODOMETRY_COMPUTER, "the Pinpoint odometry computer (it tracks where the robot is)", true),
    IMU(HardwareNames.IMU, Kind.IMU, "the Control Hub's built-in gyro (Manual TeleOp field-centric drive and the BioBuzzRobot gyro cross-check need it)", false),
    FLYWHEEL(HardwareNames.FLYWHEEL, Kind.MOTOR, "the flywheel motor at the back", true),
    FEEDER(HardwareNames.FEEDER, Kind.CONTINUOUS_SERVO, "the feeder servo at the back", true),
    // Optional like INIT: without it the robot still shoots (INIT warns).
    GATE(HardwareNames.GATE, Kind.SERVO, "the gate arm servo between the feeder and the flywheel (Control Hub servo port 4)", false),
    INTAKE_MOTOR(HardwareNames.INTAKE_MOTOR, Kind.MOTOR, "the front intake roller motor", true),
    // Optional like INIT: without it the robot still runs, only the FLOWER collect has no shovel (INIT warns).
    SHOVEL(HardwareNames.SHOVEL, Kind.SERVO, "the FLOWER shovel servo at the front (Control Hub servo port 3)", false),
    LIMELIGHT(HardwareNames.LIMELIGHT, Kind.CAMERA,
            "the Limelight camera (without it the robot cannot confirm which HIVE cell is up)", false);

    /** What sort of device it is: picks the SDK type in the hardware adapter and the words in the advice. */
    public enum Kind {
        MOTOR("motor"),
        CONTINUOUS_SERVO("continuous-rotation servo"),
        SERVO("servo (a normal Servo, not continuous rotation)"),
        ODOMETRY_COMPUTER("goBILDA Pinpoint odometry computer"),
        IMU("IMU"),
        CAMERA("Limelight 3A camera");

        /** The kind in plain words, e.g. "continuous-rotation servo". */
        public final String words;

        Kind(String words) {
            this.words = words;
        }
    }

    /** The exact name in the robot configuration (the {@code HardwareNames} value). */
    public final String configName;
    public final Kind kind;
    /** What the device is for, in plain words. */
    public final String description;
    /** True if the robot cannot work without it (missing = FAIL); false = missing is only a WARN. */
    public final boolean required;

    RobotCheckDevice(String configName, Kind kind, String description, boolean required) {
        this.configName = configName;
        this.kind = kind;
        this.description = description;
        this.required = required;
    }

    /** The four wheel motors in test order: front-left, back-left, front-right, back-right. */
    public static final RobotCheckDevice[] WHEELS = {FRONT_LEFT_MOTOR, BACK_LEFT_MOTOR, FRONT_RIGHT_MOTOR, BACK_RIGHT_MOTOR};
}
