package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.PedroDrive;

/**
 * Pedro Pathing settings, and {@link #create}, which builds Pedro's {@code Follower} (reads the odometry, powers the wheels) from them.
 * Pedro's tuners write this file in order: Mecanum, Pinpoint ({@link #localizerConfig}), Foresight ({@link #foresightConfig}), then Tests.
 */
public class Constants {
    // Drivetrain (Mecanum Tuner): the four motor names (must match the robot configuration) and which way each turns.
    // Pedro drives forward with POSITIVE power, so a motor whose wheel then turns backward needs REVERSE.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(HardwareNames.FRONT_LEFT_MOTOR);
        c.frontRightName.set(HardwareNames.FRONT_RIGHT_MOTOR);
        c.backLeftName.set(HardwareNames.BACK_LEFT_MOTOR);
        c.backRightName.set(HardwareNames.BACK_RIGHT_MOTOR);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // Localizer (Pinpoint Tuner): the Pinpoint is a goBILDA odometry computer with two pods (small wheels that roll on the floor)
    // and a gyro. Re-run the tuner after moving the pods. The "x pod" is the FORWARD pod, the "y pod" is the STRAFE (sideways) pod.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(HardwareNames.PINPOINT);
        // Kind of goBILDA pod fitted; it sets how many encoder ticks make one inch.
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // MEASURED: pod offsets from the center of rotation, in inches (Pinpoint Tuner, 2026-12-16: median of 3 runs,
        // x 2.69-3.11, y -2.30 to -3.06). Use these, not tape values.
        // xPodOffset: positive = forward pod is LEFT of center. yPodOffset: positive = strafe pod is FORWARD of center.
        c.xPodOffset.set(2.9625023068405514);
        c.yPodOffset.set(-3.0018880048136074);
        // Pod counting direction: FORWARD = keep, REVERSED = flip (x pod counts negative when pushed forward, y pod when pushed left).
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        // Units: inches, for positions and for the offsets.
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Foresight (turns "be at this point" into motor powers): Foresight Tuner result, 2026-12-16.
    // Units: distances in inches, speeds in inches per second, turn angles in radians.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // Position correction (forward and sideways): output = error x kP. The smaller kP is used under 2.5 in of error.
        Controller forwardPrimary = Controller.proportional(0.22928821179419717);
        Controller forwardSecondary = Controller.proportional(0.08471586756409978);
        Controller strafePrimary = Controller.proportional(0.3218892820991616);
        Controller strafeSecondary = Controller.proportional(0.1189294886956149);
        c.forwardTranslational.set(Controller.piecewise(forwardSecondary).put(2.5, forwardPrimary));
        c.strafeTranslational.set(Controller.piecewise(strafeSecondary).put(2.5, strafePrimary));
        // Feedforward: the power a given speed needs (kV = power per unit of speed).
        // "coast" is for cruising along a path, "brake" for slowing down.
        c.coast.set(Controller.proportionalFeedforward(0.01740645641083253));
        c.brake.set(Controller.proportionalFeedforward(0.01479548794920765));
        // How hard the robot turns to correct a heading error (proportional kP).
        c.headingFeedback.set(Controller.proportional(4.221320655109951));
        // Turning after power is cut: angle (rad) = first number x turn speed + second number x turn speed squared (rad/s).
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03929125583076746, 0.006678248292155735));
        // Sliding after power is cut: braking distance (inches) = linear number x speed + quadratic number x speed squared.
        // In each pair the first value is FORWARD, the second STRAFE (sideways).
        c.linearBrakeCoefficients.set(Matrix.diag(0.05533718335339771, 0.052862515707894624));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016282039534484167, 0.0016215772671324213));
        // Top speed the robot can really reach, in inches per second (forward, then sideways).
        c.maxAchievableForwardVelocity.set(60.62760367627694);
        c.maxAchievableStrafeVelocity.set(50.62044943738876);
        // How fast the robot slows down by itself with the motors off, in inches per second per second (forward, then sideways).
        c.naturalForwardDeceleration.set(38.751561795454);
        c.naturalStrafeDeceleration.set(59.75351857534271);
    });

    /**
     * Builds the Follower from the settings above (Pinpoint localizer, mecanum drivetrain, Foresight). Call once per OpMode, in init.
     * Throws if a device is missing from the robot configuration; {@code BioBuzzRobot} catches that and falls back to MecanumDrive.
     */
    public static Follower create(HardwareMap hardwareMap) {
        PedroDrive.releaseAutoLimits();      // an AUTO stopped mid-move must not leave its speed limit for this OpMode (tuners too)
        return new Follower(
            new PinpointLocalizer(hardwareMap, localizerConfig),
            new Mecanum(hardwareMap, drivetrainConfig),
            new Foresight(foresightConfig)
        );
    }
}
