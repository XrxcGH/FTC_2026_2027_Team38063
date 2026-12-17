package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;
import org.firstinspires.ftc.teamcode.logic.run.RouteExecutor;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;

/**
 * Glue between the route runner ({@link RouteExecutor}, plain Java) and the robot; it decides nothing.
 * Each loop: {@link #sense} (also runs Pedro), {@code executor.update(inputs)}, then {@link #act}.
 * The shovel is held STOWED except while the runner asks for it out (a FLOWER collect).
 */
public final class RouteRunnerHardware {
    private final PedroDrive drive;
    private final Launcher launcher;
    private final Intake intake;
    private final Shovel shovel;
    private final LimelightVision vision;
    private final GoBildaPinpointDriver pinpoint;

    // The intake motor is written only when this changes.
    private boolean intakeIsOn;
    private boolean shovelIsOut;      // last asked: out (in a FLOWER), so a stop does not swing it up into the plate

    /**
     * @param shovel the FLOWER shovel, already STOWED at INIT (a missing servo is fine)
     * @param vision the Limelight camera, or null if it did not start
     * @param pinpoint the odometry computer Pedro reads (only its status is read here)
     */
    public RouteRunnerHardware(PedroDrive drive, Launcher launcher, Intake intake, Shovel shovel,
                               LimelightVision vision, GoBildaPinpointDriver pinpoint) {
        this.drive = drive;
        this.launcher = launcher;
        this.intake = intake;
        this.shovel = shovel;
        this.vision = vision;
        this.pinpoint = pinpoint;
    }

    /**
     * Runs the drive (Pedro's follower) and reads the robot for the runner.
     * Clocks in s: {@code routeClockSec} since PLAY, {@code visionClockSec} since INIT (spots a frozen camera).
     */
    public RouteExecutor.Inputs sense(double routeClockSec, double visionClockSec) {
        drive.update();
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.nowSec = routeClockSec;
        in.pose = drive.pose();
        in.odometryFault = odometryFault();
        in.speedInS = drive.speedInPerSec();
        in.omegaRadS = drive.omegaRadPerSec();
        in.flywheelTps = launcher.velocity();
        in.frame = camera(visionClockSec);
        return in;
    }

    /** "" if the Pinpoint is READY (status from Pedro's read this loop, no extra I2C read); otherwise what is wrong. */
    private String odometryFault() {
        if (pinpoint == null) {
            return "no Pinpoint";
        }
        try {
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            return status == GoBildaPinpointDriver.DeviceStatus.READY ? "" : "Pinpoint " + status;
        } catch (RuntimeException e) {
            return "Pinpoint status unreadable: " + e.getMessage();
        }
    }

    /** This loop's camera frame; "not connected" if there is no Limelight. */
    public VisionFrame camera(double visionClockSec) {
        return vision != null ? vision.read(visionClockSec) : VisionFrame.unavailable(VisionFrame.Status.NOT_CONNECTED, visionClockSec);
    }

    /** Carries out what the runner asked for. */
    public void act(RouteExecutor.Outputs out) {
        if (out.setPose != null) {
            drive.setPose(out.setPose);       // first, so the drive command below uses the new pose
        }
        launcher.setTargetVelocity(out.flywheelTps);
        launcher.setGateOpen(out.gateOpen);       // before the feeder: closed = the feeder never pushes into it
        launcher.setFeeder(out.feederOn, out.feederCreep);      // creep: slow push while the shovel collects (gate closed)
        setIntake(out.intakeOn);
        shovelIsOut = out.shovelOut;
        shovel.setExtended(out.shovelOut, out.shovelLift);    // out only at a FLOWER collect (lifted while it jogs); else held stowed
        drive.apply(out.drive);
    }

    private void setIntake(boolean on) {
        if (on == intakeIsOn) {
            return;
        }
        intakeIsOn = on;
        if (on) {
            intake.startIntake();
        } else {
            intake.stopIntake();
        }
    }

    /** True if the runner last asked for the shovel out (it may be inside a FLOWER): saved for the TeleOp at the end. */
    public boolean shovelOut() {
        return shovelIsOut;
    }

    /** Stops flywheel, feeder, intake, drive and camera; the shovel is stowed (held), unless it is out in a FLOWER. Safe to call twice. */
    public void stopAll() {
        setIntake(false);
        if (!shovelIsOut) {
            shovel.stow();            // out in a FLOWER: stays out, stowing there would hit the plate
        }
        launcher.stop();
        drive.stop();
        if (vision != null) {
            vision.stop();
        }
    }
}
