package org.firstinspires.ftc.teamcode.opmodes.diagnostics;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.dashboard.DashboardHooks;
import org.firstinspires.ftc.teamcode.logic.input.ButtonPress;
import org.firstinspires.ftc.teamcode.logic.shooting.BallGate;
import org.firstinspires.ftc.teamcode.logic.shooting.FlywheelReady;
import org.firstinspires.ftc.teamcode.logic.shooting.ShotCounter;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

/**
 * Builds the shot table (guide steps 45 to 50): park at a known range from the HIVE, set a flywheel speed (ticks/s), fire, record a row.
 * Range = tape from the BALL EXIT to the HIVE foot line + 3.0 in. SAFETY: keep hands clear of the flywheel and the back (shot path).
 */
@TeleOp(name = "Shooter Tuner", group = "AutoShoot")
public class ShooterTuner extends OpMode {
    private Launcher launcher;
    // Decides when the flywheel is "at speed": inside a window around the target for long enough.
    private FlywheelReady ready;
    // Counts balls fired by watching the speed dip when a ball is pulled through.
    private ShotCounter counter;
    // The gate arm: B opens it once the flywheel is at speed, and the feeder waits until it is fully open (as in a match).
    private final BallGate gate = new BallGate();

    // Flywheel speed being tried, ticks per second. Starts at the manual launch speed.
    private double targetTps = BioBuzzConstants.Shooter.MANUAL_TARGET_TPS;
    // Range a recorded row is labelled with, in inches. Starts at TUNER_START_RANGE_IN.
    private double rangeIn = BioBuzzConstants.Shooter.TUNER_START_RANGE_IN;
    // True while the flywheel is on (A toggles it).
    private boolean running;
    // System.nanoTime() (ns) at PLAY.
    private long startNanos;

    // One per button, so a held button acts only once (when it goes down).
    private final ButtonPress upPress = new ButtonPress();
    private final ButtonPress downPress = new ButtonPress();
    private final ButtonPress leftPress = new ButtonPress();
    private final ButtonPress rightPress = new ButtonPress();
    private final ButtonPress aPress = new ButtonPress();
    private final ButtonPress yPress = new ButtonPress();
    private final ButtonPress xPress = new ButtonPress();

    // Lowest flywheel speed (tps) since the feeder last started; NaN until the first feed.
    private double minSinceFeed = Double.NaN;
    // Dip depth of the last feed as a fraction of the target speed (0.05 = 5 %); NaN until a feed ends.
    private double lastDipDepthFrac = Double.NaN;
    // Feeder state on the previous loop (to notice when a feed starts and stops).
    private boolean prevFeeding;
    // Rows recorded with Y, as text to paste into the shot table.
    private final List<String> rows = new ArrayList<>();
    // True when rows changed and must be sent to the dashboard again (sent once at the start too).
    private boolean rowsChanged = true;

    // INIT: set up the shooter and the helpers with the same settings as the real robot.
    @Override
    public void init() {
        DashboardHooks.tab(DashboardHooks.TAB_FLYWHEEL);   // Kinetic laptop: open our "Flywheel" tab
        launcher = new Launcher();
        launcher.init(hardwareMap);
        ready = new FlywheelReady(BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC, BioBuzzConstants.Shooter.AT_SPEED_ABOVE_FRAC,
                BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS, BioBuzzConstants.Shooter.AT_SPEED_RISE_SEC,
                BioBuzzConstants.Shooter.AT_SPEED_FALL_SEC);
        counter = new ShotCounter(BioBuzzConstants.Shooter.SHOT_DIP_FRAC, BioBuzzConstants.Shooter.AT_SPEED_FLOOR_TPS,
                BioBuzzConstants.Shooter.SHOT_REFRACTORY_SEC, BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC);
        DashboardHooks.status("ok", "Shooter Tuner ready: A = flywheel on");
    }

    // PLAY: start the clock and the shot counter.
    @Override
    public void start() {
        startNanos = System.nanoTime();
        counter.start(0.0);
    }

    @Override
    public void loop() {
        DashboardHooks.loopTick();
        // Seconds since PLAY.
        double now = (System.nanoTime() - startNanos) / 1.0e9;
        // Step sizes: speed in tps, range in inches; hold the left bumper for the big step.
        double stepV = gamepad1.left_bumper ? BioBuzzConstants.Shooter.TUNER_SPEED_BIG_STEP_TPS : BioBuzzConstants.Shooter.TUNER_SPEED_STEP_TPS;
        double stepR = gamepad1.left_bumper ? BioBuzzConstants.Shooter.TUNER_RANGE_BIG_STEP_IN : BioBuzzConstants.Shooter.TUNER_RANGE_STEP_IN;

        // Flywheel state before A or the dashboard changes it (for the status line).
        boolean runningBefore = running;
        // Once per press: D-pad up/down = speed, left/right = range (one step each), A = flywheel on/off.
        if (upPress.pressed(gamepad1.dpad_up)) {
            targetTps += stepV;
        }
        if (downPress.pressed(gamepad1.dpad_down)) {
            targetTps = Math.max(0.0, targetTps - stepV);
        }
        if (rightPress.pressed(gamepad1.dpad_right)) {
            rangeIn += stepR;
        }
        if (leftPress.pressed(gamepad1.dpad_left)) {
            rangeIn = Math.max(0.0, rangeIn - stepR);
        }
        if (aPress.pressed(gamepad1.a)) {
            running = !running;
            counter.start(now);
        }
        // The laptop dashboard can set the same three things (whichever changed last wins).
        // Sliders: speed and range from 0 to their max, with the step sizes in DiagnosticsSettings.
        targetTps = Math.max(0.0, DashboardHooks.syncNumber("Shooter Tuner/Speed (tps)", targetTps,
                0.0, DiagnosticsSettings.SHOOTER_TUNER_MAX_TPS, DiagnosticsSettings.SHOOTER_TUNER_SPEED_STEP_TPS));
        rangeIn = Math.max(0.0, DashboardHooks.syncNumber("Shooter Tuner/Range (in)", rangeIn,
                0.0, DiagnosticsSettings.SHOOTER_TUNER_MAX_RANGE_IN, DiagnosticsSettings.SHOOTER_TUNER_RANGE_STEP_IN));
        boolean wasRunning = running;
        running = DashboardHooks.syncToggle("Shooter Tuner/Flywheel on", running);
        if (running != wasRunning) {
            counter.start(now);
        }
        DashboardHooks.range(rangeIn);

        // Command the flywheel (0 = off) and read its measured speed.
        launcher.setTargetVelocity(running ? targetTps : 0.0);
        double v = launcher.velocity();
        // "At speed" = inside the window around the target for long enough.
        boolean atSpeed = ready.update(now, running, targetTps, v);
        // No odometry here, so the gate uses the at-speed rule: B held and the flywheel at speed opens it. The feeder runs only
        // while B is held, the flywheel is at speed and the arm is fully open.
        boolean feedAsked = running && gamepad1.b;
        gate.update(now, feedAsked, atSpeed);
        launcher.setGateOpen(gate.commandedOpen());
        boolean feeding = feedAsked && atSpeed && gate.fullyOpen();
        if (feeding) {
            gate.feederRan();
        }
        launcher.setFeederOn(feeding);
        counter.update(now, feeding, atSpeed, targetTps, v);

        // Track the lowest speed during a feed; when it ends, the dip depth as a fraction of the target (compare with SHOT_DIP_FRAC).
        if (feeding && !prevFeeding) {
            minSinceFeed = v;
        }
        if (feeding) {
            minSinceFeed = Math.min(minSinceFeed, v);
        }
        if (!feeding && prevFeeding && !Double.isNaN(minSinceFeed) && targetTps > 0) {
            lastDipDepthFrac = 1.0 - minSinceFeed / targetTps;
        }
        prevFeeding = feeding;

        // Flywheel on/off goes to the dashboard status line (only when it changes).
        if (running != runningBefore) {
            DashboardHooks.status(running ? "info" : "ok", running ? "Flywheel on" : "Flywheel off");
        }

        // Y records a row "{range, speed}," (also logged); X forgets all rows.
        // The app's Shot table "Record row" presses "Shooter/Record row" (turn on "Robot record button" in its settings).
        // Read all three every loop so each dashboard press is used up once.
        boolean recordY = yPress.pressed(gamepad1.y);
        boolean recordTuner = DashboardHooks.button("Shooter Tuner/Record row");
        boolean recordShotTable = DashboardHooks.button("Shooter/Record row");
        if (recordY || recordTuner || recordShotTable) {
            String row = String.format(Locale.US, "{%.1f, %.0f},", rangeIn, targetTps);
            rows.add(row);
            rowsChanged = true;
            RobotLog.ii("ShooterTuner", "SHOT_TABLE row: " + row);
            Kinetic.notify("info", "Shot row recorded", row);
            DashboardHooks.status("info", "Row recorded: " + row);
        }
        if (xPress.pressed(gamepad1.x)) {
            if (!rows.isEmpty()) {
                rowsChanged = true;
                DashboardHooks.status("ok", "Rows cleared");
            }
            rows.clear();
        }
        // Send the rows only when they changed (no new array every loop).
        if (rowsChanged) {
            Kinetic.put("Shooter Tuner/Rows", rows.toArray(new String[0]));
            rowsChanged = false;
        }
        Kinetic.put("Shooter Tuner/Dip (fraction)", Double.isNaN(lastDipDepthFrac) ? 0.0 : lastDipDepthFrac);
        Kinetic.put("Shooter/ShotsCounted", counter.count());

        // target / measured speed (ticks/s)
        telemetry.addData("Flywheel", String.format(Locale.US, "%s  %.0f / %.0f tps%s",
                running ? "ON" : "off", targetTps, v, atSpeed ? "  READY" : ""));
        telemetry.addData("Range", String.format(Locale.US, "%.1f in", rangeIn));
        // last dip depth (%)
        telemetry.addData("Shots", counter.count() + (Double.isNaN(lastDipDepthFrac) ? ""
                : String.format(Locale.US, "  dip %.1f%%", lastDipDepthFrac * 100.0)));
        telemetry.addLine("Rows for Shooter.SHOT_TABLE:");
        for (String r : rows) {
            telemetry.addLine("  " + r);
        }
    }

    // STOP: switch the flywheel and feeder off.
    @Override
    public void stop() {
        launcher.stop();
    }
}
