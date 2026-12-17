package org.firstinspires.ftc.teamcode.logic.run;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.driving.FlowerCollect;
import org.firstinspires.ftc.teamcode.logic.driving.HeadingProfile;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.geometry.Angles;
import org.firstinspires.ftc.teamcode.logic.geometry.BruteForceFootprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.geometry.RobotShape;
import org.firstinspires.ftc.teamcode.logic.routes.AllianceField;
import org.firstinspires.ftc.teamcode.logic.routes.DrivePath;
import org.firstinspires.ftc.teamcode.logic.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.logic.routes.LegMotion;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.shooting.AutoShootController;
import org.firstinspires.ftc.teamcode.logic.shooting.ShootWorld;
import org.firstinspires.ftc.teamcode.logic.vision.VisionFrame;

/**
 * Closed-loop test world: {@link ShootWorld} driven by the real {@link RouteExecutor}, plus a path-following robot, a partner,
 * FLOWER and GARDEN POLLEN and a field-rule referee. Odometry is perfect: a pass proves the logic, not the robot.
 */
public final class RouteWorld extends ShootWorld {
    /** The route being played. */
    public final RouteAnalysis plan;
    /** The real runner under test. */
    public final RouteExecutor executor;
    private final AllianceField allianceField;
    private final RobotShape perimeter = RobotShape.fromConstants();
    private RobotShape chassis;
    /** True = the robot cannot move, whatever it is told (like a wall or another robot). */
    public boolean frozen;
    /** The robot's center cannot go below this y (in): like the audience wall or POLLEN it pushes on (-infinity = off). */
    public double wallMinY = Double.NEGATIVE_INFINITY;
    /** True = the robot cannot turn, whatever it is told. */
    public boolean headingFrozen;
    /**
     * Odometry heading error (rad): the robot is really turned this much MORE than its odometry says (0 = perfect odometry).
     * Set it before the first tick: the robot was put down turned by this much, but the odometry is told the planned start heading.
     */
    public double odoHeadingErrorRad;
    /** True once the camera steered the robot (a ROBOT drive command that turns). */
    public boolean cameraSteered;
    /** From this route time (s) the Pinpoint is dead (loose I2C cable): its pose stays what it last read; 0 = dead from the start. */
    public double odometryDeadFrom = Double.POSITIVE_INFINITY;
    /** From this route time (s) the dead Pinpoint works again (READY, true pose); infinity = it stays dead. */
    public double odometryDeadUntil = Double.POSITIVE_INFINITY;
    /** The status a dead Pinpoint reports to the runner ("" = it still says READY). */
    public String deadOdometryFault = "Pinpoint FAULT_BAD_READ";
    /** Every this many ticks one Pinpoint read is bad (0 = never); a healthy Pinpoint does this now and then. */
    public int badReadEvery;
    /** True = the runner gets no speed reading (NaN speed and turn rate) while the Pinpoint still says READY. */
    public boolean speedUnknown;
    /** Camera position error (in, field frame): the AprilTags put the robot this far from where it really is (0 = perfect camera). */
    public double cameraBiasX, cameraBiasY;
    /**
     * True = an odometry reset after START (the AprilTag fix) moves only the odometry: the robot stays where it is, and from then on
     * the odometry is off by the difference and the drive follows the odometry. False = the robot jumps to the reset pose (perfect
     * odometry, as before).
     */
    public boolean realOdometryReset;
    // realOdometryReset: odometry minus the true position (in)
    private double odoOffX, odoOffY;
    /**
     * True = a drive like the real one for robot-power commands (the FLOWER seating and collect, camera steering): it speeds up and
     * slows down (time constant REAL_TAU_SEC), small wheel powers do nothing, a strafe turns it a little, and the odometry pose is
     * REAL_LAG_TICKS loops old (also for paths and holds). The same numbers as FlowerSlideLoopSimTest. False = the old ideal drive
     * (speed jumps to the command at once; braking controls ease in slowly there, so timing tests of FLOWER routes use the realistic one).
     */
    public boolean realisticDrive;
    private static final double REAL_TAU_SEC = 0.15;
    private static final int REAL_LAG_TICKS = 3;
    private static final double REAL_TOP_FORWARD_IN_S = 50.0;
    private static final double REAL_TOP_STRAFE_IN_S = 40.0;
    private static final double REAL_TOP_TURN_RAD_S = 5.0;
    private static final double REAL_WHEEL_DEADZONE = 0.06;
    private static final double REAL_STRAFE_YAW = 0.01;
    // realisticDrive: robot-frame speeds (in/s, rad/s) and the recent true poses (oldest first).
    private double realForward;
    private double realLeft;
    private double realTurn;
    private boolean realInRobotMode;
    private final java.util.ArrayDeque<Pose2> realHistory = new java.util.ArrayDeque<Pose2>();
    /** Drive commands waiting for the command delay ({@code commandDelayTicks}), oldest first. */
    private final List<DriveCommand> pendingCommands = new ArrayList<DriveCommand>();
    /** The odometry's last reading; a Pinpoint never read says (0, 0, 0). */
    private Pose2 lastOdometry = new Pose2(0, 0, 0);
    private int ticks;

    /** Seconds of feeding per POLLEN in a whole-route run: the field's 0.50-0.57 s (2026-12-16 logs), not the fast 0.45 of the shooter tests. */
    public static final double FIELD_FEED_SEC_PER_BALL = 0.55;
    /**
     * The heavier flywheel's time constant (s): from a stop it reaches the at-speed window in about Auto.AIM_SPINUP_SEC (1.1 s, field 0.82-0.86), as the
     * plan assumes, so a volley that starts from a stop really waits for the spin-up and a pre-spin really saves it.
     */
    public static final double HEAVY_FLYWHEEL_TAU_SEC = (BioBuzzConstants.Auto.AIM_SPINUP_SEC - BioBuzzConstants.Shooter.AT_SPEED_RISE_SEC)
            / Math.log(1.0 / BioBuzzConstants.Shooter.AT_SPEED_BELOW_FRAC);

    /** Route time (s) at which the alliance partner's tip is done and the HIVE flips; infinity = never. */
    public double partnerTipAt = Double.POSITIVE_INFINITY;
    private boolean partnerTipped;
    /** Seconds at the GARDEN with the intake on per POLLEN; 4 percent quicker than the plan, so it never takes extra POLLEN. */
    public double gardenSecPerPollen = GARDEN_PACE_OF_THE_SIMULATION * BioBuzzConstants.Auto.INTAKE_DWELL_GARDEN_SEC / GameRules.GARDEN_POLLEN;
    private static final double GARDEN_PACE_OF_THE_SIMULATION = 0.96;
    /** Largest distance (in) from the robot's center to the middle of the GARDEN POLLEN line for taking POLLEN. */
    public double gardenReachIn = 14.0;

    // what the world counted
    /** Route times (s) at which a POLLEN left the robot. */
    public final List<Double> shotTimes = new ArrayList<Double>();
    /** The HIVE side (the cell aimed at) for each POLLEN that left, in the same order as {@link #shotTimes}. */
    public final List<Side> shotSides = new ArrayList<Side>();
    /** The most POLLEN the robot held at one moment. */
    public int maxHeld = 4;
    /** POLLEN the shovel collect took from FLOWERs, and POLLEN the robot took from the GARDEN. */
    public int takenFromFlowers;
    public int takenFromGarden;
    /** Robot center this close (in) to an emptied FLOWER: nothing is left there to take. */
    private static final double FLOWER_NEAR_IN = 24.0;
    /** Shovel out and the front this close (in) to a FLOWER's plate, centered on it: its POLLEN roll in (the shovel reaches 4.4 in past the front; 7 and 7.5 in drive-ins were tried on 2026-12-16). */
    private static final double FLOWER_COLLECT_GAP_IN = 2.0;
    /** Seconds (s) per FLOWER POLLEN while it rolls in: all 4 in half the planned COLLECT_SEC. */
    private static final double FLOWER_SEC_PER_POLLEN = 0.5 * BioBuzzConstants.Shovel.COLLECT_SEC / GameRules.FLOWER_POLLEN;
    /** Seconds the intake ran while the robot held 4 or more POLLEN where it could take another (must be 0: G407). */
    public double intakeOnWhenFullSec;
    /** Stiction for robot-centric power (0-1): a forward or sideways power below this does not move the robot (0 = off). */
    public double minDrivePower = 0.0;
    /** Ticks on which the robot's rectangle broke a field rule (wall, HIVE frame, chassis over a FLOWER plate). */
    public int clipTicks;
    /** The first such moment in words, or null if none. */
    public String firstClip;
    /** Smallest gap (in) between a robot corner and a wall during the run; negative = through the wall. */
    public double worstWallGapIn = Double.POSITIVE_INFINITY;
    /** Every robot pose while the FLOWER collect drove in, waited or backed out (one per tick). */
    public final List<Pose2> collectPoses = new ArrayList<Pose2>();
    /** Every DRIVE leg the runner gave to the drive, each once, in order. */
    public final List<DrivePath> legsFollowed = new ArrayList<DrivePath>();
    /** The last outputs the runner gave. */
    public RouteExecutor.Outputs lastOut;
    /** The last inputs the runner got (what it measured: speed, turn rate, odometry fault). */
    public RouteExecutor.Inputs lastIn;
    /** Every phase the runner went through, in order. */
    public final List<RouteExecutor.Phase> phases = new ArrayList<RouteExecutor.Phase>();

    // the FLOWER and GARDEN sources
    private final int[] flowerBalls = new int[FieldGeometry.FLOWER_CENTERS_IN.length];
    private double flowerProgress;
    // The GARDEN POLLEN the intake can reach: all 4, the wedges funnel the corner one in (Auto.GARDEN_REACHABLE_POLLEN).
    private int gardenBalls = BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
    private double gardenProgress;

    // the follower
    private Object activeCommand;
    private HeadingProfile profile;
    private DrivePath leg;
    private double along;
    private double pathSpeed;
    private double legSpeedFraction = 1.0;
    /** The speed limits of the move being driven (null = the old lag model). */
    private LegMotion motion;

    /** Follower numbers: heading gain (1/s), turn limit (rad/s), slow-down (in/s per inch left), speed lag (s). */
    private static final double HEADING_GAIN = 10.0;
    private static final double TURN_LIMIT = 6.0;
    private static final double SLOW_DOWN_PER_SEC = 4.0;
    private static final double SPEED_LAG_SEC = 0.12;
    /** The follower's top speed along a path (in/s), below the plan's 40 in/s so a route runs a little slower than planned. */
    private static final double TOP_SPEED = 32.0;

    /** @param plan the route played, in its alliance's frame; the robot starts ON its start pose */
    /**
     * POLLEN the plan takes from FLOWERs. An on-plan run must take all of them: no route skips a FLOWER collect on its plan
     * (checked 2026-12-17: every route, RED and BLUE, both park sides, realistic and ideal drive, park margins 0 and 0.3 s), so a
     * "the collect is skipped so the robot still parks" line fails the whole-route sims. If a route ever needs that skip, allow it
     * there only, by route id and step.
     */
    public int plannedFlowerPollen() {
        int n = 0;
        for (RouteAnalysis.StepInfo s : plan.steps()) {
            if (s.step instanceof Step.Intake && ((Step.Intake) s.step).source() == IntakeSource.FLOWER && !s.skipped) {
                n += s.pollenAfter - s.pollenBefore;
            }
        }
        return n;
    }

    public RouteWorld(RouteAnalysis plan) {
        this(plan, RouteExecutor.Config.fromConstants());
    }

    /** @param cfg the runner's numbers (a test may change one, e.g. switch the pre-spin off) */
    public RouteWorld(RouteAnalysis plan, RouteExecutor.Config cfg) {
        super(plan.route().alliance(), plan.route().startPose(), false);
        this.plan = plan;
        this.allianceField = plan.field();
        this.executor = new RouteExecutor(plan, cfg);
        // the referee's chassis: the perimeter with its front at the frame (the corner wedges stick out past it)
        this.chassis = new RobotShape(BioBuzzConstants.Robot.FRAME_FRONT_IN, perimeter.rearIn(), perimeter.leftIn(), perimeter.rightIn());
        this.flyTauSec = HEAVY_FLYWHEEL_TAU_SEC;
        this.feedSecPerBall = FIELD_FEED_SEC_PER_BALL;
        for (RouteAnalysis.StepInfo info : plan.steps()) {
            if (info.step instanceof Step.Intake && ((Step.Intake) info.step).source() == IntakeSource.GARDEN) {
                Step.Intake pickUp = (Step.Intake) info.step;
                gardenSecPerPollen = GARDEN_PACE_OF_THE_SIMULATION * pickUp.dwellSec() / pickUp.expectedCount();
                if (info.straightPickup != null && !info.straightPickup.dwells) {
                    // a GARDEN pick-up never stands still: the POLLEN come in once the wedge tips reach them (all 4 in half the plan's
                    // drive in time, however many the route asks for), so even one with no wiggle takes all 4
                    gardenSecPerPollen = GARDEN_PACE_OF_THE_SIMULATION * 0.5 * plan.timing().legTravelSeconds(info.straightPickup.approach,
                            BioBuzzConstants.Auto.INTAKE_APPROACH_SPEED_FRACTION, false) / BioBuzzConstants.Auto.GARDEN_REACHABLE_POLLEN;
                }
                break;
            }
        }
        for (int i = 0; i < flowerBalls.length; i++) {
            flowerBalls[i] = GameRules.FLOWER_POLLEN;
        }
        // The UP cell holds 3 staged NECTAR (the 3rd POLLEN tips it); the next cell is empty and needs 8.
        // A ball flies half a second, the HIVE swings over a second.
        this.tipAfterHits = GameRules.NECTAR_STAGED_IN_UP_CELL;
        this.tipAfterHitsLater = GameRules.TIP_POLLEN_EQUIVALENT_THRESHOLD;
        this.flightSec = BioBuzzConstants.Auto.BALL_FLIGHT_SEC;
        this.swingSec = 1.2;
    }

    // ---- one tick ----

    /** Runs one 20 ms tick: the world measures, the runner decides, the world moves. */
    public void tick() {
        t += DT;
        ticks++;
        landBalls();
        if (!partnerTipped && t >= partnerTipAt) {
            partnerTipped = true;
            tipNow();
        }
        VisionFrame frame;
        if (cameraBiasX != 0.0 || cameraBiasY != 0.0) {
            // the camera sees the robot as if it stood shifted by the bias
            double tx = x;
            double ty = y;
            x = tx + cameraBiasX;
            y = ty + cameraBiasY;
            frame = makeFrame();
            x = tx;
            y = ty;
        } else {
            frame = makeFrame();
        }
        RouteExecutor.Inputs in = new RouteExecutor.Inputs();
        in.nowSec = t;
        in.pose = odometryPose();
        boolean dead = odometryDead();
        boolean badRead = badReadEvery > 0 && ticks % badReadEvery == 0;
        in.odometryFault = dead ? deadOdometryFault : badRead ? "Pinpoint FAULT_BAD_READ" : "";
        in.speedInS = speedUnknown ? Double.NaN : Math.hypot(vx, vy);
        in.omegaRadS = speedUnknown ? Double.NaN : omega;
        in.flywheelTps = flyV;
        in.frame = frame;
        RouteExecutor.Outputs out = executor.update(in);
        lastIn = in;
        lastOut = out;
        if (phases.isEmpty() || phases.get(phases.size() - 1) != out.status.phase) {
            phases.add(out.status.phase);
        }
        if (out.setPose != null && realOdometryReset && ticks > 1) {
            // a reset after START: only the odometry moves
            odoOffX = out.setPose.x - x;
            odoOffY = out.setPose.y - y;
        } else if (out.setPose != null) {
            x = out.setPose.x;
            y = out.setPose.y;
            heading = Angles.normalize(out.setPose.heading + odoHeadingErrorRad);   // the odometry is told the plan; the truth is turned
            vx = 0.0;
            vy = 0.0;
            omega = 0.0;
        }
        if (frozen) {
            vx = 0.0;
            vy = 0.0;
            omega = 0.0;
        } else {
            double x0 = x;
            double y0 = y;
            if (realOdometryReset) {
                // the drive follows the odometry: move in the odometry's frame, then back to the true one
                x += odoOffX;
                y += odoOffY;
                drive(delayed(pendingCommands, out.drive));
                x -= odoOffX;
                y -= odoOffY;
            } else {
                drive(delayed(pendingCommands, out.drive));
            }
            if (y < wallMinY) {
                // the wall stops it: the speed is what it really moved
                y = wallMinY;
                vx = (x - x0) / DT;
                vy = (y - y0) / DT;
            }
            if (out.shovelOut && shovelAtFlowerWall()) {
                // the extended shovel hits the FLOWER's wall: the robot stops there (the stall the collect waits for)
                vx = (x - x0) / DT;
                vy = (y - y0) / DT;
            }
        }
        AutoShootController.Outputs shooter = new AutoShootController.Outputs();
        shooter.flywheelTargetTps = out.flywheelTps;
        shooter.feederOn = out.feederOn;
        applyFlywheelAndFeeder(shooter);
        intake(out.intakeOn, out.shovelOut);
        referee();
        RouteExecutor.Phase ph = out.status.phase;
        if (ph == RouteExecutor.Phase.FLOWER_DRIVE_IN || ph == RouteExecutor.Phase.FLOWER_COLLECT || ph == RouteExecutor.Phase.FLOWER_BACK_OUT) {
            collectPoses.add(pose());
        }
    }

    /** Runs until the runner is finished or {@code maxSec} (s) of simulated time has passed. */
    public void runUntilFinished(double maxSec) {
        while (t < maxSec && !executor.finished()) {
            tick();
        }
    }

    /** Runs {@code seconds} (s) more of simulated time; a finished runner only holds. */
    public void runFor(double seconds) {
        double end = t + seconds;
        while (t < end) {
            tick();
        }
    }

    @Override
    public void fire(AutoShootController.Outputs out) {
        shotTimes.add(t);
        shotSides.add(robotSide());
        super.fire(out);
    }

    /**
     * Shovel out, lined up with a FLOWER: its tip (Robot.SHOVEL_EXTENDED_REACH_IN, 12.425 in ahead) cannot go past that FLOWER's wall.
     * Moves the robot back out to the wall if it went past. @return true if it did.
     */
    private boolean shovelAtFlowerWall() {
        for (int f = 0; f < flowerBalls.length; f++) {
            Point2 c = new Point2(x, y);
            if (Math.abs(allianceField.flowerLateral(f, c)) > BioBuzzConstants.Robot.SHOVEL_HALF_WIDTH_IN) {
                continue;
            }
            double past = BioBuzzConstants.Robot.SHOVEL_EXTENDED_REACH_IN - allianceField.flowerWallDistance(f, c);
            if (past > 0.0 && past < BioBuzzConstants.Robot.SHOVEL_EXTENDED_REACH_IN) {
                Point2 n = allianceField.flowerInward(f);
                x += n.x * past;
                y += n.y * past;
                return true;
            }
        }
        return false;
    }

    // ---- the robot follows the command ----

    private void drive(DriveCommand cmd) {
        if (cmd.kind != DriveCommand.Kind.ROBOT) {
            realInRobotMode = false;
        }
        switch (cmd.kind) {
            case WAYPOINTS:
                if (activeCommand != cmd.waypoints) {
                    activeCommand = cmd.waypoints;
                    profile = HeadingProfile.build(pose(), cmd.waypoints, cmd.pose.heading, cmd.turnHoldIn, cmd.turnSettleIn);
                    leg = null;
                    along = 0.0;
                    motion = cmd.motion;
                    Pose2 ahead = profile.isEmpty() ? pose() : profile.poseAt(Math.min(0.5, profile.length()));
                    pathSpeed = motion != null && motion.gentleStart ? speedAlong(ahead.x, ahead.y) : Math.hypot(vx, vy);
                    legSpeedFraction = 1.0;
                }
                if (profile.isEmpty()) {
                    hold(cmd.pose);
                } else {
                    followPath(profile.length());
                }
                break;
            case LEG:
                if (activeCommand != cmd.leg) {
                    legsFollowed.add(cmd.leg);
                    activeCommand = cmd.leg;
                    leg = cmd.leg;
                    profile = null;
                    along = 0.0;
                    motion = cmd.motion;
                    Point2 next = leg.pointAt(Math.min(0.5, leg.length()));
                    pathSpeed = motion != null && motion.gentleStart ? speedAlong(next.x, next.y) : Math.hypot(vx, vy);
                    legSpeedFraction = cmd.speedFraction;
                }
                followPath(leg.length());
                break;
            case ROBOT:
                // The camera steers: robot-centric power, turned into the field frame by the heading.
                activeCommand = null;
                if (realisticDrive) {
                    driveRealistic(cmd);
                    break;
                }
                double vf = Math.abs(cmd.forward) < minDrivePower ? 0.0 : cmd.forward * TOP_SPEED;   // stiction: too little power to move
                double vl = Math.abs(cmd.strafe) < minDrivePower ? 0.0 : cmd.strafe * TOP_SPEED;
                vx = vf * Math.cos(heading) - vl * Math.sin(heading);
                vy = vf * Math.sin(heading) + vl * Math.cos(heading);
                omega = headingFrozen ? 0.0 : cmd.turn * TURN_LIMIT;
                if (Math.abs(omega) < minTurnRateRadS) {
                    omega = 0.0;              // stiction: too little power to start turning
                }
                cameraSteered |= Math.abs(cmd.turn) > 1e-6;
                x += vx * DT;
                y += vy * DT;
                heading = Angles.normalize(heading + omega * DT);
                break;
            case HOLD:
            default:
                activeCommand = null;
                hold(cmd.pose);
                break;
        }
    }

    /** realisticDrive: robot power through mecanum wheels with a dead zone, speeds that lag, a strafe that turns the robot a little. */
    private void driveRealistic(DriveCommand cmd) {
        if (!realInRobotMode) {
            // carry the speed it had into robot-frame speeds
            realForward = vx * Math.cos(heading) + vy * Math.sin(heading);
            realLeft = -vx * Math.sin(heading) + vy * Math.cos(heading);
            realTurn = omega;
            realInRobotMode = true;
        }
        double f = cmd.forward;
        double l = cmd.strafe;
        double tn = headingFrozen ? 0.0 : cmd.turn;
        double[] wheel = {f - l - tn, f + l - tn, f + l + tn, f - l + tn};
        double most = 1.0;
        for (double v : wheel) {
            most = Math.max(most, Math.abs(v));
        }
        for (int k = 0; k < wheel.length; k++) {
            wheel[k] = Math.abs(wheel[k] / most) < REAL_WHEEL_DEADZONE ? 0.0 : wheel[k] / most;
        }
        double fe = (wheel[0] + wheel[1] + wheel[2] + wheel[3]) / 4.0;
        double le = (-wheel[0] + wheel[1] + wheel[2] - wheel[3]) / 4.0;
        double te = (-wheel[0] - wheel[1] + wheel[2] + wheel[3]) / 4.0;
        realForward += (fe * REAL_TOP_FORWARD_IN_S - realForward) * DT / REAL_TAU_SEC;
        realLeft += (le * REAL_TOP_STRAFE_IN_S - realLeft) * DT / REAL_TAU_SEC;
        realTurn += (te * REAL_TOP_TURN_RAD_S + REAL_STRAFE_YAW * realLeft - realTurn) * DT / REAL_TAU_SEC;
        cameraSteered |= Math.abs(cmd.turn) > 1e-6;
        vx = realForward * Math.cos(heading) - realLeft * Math.sin(heading);
        vy = realForward * Math.sin(heading) + realLeft * Math.cos(heading);
        omega = realTurn;
        x += vx * DT;
        y += vy * DT;
        heading = Angles.normalize(heading + omega * DT);
    }

    /**
     * The robot's speed (in/s) toward a point just along the new move (in), at least 0: only that part carries over into a new
     * move, the rest stops at once.
     */
    private double speedAlong(double aheadX, double aheadY) {
        double dx = aheadX - x;
        double dy = aheadY - y;
        double n = Math.hypot(dx, dy);
        return n < 1e-9 ? 0.0 : Math.max(0.0, (vx * dx + vy * dy) / n);
    }

    /**
     * Moves along the active path: speeds up to the top speed, slows for the last inches, and turns toward the path's heading.
     * With a {@link LegMotion} (every route move): its top speed scaled to the test robot's, and its gentle start and stop exactly.
     */
    private void followPath(double length) {
        double top = motion != null ? TOP_SPEED * motion.cruiseInS / BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC : TOP_SPEED * legSpeedFraction;
        // a gentle stop keeps to its own limit down to the creep speed (like LegLimits on the robot), not the lag model's slow-down
        double wanted = motion != null && motion.gentleStop ? top : Math.min(top, SLOW_DOWN_PER_SEC * (length - along));
        if (motion != null && motion.hasZones()) {
            // a speed zone of the plan, scaled to the test robot's top speed like the cruise speed
            wanted = Math.min(wanted, TOP_SPEED * motion.zoneCapInS(along) / BioBuzzConstants.Auto.CRUISE_SPEED_IN_PER_SEC);
        }
        double next = pathSpeed + (wanted - pathSpeed) * Math.min(1.0, DT / SPEED_LAG_SEC);
        if (motion != null && motion.gentleStart) {
            next = Math.min(next, pathSpeed + motion.startAccelInS2 * DT);
        }
        if (motion != null && motion.gentleStop) {
            // like the robot: the fastest speed from which it slows by endDecel each tick and reaches the end at the creep speed
            double h = motion.endDecelInS2 * DT / 2.0;
            double end = motion.endSpeedInS();
            next = Math.min(next, Math.sqrt(h * h + end * end + 2.0 * motion.endDecelInS2 * Math.max(0.0, length - along)) - h);
        }
        pathSpeed = Math.max(0.0, next);
        along = Math.min(length, along + pathSpeed * DT);
        Pose2 on = profile != null ? profile.poseAt(along) : leg.poseAt(along);
        vx = (on.x - x) / DT;
        vy = (on.y - y) / DT;
        x = on.x;
        y = on.y;
        omega = turnRateTo(on.heading);
        heading = Angles.normalize(heading + omega * DT);
    }

    /** Turn rate (rad/s) toward {@code targetHeading} (rad), limited; 0 while the heading is frozen. */
    private double turnRateTo(double targetHeading) {
        if (headingFrozen) {
            return 0.0;
        }
        return Math.max(-TURN_LIMIT, Math.min(TURN_LIMIT, HEADING_GAIN * Angles.error(odometryHeading(), targetHeading)));
    }

    /** True while the Pinpoint is dead (between odometryDeadFrom and odometryDeadUntil). */
    private boolean odometryDead() {
        return t >= odometryDeadFrom && t < odometryDeadUntil;
    }

    /** The heading the odometry reports (the truth minus the odometry error). */
    private double odometryHeading() {
        return Angles.normalize(heading - odoHeadingErrorRad);
    }

    /** The pose the odometry reports: the true position with the odometry's heading; frozen while the Pinpoint is dead. */
    private Pose2 odometryPose() {
        if (odometryDead()) {
            return lastOdometry;
        }
        Pose2 now = realOdometryReset ? new Pose2(x + odoOffX, y + odoOffY, odometryHeading()) : new Pose2(x, y, odometryHeading());
        if (realisticDrive) {
            realHistory.addLast(now);
            while (realHistory.size() > REAL_LAG_TICKS + 1) {
                realHistory.pollFirst();
            }
            now = realHistory.peekFirst();
        }
        lastOdometry = now;
        return lastOdometry;
    }

    private void hold(Pose2 target) {
        double dx = target.x - x;
        double dy = target.y - y;
        double dist = Math.hypot(dx, dy);
        double speed = Math.min(20.0, 5.0 * dist);
        double tvx = dist > 1e-6 ? speed * dx / dist : 0.0;
        double tvy = dist > 1e-6 ? speed * dy / dist : 0.0;
        double a = Math.min(1.0, DT / 0.12);
        vx += (tvx - vx) * a;
        vy += (tvy - vy) * a;
        omega = turnRateTo(target.heading);
        x += vx * DT;
        y += vy * DT;
        heading = Angles.normalize(heading + omega * DT);
    }

    // ---- taking POLLEN ----

    /** @param shovelOut true while the shovel is out: at a FLOWER's plate its POLLEN roll in, one by one. */
    private void intake(boolean on, boolean shovelOut) {
        if (!on) {
            flowerProgress = 0.0;
            return;
        }
        if (balls >= GameRules.POLLEN_CAPACITY) {
            // At the emptied GARDEN or an emptied FLOWER running the intake longer takes nothing more, so it is no G407 risk.
            Point2 g = allianceField.ownGardenPollenCenter();
            // the GARDEN wiggle backs up GARDEN_WIGGLE_BACK_IN in front of the emptied GARDEN, intake on: nothing there to take either
            boolean noRisk = gardenBalls == 0
                    && Math.hypot(x - g.x, y - g.y) <= gardenReachIn + BioBuzzConstants.Auto.GARDEN_WIGGLE_BACK_IN;
            for (int f = 0; f < flowerBalls.length; f++) {
                Point2 ball = allianceField.flowerCenter(f);
                noRisk |= flowerBalls[f] == 0 && Math.hypot(x - ball.x, y - ball.y) <= FLOWER_NEAR_IN;
            }
            // the shovel still down just after a FLOWER collect (Shovel.AUTO_STOW_DELAY_SEC): it only pulls in that FLOWER's 4, already counted
            noRisk |= shovelOut;
            if (!noRisk) {
                intakeOnWhenFullSec += DT;
            }
        }
        for (int f = 0; f < flowerBalls.length && shovelOut; f++) {
            Pose2 p = pose();
            double gap = FlowerCollect.gapIn(allianceField, f, p, BioBuzzConstants.Robot.FRONT_EXTENT_IN, FieldGeometry.FLOWER_PLATE_FAR_EDGE_FROM_WALL_IN);
            boolean centered = Math.abs(allianceField.flowerLateral(f, new Point2(p.x, p.y))) <= FieldGeometry.FLOWER_PLATE_ALONG_WALL_IN / 2.0;
            if (flowerBalls[f] > 0 && gap <= FLOWER_COLLECT_GAP_IN && centered) {
                flowerProgress += DT;
                if (flowerProgress >= FLOWER_SEC_PER_POLLEN) {
                    flowerProgress = 0.0;
                    flowerBalls[f]--;
                    balls++;                // the shovel collect keeps them: the robot holds them
                    takenFromFlowers++;
                }
            }
        }
        Point2 garden = allianceField.ownGardenPollenCenter();
        // the wedge tips must reach the POLLEN row (center at most 8.6 + 1.4 in in front of the row's middle), as in the runner
        boolean tipsThere = pose().forwardOf(garden.x, garden.y) <= BioBuzzConstants.Robot.FRONT_EXTENT_IN + FieldGeometry.POLLEN_DIAMETER_IN / 2.0;
        if (gardenBalls > 0 && Math.hypot(x - garden.x, y - garden.y) <= gardenReachIn && tipsThere) {
            gardenProgress += DT;
            if (gardenProgress >= gardenSecPerPollen) {
                gardenProgress = 0.0;
                gardenBalls--;
                balls++;
                takenFromGarden++;
            }
        }
        maxHeld = Math.max(maxHeld, balls);
    }

    // ---- the referee ----

    /** True while the runner drives a DRIVE step that may go under the HIVE (allowUnderHive): then only its feet and legs are solid. */
    private boolean underHiveLane() {
        int i = executor.stepIndex();
        if (i < 0 || i >= plan.steps().size() || executor.onShortcut()) {
            return false;         // the park guard's straight move is not the lane: the whole HIVE frame is solid
        }
        Step s = plan.step(i).step;
        return s instanceof Step.Drive && ((Step.Drive) s).allowsUnderHive();
    }

    /** True if the robot hits the HIVE: its frame box, or (in the lane under it) a foot bar or leg stub. */
    private boolean inHive(Pose2 p) {
        if (underHiveLane()) {
            return field.hiveSolid().signedGap(Footprint.of(p)) < -AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN;
        }
        return BruteForceFootprint.overlaps(p, perimeter, field.hiveFrame(), AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN);
    }

    private void referee() {
        Pose2 p = pose();
        Rect fieldRect = field.fieldRect();
        double poke = BruteForceFootprint.wallPoke(p, perimeter, fieldRect);
        worstWallGapIn = Math.min(worstWallGapIn, -poke);
        String what = null;
        if (poke > AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN) {
            what = String.format("%.2f in through a wall", poke);
        } else if (inHive(p)) {
            what = underHiveLane() ? "on a foot bar or leg of the HIVE (in its lane)" : "inside the HIVE frame";
        } else {
            for (int f = 0; f < flowerBalls.length && what == null; f++) {
                if (BruteForceFootprint.overlaps(p, chassis, allianceField.flowerPlate(f), AutoPlanning.Checker.FIELD_BOUNDS_TOLERANCE_IN)) {
                    what = "the chassis is over the plate of FLOWER " + (f + 1);
                }
            }
        }
        if (what != null) {
            clipTicks++;
            if (firstClip == null) {
                firstClip = String.format("t=%.2f s at %s: %s", t, p, what);
            }
        }
    }
}
