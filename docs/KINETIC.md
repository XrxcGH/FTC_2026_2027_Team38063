# Kinetic dashboard (laptop app)

Kinetic is a laptop app that shows what the robot is doing, live, over the robot's Wi-Fi. It is for practice and the pit.
**Never during a match** (rules R704 and R904): see [Competition mode](#competition-mode).
The robot behaves the same with or without the laptop. The Driver Station is always the emergency stop.

Our code is checked against Kinetic **1.8.3** (`DashboardSetup.CHECKED_KINETIC_VERSION`). The Kinetic guides are in its **Help** menu.
Nothing on this page has been checked on our robot with 1.8.3 yet: see [Kinetic checks to do later](#kinetic-checks-to-do-later). Treat every hub warning as advice until then.

**Contents**

* [Our Kinetic code](#our-kinetic-code)
* [What the robot sends](#what-the-robot-sends)
* [Team layout](#team-layout)
* [Tunables](#tunables)
* [Flywheel PIDF](#flywheel-pidf)
* [Shot table with the Shooter Tuner](#shot-table-with-the-shooter-tuner)
* [Mechanism Tuning](#mechanism-tuning)
* [New in Kinetic 1.8.0](#new-in-kinetic-180)
* [Kinetic Drive Tuning](#kinetic-drive-tuning)
* [Hubs card](#hubs-card)
* [Printed controller sheet](#printed-controller-sheet)
* [Robot log](#robot-log)
* [Checklists on the Test Day page](#checklists-on-the-test-day-page)
* [Competition mode](#competition-mode)
* [Code & Deploy and Code Editor](#code--deploy-and-code-editor)
* [After a Kinetic update](#after-a-kinetic-update)
* [Kinetic checks to do later](#kinetic-checks-to-do-later)

## Our Kinetic code

| File (in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`) | What it does |
|---|---|
| [`dashboard/DashboardSetup.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dashboard/DashboardSetup.java) | Runs once when the robot app starts: field frame (Pedro), robot outline (distances from the turning point to each side, `Robot.*_EXTENT_IN`), the 8 `config/` classes for tuning, the controller labels. Holds `CHECKED_KINETIC_VERSION`. |
| [`dashboard/DashboardHooks.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dashboard/DashboardHooks.java) | Every value our code sends, each with a **role** so the app's cards find it. `loopTick()` calls `Kinetic.loop()` (loop time). |
| [`dashboard/RouteMenuSync.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dashboard/RouteMenuSync.java), [`dashboard/AutoPlan.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dashboard/AutoPlan.java) | The route and alliance dropdowns of "Auto Route Picker", and the route drawn on the **Field** card. |
| [`dashboard/ControlLabels.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dashboard/ControlLabels.java) | The gamepad labels for the **Controllers** page (same words as [`CONTROLS.md`](CONTROLS.md)). |
| `config/*.java` | `@KineticTunable` lines give a setting its units, its allowed range, or a lock ([Tunables](#tunables)). |

Never edit `TeamCode/src/main/java/com/kinetic/`: it is Kinetic's own copy ([After a Kinetic update](#after-a-kinetic-update)).
The hooks in `DashboardHooks` never throw into robot code and do nothing in competition mode.

## What the robot sends

A **role** tells the app what a value means ("loop time", "heading"), so a card finds it under any name.
The robot keeps the last value of every topic until the robot app restarts, so a card stays filled after its OpMode ends.

| Topic | Role (units) | Sent by | Cards |
|---|---|---|---|
| `Robot/LoopMs`, `LoopMsP95`, `LoopMsMax`, `LoopHz` | loop time (ms, ms, ms, Hz), once a second | the Kinetic library, from `DashboardHooks.loopTick()` in "BioBuzzRobot", "Manual TeleOp", "Auto Route Picker", "Shooter Tuner", "Pedro Pose Live" and the two Pedro path tests | **Loop time**, **Robot status** |
| `Robot/Status`, `Robot/StatusLevel` | status (ok / info / warn / error) | "BioBuzzRobot", "Manual TeleOp", "Auto Route Picker", "Shooter Tuner", only when it changes | **Robot status**, status bar |
| `Robot/HeadingDeg` | heading (deg, counter-clockwise +) | "Manual TeleOp" (gyro, from the driver's zero); pose OpModes (field heading) | **Heading** |
| `Field/Robot`, `Robot/Velocity` | robot pose (in, Pedro frame) and speed (in/s, rad/s) | "BioBuzzRobot", "Auto Route Picker" after PLAY | **Field**, **Position**, **Speed** |
| `Field/Start`, `Field/Target`, `Field/Path` | poses and paths (in); `Field/Target` has role targetPose (dashed outline) | "Auto Route Picker" INIT; Pedro moves; auto-score | **Field** |
| `Field/Auto`, `Field/AutoStep` | route plan, step running now | "Auto Route Picker" | **Field** |
| `Auto/Route`, `Auto/Alliance` | dropdowns (the laptop can pick too; the last change wins). The routes are in menu order, set by set; a route picked here picks its set too | "Auto Route Picker" INIT | **Auto choices** |
| `Auto/Set`, `Auto/Title`, `Auto/Placement`, `Auto/Park`, `Auto/Errors`, `Auto/Warnings` | plain readouts (no role); `Auto/Set` is the picker set, for example `PARTNER TIP`; `Auto/Park` is the `Park` line (park side, X = other end) | "Auto Route Picker" INIT | the topic list |
| `Drive/frontLeft/power` and 3 more | wheel power (-1 to 1) | "Manual TeleOp"; "BioBuzzRobot" only in LEGACY drive | **Drive** |
| `Shooter/TargetTps`, `Shooter/VelocityTps`, `Shooter/AtSpeed` | mechanism "Shooter": target, measured (ticks/s), at speed | every OpMode with the flywheel, after PLAY | **Mechanisms**, **Target vs. actual**, **At speed**, **Flywheel tuner**, **Shot table** |
| `Shooter/Shots` | launch count (POLLEN, element `pollen`): POLLEN launched since INIT, never goes down | every OpMode with the flywheel | **Practice Match** (tip assist), shot log **Add a row per launch** |
| `Shooter/RangeIn` | target range (in) | "Shooter Tuner" | **Shot table** |
| `Shooter Tuner/Rows`, `Shooter Tuner/Dip (fraction)`, `Shooter/ShotsCounted` | plain readouts (no role) | "Shooter Tuner" | the topic list |
| `Shooter Tuner/Speed (tps)`, `Shooter Tuner/Range (in)`, `Shooter Tuner/Flywheel on` | laptop sliders and switch | "Shooter Tuner" | **Setpoints**, **Commands** |
| `Shooter Tuner/Record row`, `Shooter/Record row` | laptop buttons | "Shooter Tuner" | **Robot buttons**, **Shot table** |
| `Limelight/valid`, `tagCount`, `tags`, `tagId`, `tx`, `ty`, `ta`, `rangeIn`, `ageMs`, `fps`, `status` | vision roles (deg, %, in, ms, Hz) | every OpMode that reads the camera | **Target in view**, **Tags seen**, **Limelight**, camera marker |
| `Limelight/newFrame`, `forwardIn`, `leftIn`, `heightIn` | plain readouts (no role; in) | every OpMode that reads the camera | the topic list |
| `Kinetic/Controls/<OpMode>` | control map | robot app start | **Controllers** page |
| marks `Auto step 3`, `Auto done`, `Auto stopped`, `Shot 2` | Kinetic marks (log source `mark`), one per change | "Auto Route Picker" (steps, counted from 1); every OpMode with the flywheel (each counted shot) | labeled ticks on **Logs & Recordings** graphs and the live tuning graphs |

* `Shooter/Shots` is an estimate: a dip in flywheel speed while the feeder runs, the same way auto-shoot counts a volley. There is no ball sensor, so a dip without a ball can count.
  We send no held count and no score count (no POLLEN or tip sensor), so **Practice Match** shows no held count. Its tip assist uses `Shooter/Shots` or the shot log's **Into CELL** rows, whichever is larger.
* `Limelight/rangeIn` is the floor distance to the nearest tag, not the straight-line distance.
* Kinetic itself sends the battery, the telemetry, the Limelight stream, the robot size (`Kinetic/RobotSize`, from `setRobotExtents`), and (hardware monitor on) the hub readings.
* The **Field** card draws the robot box from its real size around the rotation center (our pose): `Robot.FRONT_EXTENT_IN`, `REAR_EXTENT_IN`, `LEFT_EXTENT_IN`, `RIGHT_EXTENT_IN` (8.639 to the wedge tips, 8.228, 8.996, 8.996 in): a 16.9 x 18.0 in box, not square.
* **Game piece** cards always stay missing: the robot has no POLLEN sensor. Other cards fill once the OpMode that sends them has run since the robot app started.

## Team layout

Our layout ships in the APK (`TeamCode/src/main/assets/kinetic/layout.json`). The robot serves it to any laptop when no layout was uploaded with **File**, **Upload to robot**.

**Get it on a laptop:** connect, then **File**, **Download from robot…** (Ctrl+D), **Full reload**. Kinetic keeps it on that laptop. Do this again after a new APK changes the layout.

| Tab | Opens | Cards |
|---|---|---|
| **Pit** | no OpMode running | Robot status, Alerts, OpMode, Camera, Loop time. |
| **Route** | "Auto Route Picker" at INIT | **Field** (the route picked), Route and alliance (picker), Place robot, Route check (set, route, errors, warnings). |
| **Auto** | an Autonomous OpMode ("Auto Route Picker": at PLAY) | **Field** (route and a 30 s trail), AUTO time, Flywheel, Camera, Flywheel speed (graph with a mark at each shot). |
| **TeleOp** | a TeleOp OpMode | **Field**, TeleOp time, Flywheel, Camera, Range (robot center to nearest tag; shots score at 33 to 43 in), Shots (since INIT). |
| **Flywheel** | "Shooter Tuner" | **Flywheel tuner**, Controls (flywheel on, speed), Shots, Dip. |
| **Shot table** | by hand | **Shot table**, Range (slider), Recorded rows. |
| **Vision** | "Limelight Diagnostic" | **Limelight stream**, Target (tx, ty, area, fps, latency, range, tag numbers), Camera (status, tags seen, forward, left, height), Aim error (tx, ty graph). |
| **Drive** | "Pedro Pose Live", "Pinpoint Live", the 2 path tests | **Field** with a 30 s trail, Odometry (push 48 in), Heading, Wheels. Pedro Pose Live (after PLAY) and the path tests draw the robot; Pinpoint Live shows raw pod ticks only (its field stays empty). Wheels fills only after Manual TeleOp ran. |
| **Health** | "00 Robot Check" | Hubs (with motor currents), Warnings, Loop rate, Battery, Link and power, Loop time (graph). |
| **Testing** | any other test OpMode (Kinetic tools, Device Tester) | **Driver Station** (all telemetry lines), OpMode, Robot buttons (every robot button and slider, such as `Shooter Tuner/Record row`), Robot log. |

* **Bold** = the hero: the one big card, always on the left. 45 cards, 4 sizes: Hero 8 x 9, Wide 8 x 3, Tile 4 x 3, Panel 4 x 6 (cells).
* A value has one home tab. Battery is a card only on Health: the bars at the top and bottom show it on every tab. Tunables and Motors and servos have their own pages (**Tunables**, **Hardware**).
* Flywheel shows AT SPEED in green and NOT AT SPEED in gray: red only means a fault. The field legend is off.
* Auto, TeleOp, Pit and Testing open by themselves (Kinetic's automatic tabs). Route, Flywheel, Vision, Drive and Health are opened by their OpMode at INIT (`DashboardHooks.tab`, never in competition mode). Kinetic switches tabs only at INIT, so "Auto Route Picker" opens **Auto** itself at PLAY.
* Every card names its topic, so it works before INIT and never guesses. Battery cards find their data by role.
* Each tab fills a 16 x 9 grid (1034 x 586 px of cards at 64 px a cell). It fits a 1366 x 768 window with no scrolling.
* Change it in Kinetic, then **File**, **Save a copy as a file…**, and copy that file over `layout.json`. `KineticLayoutTest` checks the grid, the 4 sizes, the tab names and that every topic is really sent.

## Tunables

Every non-final value in the 8 `config/` classes can be changed live on the **Tunables** page.

* **Every one-setting INIT rule is the Kinetic range.** For every setting with a `@KineticTunable` range that an INIT check refuses on its own, the range is the same rule.
  So Kinetic cannot save a value that would refuse an OpMode at INIT. `KineticRangesMatchChecksTest` checks this for every setting with a range, and fails if one gets a new INIT rule without a test rule.
  This now includes `Driving.BIOBUZZROBOT_STICK_DEADBAND` (0 to 0.99), Robot Check's `PINPOINT_NO_MOVEMENT_IN` and `FLYWHEEL_NOT_TURNING_TPS` (above 0), and the route runner's `Run.PARK_GUARD_MARGIN_SEC`, `Run.LATE_VOLLEY_RUN_MARGIN_SEC` and `Run.LATE_VOLLEY_PARK_MARGIN_SEC` (0 to 2 s), `Run.PARK_GUARD_TIME_FACTOR` (1 to 2) and `Run.LINEAR_TURN_DONE_SHARE` (0.3 to 1; not 1 is a warning: the routes are only checked at 1).
  Robot Check's `BATTERY_FAIL_VOLTS` (above 0, at most 11.9 V) always stays below `BATTERY_PASS_VOLTS` (at least 12 V), so no pair Kinetic allows refuses at INIT.
  Some ranges have no INIT check (for example `Park.PARK_CUE_*`, `Run.PASS_THROUGH_*`): Kinetic keeps live edits inside them, a file edit is not checked.
* Apart from those, only a rule **between two settings** can still refuse at INIT (for example `Tags.TAG_MIN_RANGE_IN` against `TAG_MAX_RANGE_IN`). The INIT message names both settings.
* A typed value outside the range is refused. A saved value outside it is ignored at start (the code value is used).
* **Locked while running:** values read only at INIT (the at-speed window `AT_SPEED_BELOW_FRAC`, `AT_SPEED_ABOVE_FRAC`, `AT_SPEED_FLOOR_TPS`, `HardwareNames.POLL_RATE_HZ`, `Tags.FRAME_STALL_MS`, `Tags.TS_DISTRUST_AFTER_REPLIES`, `FLYWHEEL_APPLY_PIDF`). Change them between OpModes.
* **`GameRules.TIP_FALL_WINDOW_SEC`** (s, at least 0, VERIFY, 1.0 for now): how long a tipped cell's POLLEN and NECTAR fall. The route check keeps the robot out of that cell's spill zone only for this long after the tip (G409); for a partner's tip (its time is when it is done tipping) also this long before it. Being under a tipping HIVE is fine.
  Film a first tip with the 3 NECTAR staged in the UP cell, time it from the start of the tip until the last ball (POLLEN or NECTAR) is on the tiles, and set it a little longer.
  Check `TIP_SPILL_REACH_IN` and `TIP_SPILL_MARGIN_IN` on the same video: the NECTAR (3.6 in) may land farther out than the POLLEN (2.8 in). Then redraw the routes (`tools/render-autos.sh`).
* Hidden: fixed field arrays and lists (`FieldGeometry`, `PLACEHOLDERS`). Read-only: `Shooter.FLYWHEEL_BRAKE_ON_STOP` (the flywheel always brakes).
* A value read at INIT changes at the next INIT. A value read every loop changes at once.
* **Gate arm** (`Gate`, live): `CLOSED_FROM_MIDDLE_DEG` (70 = 20 deg up from straight left), `OPEN_FROM_MIDDLE_DEG` (30 = 60 deg up from straight left), `LEFT_IS_LOWER_POSITION` (which way is left), `OPEN_SEC` (s the feeder waits for the arm; measured 0.25 s), and `STILL_SPEED_IN_PER_SEC` (in/s, at most 3), `STILL_TURN_DEG_PER_SEC` (deg/s, at most 15), `STILL_SEC` (s, 0.05 to 1): below these the robot counts as standing still. With odometry (BioBuzzRobot, auto-score, AUTO) the gate opens early only while the robot stands still: during the tip wait and the aim, never while moving; it closes again if the robot moves before the first POLLEN. Manual TeleOp (once the flywheel is fast enough, 822 ticks/s) and Shooter Tuner (once at speed) have no speed reading. "Gate Servo Setup" shows the angle changes at once. `OPEN_SEC` and `STILL_*` change the auto times: redraw the routes (`tools/render-autos.sh`).
* **TeleOp pre-spin** (`AutoShoot`, live, BioBuzzRobot only): `PRESPIN_ENABLED` (false = the flywheel brakes whenever nothing shoots, as before), `PRESPIN_MAX_RANGE_IN` (in, 0 to 144: the farthest camera range to the UP cell that spins the flywheel up before RT; 72), `PRESPIN_HOLD_SEC` (s, 0 to 2: how long it keeps the wheel after the camera lost the cell; 1.0).
* **Feeder** (`Shooter.FEEDER_FORWARD_POWER`, live, VERIFY at the shop test): 0.3 (0.4 was tried 2026-12-16 and set back). `Auto.TIME_PER_SHOT_SEC` is worked out from the code value at start: 0.7 s per POLLEN at 0.3 (measured 0.69 s, 2026-12-16). `Shooter.FEEDER_FLOWER_CREEP_POWER` (0 to 0.2; 0.05): a very slow push forward during a FLOWER collect, gate closed, so the POLLEN do not stick on the feeder. `Shooter.EMPTY_AFTER_LAST_SHOT_SEC` (s, 0.7 to 3; 1.2, was 1.8; AUTO only): no new POLLEN this long while feeding = the hopper is empty, the volley ends (no POLLEN at all: 0.5 s more). Change the power in the code, then redraw the routes (`tools/render-autos.sh`).
* **FLOWER shovel** (`Shovel`, live): `STOP_SERVO_DEG` (where the hard stop is, from the servo's end), `STOWED_DEG` (3 deg off the stop), `EXTENDED_DEG` (from the stop, forward and down over the front), `FORWARD_IS_HIGHER_POSITION` (which way is out), `EXTEND_SEC` (s for the swing out). "Shovel Servo Setup" shows the angle changes at once and how to measure them. BioBuzzRobot's FLOWER collect (LT) and the AUTO FLOWER collect: `COLLECT_STANDOFF_IN`, `COLLECT_DRIVE_IN_MAX_IN`, `CLEAR_BEFORE_STOW_IN` (in; the standoff and the clear gap at least 4.5 in, because the swinging shovel reaches 4.4 in past the wedge tips, and the drive in no longer than the standoff; the shovel goes out up to `AutoPlanning.Run.FLOWER_LINEUP_TOL_IN` (1.0 in) off the spot, turned up to `TURN_DONE_DEG`, so the INIT check also wants the standoff at least 4.4 in + that tolerance + 0.5 in for the turn: 5.9 in today), `COLLECT_DRIVE_IN_POWER` (power of the first slow drive in; 0.2), `COLLECT_DRIVE_POWER` (power of the wiggles and the drive out; 0.2, was 0.25), `COLLECT_CENTER_KP_PER_IN`, `COLLECT_HEADING_KP_PER_DEG`, `COLLECT_CENTER_MIN_POWER` (least sideways power while off the centerline; 0.08), `COLLECT_FLOWER1_RIGHT_TRIM_IN`, `COLLECT_FLOWER2_RIGHT_TRIM_IN` (AUTO only: in, -3 to 3, line up this far to the robot's right of that FLOWER's center, for odometry drift; 0), `COLLECT_PROGRESS_IN` and `COLLECT_STALL_SEC` (the stall at the FLOWER's back wall), `COLLECT_WIGGLE_STALL_SEC` (the same for each wiggle's back-up, which starts from a stop; 0.8 s), `COLLECT_SEC` (s with the intake on), `COLLECT_WIGGLE_IN` and `COLLECT_WIGGLE_COUNT` (in the robot backs up and pushes in again after the wait, and how many times; 4 in, 2; 0 in = off), `COLLECT_JOG_DEG`, `COLLECT_JOG_COUNT`, `COLLECT_JOG_HALF_SEC` (at the back wall the shovel lifts this many deg toward stowed and back down, this many times, each half this long, inside the wait; 90 deg, 2, 0.3 s), `AUTO_STOW_DELAY_SEC` (AUTO only: s the shovel stays down with the intake on after backing clear, while the next drive starts; 0.5, 0 = stow at once), `STOW_TIMEOUT_SEC` (s the shovel stays out after an early let-go if odometry never shows it clear). `EXTEND_SEC` and the `COLLECT_*` numbers change the AUTO FLOWER collect times too: redraw the routes (`tools/render-autos.sh`).

**Save on robot** keeps values on the robot. They apply at every start, **even in competition mode**, until reverted. Keep the code the truth:

1. **Snapshot…** lists every robot value that differs from the code.
2. **Write to code…** (the project folder must be set on **Code & Deploy**). Check each before/after, then write.
3. [Build and deploy](../README.md#build-and-deploy), commit.
4. **Revert all**. Filter **Saved on robot**: it must be empty.

## Flywheel PIDF

The 4 gains are `BioBuzzConstants.Shooter.FLYWHEEL_PIDF_P`, `_I`, `_D`, `_F`. A new gain reaches the motor on the next loop of any OpMode that runs the flywheel.

1. Robot on blocks. "Shooter Tuner", PLAY, press **A** (flywheel on).
2. **Flywheel** tab (opens by itself), **Flywheel tuner** (Mechanism **Automatic (Shooter)**): target vs. measured, the at-speed band and the 4 gains.
3. Change one gain at a time and watch the spin-up.
4. Step test (optional): **Add widget**, **PID tuner**, Mechanism **Shooter**, **Setpoint topic** `Shooter Tuner/Speed (tps)`. Keep hands clear.
5. Good gains: **Save on robot**, then **Write to code** at the end of the day ([Tunables](#tunables)).

## Shot table with the Shooter Tuner

Only when you redo the shot table (`BioBuzzConstants.Shooter.SHOT_TABLE`, rows `{range in, speed ticks/s}`).

1. "Shooter Tuner", PLAY, press **A**. Set the range to the tape number (D-pad left / right, or the **Range (in)** slider).
2. Find the lowest speed that scores (D-pad up / down, or the **Speed (tps)** slider).
3. **Shot table** tab, **Shot table** card: **Record row** (the flywheel must be on). With **Robot record button** on (`Shooter/Record row`), the Driver Station lists the row too, same as **Y**.
4. **Send live**, then INIT again to use the rows. **Save on robot** keeps them. At the end of the day **Write to code**. **Revert** throws away rows not sent yet.

## Mechanism Tuning

"Kinetic Mechanism Tuning" (TeleOp, group "Kinetic") is run by the **Mechanisms** page. It can measure the flywheel (kS, kV, kA) without changing our code. Practice and pit only.

**Never press Save to make a Kinetic flywheel class.** Our `Launcher` uses the hub's own speed control (`setVelocity` with the 4 `FLYWHEEL_PIDF` gains). The two must never run on one motor.
Keep tuning with the **Flywheel tuner** ([Flywheel PIDF](#flywheel-pidf)).

## New in Kinetic 1.8.0

What 1.8.0 adds and how our robot uses it. Practice and pit only, like all of Kinetic.

**1.8.1** (fix): the **Hardware** page lists our devices and hub voltages right after the robot app starts. With 1.8.0 it stayed empty until an OpMode's INIT.

**1.8.2**: the **Field** card draws the robot outline from its real size around the rotation center (`Kinetic.setRobotExtents`), not centered on the pose. Our drive target `Field/Target` (the hold pose, or the end of the path the robot drives) is sent as the Kinetic target (`Kinetic.targetPose`) and shows as a dashed robot outline. It stays on the last target after the robot stops holding (Kinetic has no way to clear it).
The app can also **Connect over USB** (**Settings**, **Network**).

**1.8.3**: the robot size is also sent on its own (`Kinetic/RobotSize`), so the **Field** card knows our outline before any pose, even in "Pinpoint Live" or BioBuzzRobot on blocks. No code change: `DashboardSetup` already calls `setRobotExtents`.
The **Hardware** page now shows where each device is plugged in: the I2C bus (Pinpoint on bus 3), the Limelight as a USB network device, and the hubs' real serial numbers. The SDK's "Control Hub Portal" entry is gone from the list.

* **Marks:** route steps and counted shots show as labeled ticks on the graphs ([What the robot sends](#what-the-robot-sends)). Use them to line up a flywheel dip with its shot, or a slow step with the route.
* **Vision page** (Tune section): the **Limelight** card shows temperature, CPU, fps and pipeline. **Never press Switch.** Our code uses pipeline 0 (`HardwareNames.PIPELINE_INDEX`): on any other pipeline the camera status reads `WRONG_PIPELINE` and the camera gives no aim until the next INIT selects pipeline 0 again.
  The **MegaTag** card stays empty: our robot steers by the camera and sends no camera pose.
* **Mechanisms, Flywheel tools:** burst results (time to speed, the dip and recovery per POLLEN, shots per second), **Counted versus fed** and a hub PIDF starting point. Measure only, and compare with our 4 `FLYWHEEL_PIDF` gains. **Never Save** a Kinetic flywheel class ([Mechanism Tuning](#mechanism-tuning)).
* **Logs & Recordings:** **Export WPILOG** for a recording; **Model check** and **Compare runs** for flywheel step tests.
* **Drive Station** page: "Auto Route Picker" shows "then TeleOp: BioBuzzRobot" (its `preselectTeleOp`).
* **Tunables:** Kinetic now also lists plain objects inside a config class. Ours has none (only numbers, text, arrays and enums), so the list did not change.
* **Not used:** the adapters for FTC Dashboard, Road Runner, Pedro Pathing, Panels, FTCLib, SolversLib and NextFTC. `PedroDrive` already sends our pose, path and hold target; the Pedro adapter would send `Field/Robot` a second time.
  Since 1.8.2 the **Field** card draws our `Field/Target` as the dashed "Target" outline. **Wheel vectors** stays empty: we send wheel power, not wheel speed.

## Kinetic Drive Tuning

"Kinetic Drive Tuning" (TeleOp, group "Kinetic") is run by the **Drive Tuning** page. It moves nothing until the laptop starts a test. Practice and pit only.
Our drive numbers are in `pedro/Constants.java`, measured with Pedro's own tuners.

1. First: "00 Robot Check" shows 0 FAIL, and "Pedro Pose Live" shows the right signs (push forward: x goes up; push left: y goes up; turn left: heading goes up).
2. Run **Measure only** (it writes nothing). Compare with `pedro/Constants.java` and write the numbers down. Do not replace the Pinpoint pod offsets without comparing.
3. Before you apply anything: commit. Follower gains are written to code only: build and deploy, then run "PedroPathingAuto_Forward" and "PedroPathingAuto_Strafe". Worse? Go back to the commit.
4. One tuner at a time. A charged battery (tests need 12.0 V), clear floor, one person at **STOP** (or **Esc**).

## Hubs card

**Hardware** page, **Hubs** card: one row per hub (Control Hub and Expansion Hub) with input volts, current, temperature, **Firmware**, **Bulk reads** and **Hub warnings**.

* Reading the hubs costs loop time. It happens while the card (or a **Hub health** widget) is on screen with **Live hub readings** on. Leave the **Hardware** page when you are done. Never in competition mode.
* A firmware **!** mark (**Older than 1.8.2**, or **Differs from** between the hubs): write down both versions. A mentor updates them with REV Hardware Client.
* The status bar **fault chip** shows the newest fault (**Possible brownout** = a hub input at 9 V or less, **Hub not responding**, **Over-current**). It only shows things: Kinetic never stops our OpModes.
* "Kinetic Device Tester" (run by the **Hardware** page) has a **Current limit** and stops everything on a brownout sign. Fix the cause, then **Clear**.

## Printed controller sheet

The robot sends one label map per OpMode ("BioBuzzRobot", "Manual TeleOp", "Auto Route Picker", "Shooter Tuner", "00 Robot Check", "Limelight Diagnostic").

1. Laptop on the robot's Wi-Fi. INIT "BioBuzzRobot" on the Driver Station.
2. **Controllers** page, **Source**: **Robot**, **Labels**: **The running OpMode**. The labels show the badge **From robot**.
3. **Export PNG**. Good options: Theme **Print**, Gamepads **Both side by side**, **Binding table** on.

Change the words in `ControlLabels.java` and in [`CONTROLS.md`](CONTROLS.md) together.

## Robot log

**Logs & Recordings**, **Robot log**, source **Wi-Fi: whole log** or **Wi-Fi: robot files**.
To review a match: in the pit, USB data cable to the Control Hub, source **USB: device files**, open the match log in `FIRST/matchlogs`.
"Auto Route Picker" also writes a stopped route and its camera `CHECK` line to the Kinetic log, once each (not in competition mode).

## Checklists on the Test Day page

The **Test Day** page turns any Markdown file with `- [ ]` boxes into a checklist with Pass / Fail / Skip, notes and INIT / START / STOP buttons.
Click **Open…** (or **Checklists in your project**) and pick:

* [`docs/AUTOS.md`](AUTOS.md#new-auto-test-checklist): the new-auto test checklist;
* this file: [Kinetic checks to do later](#kinetic-checks-to-do-later);
* [`README.md`](../README.md#before-an-event): the steps before an event.

Do not press **Create a starter checklist**: it writes a generic "Test day checklist" file into `docs/`, and Test Day then opens that file on every visit. If it appears, delete it. **Export report** writes to `docs/test-results/`.

## Competition mode

The FTC rules allow only the Driver Station on the robot's Wi-Fi during a match (R704). Gamepads must be cabled (R904).

* Every Kinetic call in our code does nothing in competition mode. Our OpModes take no laptop input then; "Auto Route Picker" follows the Driver Station menu only.
* While competition mode is OFF, the INIT screens of "BioBuzzRobot", "Auto Route Picker" and "Manual TeleOp" show `Kinetic laptop link ON: run 'Kinetic Competition Mode' before matches`.
* Values **saved on the robot** still apply in competition mode: write them to code first.

The steps before and after an event are in [`README.md`](../README.md#before-an-event).

## Code & Deploy and Code Editor

* **Code & Deploy:** the **Build & Deploy** card has the tabs **Build**, **Deploy** and **Commit**. The **Project** card has a **History** tab: test an older commit (build and deploy it, then go back) or undo a commit with a new commit.
  Never test an older commit right before a match: deploy the commit you mean to compete with.
* **Code Editor** page: edit code inside Kinetic. **Check** (Ctrl+F9) compiles TeamCode and lists errors. It also shows our Markdown docs side by side. Android Studio stays our main editor.
* **Kinetic for Mac:** a `.dmg` for Apple Silicon and Intel Macs. macOS asks once to allow it (it is not signed).
* **Linked scripts:** Help and the Markdown preview do not run a linked script (a link to a `.bat` or `.sh` file shows it in its folder). Run `tools/render-autos.sh` from a terminal.

## After a Kinetic update

`KineticVersionTest` fails on purpose when the library copy changes (`KineticCore.VERSION` is not `CHECKED_KINETIC_VERSION`). Then:

1. Read Kinetic's changelog (the app shows it after an update).
2. Update our copy only with the app: **Settings**, **About**, **Robot library**, **Update Kinetic in this project**. Never edit `com/kinetic` by hand, and never update on a match day.
3. Build with JDK 17 ([Build and deploy](../README.md#build-and-deploy)).
4. Run `./gradlew :TeamCode:testDebugUnitTest`. Only `KineticVersionTest` may fail. Fix anything else first (`TunableRangesTest`, `KineticRangesMatchChecksTest`, `ControlLabelsTest`, `PureJavaBuildTest`).
5. Compare Kinetic's roles table ("How the default tabs find your data") with [What the robot sends](#what-the-robot-sends). If the library now sends a topic ours sends too, use the library's.
   Check that competition mode still turns every call off. Add new pages or cards the robot uses to this file and to [Kinetic checks to do later](#kinetic-checks-to-do-later).
6. Make TeamCode competition ready: build, deploy, INIT "BioBuzzRobot", "Auto Route Picker" and "Manual TeleOp" with no new warning.
7. Change `DashboardSetup.CHECKED_KINETIC_VERSION` to the new version and the version at the top of this file. Run the tests again (all pass). Commit.

## Kinetic checks to do later

Robot on blocks, no POLLEN unless a box says so. One person at the Driver Station **STOP**. Write down the numbers the boxes ask for.

- [ ] **K1** Laptop on the robot's Wi-Fi. Open Kinetic, then **File**, **Download from robot…**, **Full reload** ([Team layout](#team-layout)).
  You should see: the robot connected (`192.168.43.1:5810`, or `:5812`), live telemetry, the 10 tabs Pit, Route, Auto, TeleOp, Flywheel, Shot table, Vision, Drive, Health, Testing, and **Settings**, **About** shows Kinetic 1.8.3 or newer.
- [ ] **K2** **Code & Deploy**: the **Project** card shows the tabs Overview, History, Folder, GitHub, Robot, and the **Build & Deploy** card. **Build & Deploy** once.
  You should see: every step ✓ and "the robot runs your current commit".
- [ ] **K3** **"Manual TeleOp"**: INIT, PLAY, move the left stick. Kinetic opens the **TeleOp** tab by itself.
  You should see: **Drive** tab, the **Wheels** card follows the stick; **Heading** follows the robot; **Health** tab, **Loop time** about ____ ms (leave **Live hub readings** off). STOP.
- [ ] **K4** **"Shooter Tuner"**: INIT, PLAY, press **A**. Kinetic opens the **Flywheel** tab by itself.
  You should see: the **Flywheel tuner** with target, measured speed, the 4 `FLYWHEEL_PIDF` gains, and **At speed** on.
- [ ] **K5** **Shot table** tab, **Shot table** card, settings: **Robot record button** on. **Record row**.
  You should see: "Added row {39.0, 1125}" (or "Replaced row ...") on the laptop, and `{39.0, 1125},` under "Recorded rows" on the Driver Station. Then **Revert** in the card (do not **Send live**).
- [ ] **K6** Still in "Shooter Tuner", flywheel at speed: feed 3 POLLEN, one at a time (nobody in front).
  You should see: `Shooter/Shots` (not `Shooter/ShotsCounted`) goes 1, 2, 3, the same as "Shots counted by dip" on the Driver Station. A new INIT starts it at 0. STOP.
- [ ] **K7** **"Auto Route Picker"**: INIT (do not PLAY). Pick a route on the laptop's **Auto choices**, then one with LB / RB and the D-pad.
  You should see: both ways change the route (and `Auto/Set`); the **Route** tab's **Field** card draws it; **Place robot** shows where to place the robot and **Route check** the set, the route and the errors and warnings; the **Pit** tab's **Robot status** shows READY or REFUSED. STOP.
- [ ] **K8** INIT **"BioBuzzRobot"**. **Controllers** page, **Source**: **Robot**, **Labels**: **The running OpMode**.
  You should see: the labels with the badge **From robot**, the same as [`CONTROLS.md`](CONTROLS.md). STOP.
- [ ] **K9** No OpMode running. **Hardware** page, **Hubs** card, **Live hub readings** on. Driver Station battery ____ V.
  You should see: both hubs, each **Input** within about 0.5 V of the battery, **Firmware** with no **!** mark, no **Hub warnings**. Then leave the **Hardware** page.
- [ ] **K10** **Code Editor**: open `docs/AUTOS.md` with the preview, then **Check** (Ctrl+F9).
  You should see: the doc side by side with its preview, and no errors in **Problems**.
- [ ] **K11** **"Auto Route Picker"**: pick a short route, PLAY, let it finish (robot on blocks is fine). **Logs & Recordings**, the newest recording.
  You should see: marks `Auto step 1`, `Auto step 2` ... and `Auto done` on the graph, in step order. Write down any step that took much longer than planned ____ .
- [ ] **K12** **"Shooter Tuner"**, flywheel at speed: feed 2 POLLEN. **Flywheel** tab, **Flywheel tuner** graph.
  You should see: a `Shot 1` and a `Shot 2` mark on each speed dip.
- [ ] **K13** **Vision** page (Limelight on): look only, do not press **Switch**.
  You should see: the **Limelight** card with temperature ____ °C, fps ____ and pipeline 0.
- [ ] **K14** No OpMode running, then INIT each of "Auto Route Picker", "BioBuzzRobot", "Shooter Tuner", "Limelight Diagnostic", "Pedro Pose Live" and "00 Robot Check" (STOP after each).
  You should see: Pit, then Route, TeleOp, Flywheel, Vision, Drive and Health open by themselves (Auto opens at PLAY of "Auto Route Picker"). Write down any that did not ____ .
- [ ] **K15** Every tab at the laptop's normal window size (1366 x 768 or larger), layout locked, **Topics** panel closed.
  You should see: every tab without scrolling; no card says **Waiting** after its OpMode ran (except the Drive tab's **Wheels** before Manual TeleOp ran). Write down any card that is empty, cut off or too small ____ .
- [ ] **K16** No OpMode running. **Hardware** page (Kinetic 1.8.3).
  You should see: the Pinpoint on the Control Hub, I2C bus 3; the Limelight as a USB network device; no "Control Hub Portal" row. In the topic list, `Kinetic/RobotSize` = 17.992, 16.867, 8.639, 8.228, 8.996, 8.996 (in) before any OpMode runs.
