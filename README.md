# Team 38063 BIOBUZZ robot code (FTC 2026-27)

Robot code for our goBILDA StarterBot (converted to mecanum wheels) in the FIRST Tech Challenge game **BIOBUZZ**.
It uses the FTC SDK, Pedro Pathing with a goBILDA Pinpoint for odometry, and a Limelight 3A camera.
The intake is at the front. The shooter (a flywheel, a feeder servo and a gate arm between them) and the camera face the back. The gate arm holds the POLLEN back. In BioBuzzRobot and AUTO it opens only while the robot stands still (in AUTO also during the wait for the HIVE tip), never while it moves. With no odometry it opens once the flywheel is fast enough (Manual TeleOp and the hand shot: `Shooter.MANUAL_MIN_TPS`, 822 ticks/s) or at speed (auto-score, AUTO after a Pinpoint fault).

The other guides:

* [`docs/CONTROLS.md`](docs/CONTROLS.md): every button of every OpMode.
* [`docs/AUTOS.md`](docs/AUTOS.md): the 9 autonomous routes, how to pick one, the partner-team routes, and the test checklist for the new autos. Pictures: [`docs/autos/index.html`](docs/autos/index.html).
* [`docs/KINETIC.md`](docs/KINETIC.md): the Kinetic laptop app (what the robot sends, tuning, competition mode, updates).
* [`docs/booklet/BIOBUZZ-drive-team-booklet.pdf`](docs/booklet/BIOBUZZ-drive-team-booklet.pdf): the drive team booklet to print ([Print the drive team booklet](#print-the-drive-team-booklet)).

**Contents**

* [OpModes on the Driver Station](#opmodes-on-the-driver-station)
* [Match day](#match-day)
* [Print the drive team booklet](#print-the-drive-team-booklet)
* [Build and deploy](#build-and-deploy)
* [Troubleshooting](#troubleshooting)
* [After a change to the robot](#after-a-change-to-the-robot)
* [Robot configuration](#robot-configuration)
* [Where the numbers live](#where-the-numbers-live)
* [Folders](#folders)

## OpModes on the Driver Station

| OpMode | Group | What it is for |
|---|---|---|
| BioBuzzRobot | 0 Competition | **The competition TeleOp: use this in matches.** Hold RT to auto-aim and shoot, hold LT at a FLOWER to collect its POLLEN with the shovel, hold D-pad down to park, Menu switches field/robot-centric. The Auto Route Picker picks it after AUTO. |
| 00 Robot Check | 1 Start here | A guided test of every part, robot on blocks. Run it after a change to a part or a cable. |
| Pinpoint Live, Pedro Pose Live | 1 Start here | Show what the odometry counts while you push the robot. Motors stay off. |
| Auto Route Picker | 2 Autonomous | **The way to run an auto.** Pick one of the 9 routes, the alliance and the park side at INIT ([`docs/AUTOS.md`](docs/AUTOS.md)). |
| Manual TeleOp | 3 Backup | The backup TeleOp: drive, aim and shoot by hand (no camera, no odometry). Only when BioBuzzRobot cannot run. |
| Limelight Diagnostic, Shooter Tuner, Gate Servo Setup, Shovel Servo Setup | AutoShoot | Check the camera; build the shot table; check the gate arm's closed and open positions; measure the FLOWER shovel's hard stop, out angle and direction. |
| PedroPathingAuto_Forward, _Strafe | Autonomous | Pedro path tests. They stop if a leg takes over 6 s or the robot gets 60 in from its start. |
| Kinetic Competition Mode | Kinetic | Turns the Kinetic laptop link off (or on) for an event: PLAY switches it. Run it before every event ([Before an event](#before-an-event)). |
| Kinetic Device Tester, Kinetic Drive Tuning, Kinetic Mechanism Tuning | Kinetic | Run only by the Kinetic laptop app. Practice only. Never **Save** a Kinetic flywheel class ([`docs/KINETIC.md`](docs/KINETIC.md#mechanism-tuning)). |

The Pedro tuners are a web page, not a list item: `http://192.168.43.1:10158` on the robot's Wi-Fi (only after a change to the wheels, pods or weight).

**Buttons** (all of them: [`docs/CONTROLS.md`](docs/CONTROLS.md)):
BioBuzzRobot: RT = auto-score, LT = FLOWER collect (shovel), D-pad down = park, D-pad up = shoot by hand, right bumper = intake, left bumper = slow, Y / B / A = reverse, Menu = field/robot-centric.
Manual TeleOp (backup): RT = shoot; LT = shovel out + intake; the same RB, LB and Y / B / A; D-pad = shoot speed.

## Match day

**Safety.** Robot on blocks for a motor test, POLLEN out. Hands, hair and sleeves away from the wheels, the front roller and the back flywheel.
One person always holds the Driver Station, ready to press **STOP**. Stand clear when the robot drives itself (auto-score, park, an auto).
Shoot only into the cell that is UP.

### Before an event

During matches only the Driver Station may be on the robot's Wi-Fi (rules R704 and R904).
Values saved on the robot from Kinetic still apply in competition mode, so write them into the code first ([`docs/KINETIC.md`](docs/KINETIC.md#competition-mode)).

- [ ] **E1.** Programmer: Kinetic **Tunables** page, filter **Saved on robot**. **Write to code…** the values to keep. [Build and deploy](#build-and-deploy) and commit. Then **Revert all**.
  You should see: the **Saved on robot** filter is empty.
- [ ] **E2.** Print the drive team booklet ([Print the drive team booklet](#print-the-drive-team-booklet)): checklists, controllers, every auto.
- [ ] **E3.** Driver Station: TeleOp, group "Kinetic", **"Kinetic Competition Mode"**. INIT.
  You should see: `Tuned values: all match the code.` If not: a programmer does E1 again.
- [ ] **E4.** PLAY.
  You should see: `Competition mode flag written: Kinetic is off.` It stays on after a restart. STOP.
- [ ] **E5.** INIT **"BioBuzzRobot"**, then **"Auto Route Picker"**, then **"Manual TeleOp"**.
  You should see: no `Kinetic laptop link ON` line, no `Manual TeleOp WARNINGS` line and no `Constants WARNINGS` line.
  `Kinetic laptop link ON`: E3 and E4 again. `Manual TeleOp WARNINGS` or `Constants WARNINGS`: a programmer fixes the setting it names (E1 for a value saved on the robot).
- [ ] **E6.** Programmer: every team laptop: Kinetic **Settings**, **Network**, **Competition mode** on. Then keep every laptop off the robot's Wi-Fi for the whole event.
- [ ] **E7.** Pack: charged batteries, gamepads with USB cables (no Bluetooth), the drive team booklet printed.
- [ ] **New venue:** [build and deploy](#build-and-deploy) if the code changed, pair the Driver Station, check the OpMode list (table above), and drive "BioBuzzRobot" once.
- [ ] **After the event:** run "Kinetic Competition Mode" again and press PLAY (`Competition mode flag removed.`).

### Before every match

Step 1 in the pit, with no POLLEN in the robot. Steps 2 to 8 at the field, about 60 seconds:

1. In the pit, before you queue, POLLEN out: INIT "BioBuzzRobot", connect gamepad 1 (**Menu and A**), PLAY, drive once (stick forward, stick right, turn right), press Y, B, A, hold D-pad up with the robot still: the gate arm opens; let go: the flywheel stops and the gate closes. Then STOP.
2. Put in a fresh battery.
3. Check that the Driver Station shows the configuration name.
4. TeleOp, group "0 Competition", **"BioBuzzRobot"**. INIT. Check each line:
   - [ ] No error.
   - [ ] The Drive line says `Drive: Pedro + Pinpoint`.
   - [ ] No `Constants WARNINGS` line (it names a setting: fix it first). A list of numbers still to measure is normal (auto times nobody has measured yet).
   - [ ] No `Kinetic laptop link ON` line on either TeleOp (else run "Kinetic Competition Mode").
   - [ ] No `NO GATE SERVO` line, and the gate arm is closed (20 deg up from straight left).
   - [ ] No `NO SHOVEL SERVO` line, and the shovel is stowed (just off its hard stop).
   If you see `LEGACY drive`, or the camera does not work: use the backup "Manual TeleOp" (group "3 Backup") for this match. Its INIT must show no `Manual TeleOp WARNINGS` line.
5. Load exactly 4 POLLEN pre-loads, in the robot or on our tiles touching it (rule G304.G). Not 3, not 5.
6. Connect gamepad 1: press **Menu and A** together.
   A second person's gamepad 2 (optional): press **Menu and B** together. Never press Menu and A on the second pad: it takes over driving.
   Logitech gamepad: the light next to **MODE** must be off.
7. "BioBuzzRobot": press **D-pad left** (RED) or **D-pad right** (BLUE) during INIT. The gamepad light shows the alliance.
8. Press STOP before you choose the auto.

### Choosing the auto

1. **Ask the partner team** what their auto does and when its tip of our HIVE is COMPLETE. Pick the route with [How to pick a route](docs/AUTOS.md#how-to-pick-a-route).
   Partner is COASTSIDE CIRCUITS: route 7 (WATER BEARS). Partner is MERCY MECHS: route 8 (M&Ms). Partner is TEAM M: route 9 (M²; the Driver Station writes M^2). See [TEAM ROUTES](docs/AUTOS.md#team-routes-routes-7-to-9).
   Shooter broken: route 6 `red_leave_park` (no shooting, no camera).
2. Autonomous, group "2 Autonomous", **"Auto Route Picker"**. Check that the 30 s timer next to the OpMode name is ON (rule G305). INIT. Gamepad 1: **Menu and A** together.
   The routes come in 4 sets: SELF TIP (routes 1–2), PARTNER TIP (3–5), NO TIP (6), TEAM ROUTES (7–9).
   **LB / RB** = previous / next set. **D-pad down / up** = next / previous route in that set (it wraps inside the set).
   It opens on `Set 1/4: SELF TIP` and route 1 (`Route 1/9: SHOOT 4, SIDE FLOWER, SHOOT 4, FLOWER, PARK`). **D-pad left** = RED, **D-pad right** = BLUE.
   **X** = park at the other end of the LOADING ZONE (LEFT / RIGHT as you see it). The `Park` line shows the side. Ask the partner where it parks and take the other end ([Park side](docs/AUTOS.md#park-side)).
3. **Place the robot** in the tile the `Start` line names, for example `Start C1: front on audience wall, centered on C1`.
   Put the side it names against that wall, square to the floor tiles ([Place the robot](docs/AUTOS.md#place-the-robot)).
   The robot believes it stands where the screen says.
4. Wait for `>>> READY` on the first line. There must be no `Camera ...` line: if one shows, fix the camera first. Clear the path, stand back, press PLAY.
   `>>> REFUSED:` and a reason (for example `camera not working, this route needs it`) = the robot will not move: fix it or pick another route ([On the Driver Station](docs/AUTOS.md#on-the-driver-station)).
   Anything unsafe during the run: press STOP and read the `PROBLEM` line.

### After the auto

When AUTO ends, the Driver Station has already picked **"BioBuzzRobot"**. Press INIT and check the alliance (D-pad left = RED, D-pad right = BLUE).
The `Start` line should say AUTO (where the auto ended): if an autonomous ended (or was stopped) less than 30 s ago, AUTO is already chosen.
RT steps through the choices (the order is NONE, AUTO, START PLACE; the `Start` line shows the choice).
`START PLACE` = the robot in the middle of tile C1, front on the audience wall (BLUE: tile D6, front on the rear wall). If the robot was moved after the auto, choose NONE: the camera finds the position. Then PLAY.
If the screen says `SHOVEL OUT from AUTO`, the auto ended in a FLOWER: the shovel stays out; drive straight back about 8 in and it stows.
Both TeleOps start robot-centric (`Driving.FIELD_CENTRIC_START`). After a Menu press to field-centric, if the `Sticks` line says `hold View to set heading`, face the robot away from you and hold **View** 0.5 s (two blips).

With the backup "Manual TeleOp", only for field-centric (Menu): face the robot away from you (toward the other alliance's wall) and hold **View** 0.5 s until `HEADING NOT ZEROED` is gone.

### During TeleOp

* Hold **RT**: auto-score (drive to the UP cell, aim, shoot). The flywheel and feeder keep going until you let go: no time limit. Hold **D-pad down**: park in our LOADING ZONE. Let go to stop either one.
* Pre-spin: when the camera sees our UP cell 72 in away or closer, the flywheel spins up by itself before RT (gate closed, feeder off: nothing is shot). A spinning flywheel with RT up is normal.
* The feeder runs at 0.3 power: about 0.7 s per POLLEN (measured 2026-12-16; 0.4 was tried and set back).
* Come EMPTY to a FLOWER (no POLLEN counter in TeleOp; rule G407: at most 4 balls). Next to it, hold **LT**: the robot centers on it, puts the shovel out, drives in, takes the POLLEN with the intake, backs out and stows the shovel (one rumble). Let go early: the shovel stays out until you have backed clear. RT and D-pad down wait while the shovel is out: let go and press again.
* Driving and turning at once: the drive keeps its power, the turn gets the rest (full drive + full turn = drive 0.7, turn 0.3; `Driving.BIOBUZZROBOT_TURN_WHILE_DRIVING`).
* **Y** or **B** cancels auto-score. A hard push of the left stick cancels any automatic driving.
* A jam: hold **Y** (feeder backward) or **B** (flywheel backward). A POLLEN stuck in the front: hold **A** (roller backward).

### After the match

1. Robot off. Battery out and on the charger.
2. Write down for the programmers: the auto, the partner's tip COMPLETE time, the result, and a photo of any `PROBLEM` line (the hub log keeps it too).
3. Look over the robot: wheels, front roller, flywheel, cables, the camera and its cable.
4. Shots high or short in "Manual TeleOp"? Write down the speed that scored ([Troubleshooting](#troubleshooting)).
5. Another match soon: start again at [Before every match](#before-every-match).

## Print the drive team booklet

[`docs/booklet/BIOBUZZ-drive-team-booklet.pdf`](docs/booklet/BIOBUZZ-drive-team-booklet.pdf) is the paper copy for the drive team and our alliance partners.
Print it on US Letter, landscape, single-sided (black and white is fine). It has the match checklist of this page, the "BioBuzzRobot" gamepad 1 drawing,
how to choose the auto, the alliance partner page and one page per TEAM ROUTE partner, one page per auto (RED and BLUE side by side, with the steps),
the Driver Station messages, troubleshooting and the indicator light.

It is made from the code and from this page, so it never needs editing by hand. After a change to the code, the buttons or the match-day text here, make it again:

```bash
tools/render-booklet.sh     # Git Bash; needs a JDK and Microsoft Edge or Google Chrome
```

It writes [`docs/booklet/booklet.html`](docs/booklet/booklet.html) and prints it to the PDF. Commit both. The unit tests fail when the committed booklet no longer matches the code.

## Build and deploy

Every time the code changes. The build needs **JDK 17**.

* **Android Studio:** first time only: **File**, **Settings**, **Build, Execution, Deployment**, **Build Tools**, **Gradle**, **Gradle JDK**: pick a JDK 17 (Eclipse Adoptium 17), not the built-in JBR.
  Open this project and wait for the progress bar to end. Plug the laptop into the Control Hub with a USB cable. Choose `TeamCode` next to the green Run triangle and press Run.
* **Terminal** (Git Bash, project folder, `JAVA_HOME` set to a JDK 17):

  ```bash
  export JAVA_HOME="C:\Program Files\Eclipse Adoptium\jdk-17.0.19.10-hotspot"   # your JDK 17 folder
  ./gradlew :TeamCode:assembleDebug                                  # build the robot app
  adb install -r TeamCode/build/outputs/apk/debug/TeamCode-debug.apk  # put it on the robot (USB)
  ./gradlew :TeamCode:testDebugUnitTest                              # unit tests on a laptop, no robot needed
  tools/render-autos.sh                                              # redraw docs/autos after a route change (tools\render-autos.bat on Windows)
  ```

  By Wi-Fi: join the robot's Wi-Fi, `adb connect 192.168.43.1:5555`, then the same `adb install`. (`adb` is in `%LOCALAPPDATA%\Android\Sdk\platform-tools`.)
* **Kinetic:** **Code & Deploy**, JDK 17, pick Wi-Fi or USB, **Build & Deploy**.

You should see: `BUILD SUCCESSFUL`, then `Success` (Kinetic: every step ✓ and "the robot runs your current commit"), and the OpModes of the table above on the Driver Station.
If not: try another USB cable (some only charge). Ask a mentor. Do not edit code to "fix" a build error.

## Troubleshooting

Only problems that can happen at a match. If an auto is refused or stops, see [On the Driver Station](docs/AUTOS.md#on-the-driver-station).

| What you see | What to try |
|---|---|
| An OpMode refuses to start at INIT (`... has errors`) | The message names the setting. Fix that number, or press **Revert** for that value on the Kinetic dashboard. |
| The Driver Station does not list the OpModes | [Build and deploy](#build-and-deploy) again. |
| "BioBuzzRobot" says `LEGACY drive`, or every auto is refused with `odometry failed` | The odometry (Pinpoint and the path follower) did not start. Check the name `pinpoint`, its I2C cable (bus 3) and the pod cables (forward = X port, sideways = Y port). Restart the robot app. Use "Manual TeleOp" meanwhile. |
| "NO Limelight", `NO LINK`, `NOT_CONNECTED`, `NO_RESULT`, `STALE`, `STALLED` or `WRONG_PIPELINE` | Cable in the Control Hub's **blue** USB 3 port. Wait 20 s after power-on. The name must be exactly `limelight`. Pipeline 0 must be the AprilTag pipeline. |
| The camera sees no tags | Exposure (redo it under the field's lights), marker size 82.55 mm (the printed tags measure 82.5 mm; the code scales the Limelight's distances by `Vision.CAMERA_DISTANCE_SCALE`, 0.96: the camera reads about 4% long), ID filter `30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45`, Full 3D on. Then the [camera check](#camera-check). |
| The robot will not shoot | Read the `Waiting:` or `Stopped:` line ([table below](#waiting-and-stopped)). |
| The flywheel never gets to speed | Fresh battery. Check the flywheel cable and encoder (Robot Check). |
| A POLLEN is jammed | Hold **Y** (feeder backward) or **B** (flywheel backward); in "BioBuzzRobot" let go of RT first. Stuck at the intake: **A** (roller backward). Still stuck: robot off, free it by hand with a mentor. |
| Shots high or short ("Manual TeleOp") | D-pad up or down until it scores. After the match set the manual flywheel speed on the dashboard to that speed (`Shooter.MANUAL_TARGET_TPS`), and the feed-start speed to about three quarters of it (`Shooter.MANUAL_MIN_TPS`; now 822 of 1125 counts per second). |
| **IMU LOST** (long buzz) | ("Manual TeleOp") The drive is robot-relative (stick up = robot forward) until the gyro works again. If the screen says `IMU came back`, face the robot away from you, hold View, then press Menu. Tell a mentor. |
| `GYROS DISAGREE` ("BioBuzzRobot") | The Pinpoint and hub gyros turned differently. Keep driving. After the match check the Pinpoint cable (I2C bus 3) and tell a mentor. |
| The `Position` line stays `UNKNOWN` | The camera must see 2 or more tags of one HIVE cell (back of the robot toward the HIVE). |
| `NO SHOVEL SERVO` at INIT, or the shovel does not move | Add a **Servo** named `shovel` on Control Hub servo port 3 (servo mode: programmer "S"). Check its cable. Driving and shooting still work without it. Wrong side or wrong angle: "Shovel Servo Setup" ([after a change](#after-a-change-to-the-robot)). |
| The shovel stays out after you let go of LT | It waits until the robot is 8 in clear of the FLOWER (or 3 s): drive straight back. Auto-score and park stow it at once. |
| "Park refused" | `Position` must say `KNOWN`: let the camera see HIVE tags, then hold D-pad down again. "no safe route": try from open floor. |
| It goes to the wrong side after a tip | Let go of RT. The camera alone decides which cell is UP: do the [camera check](#camera-check) after the match. |

### Waiting and Stopped

`Waiting:` = the feeder is paused until this clears. `Stopped:` = the robot gave up and you drive; let go of RT, then press it once more to retry.
The hub log also writes the code name behind each line (`auto-score code`), for a mentor.

| Word | Meaning | What to do |
|---|---|---|
| `Waiting: position unknown` | The robot does not know its field position (`POSE_UNTRUSTED`). | Let the camera see HIVE tags. |
| `Waiting: UP cell not confirmed`, `Waiting: HIVE tags lost` | The camera has not confirmed the UP cell, or lost its tags (`HIVE_UNCONFIRMED`, `TAGS_LOST`). | Keep the UP cell's tags in view. Wait if the HIVE is tipping. |
| `Waiting: too far or too close` | Too far from or too close to the HIVE to shoot (`OUT_OF_RANGE`). | Drive to about 39 in from the HIVE. |
| `Waiting: robot still moving`, `Waiting: not aimed yet` | Not still yet, or not pointed at the cell yet (`ROBOT_MOVING`, `HEADING_ERROR`). | Wait. |
| `Waiting: flywheel speeding up` | The flywheel is not at speed yet (`FLYWHEEL_NOT_AT_SPEED`). | Wait. If it never feeds, fresh battery. |
| `Waiting: gate opening` | The gate arm opens only once the robot stands still, then swings open; the feeder starts once it is fully open (`GATE_OPENING`). | Stand still (about a quarter second). |
| `4 counted: let go when empty` | 4 shots counted (one buzz pattern). The feeder keeps running while you hold RT. | All shot: let go. |
| `Stopped: position unknown`, `Stopped: camera sees no tags` | The camera sees no HIVE tags, so the position or the UP cell is not known (`NO_POSE`, `HIVE_NOT_VISIBLE`). | Let go of RT. Back of the robot toward the HIVE, press again. |
| `Stopped: no safe spot, open floor` | No safe spot to shoot from (`NO_FEASIBLE_POSE`). | Let go of RT. Open floor, press again. |
| `Stopped: drive took too long`, `Stopped: robot blocked`, `Stopped: could not aim in time` | Blocked, or could not settle on the aim in time (`APPROACH_TIMEOUT`, `APPROACH_STALLED`, `ALIGN_TIMEOUT`). | Let go of RT. Clear the way. Camera check after the match. |
| `Stopped: you pushed the left stick` | You pushed the left stick hard (`DRIVER_OVERRIDE`). | Let go of RT and press it again. |

### Camera check

Do this when the camera seems wrong, or after a change to the camera mount.

1. Put the robot on the start place: RED, front touching the audience wall, centered on tile C1. (BLUE: front touching the rear wall, centered on tile D6.)
2. TeleOp, group "AutoShoot", "Limelight Diagnostic". INIT. D-pad left (RED) or D-pad right (BLUE). Wait for `connected=true pipeline=0` and fps above 0. PLAY. The robot does not drive.
3. The "Frame" line says `OK` and `tags` is above 0. The cell line says `Cell ...: UP  4 tags`.
   Tag numbers: red audience side 34-37, red far side 30-33, blue audience side 38-41, blue far side 42-45.
4. The `dx / dy` line is within about 1 in each. dx (across the field) and dy (toward the rear wall) are how far, in inches, the camera's place is from where you put the robot. The stated place is the middle of tile C1, the same as the start place, so dx should be about 0 in. (BLUE: tile D6.)
5. The range in the `range / aim` line matches a tape within about 1 in: tape from the shooter exit (where the POLLEN leaves the shooter) to the **foot line** of the HIVE frame at the end you shoot into, then **add 3 in**.

Still wrong? Tell a mentor (`Vision.CAMERA_*` settings in `BioBuzzConstants`).

## After a change to the robot

Everything here has passed on the robot. Redo a step only after the change it names.

* **A part, a cable or the configuration:** "00 Robot Check" (group "1 Start here"), robot on blocks, until `RESULT: ... 0 FAIL`.
* **Wheels, odometry pods or weight:** the Pedro tuners (`http://192.168.43.1:10158`): Mecanum Tuner, Pinpoint Tuner (3 runs, use the average), Foresight Tuner, then "PedroPathingAuto_Forward" and "PedroPathingAuto_Strafe" (each ends within about 1 to 2 in of its start).
* **The Control Hub's mounting:** the heading test in "Manual TeleOp" (a quarter turn counter-clockwise reads about +90). Ours: `HardwareNames.HUB_LOGO_FACING = LEFT`, `HUB_USB_FACING = BACKWARD`.
* **The camera mount or Limelight software:** upload `docs/limelight/AprilTagsFTC_pipeline0.vpr` to pipeline 0, type the ID filter (above), redo the exposure, then the [camera check](#camera-check).
* **The gate arm or its servo:** "Gate Servo Setup" (group "AutoShoot"): CLOSED = 20 deg up from straight left, OPEN = 60 deg up from straight left. Wrong side: flip `Gate.LEFT_IS_LOWER_POSITION`. Time the open swing (its B button and the hub light, see [CONTROLS.md](docs/CONTROLS.md#gate-servo-setup)) and set `Gate.OPEN_SEC` to it (measured 2026-12-09: about 0.25 s, used as is; if a POLLEN still hits the arm, add about 0.03 s).
* **The FLOWER shovel or its servo:** "Shovel Servo Setup" (group "AutoShoot", [CONTROLS.md](docs/CONTROLS.md#shovel-servo-setup)): press A; if D-pad up swings the shovel IN, press LB; jog to the hard stop, X; jog to full extension, B; type the lines it shows into `BioBuzzConstants.Shovel`; film A then Y for `Shovel.EXTEND_SEC`. Then "00 Robot Check" step 9.
* **The flywheel or the shooter:** "Shooter Tuner" ([`docs/KINETIC.md`](docs/KINETIC.md#shot-table-with-the-shooter-tuner)): rows into `Shooter.SHOT_TABLE`, speed into `Shooter.MANUAL_TARGET_TPS`.
  Then re-measure the distance from the ball exit to the cell opening center with a tape, with the robot on the C1 start (wedge tips on the audience wall): it should be 40.1 in; else tell a mentor. Every shot is from 33 to 43 in (`Shooter.SHOT_TABLE`).
* **Something that sticks out of the robot:** measure from the center of rotation to each edge: `Robot.FRONT_EXTENT_IN`, `REAR_EXTENT_IN`, `LEFT_EXTENT_IN`, `RIGHT_EXTENT_IN`.
  Also set the new outside size: `Robot.LENGTH_IN` and `Robot.WIDTH_IN`. All six are set only in the code, then [build and deploy](#build-and-deploy).
  FRONT + REAR must equal LENGTH_IN and LEFT + RIGHT must equal WIDTH_IN, or "BioBuzzRobot" and every auto refuse at INIT.
* **A lost robot configuration:** rebuild it from [Robot configuration](#robot-configuration).

## Robot configuration

Keep this for the day a configuration is lost (a new Control Hub, a reset). Driver Station: three-dot menu, **Configure Robot**, one entry per part.
**The names must be exactly as written, capital letters included**, and each part must be on the port it is really plugged into.

| Name | Part | Type | Where |
|---|---|---|---|
| `frontLeft`, `frontRight`, `backLeft`, `backRight` | the four wheel motors | goBILDA 5202 motor | Control Hub motor ports 0, 1, 2, 3 |
| `pinpoint` | goBILDA Pinpoint (odometry computer) | goBILDA Pinpoint | Control Hub I2C **bus 3** |
| `imu` | the Control Hub's built-in gyro | REV internal IMU (BHI260AP) | Control Hub I2C bus 0 |
| `intakeMotor` | the front roller | goBILDA 5202 motor | Expansion Hub motor port 0 |
| `flywheel` | the flywheel at the back | goBILDA 5202 motor | Expansion Hub motor port 1 |
| `feeder` | the feeder at the back | continuous-rotation servo | Expansion Hub servo port 0 |
| `shovel` | the FLOWER shovel at the front (goBILDA 2000-0025-0002 torque dual mode servo, set to **servo** mode: programmer switch "S") | **Servo** (not continuous) | Control Hub servo port 3 |
| `gate` | the gate arm between the feeder and the flywheel (goBILDA dual mode servo, set to **servo** mode: programmer switch "S") | **Servo** (not continuous) | Control Hub servo port 4 |
| `light` | the indicator light (goBILDA RGB light 3118-0808-0002) | **Servo** | Control Hub servo port 5 |
| `limelight` | the Limelight 3A camera | Ethernet device (scan, then rename) | Control Hub **blue** USB 3 port |

* **`imu` missing:** open the configuration, **Control Hub Portal**, **Control Hub**, **I2C Bus 0**, add **REV Internal IMU** (BHI260AP unless the hub says BNO055), name it `imu`. Without it "Manual TeleOp" drives robot-centric only.
* **`gate` (the gate arm):** closed = arm 20 deg up from straight left (at INIT too), open = 60 deg up from straight left. The servo's middle (the programmer's "P" key) = arm straight up. It opens while the robot stands still: during the AUTO tip wait (flywheel already spinning for the volley) and the aim, never while moving. It opens once the robot has stood still for `Gate.STILL_SEC` (0.05 s; still = below `Gate.STILL_SPEED_IN_PER_SEC` 3 in/s and `STILL_TURN_DEG_PER_SEC` 15 deg/s, and not told to drive). If the robot moves before the first POLLEN (also an unplanned camera turn after the tip wait), it closes again and the opening starts over. In AUTO it is closed when no volley follows the wait (gave up, volley skipped), and it stays closed in a wait when the plan says the camera turns the robot before the volley. With no odometry (Manual TeleOp) it opens once the flywheel is fast enough (`Shooter.MANUAL_MIN_TPS`, 822 ticks/s). The feeder waits until it is fully open (`Gate.OPEN_SEC`, 0.25 s) and the flywheel is at speed (hand shots: fast enough, 822 ticks/s); once a POLLEN went through it stays open (speed dips do not close it), and it closes when shooting ends or you let go. Check it with "Gate Servo Setup" (group "AutoShoot"): A = open / close, Y = middle (arm straight up). "00 Robot Check" step 8 opens and closes it too. If CLOSED leans right, flip `Gate.LEFT_IS_LOWER_POSITION`. Missing, the robot still shoots and INIT warns.
* **`shovel` (the FLOWER shovel):** passive wedges sit in the front corners (no corner servos any more). The shovel rests against a hard stop; STOWED = `Shovel.STOWED_DEG` (3 deg) off it, held from INIT on (the servo is never switched off, so the shovel never hangs loose); EXTENDED = `Shovel.EXTENDED_DEG` from the stop, swung FORWARD and down over the front (the servo turns the shovel directly, no gears). It is out only while LT is held (BioBuzzRobot's FLOWER collect, or Manual TeleOp) and during an AUTO FLOWER collect ([AUTOS.md](docs/AUTOS.md#the-9-routes)); stowed the rest of AUTO, during auto-score and park, at STOP and after a loop error. Check it with "Shovel Servo Setup"; "00 Robot Check" step 9 swings it out and back. Missing, the robot still runs and INIT warns.
* **`limelight` missing:** camera on (green light, 20 s) in the blue USB 3 port. **Control Hub Portal**, **Ethernet Devices**, scan, add **Limelight 3A**, name it `limelight`.

A copy of the working configuration is `robot-config/Competition.xml`. The names are in `HardwareNames.java`. Save the configuration and make it active.

## Where the numbers live

All files are in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/`. In Android Studio press `Shift` twice and type the file name.

| To change | File |
|---|---|
| How the robot behaves: sizes (`Robot`), shooter and shot table (`Shooter`), camera mount (`Vision`), camera steering (`CameraServo`), driving feel (`Driving`), intake powers (`IntakePower`), auto timings (`Auto`) | `BioBuzzConstants.java` |
| A gamepad button | `Controls.java` |
| A Driver Station device name | `HardwareNames.java` (only if the robot configuration changes) |
| Game rules and field sizes (a mentor, only after a Q&A or a test on a real HIVE) | `GameRules.java`, `FieldGeometry.java` |
| Advanced, ask a mentor: auto-aim, park, positioning, route checker, Robot Check | `AutoAimSettings.java`, `AutoPlanning.java`, `DiagnosticsSettings.java` |
| Pedro drive tuning (written by the tuners) | `pedro/Constants.java` |

A name like `Shooter.SHOT_TABLE` means `SHOT_TABLE` in the block `Shooter` of `BioBuzzConstants`. The unit is in the name: `_IN` inches, `_DEG` degrees, `_SEC` seconds, `_TPS` ticks per second.
Every number has a comment that starts with one word: **FIXED** (manual, field CAD or team rule: do not change), **ADD** (waits for a measurement), **VERIFY** (check once), **TUNE** (adjust by testing), **MEASURED** (our tape), **CAD** (from the robot CAD), **DRAWING** (from the robot drawing), **Derived** (change the numbers it is made of).

**To change a number:** type the new number. If its word was ADD, change it to VERIFY or TUNE and delete its name from `PLACEHOLDERS` at the top of `BioBuzzConstants` (a test checks the two agree). Then [build and deploy](#build-and-deploy).

## Folders

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
  config/       every setting (table above), plus the check that runs at INIT
  opmodes/      the Driver Station programs: teleop/, auto/, diagnostics/ (pathtests/ = Pedro path tests)
  subsystems/   the robot parts: Launcher, Intake, MecanumDrive
  hardware/     wrappers for the Limelight, Pedro, the hub gyro and the gamepad buttons
  logic/        plain Java, tested on a laptop: geometry, field, vision, position, shooting,
                driving, input, robotcheck, routes (autos as data), run (route runner), render (route pictures)
  dashboard/    hooks for the Kinetic laptop app (docs/KINETIC.md)
  pedro/        Pedro Pathing settings and tuners
TeamCode/src/main/java/com/kinetic/   Kinetic dashboard library (copied in: do not edit)
TeamCode/src/test/                    unit tests
docs/           guides; docs/autos/ = route pictures (generated: do not edit); docs/limelight/ = camera pipeline backup
robot-config/   the robot configuration that worked on the robot (names: README "Robot configuration")
tools/          scripts that draw the route pictures and search start poses
doc/legal/      FTC SDK licence notices
```

## Licence

The FTC SDK (`FtcRobotController`) is © FIRST under the licence in [`LICENSE`](LICENSE). Sound and LEGO licence notices are in `doc/legal/`.
