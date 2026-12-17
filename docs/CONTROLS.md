# Controller map

Every button of every OpMode, in one place. The buttons are set in
[`config/Controls.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/Controls.java) (Shooter Tuner's, Gate Servo Setup's and Shovel Servo Setup's buttons are fixed in their code).
How the robot drives (slow speed, stick signs) is the `Driving` group of `BioBuzzConstants`; intake and reverse powers are `IntakePower`.

**Printed sheet:** the Kinetic laptop app's **Controllers** page shows the same labels (badge **From robot**) and prints them (**Export PNG**): see [`KINETIC.md`](KINETIC.md#printed-controller-sheet).
The robot sends them from [`dashboard/ControlLabels.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dashboard/ControlLabels.java).
The rows of the two TeleOps ("BioBuzzRobot" and "Manual TeleOp") are one table, [`logic/booklet/ControllerBindings.java`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/logic/booklet/ControllerBindings.java): Kinetic and the controller pages of the [drive team booklet](booklet/BIOBUZZ-drive-team-booklet.pdf) are made from it.
Change its words and this file together (`ControllerBindingsTest` checks the two TeleOp tables below against it and the OpMode code).

## The gamepad

Use an Xbox-style gamepad (the Xbox controller or the Logitech F310).

**The D-pad drives the robot, or the left stick changes the shoot speed?** The Logitech **MODE** button is on (its light is lit): it swaps the D-pad and the left stick.
Press MODE once so the light goes off. The code cannot see this, so check the light before every match.

```
  LT = left trigger                      RT = right trigger
  LB = left bumper                       RB = right bumper
.----------------------------------------------------------.
|                                                          |
|               VIEW      [ XBOX ]      MENU               |
|                                                          |
|  LEFT STICK                                FACE BUTTONS  |
|  (push = LS)                                          Y  |
|                                                   X   B  |
|  D-PAD                                                A  |
|     UP                                                   |
|  LEFT  RIGHT                                RIGHT STICK  |
|    DOWN                                     (push = RS)  |
|                                                          |
'----------------------------------------------------------'
```

- **Menu** is also called **Start**. **View** is also called **Back**.
- LS and RS mean pushing a stick straight down, like a button.
- A PlayStation pad works too: cross = A, circle = B, square = X, triangle = Y, Options = Menu, Share = View.
- A trigger counts as pressed when it is more than 0.3 of the way down (`Driving.TRIGGER_THRESHOLD`).
- **Hold** means keep it pressed. **Press** means one quick press.
- Gamepad 1 (driver): press **Menu and A** together. Gamepad 2 (optional, second person): press **Menu and B** together.
  Never press Menu and A on the second pad: it takes over driving.

## "BioBuzzRobot" (the competition TeleOp)

TeleOp, group "0 Competition". **Use this at competition.** After an autonomous the Driver Station has already picked it. It drives with Pedro and the Pinpoint, and uses the camera to find its position.
Gamepad 2 is optional. It can do everything in the "Either" rows, so one person can drive while another shoots.

**During INIT (gamepad 1):**

| Control | What it does | Setting |
|---|---|---|
| D-pad left / right (press) | Choose RED / BLUE. The gamepad light shows the alliance. | `Controls.ALLIANCE_RED_BUTTON`, `ALLIANCE_BLUE_BUTTON` |
| RT (press) | Next start pose: NONE (the camera finds the position), AUTO (where the autonomous ended; offered for 30 s after it) or START PLACE (the robot stands exactly on the start place). If an autonomous ended (or was stopped) less than 30 s ago, AUTO is already chosen. If the robot was moved after the autonomous, press RT until the screen says NONE (the order is NONE, AUTO, START PLACE). | `Controls.SHOOT_BUTTON`, `AutoAimSettings.Positioning.START_CARRYOVER_MAX_AGE_SEC` |

**After PLAY:**

| Control | Gamepad | What it does | Setting |
|---|---|---|---|
| Left stick | 1 | Drive. Robot-centric by default: stick up drives the robot's front forward. Menu switches to field-centric: stick up drives away from you (away from your alliance wall). While the robot drives itself (auto-score, FLOWER collect or park assist), a small push does nothing: a hard push takes over, and you drive until you let go of RT, LT or D-pad down. Field-centric needs the Pinpoint: if it is not READY for 0.3 s, the sticks drive robot-centric, one long rumble, and the `Sticks` line says `Pinpoint NOT READY`; field-centric comes back by itself when it is READY. | `Driving.BIOBUZZROBOT_FORWARD_REVERSED`, `BIOBUZZROBOT_STRAFE_REVERSED`, `BIOBUZZROBOT_DRIVE_SCALE`, `BIOBUZZROBOT_STICK_DEADBAND` |
| Right stick, left / right | 1 | Turn (right = clockwise). Driving and turning at once: the drive keeps its power and the turn gets what is left, at least 0.3 of the stick (full drive + full turn = drive 0.7, turn 0.3; was 0.5 each), field-centric too. | `Driving.BIOBUZZROBOT_TURN_REVERSED`, `BIOBUZZROBOT_TURN_SCALE`, `BIOBUZZROBOT_TURN_WHILE_DRIVING` |
| **RT** (hold) | 1 | **Auto-score:** the robot drives to the closest spot in front of the UP cell, aims and shoots. The gate arm opens while the robot aims and spins up, but only once the robot stands still (it closes again if the robot moves before the first POLLEN); the feeder starts when it is fully open and the flywheel is at speed; the flywheel and feeder keep going as long as you hold RT: no time limit. Let go: the gate closes. One buzz pattern when 4 shots are counted. Aim lost for 0.3 s while feeding: it aims again. While it stands still to shoot, it corrects its position from the AprilTags once (as in AUTO), but not while it holds a planned spot (the spot would move). Does not start while the shovel is out (FLOWER collect, LT by hand, or left out by AUTO): let go of RT and press again once it is stowed. Let go to stop. | `Controls.SHOOT_BUTTON` |
| **LT** (hold) | 1 | **FLOWER collect:** come EMPTY (see below). Drive up to a FLOWER first (its center within 36 in of the robot's center). The robot lines up CENTERED on the nearest FLOWER, front (the intake) toward it, 8 in out, the last 4 in slowly (as in AUTO); the shovel starts out in the last 1.5 in (it swings FORWARD and down over the front, still clear of the plate) and the robot waits for it; drives straight in slowly (0.2 power) until the shovel stops against the FLOWER's back wall (at most 8 in, so the wedge tips stop at the plate edge at the latest); waits 1.0 s there with the intake on while the POLLEN roll in, jogging the shovel up 90 deg and back down twice at the start; wiggles twice (backs 4 in, pushes in again) to knock POLLEN in; backs straight out (0.2 power) until the front is 8 in clear; then stows the shovel. One rumble when it is done. While you hold LT it steers by odometry only (camera corrections wait until you let go). **Let go early:** the robot stops and the intake stops, but the shovel STAYS OUT until you have driven 8 in clear of the FLOWER (or 3 s passed), so it never swings back inside the FLOWER. Needs numbers on the `Position` line (not `UNKNOWN`); without it (or far from a FLOWER, or after a hard stick push) LT puts the shovel out by hand with the intake on and you drive: let go = stowed. | `Controls.FLOWER_BUTTON`, `AutoAimSettings.FlowerAssist.MAX_RANGE_IN`, `Shovel.*` |
| **D-pad down** (hold) | 1 | **Park assist:** the robot drives into its own LOADING ZONE and holds there. Let go to stop. Does not start while the shovel is out: let go and press again once it is stowed. | `Controls.PARK_BUTTON` |
| **D-pad up** (hold) | Either | **SHOOT by hand.** The flywheel spins up to 1125 ticks/s (no speed trim here). The gate arm opens once the robot stands still (sticks let go; with no odometry: once the flywheel is fast enough), and closes again if you drive before the first POLLEN; the feeder pushes POLLEN in when the gate is fully open and the flywheel is fast enough (822 ticks/s). Let go: the flywheel brakes to a stop and the gate closes. | `Controls.HAND_SHOOT_BUTTON`, `Shooter.MANUAL_TARGET_TPS`, `Shooter.MANUAL_MIN_TPS` |
| **RB** (hold) | Either | **INTAKE.** The front roller pulls POLLEN in (passive wedges in the corners guide it). | `Controls.INTAKE_BUTTON` |
| LB (hold) | 1 | Slow drive (40% speed), for careful aiming. | `Controls.SLOW_MODE_BUTTON`, `Driving.SLOW_MODE_SCALE` |
| **Menu** (press) | 1 | Switch field-centric / robot-centric (one buzz = field, two blips = robot). Kept away from RT so an auto-score press cannot switch it. Press Menu alone. Menu with A or B re-assigns the gamepad. | `Controls.DRIVE_MODE_BUTTON` |
| View (hold 0.5 s) | 1 | "The robot's front faces away from me now": sets the field-centric heading. After AUTO it starts at the heading AUTO ended with. The camera never changes it, so auto-shoot cannot turn your "up". Works only when no automatic feature is running. | `Controls.HEADING_RESET_BUTTON` |
| Y (hold) | Either | Indexer (feeder) runs slowly **backward**: clears a jam. Also cancels auto-score. | `Controls.UNJAM_INDEXER_BUTTON`, `Shooter.FEEDER_REVERSE_POWER` |
| B (hold) | Either | Flywheel runs slowly **backward**: clears a jam. Brakes when you let go. Also cancels auto-score. | `Controls.UNJAM_SHOOTER_BUTTON`, `Shooter.FLYWHEEL_UNJAM_POWER` |
| A (hold) | Either | Intake roller runs **backward**: pushes a POLLEN out of the front. | `Controls.REVERSE_INTAKE_BUTTON`, `IntakePower.ROLLER_REVERSE_POWER` |

- **Shovel left out by AUTO:** if AUTO ended with the shovel in a FLOWER (and less than 30 s ago), the shovel stays OUT from INIT and the screen says `SHOVEL OUT from AUTO`. Drive straight back about 8 in: then it stows. LT still works as usual. RT and D-pad down wait until it is stowed. (`Shovel.CLEAR_BEFORE_STOW_IN`)
- While the robot auto-scores or parks, the shovel is stowed. While it auto-scores, D-pad up, RB and A do nothing and the intake is off: the robot may control at most 4 balls, POLLEN and NECTAR together (rule G407).
- A NECTAR counts toward the 4 too: with 4 POLLEN inside, do not pick up or push a NECTAR (for example one spilled from a tipped cell).
- **FLOWER collect, rule G407:** this TeleOp does not count the POLLEN on board. Come to a FLOWER EMPTY: the robot may control at most 4 balls, POLLEN and NECTAR together.
- If you hold several: Y or B (clear a jam) beats shooting, and shooting beats intake. A works at any time when you shoot by hand (not during auto-score).
- **Pre-spin:** while RT is not held, the flywheel spins up to the full shot speed by itself (the speed the auto-score will use, so after RT the gate opens and the feeder turns as soon as the robot is aimed and still) whenever the camera sees our UP cell 72 in away or closer. The gate arm stays closed and the feeder off, so no POLLEN leaves; driving and the intake (RB) do not stop it. Then RT starts with a fast wheel; after you let go of RT or D-pad up it keeps spinning while the camera still sees the cell. It brakes 1 s after the camera lost the cell (or the cell is farther away), and at once while the FLOWER collect drives (LT) or D-pad down (park) is held; right after a FLOWER collect ends it spins up again, even with LT still held; D-pad up, Y and B take the flywheel over as usual. The screen's `Auto-shoot` line says `PRE-SPIN`. (`AutoAimSettings.AutoShoot.PRESPIN_ENABLED`, `PRESPIN_MAX_RANGE_IN`, `PRESPIN_HOLD_SEC`)
- **Feeder:** runs at 0.3 power: about 0.7 s per POLLEN (measured 2026-12-16; 0.4 was tried and set back). (`Shooter.FEEDER_FORWARD_POWER`)
- A hard push of the left stick (pushed more than 60% of the way for 0.15 s) cancels automatic driving. (`AutoAimSettings.AutoShoot.DRIVER_OVERRIDE_STICK`, `DRIVER_OVERRIDE_SEC`)
- If Pedro failed to start (the screen says "LEGACY drive"): the sticks drive robot-centric only, and LB slow drive still works. No View, no auto-score, no FLOWER collect, no park. LT puts the shovel out by hand with the intake on (let go = stowed). D-pad up, RB, Y, B and A still work.
- Not used: X, left stick press, right stick press, and D-pad left and right after PLAY. The HIVE cell is chosen by the camera only (there is no flip button).

**Park assist, in more detail.**

1. It needs the screen line numbers on the `Position` line (not `UNKNOWN`). Before that it says "Park refused" (let the camera see HIVE tags, then hold D-pad down again).
2. It picks the nearest safe spot at least 8 in inside your LOADING ZONE (`AutoAimSettings.Park.MIN_OVERLAP_IN`), clear of the walls, the HIVE and the FLOWERS.
3. It drives there on the same safe road as auto-score, then holds the spot. The screen says "Parking: driving to the LOADING ZONE", then "Parked: release the button".
   While you hold D-pad down it steers by odometry only: camera corrections wait until you let go (a jumping camera pose made the robot wander, 2026-12-09).
4. It gives up with a plain message if there is no safe road, or the robot is stuck or too slow.
5. A robot partly inside its LOADING ZONE at the end of TeleOp scores PARK (5 points).

**Park cue (END GAME).** From 100 s after PLAY the screen shows `PARK: leave in X s (drive Y s)`. Y = the time to drive park assist's road from where the robot is, plus 0.3 s to settle; X = the time left minus Y minus 2 s for you to react. At 0 the line says `PARK: leave NOW` and the gamepad rumbles once (not while park assist already drives). Already in the LOADING ZONE (8 in deep): `PARK: in the LOADING ZONE, stay`, no rumble. While an assist drives (RT, LT, D-pad down) it finds no new road, but keeps timing the last one from where the robot is (`PARK: no time yet (an assist is driving)` if it has none yet). It only informs: it never drives the robot and does not change the light. Needs the `Position` line (else `PARK: no time yet (needs the field position)`). (`AutoAimSettings.Park.PARK_CUE_LEAD_SEC`, `PARK_CUE_SETTLE_SEC`; the start is `Light.END_GAME_FROM_SEC`)

**HIVE fill.** The `HIVE up` line also says how many more of OUR POLLEN tip the UP cell, e.g. `HIVE up: AUDIENCE ~1 more to tip (ours)`. AUTO hands over what the cell holds (its NECTAR and our POLLEN), whatever start pose you choose; each RT press adds the POLLEN it fired at the UP cell when you let go (shots fired before a tip the camera saw count for the old cell); a tip the camera sees starts the new cell at 8. The partner's POLLEN and D-pad up shots are not counted, so it is the most still needed. `? more to tip` = not known (no AUTO hand-off, or the camera changed an unchecked belief) until the camera sees a tip. `~0 more: tip not seen` = our count says it should have tipped.

## "Manual TeleOp" (the backup TeleOp)

TeleOp, group "3 Backup". You aim and shoot by hand. No camera, no odometry. Use it only when "BioBuzzRobot" cannot run (Pedro, the Pinpoint or the camera does not work).
Gamepad 2 is optional. It can do everything in the "Either" rows. RB, LB, Y, B and A work as in "BioBuzzRobot" (LB here works on either gamepad).

| Control | Gamepad | What it does | Setting |
|---|---|---|---|
| Left stick | 1 | Drive. **Robot-centric** by default: stick up drives the robot's front forward. Menu switches to **field-centric**: stick up always drives away from you, however the robot is turned. If the gyro failed (the screen says IMU FAILED or IMU LOST, with a long buzz), it is robot-centric only. When IMU LOST ends, field-centric comes back by itself if the heading did not jump; if it jumped, hold View, then press Menu. | `Driving.FIELD_CENTRIC_START` |
| Right stick, left / right | 1 | Turn (right = clockwise). | |
| **RT** (hold) | Either | **SHOOT.** The flywheel spins up. The gate arm opens once the flywheel is fast enough (822 ticks/s at the normal 1125; no odometry here, so it cannot wait for the robot to stand still); the feeder pushes POLLEN in when the gate is fully open. Let go: the flywheel brakes to a stop and the gate closes. If the INIT screen warns about `Shooter.MANUAL_MIN_TPS`, the TeleOp still runs but the feeder never pushes: set it below `Shooter.MANUAL_TARGET_TPS`. | `Controls.MANUAL_SHOOT_BUTTON`, `Shooter.MANUAL_TARGET_TPS`, `Shooter.MANUAL_MIN_TPS` |
| D-pad up / down (press) | Either | Shoot speed 25 ticks/s faster / slower (800 to 1600). | `Controls.SPEED_UP_BUTTON`, `SPEED_DOWN_BUTTON`, `Shooter.MANUAL_SPEED_*` |
| D-pad left (press) | Either | Shoot speed back to normal (1125). | `Controls.SPEED_RESET_BUTTON` |
| **Menu** (press) | 1 | Switch field-centric / robot-centric. One buzz = field-centric, two blips = robot-centric, one long rumble = refused (no gyro). Press Menu alone. Menu with A or B re-assigns the gamepad. | `Controls.DRIVE_MODE_BUTTON` |
| View (hold 0.5 s) | 1 | "The robot faces away from me now": sets the field-centric heading. Works in INIT and after PLAY. Two blips = done. | `Controls.HEADING_RESET_BUTTON`, `Driving.HEADING_RESET_HOLD_SEC` |
| **LT** (hold) | Either | **FLOWER shovel out + INTAKE.** The shovel swings FORWARD and down over the front and the roller pulls in. Let go: the shovel stows at once, so back out of the FLOWER BEFORE you let go. If AUTO left the shovel in a FLOWER, it stays OUT from INIT (the screen says so): back straight out, then press and let go of LT. Come EMPTY (rule G407). Y, B and A still win over the intake. | `Controls.SHOVEL_BUTTON`, `Shovel.*` |
| RB, LB, Y, B, A (hold) | Either | As in "BioBuzzRobot": intake, slow drive, and the three reverse buttons. | as above |

- If you hold several: Y or B (clear a jam) beats shooting, and shooting beats intake. A works at any time.
- You may control at most 4 balls, POLLEN and NECTAR together (rule G407). Nothing stops the intake here: with 4 inside, do not hold RB or push a NECTAR (for example one spilled from a tipped cell).
- Until you hold View, the screen says `HEADING NOT ZEROED`. Before you drive, hold View with the robot facing away from you: toward the other alliance's wall, away from your own alliance wall (red or blue). Not toward the audience or the rear wall.
- Not used: X, D-pad right, left stick press, right stick press.

## "00 Robot Check"

TeleOp, group "1 Start here". Gamepad 1 only. Robot on blocks (step 4 Pinpoint: on the floor), no POLLEN inside.
Steps: 0 safety, 1 battery, 2 hardware names, 3 drive wheels, 4 Pinpoint, 5 intake roller, 6 flywheel, 7 feeder, 8 gate arm (it swings OPEN, stays open 1 s, then swings back CLOSED: keep fingers away), 9 shovel (it swings out FORWARD over the front, holds 2 s, then swings back STOWED: keep fingers away), 10 Limelight, 11 gamepad, 12 summary.

| Control | What it does | Setting |
|---|---|---|
| A | Yes. Continue. Start the check you are on. | `Controls.ROBOT_CHECK_YES_BUTTON` |
| B | No, there is a problem. Also stops a running motor at once (and closes the gate arm, stows the shovel). | `Controls.ROBOT_CHECK_NO_BUTTON` |
| Y | Skip this check (the safety check cannot be skipped). | `Controls.ROBOT_CHECK_SKIP_BUTTON` |
| X | Do the check again. | `Controls.ROBOT_CHECK_REPEAT_BUTTON` |
| RS (push) | Finish the gamepad check early. | `Controls.ROBOT_CHECK_GAMEPAD_FINISH_BUTTON` |
| D-pad up / down | Scroll the summary. | `Controls.ROBOT_CHECK_SCROLL_UP_BUTTON`, `ROBOT_CHECK_SCROLL_DOWN_BUTTON` |

- In the gamepad check the face buttons, D-pad, bumpers, View, Menu and both triggers are only tested. They do nothing else.
- A press less than 0.4 s after the screen changed is ignored (`DiagnosticsSettings.RobotCheck.BUTTON_LOCKOUT_SEC`).

## "Auto Route Picker"

Autonomous, group "2 Autonomous". Buttons work during INIT only, on gamepad 1. After PLAY the robot drives itself.
The gate arm opens only while the robot stands still: during the wait for the HIVE tip (flywheel spinning for the volley) and the aim, never while moving. It closes if the robot moves (or the camera turns it) before the first POLLEN, and when no volley follows. If the plan says the camera turns the robot after the wait, it stays closed in that wait.

| Control | What it does | Setting |
|---|---|---|
| LB / RB (press) | Previous / next set: SELF TIP (routes 1–2), PARTNER TIP (3–5), NO TIP (6), TEAM ROUTES (7–9). Wraps round. Goes back to the route last chosen in that set. | `Controls.MENU_PREVIOUS_SET_BUTTON`, `MENU_NEXT_SET_BUTTON` |
| D-pad up / down (press) | Previous / next route in the set. Wraps round inside the set. | `Controls.MENU_PREVIOUS_ROUTE_BUTTON`, `MENU_NEXT_ROUTE_BUTTON` |
| D-pad left / right (press) | Choose RED / BLUE. The gamepad light shows the alliance. | `Controls.ALLIANCE_RED_BUTTON`, `ALLIANCE_BLUE_BUTTON` |
| X (press) | Park at the other end of the LOADING ZONE: LEFT (corner end) or RIGHT (HIVE end), as the drive team sees it from behind its alliance wall. The `Park` line shows it. A side that fails the route check is not offered (the line says why). TEAM ROUTES keep the park agreed with the partner. | `Controls.MENU_PARK_SIDE_BUTTON` |

## "Shooter Tuner"

TeleOp, group "AutoShoot". Gamepad 1 only.

| Control | What it does | Setting |
|---|---|---|
| D-pad up / down (press) | Flywheel target speed +10 / -10 ticks/s. | `Shooter.TUNER_SPEED_STEP_TPS` |
| D-pad right / left (press) | Range +0.5 / -0.5 in. | `Shooter.TUNER_RANGE_STEP_IN` |
| LB (hold, with the D-pad) | Big steps: 50 ticks/s and 2 in. | `Shooter.TUNER_SPEED_BIG_STEP_TPS`, `TUNER_RANGE_BIG_STEP_IN` |
| A (press) | Flywheel start / stop. | fixed in code |
| B (hold) | Feed POLLEN (only while the flywheel runs). No odometry here: B opens the gate arm once the flywheel is at speed; the feeder runs once the arm is fully open and the flywheel is at speed. | fixed in code |
| Y (press) | Record a row: the range and the speed. Kinetic's "Shooter Tuner/Record row" button and its Shot table **Record row** (with **Robot record button** on) do the same. | fixed in code |
| X (press) | Forget all recorded rows. | fixed in code |

## "Gate Servo Setup"

TeleOp, group "AutoShoot". Gamepad 1 only, after PLAY. No motors move. INIT closes the arm (20 deg up from straight left).

| Control | What it does | Setting |
|---|---|---|
| A (press) | Open / close the gate arm: OPEN = 60 deg up from straight left, CLOSED = 20 deg up from straight left. | fixed in code; angles `Gate.OPEN_FROM_MIDDLE_DEG`, `CLOSED_FROM_MIDDLE_DEG` |
| Y (press) | Middle: arm straight up. | fixed in code |
| B (press) | 3 open / close swings, 1 s apart, for a slow-motion video. | fixed in code |

**Timing the arm (`Gate.OPEN_SEC`):** the Control Hub light turns GREEN in the same loop OPEN is sent, RED for CLOSED, BLUE for middle.
Film the light and the arm together in slow motion (240 fps if the phone has it). Count the frames from GREEN until the arm stops, divide by the fps: that is the open time.
Set `Gate.OPEN_SEC` to that time (measured 2026-12-09: about 0.25 s, used as is; if a POLLEN still hits the arm, add about 0.03 s). STOP gives the light back its normal blinking.

## "Shovel Servo Setup"

TeleOp, group "AutoShoot". Gamepad 1, after PLAY. No motors move. The servo stays limp until the first button.
Measured 2026-12-16: `FORWARD_IS_HIGHER_POSITION = false`, `STOP_SERVO_DEG = 140`, `EXTENDED_DEG = 130`.

| Control | What it does | Setting |
|---|---|---|
| A (press) | Shovel STOWED. Press it first. | fixed in code |
| Y (press) | Shovel EXTENDED. | fixed in code |
| D-pad up / down (press) | 1 deg more / less. | fixed in code |
| D-pad right / left (hold) | 10 deg more / less, repeating. | fixed in code |
| LB (press) | Flip the direction (D-pad up = OUT). The servo stays put. | fixed in code |
| X (press) | Record ZERO: the shovel just touches the hard stop. | fixed in code |
| B (press) | Record EXTENDED: full extension. | fixed in code |

Until ZERO is recorded the D-pad covers the servo's whole 300 deg both ways, so a wrong direction or a wrong `STOP_SERVO_DEG` cannot pin
the shovel on its hard stop.

**Measuring:** press A. If D-pad up swings the shovel IN, press LB. Jog until the shovel just touches the hard stop, press X. Jog out to
full extension, press B. Type the lines on the screen into `BioBuzzConstants.Shovel`. Film A then Y in slow motion for `Shovel.EXTEND_SEC`.

## "Limelight Diagnostic"

TeleOp, group "AutoShoot". During INIT: D-pad left = RED, D-pad right = BLUE (`Controls.ALLIANCE_*_BUTTON`).
No other buttons. The robot does not drive.

## No buttons

- "Pinpoint Live" and "Pedro Pose Live" (group "1 Start here"): the motors stay off; you push the robot by hand.
- "PedroPathingAuto_Forward" and "PedroPathingAuto_Strafe" (Autonomous): path tests, no buttons.
- "Kinetic Device Tester" (group "Kinetic"): the Kinetic laptop app's **Hardware** page runs it.
- "Kinetic Drive Tuning" (group "Kinetic"): the Kinetic laptop app's **Drive Tuning** page runs it ([`KINETIC.md`](KINETIC.md#kinetic-drive-tuning)).
- "Kinetic Mechanism Tuning" (group "Kinetic"): the Kinetic laptop app's **Mechanisms** page runs it ([`KINETIC.md`](KINETIC.md#mechanism-tuning)).
- "Kinetic Competition Mode" (group "Kinetic"): INIT shows whether the Kinetic laptop link is off for competition and any tuned values that differ from the code; PLAY switches it. Run it before an event ([`README.md`](../README.md#before-an-event)).

## Indicator light (goBILDA RGB light 3118-0808-0002)

It is on Control Hub servo port 5: a **Servo** named `light` to the robot configuration. Without it the robot runs as before.
The highest row that is true wins (settings: `BioBuzzConstants.Light`). Red and blue solid only show before PLAY.

| Light | TELEOP | AUTO |
|---|---|---|
| red, fast flash | an assist gave up (let go of the button), or a loop error (sticks only) | the route stopped |
| white, flashing (first 5 s) | END GAME starts: go park | |
| green, fast flash | shooting | shooting |
| green, slow flash | auto-score aiming and spinning up | |
| yellow, flashing | | waiting for the camera to see the HIVE tip |
| violet | FLOWER collect (flashing: LT puts the shovel out by hand) | taking GARDEN POLLEN, or FLOWER collect |
| azure | park assist: flashing while driving, solid when parked | parking (flashing) |
| white | flashing: END GAME, the last 20 s: go park; solid: ready (position known), nothing running | solid: driving the route, or route done |
| orange | field position not known yet (let the camera see HIVE tags) | fast flash in INIT: REFUSED |
| red or blue, solid (INIT only) | ready: our alliance color | ready: our alliance color |
