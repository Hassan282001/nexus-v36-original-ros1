# PS4 controller bridge for the original ROS 1 system

The original Nexus software has **no joystick teleop**, only the keyboard (`nexus_teleop/kb_teleop.launch`). This
bridge lets a PS4 (DualShock 4) controller connected to a **laptop** drive the robot through the original software.
It publishes only topics the original software already listens to; **nothing in the original code is changed**.

**Full use, with the start of the original system: [`docs/02_operating_guide.md`](../../docs/02_operating_guide.md),
Part B (B3: driving and the controls).**

## How it works
```
PS4 controller --USB/Bluetooth--> laptop: ps4_to_fieldpc.py --ssh   (reads the controller, shows the state)
  --(what the hands do: stick, triggers, D-pad, button presses; 20/s; by SSH and by UDP at the same time)-->
  field computer, inside the container nexus_rcs_test: ps4_bridge_ros1.py   (THE CONTROL RUNS HERE)
      <-- measured wheel angles /nexus/{fr,fl,bl,br}_r/feedback, lift heights /nexus/node_9..12/feedback/mm
      --> /nexus/key_vel (Twist, 20 Hz) --> twist_mux ("keyboard", priority 100) --> base_controller --> wheels, steering
      --> /nexus/key_lock = True (10 Hz)
      --> /nexus/outphase_steering (10 Hz): True = counter-steer, False = Ackermann
      --> /nexus/frame_absolute/command (mm target, while the D-pad is held) --> bcs_can frame controller --> lift actuators 9-12
  <--(state, target and measured wheel angles, lift height; 10/s by UDP)-- back to the laptop terminal
```
The control runs on the field computer, beside the robot, because a steering or lift motion is smooth only if its
target is renewed all the time. When the laptop made the targets, every gap in the Wi-Fi left the actuator with an
old target: it reached it, stopped, and went on when the next one got through (CAN 2026-12-02 23:20:11-18: new
steering targets only every 1.2-1.9 s although 20 a second were sent). Now the laptop sends only what the
operator's hands do, and a gap changes nothing as long as the last thing heard was "stick held".

| File | Runs on | What it does |
|---|---|---|
| `ps4_teleop.sh` | laptop | **the one command to start it**: copies the two Python files into the container's `/tmp` if they differ from what is there (temporary name + rename, checked by checksum), then starts `ps4_to_fieldpc.py --ssh` |
| `ps4_to_fieldpc.py` | laptop, and its control logic (class `Bridge`) inside the container (Python 3, standard library only) | laptop: reads `/dev/input/js0`, sends the raw input twice with a sequence number (SSH line and UDP datagram, port 47810, session token), shows what the field side reports, `*** LINK LATE` / `*** LINK LOST` / `*** CONTROLLER SILENT`, reconnects every 3 s (drive mode and speed level come back), writes both log files. Without `--ssh` the control runs on the laptop and prints command lines (for checking) |
| `ps4_bridge_ros1.py` | field computer, inside the ROS 1 container (`/tmp`) | takes the input (newest sequence number wins), runs the control with the wheel angles and lift heights it measures itself, publishes the four topics above (it never changes the drive mode on its own), reports back 10 times a second. No input for 0.5 s: triggers and D-pad count as released (speed 0, lift stopped); a held stick counts as held for up to 2 s; end of input: zeros for 1 s, `key_lock` False, exit |
| `plc_read.py` | field computer (pymodbus 2.5.3 is installed there) | **read-only** Modbus read of PLC holding registers 0-110, one at a time (`ssh nexus-fieldpc-wifi 'python3 -' < plc_read.py`) |
| `tests/` | laptop | offline tests (see `tests/README.txt`) |

## Controls (button numbers: Linux `hid-playstation` driver, same as `jstest`)
| Control | Effect | Status |
|---|---|---|
| R2 / L2 (axes 5 / 2) | drive forward / backward; more trigger = faster, up to the speed level | ✅ tested |
| left stick X (axis 0) | **hold** = the wheels turn evenly at the steering actuators' own speed (about 4 deg/s); **let go** = they stop within about 1 deg and **stay there**, also with the robot standing still. The stick counts from 30 % deflection (and until it is back under 12 %). Counter-steer, standing still: straight or 7.8 deg and more; the wheels run through the range between without stopping | ✅ tested (CAN 2026-12-02 23:33-23:40 UTC: 23 motions per wheel, each continuous) |
| Square (button 3) | wheels straight again (also leaves spin mode) | ✅ tested |
| Triangle (button 2) | drive mode: **counter-steer** (front and rear wheels opposite) <-> **Ackermann** (the axle that leads steers: front wheels forward, rear wheels backward). The wheels go straight on a change. **Nothing else changes the drive mode** | ✅ tested |
| L1 / R1 (buttons 4 / 5) | speed level down / up: 0.05, 0.10, 0.15, 0.20, 0.30, 0.40, 0.50 m/s (starts at 0.05); changes on the press | ✅ tested |
| Cross (button 0) | **spin-on-the-spot mode** on / off. The wheels turn to 52 deg and wait. The robot spins only while R2 or L2 is held: stick left / right = direction, trigger = how fast | ✅ tested |
| D-pad up / down (axis 7) | **hold**: the lift moves up / down continuously at the actuators' own speed (about 38 mm/s); **let go**: it stops 5-15 mm further (less after a short tap), where it can stop without coming back. Only while the robot stands still | ✅ tested (CAN 2026-12-02: every stop without coming back) |
| Share (button 8) | lift back to its default height (120 mm) | ✅ tested |
| Circle (button 1) | stop; stays stopped until both triggers are released | ✅ tested |
| PS (button 10) | quit | ✅ tested |
Not armed (only zeros) until both triggers have been seen fully released after the start.

## How it works without changing the original code
- **Even steering motion.** The steering actuators run at about 4.2 deg/s or stand; they brake when their target
  is closer than about 0.7 deg (2-3 mm). A target that moves just ahead of them (earlier versions: 4 deg/s, or
  waiting for the measured angle) makes them brake, stop and start again (CAN 2026-12-02 23:04:42-48: targets 2-4
  mm ahead, wheel speed 0 / 7 / 0 / 9 mm/s; with the target 26 mm ahead the same actuator ran evenly at 14 mm/s).
  So while the stick is held the bridge keeps the target **3 deg ahead** of the wheel, and on release it puts the
  target **1.2 deg ahead**, where the wheel can stop once without coming back. "Where the wheel is" = the measured
  wheel angle the field side reports (the actuators send a new position only about 4 times a second, so its age
  is reported too and the bridge brings it forward), or a 4.15 deg/s model when no measurement arrives.
- **Steering held at standstill.** The original base controller turns the wheels straight whenever the command is
  zero, and steers only when the command has a speed. The bridge therefore sends a tiny speed (0.00005-0.000125 m/s)
  with the angle. The CAN node rounds every wheel speed to whole motor rpm (`profile_velocity.cpp:145`, gear 144), and
  these speeds round to **0 rpm**, so the wheels do not turn.
- **Ackermann** (in-phase): steering angle up to 0.33 rad = 19 deg (`base_controller_inphase.cpp:194-198`).
  Forward the **front** wheels steer, backward the **rear** wheels steer (`base_controller_inphase.cpp:63-103`):
  that is the original behaviour and it is kept. When the direction changes with the wheels turned, the bridge
  first lets the steering move to the other axle with the robot standing, until both axles are measured in place
  (a timer of angle / 4 deg/s + 0.3 s if no measurement arrives; shown in the terminal), and only then drives; the
  original base controller would start at once with both axles half way.
- **Counter-steer** (out-of-phase): the base controller keeps the turning radius at `min_curvature_radius` or more
  (code default 5.5 m, `base_controller_outphase.cpp:12, 124-130`), so the inner wheels reach about 16 deg; with the
  parameter set to 4.95 m before the base controller starts (operating guide step 5b) they reach 18.6 deg. **Standing still** it cannot hold
  an angle under about 7.8 deg: the base controller ignores yaw rates of 1e-5 rad/s or less, and a larger one would
  turn the wheels (more than 0.5 motor rpm). So standing still the stick goes from straight directly to 7.8 deg and
  back; while driving every angle works, and if the robot stops with a smaller angle the wheels go straight and
  the angle returns when it moves again. The bridge never changes the drive mode to work around this (one version
  on 2026-12-02 showed small angles on the front wheels with an Ackermann hold: the wheels then switched between
  front-only and counter-steer on their own, CAN 21:41-21:43).
- **Steering limit.** Each steering actuator has 0-300 mm of travel and the wheel is straight at 66 mm
  (`profile_position_linak.cpp`: mm = 66.055 +- 3.3237 x degrees). So each wheel turns about 70 deg one way (spin
  mode uses this side: 52 deg = 239.5 mm) but only 19.9 deg the other way, and in any turn the inner wheels need
  the short side. The CAN node refuses a target below 0 mm and then ignores *every* steering command
  (`steering_controller.cpp:131-145, 205-217`). Seen on the robot 2026-12-02: straight 66.0 mm on all four,
  Ackermann full lock (0.33 rad) put the inner actuator at **3.1 mm**, spin at 240 mm. Counter-steer at 5.5 m puts
  the inner actuators at 11.6 mm. The original system runs with all four steering offsets at 0: the `<rosparam>`
  block in `drive.launch:141-146` does not fill in `$(arg ...)`, and the live parameter is that text.
- **Spin mode:** a tiny turn rate (0.00005 rad/s) with no speed makes the base controller turn the wheels to 52 deg
  first (it stops the wheels, then waits until all four angles are reached); the wheel speed rounds to 0 rpm.
  R2 / L2 then give the real turn rate.
- **Lift:** an absolute target in mm on `/nexus/frame_absolute/command`, which the original frame controller sends to
  all four lift actuators, so the frame stays level and moves at the actuators' normal speed. While the D-pad is
  held the field side keeps the target 30 mm ahead of the measured height (renewed every 0.1 s), so the lift runs
  continuously. On release it puts the target where the lift can stop without coming back: its position now (last
  reading + speed x age of the reading) + 11.5 mm x speed / 38 mm/s + 2.5 mm (from the CAN recordings: at full speed
  the lift runs on about 11.5 mm after a new target). A stop target behind the lift makes it reverse, which felt
  "springy" in earlier versions. The target stays in 120-340 mm (the CAN node refuses less than 120). D-pad down =
  larger mm = the frame goes down, up = smaller mm = up (confirmed on V3-6, 2026-12-02); `--lift-invert` swaps it.

## Run (after the original system is ENABLED_MANUAL; see the operating guide)
```bash
export REPO=~/nexus-v36-original-ros1        # where you cloned this repository
$REPO/tools/ps4_bridge/ps4_teleop.sh --cs-min-radius 4.95   # the option only with the rosparam line of guide B2 / step 5b
```
`PS4_HOST=nexus-fieldpc` before the command uses the direct cable instead of the robot Wi-Fi.
Options (passed on): `--device /dev/input/js0`, `--max-speed 0.5` (highest speed level), `--cs-min-radius 5.5`
(counter-steer smallest radius; must equal the base controller's `min_curvature_radius`; 4.95 gives 18.6 deg on the
inner wheel, see the operating guide step 5b; values under 4.95 are refused), `--lift-invert` (lift up = larger mm).

## Safety
- **Starting it moves the lift to 120 mm** (the original `frame_height_caller` reacts to the first
  `outphase_steering` message, exactly as with the keyboard teleop). After that, changing the drive mode does not move
  the lift: the caller only acts again during autonomous row driving (`frame_height_caller.py:49-59`).
- **While the lift moves, the field side holds every driving command at zero**, and the bridge ignores the D-pad and
  Share while the robot moves (let go of the D-pad and press it again once the robot stands still).
- Caps on the field side: 0.5 m/s; counter-steer 0.30 rad/s; Ackermann angle 0.33 rad; lift 120-340 mm.
- **Weak Wi-Fi.** The input goes two ways at once: as a line in the SSH stream and as a UDP datagram (port 47810
  inside the container, accepted only with the session token sent through SSH). SSH is one TCP stream: after a few
  lost packets it waits longer and longer before retrying and everything behind waits too (2026-12-02: input 1 to
  28 s late); a lost datagram is replaced by the next one 50 ms later. If UDP is blocked, everything works through
  SSH and the laptop says so.
- **Gaps in the input** (seen on the robot: 0.8-1.9 s at a time when the robot router stalls):
  after **0.5 s** without input the triggers and the D-pad count as released: speed 0, lift stopped, the steering
  angle kept (0 rpm hold). A **held stick counts as held for up to 2 s**, so a steering motion is not interrupted
  by a gap; the price is that a release during a gap is acted on up to 2 s late (the robot does not drive in
  that time). The drive mode is never touched. The laptop shows `*** LINK LATE` when the robot reports no input
  for 0.6 s or nothing was heard from it for 1.5 s, and `*** LINK LOST` when SSH ended; it then reconnects every
  3 s and the drive mode and speed level come back.
- If the bridge, SSH or Wi-Fi stops for good: the field side publishes zeros and stops; behind it twist_mux drops the input after
  0.5 s and the base controller zeroes after 1 s (wheels stop and go straight). A moving lift stops 0.5 s after the last
  line (the field side sends a stop target); if the field side itself dies, the lift ends at most 30 mm further. A
  Share already sent finishes the way back to 120 mm.
- **Bluetooth controller going silent:** its radio link can hang while Linux still shows it connected and keeps
  the last stick and trigger values, with no error (2026-12-02 16:53:51: the bridge kept sending the last command
  for 26 minutes; with a trigger held the robot would have kept driving). The laptop side therefore watches the
  Bluetooth adapter's received-packet counter (a DualShock 4 sends about 800 reports a second, also untouched): no
  packet for 0.5 s -> `*** CONTROLLER SILENT`, zeros, and no re-arming until it sends again. A USB cable avoids the
  problem (unplugging removes the device, which is noticed at once) and is preferred.
- Do not run the keyboard teleop at the same time (both publish `/nexus/key_vel`).
- With the test jumpers fitted, only the key switch cuts power.

## Changing the bridge (for developers)

- **Where the logic is:** `ps4_to_fieldpc.py` holds the control logic (class `Bridge`: modes, steering targets, speed
  levels, spin, lift requests) **and** the laptop side (controller reader, SSH + UDP link, status display, logs).
  `ps4_bridge_ros1.py` runs inside the original container, imports `ps4_to_fieldpc.py` from `/tmp` and runs the
  `Bridge` there, so the control keeps running smoothly through short Wi-Fi gaps. The docstrings at the top of both
  files describe the protocol: the laptop sends raw controller state as numbered `i <seq> ...` lines over the SSH link
  and as UDP datagrams carrying a per-session token; the field side answers with a status line 10 times a second.
- **Python 3.8:** both files run inside the ROS Noetic container (Python 3.8). Keep them 3.8 compatible (no `match`,
  no `X | None` types, no `str.removeprefix`); check with
  `python3 -c "import ast; ast.parse(open('ps4_to_fieldpc.py').read(), feature_version=(3, 8))"`. Standard library
  only on the laptop side.
- **Test before the robot:** run the offline tests in `tests/` (`README.txt`: `test_spec.py`, `test_steer.py`,
  `run_field.py` must all print `ALL OK`). Add a test for every new behaviour.
- **Deploy:** nothing to install. `ps4_teleop.sh` compares the two files with the copies in the container (md5) and
  copies them in again when they differ (to a `.new` file, then renamed), at every start.
- **Check on the robot:** write down what the wheels and lift will do in every state (standing, driving, link gap,
  reconnect) before coding; on the robot, record the CAN bus (operating guide Part C, step 4) and check the
  steering targets and drive speeds in the recording, not only the bridge logs. The drive mode must change only
  with Triangle.

## Tested
- 2026-12-01: R2/L2 driving, Circle, PS (19:49-19:53 and 20:06 UTC, +-0.10 m/s; no drive EMCY, no CAN error).
- 2026-12-02 on the robot, on stands, four runs (bridge logs and CAN recordings read afterwards):
  Ackermann and counter-steer steering held at standstill; Square; Triangle; spin mode both ways (to 150 rpm);
  continuous lift with **0.0 mm** coming back after a stop at full speed (CAN 21:43:57, 21:44:15, 21:44:24);
  4.95 m counter-steer setting (18.3 deg); Ackermann full lock 3.1 mm from the actuator end; every commanded drive
  followed by the wheels; **no drive ever got a target of 1-5 rpm** during 12 minutes of holds (0 rpm exactly).
- Found and fixed that day: steering target faster than the actuators (15 against 4 deg/s); lift stop behind the
  lift ("springy"); zero commands in Wi-Fi gaps; start during the script copy; **drive mode changes without
  Triangle** (front-only work-around for small counter-steer angles, and the restart after a lost link coming back
  in counter-steer); the steering axle changing while already driving after a direction change in Ackermann.
- Run 5 (22:25-22:38 UTC, on stands): no automatic mode change any more, L1 / R1 speed levels, Ackermann axle
  change at standstill, Bluetooth watch. Found: (1) a pause of about 0.6 s when the stick reached 7.8 deg in
  counter-steer (a fixed wait); (2) the lift sometimes came back 1-3 mm (stop target from a stepped reading and a
  speed estimate that scattered 21-49 mm/s); (3) commands 1-28 s late on a weak Wi-Fi (TCP, above), then the robot
  router stopped (beacon loss 17:38 local) while the field computer stayed up.
- Run 6 (23:04-23:09 UTC, on stands) with the UDP path and measured angles: link fine, but the steering went in
  stops and starts (counter-steer worst): the sweep from 7.8 to 18.6 deg took 7 s instead of 2.6 s.
- Run 7 (23:20 UTC) with the even-motion method on the laptop: still stops and starts. CAN: the actuator got a
  new target only every 1.2-1.9 s (38.9, 29.1, 22.1, 14.1, 5.2 mm) although 20 a second were sent; the field side
  logged input gaps of 0.8-1.9 s eight times and 86 of about 200 commands arrived. The link, not the method.
- Last version (the control on the field side), on the robot 2026-12-02 23:33-23:40 UTC, on stands; CAN recording
  read afterwards: 23 steering motions per wheel, each one continuous (at most 1 of 20-41 position reports per
  motion standing still; in the earlier versions it stood at most of them); four lift motions 120-340 mm, every stop
  where it was sent, nothing coming back. Again 2026-12-03 (start-up with the short commands, PS4): reported working.
- Offline tests in `tests/` (see its README): 43 steering-motion checks and 38 specification checks of the logic;
  14 field-side checks with the real field script; 60 random lift holds; end-to-end runs of both real scripts (link
  cut for 1.5 s inside a 4.3 s stick hold: 4.20 deg/s throughout; link lost and back: drive mode and speed level
  restored).
