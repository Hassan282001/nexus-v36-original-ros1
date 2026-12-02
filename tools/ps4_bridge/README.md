# PS4 controller bridge for the original ROS 1 system

The original Nexus software has **no joystick teleop**, only the keyboard (`nexus_teleop/kb_teleop.launch`). This
bridge lets a PS4 (DualShock 4) controller connected to a **laptop** drive the robot through the original software,
by publishing exactly what the keyboard teleop publishes.

**Full step-by-step use (with the start of the original system): [`docs/02_operating_guide.md`](../../docs/02_operating_guide.md),
step 10.**

## How it works
```
PS4 controller --USB/Bluetooth--> laptop: ps4_to_fieldpc.py  --(text lines "speed turn", 20/s, over SSH)-->
  field computer, inside the container nexus_rcs_test: ps4_bridge_ros1.py --> /nexus/key_vel (Twist, 20 Hz)
                                                                          --> /nexus/key_lock = True (10 Hz)
                                                                          --> /nexus/outphase_steering = True (10 Hz)
  --> twist_mux ("keyboard" input, priority 100) --> base_controller --> wheels and steering
```

| File | Runs on | What it does |
|---|---|---|
| `ps4_to_fieldpc.py` | laptop (Python 3, standard library only) | reads `/dev/input/js0`, turns triggers/stick into speed (m/s) and turn rate (rad/s), writes them 20 times a second to stdout; status to stderr |
| `ps4_bridge_ros1.py` | field computer, inside the ROS 1 container (copied to its `/tmp`) | reads those lines from stdin and publishes the three topics; zero if no fresh line for 0.3 s; caps 0.15 m/s and 0.15 rad/s; at the end of input: zeros for 1 s, `key_lock` False, exit |
| `plc_read.py` | field computer (pymodbus 2.5.3 is installed there) | **read-only** Modbus read of PLC holding registers 0-110, one at a time (`ssh nexus-fieldpc-wifi 'python3 -' < plc_read.py`) |

## Controls (button numbers: Linux `hid-playstation` driver, same as `jstest`)
| Control | Effect |
|---|---|
| R2 / L2 (axes 5 / 2) | forward / backward, proportional, up to `--vmax` (default 0.1 m/s) |
| left stick X (axis 0), with R2 or L2 | turn while moving, up to `--wmax` (default 0.1 rad/s) |
| Cross (button 0) held + left stick | turn on the spot (no forward speed) |
| nothing pressed | zero |
| Circle (button 1) | stop; stays stopped until both triggers are released |
| PS (button 10) | quit |
Not armed (only zeros) until both triggers have been seen fully released after the start.

## Run (after the original system is ENABLED_MANUAL; see the operating guide)
```bash
export REPO=~/nexus-v36-original-ros1        # where you cloned this repository
ssh nexus-fieldpc-wifi 'docker exec -i nexus_rcs_test sh -c "cat > /tmp/ps4_bridge_ros1.py"' < $REPO/tools/ps4_bridge/ps4_bridge_ros1.py
python3 -u $REPO/tools/ps4_bridge/ps4_to_fieldpc.py | ssh nexus-fieldpc-wifi 'docker exec -i nexus_rcs_test bash -c "source /work/devel/setup.bash && exec python3 -u /tmp/ps4_bridge_ros1.py"'
```
Options of `ps4_to_fieldpc.py`: `--device /dev/input/js0`, `--vmax 0.1`, `--wmax 0.1`, `--rate 20`.

## Safety
- **Starting it moves the lift to 120 mm** (the original `frame_height_caller` reacts to `outphase_steering = True`,
  exactly as with the keyboard teleop).
- If the bridge, SSH or Wi-Fi stops: the field side publishes zeros and stops; behind it twist_mux drops the input after
  0.5 s and the base controller zeroes after 1 s.
- **Bluetooth:** if the radio link drops silently, Linux keeps the last trigger value for a few seconds, so the robot
  can keep its last speed that long. Prefer a USB cable; keep the speed low.
- Do not run the keyboard teleop at the same time (both publish `/nexus/key_vel`).
- With the test jumpers fitted, only the key switch cuts power.

## Tested
- Laptop side with a fake controller (a FIFO fed with joystick events): arming, R2/L2, stick, Circle, Cross, PS all
  as described.
- Field side with zero input (2026-12-01 19:43): 75 `key_vel` messages at 20 Hz, `key_lock` True then False, clean
  exit (and the lift moved to 120 mm, see above).
- Driving 2026-12-01 19:49-19:53 and 20:06: about 670 command changes, +-0.10 m/s, +-0.10 rad/s; no drive EMCY, no CAN
  error.
