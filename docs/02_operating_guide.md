# Operating guide: run the ORIGINAL Nexus ROS 1 system (drive-only) and drive it with the keyboard or a PS4 controller

**Flags used on every step**

| Flag | Meaning |
|---|---|
| ✅ **Tested** | done on robot V3-6 on 2026-12-01 (or the date given) and it worked |
| ⚠️ **Not tested yet** | written from the original code or scripts; watch the result the first time |

---

## At a glance

**A normal session needs two laptop terminals: T1 to start the robot software, T2 to drive with the PS4
controller (Part B).** Part C is the same start-up step by step, with checks, log files and a CAN recording, for
when something goes wrong or a test should be recorded; only there a third terminal (T3) is useful, to watch logs.
**The PS4 controls are in Part B, B3 ("PS4 controls").**

### How everything is connected

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 40, "rankSpacing": 60, "curve": "basis"}}}%%
flowchart LR
  subgraph LAP["&nbsp;&nbsp;Your laptop&nbsp;&nbsp;"]
    direction TB
    T["Terminals<br/><i>T1 start · T2 drive</i>"]
    JS["🎮 PS4 controller<br/><i>USB or Bluetooth</i>"]
  end
  WALL["🌐 Wall network<br/><i>internet (optional)</i>"]
  subgraph ROB["&nbsp;&nbsp;Robot V3-6 · network 85.85.85.x&nbsp;&nbsp;"]
    direction TB
    WIFI["📶 Wi-Fi v36<br/><i>router .1</i>"]
    FPC["🖥️ Field computer v36-bcs · .10<br/><i>Docker: original ROS 1</i>"]
    PLC["🔌 PLC · .24"]
    CAN["CAN canslow<br/><i>wheels · steering · lift</i>"]
  end
  LAP -- "Ethernet cable<br/>(wired-dhcp)" --> WALL
  LAP -- "Wi-Fi + SSH<br/>(nexus-fieldpc-wifi)" --> WIFI
  WIFI --> FPC
  FPC -- "Modbus TCP" --> PLC
  FPC -- "PEAK USB adapter" --> CAN

  classDef you fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#0f172a
  classDef sw fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#0f172a
  classDef hw fill:#ffedd5,stroke:#ea580c,stroke-width:2px,color:#0f172a
  classDef plc fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#0f172a
  class T,JS you
  class WIFI,FPC sw
  class CAN hw
  class PLC plc
  class WALL you
```

### A normal session (Part B)

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 30, "rankSpacing": 45, "curve": "basis"}}}%%
flowchart TD
  B0(["B0 · at the robot<br/><i>stands · PEAK adapter · Manual · key ON</i>"])
  B1["B1 · T1: laptop on v36, robot reachable<br/>✅"]
  B2["B2 · T1: start the original system<br/><i>one paste</i> ✅"]
  B3["B3 · T2: drive with the PS4 controller<br/><i>one command</i> ✅"]
  B4(["B4 · PS button, key OFF"])
  C["Part C · step by step with checks,<br/>logs and CAN recording (optional)"]

  B0 --> B1 --> B2 --> B3 --> B4
  B2 -. "start-up fails, or a test<br/>should be recorded" .-> C

  classDef ok fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#0f172a
  classDef opt fill:#fef3c7,stroke:#d97706,stroke-width:2px,color:#0f172a
  classDef neutral fill:#f1f5f9,stroke:#64748b,stroke-width:2px,color:#0f172a
  class B1,B2,B3 ok
  class C opt
  class B0,B4 neutral
```

### Status of every part

| Part / step | What | Status | Effect on the robot |
|---|---|---|---|
| A0-A8 | one-time laptop set-up | ✅ tested | - |
| B0 | at the robot | checklist | - |
| B1 | laptop on the robot Wi-Fi | ✅ tested | changes nothing |
| B2 | start the original system (one paste) | ✅ tested 2026-12-03 | starts the software, powers drives, steering, lift |
| B3 | drive with the PS4 controller | ✅ tested 2026-12-01 to 2026-12-03 | moves the robot and the lift |
| B4 | finish (PS button, key off) | ✅ tested | stops everything |
| 1-3 | laptop network, reach the field computer, read-only checks | ✅ tested | changes nothing |
| 4 | container, CAN port, CAN recording | ✅ tested | starts the container, switches the CAN port on |
| 5 | PLC side (`plc.launch`) | ✅ tested | first PLC writes |
| 5b | larger counter-steer angle | ✅ tested 2026-12-02 and 2026-12-03 | one setting of the base controller, this run only |
| 6 | drive software (`bcs-v3-6.launch`, `tf_tree_v36.launch`) | ✅ tested | nothing moves |
| 7 | enable (`auto-start.py`) -> ENABLED_MANUAL | ✅ tested | powers drives, steering, lift |
| 8 | watch the logs live (T3, optional) | ⚠️ not tested | changes nothing |
| 9 | keyboard teleop (instead of the PS4 controller) | ⚠️ not tested | moves the robot and the lift |
| 10 | PS4 teleop after steps 1-7 | ✅ tested (same command as B3) | moves the robot and the lift |
| 11 | shutdown, copy the logs, key off | ✅ tested 2026-12-02 (⚠️ the `rm` line not tested) | stops everything |
| Part E | read-only commands while running (optional) | ✅ most used on 2026-12-01 | changes nothing |

---

## 0. Read this first (safety)

- **The jumpers are fitted** (+24 V onto the coils of the E-stop contactor CR401-2A, the drive contactor CR403-2 and the
  steering/lift contactors). The **E-stop buttons, the software E-stop and the space bar do NOT cut power. Only the key
  switch does.**
- The **field computer is powered from the robot**: the key switch also switches it off (no clean shutdown), and it
  **empties `/tmp` when it starts again, so copy the logs (step 11) before turning the key off.**
- **Starting teleop (keyboard or PS4) moves the lift by itself to 120 mm** (the original `frame_height_caller`). Check
  the lift has room to move before step 9 or 10, and keep people away from it.
- Wheels off the ground (frame on stands) until the drive has been checked; nobody near wheels, lift or arms.
- The arms stay off in everything below (`using_amc:=False`). Never start `rcs-v3-6.launch`, `bin/actuators`,
  `bin/weeding`; never run `bin/teleop` or `fetch_config` as they are (the scripts first run `fetch_config`, which rewrites the robot
  configuration from the old cloud, and they delete stopped containers).
- **Every restart of the original system needs a key cycle** (key off at least 10 s). If the software is stopped
  while the robot stays powered, the steering actuators latch "heartbeat lost" (LINAK error 5) and the next start
  crashes the drive software (step 7 ends in `ST_DISABLED`; seen 2026-12-02). A key-off alone, without step 11, is fine.
- **Keep the robot battery charged.** On 2026-12-02 a low battery made the robot's Wi-Fi router slow, then drop out;
  the router can also stall for 1-2 s now and then. The PS4 bridge rides short gaps out (step 10); without the router
  there is no control at all (the robot then stops by itself within about 1 s).
- **One laptop at a time.** Before starting (B2), check nobody else already runs the system:
  `ssh -n nexus-fieldpc-wifi 'docker ps --format "{{.Names}}" | grep nexus_rcs_test'` prints `nexus_rcs_test` if it
  is running. A second start or a second PS4 bridge fights the first one's commands.
- PS4 by **Bluetooth**: the radio link can hang while Linux still shows the controller as connected. The bridge
  watches for this and stops the robot within 0.5 s (`*** CONTROLLER SILENT`). The **USB cable is still preferred**.

### Names used below
| Name | What it is |
|---|---|
| laptop | the laptop you work from (tested with Ubuntu 26.04) |
| field computer | the robot's original computer, hostname `v36-bcs`, user `nexus` (password `nexus`, only needed once in A3), robot-network address 85.85.85.10 |
| `v36` | the robot's Wi-Fi, password `nexusv36` (router 85.85.85.1, admin page `https://85.85.85.1/admin/`, login `admin` / `iL6Tn8jcnQqBwK`); the laptop gets an address 85.85.85.x |
| `nexus-fieldpc-wifi` / `nexus-fieldpc` | SSH shortcuts on the laptop: over the robot Wi-Fi / over a direct cable |
| `nexus_rcs_test` | the Docker container in which the original ROS 1 software runs (removes itself when stopped) |
| `canslow` | the CAN port of the PEAK adapter on the field computer, 500 kbit/s: wheel drives 1-4, steering 5-8, lift 9-12 |
| `nx_candump`, `nx_plc`, `nx_mobility`, `nx_tf`, `nx_autostart` | `screen` sessions on the field computer: they keep running if the Wi-Fi drops |
| `/tmp/nexus_test/` | log folder on the field computer (CAN recording and every launch's output): only with Part C |
| T1, T2, T3 | laptop terminals. **T1**: start-up and commands; **T2**: driving (the PS4 bridge, or the keyboard teleop); **T3**: only to watch logs in Part C (optional) |
| times | the field computer's clock is **UTC** (log file names like `plc_1929.log` use UTC hours); the laptop uses local time |
| `eno1`, `wlp4s0` | the test laptop's Ethernet and Wi-Fi port names. Yours may differ: `ip -br link` lists them; replace the names in the commands |

---

## Part A. One-time set-up on the laptop (once per laptop)

Skip Part A on a laptop that is already set up.

### A0. What you need
**Status:** ✅ tested (the test laptop had all of this on 2026-12-01)
- **Laptop:** Linux, e.g. Ubuntu 20.04 or newer (tested 26.04), with NetworkManager (`nmcli`), OpenSSH client and
  Python 3.8 or newer (all standard); Wi-Fi. **Windows and macOS laptops cannot run the PS4 bridge** (it reads the
  controller through Linux's `/dev/input/js0`).
  Optional: `joystick` (for `jstest`). Nothing else is installed on the laptop: ROS runs on the field computer.
- **Passwords:** all in `PASSWORDS.md` at the top of this repository (field computer `nexus` / `nexus` for A3, Wi-Fi
  `v36`: `nexusv36` for A5, router `admin` / `iL6Tn8jcnQqBwK`).
- **At the robot:** the PEAK PCAN-USB adapter for the wheel bus (hardware version 54.01), a PS4 controller if wanted.

<!-- A0-files -->
Get this repository and tell the shell where it is:
```bash
git clone https://github.com/Hassan282001/nexus-v36-original-ros1.git ~/nexus-v36-original-ros1
export REPO=~/nexus-v36-original-ros1      # where you cloned it; set this in every new terminal
```
<!-- /A0-files -->

### A1. Create the SSH key (laptop, T1)
**Status:** ✅ tested
```bash
ssh-keygen -t ed25519 -f ~/.ssh/nexus_fieldpc_ed25519 -N "" -C "$(hostname)_to_nexus-fieldpc_$(date +%F)"
# Makes a key pair: ~/.ssh/nexus_fieldpc_ed25519 (private: never copy it anywhere) and .pub (public).
# -N "" = no passphrase (commands can run without prompts).
ssh-keygen -lf ~/.ssh/nexus_fieldpc_ed25519.pub
# Prints the key's fingerprint.
```

### A2. Add the two SSH shortcuts (laptop, T1)
**Status:** ✅ tested (the exact block, `IgnoreUnknown` lines included, checked with OpenSSH 10.2 on 2026-12-03)
```bash
cat >> ~/.ssh/config <<'EOF'

# Nexus robot V3-6 field computer over a direct Ethernet cable (laptop eno1, IPv6 link-local address)
Host nexus-fieldpc
    HostName fe80::207:32ff:fe8f:2d43%%eno1
    User nexus
    IdentityFile ~/.ssh/nexus_fieldpc_ed25519
    IdentitiesOnly yes
    ConnectTimeout 5
    ServerAliveInterval 15
    IgnoreUnknown WarnWeakCrypto
    WarnWeakCrypto no-pq-kex

# The same field computer over the robot Wi-Fi "v36" (its robot-network address)
Host nexus-fieldpc-wifi
    HostName 85.85.85.10
    HostKeyAlias nexus-fieldpc
    User nexus
    IdentityFile ~/.ssh/nexus_fieldpc_ed25519
    IdentitiesOnly yes
    ConnectTimeout 5
    ServerAliveInterval 15
    IgnoreUnknown WarnWeakCrypto
    WarnWeakCrypto no-pq-kex
EOF
chmod 600 ~/.ssh/config
# What the lines mean: HostName = where to connect (the cable one is the field computer's fixed IPv6 link-local
# address, so the laptop needs no IP set-up and no sudo); %%eno1 = through the laptop's Ethernet port;
# HostKeyAlias = both shortcuts share one saved identity of the field computer; IdentitiesOnly = use only this key;
# ServerAliveInterval = notice a dead link; WarnWeakCrypto = hide a new laptop's warning about the old server's
# encryption (IgnoreUnknown lets older OpenSSH versions, which do not know this option, skip it).
# eno1 = this laptop's Ethernet port name: check yours with  ip -br link  and replace eno1 if it differs.
```

### A3. Install the public key on the field computer (once; field computer password: `nexus`)
**Status:** ✅ tested (over the direct cable)
Either over the robot Wi-Fi (do A5 first) or over a direct cable (A4 first). Run these lines **one at a time** (the
first one is an interactive login).
```bash
ssh nexus-fieldpc-wifi            # or: ssh nexus-fieldpc
# First time it shows the field computer's fingerprint. It must be:
#   ED25519 key fingerprint is SHA256:WeTXk++PabtdhrfpBltXmg/4bvycNmMhabX6HpPWhXI
# (check on the field computer's own screen with: ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub)
# Only if it matches: type "yes". Then it asks the password: nexus   (then type "exit" to leave).
ssh-copy-id -i ~/.ssh/nexus_fieldpc_ed25519.pub nexus-fieldpc-wifi
# Appends the public key to ~nexus/.ssh/authorized_keys on the field computer. It asks the password once more: nexus
ssh -n nexus-fieldpc-wifi 'hostname'
# Must print "v36-bcs" WITHOUT asking a password: the key works.
```
`ssh-copy-id` always asks for the password itself (it cannot take it on the command line). To remove the access later: on the field computer delete the
line ending in `_to_nexus-fieldpc_<date>` from `~/.ssh/authorized_keys`; on the laptop delete the two key files and the
two `Host` blocks.

### A4. Direct cable to the field computer (only when not using Wi-Fi)
**Status:** ✅ tested
```bash
nmcli con up netplan-eno1
# Puts the laptop's Ethernet port in "link-local only" mode (no internet on it).
# A laptop without that profile: create one once with
#   nmcli con add type ethernet ifname eno1 con-name robot-direct ipv4.method link-local ipv6.method link-local connection.autoconnect no
# and use  nmcli con up robot-direct  instead.
ping -6 -c 3 ff02::1%eno1
# Lists every computer on the cable; the field computer answers from fe80::207:32ff:fe8f:2d43.
ssh -n nexus-fieldpc 'hostname'   # "v36-bcs"
```

### A5. Join the robot Wi-Fi "v36" (once; Wi-Fi password: `nexusv36`)
**Status:** ✅ tested (joined from the laptop's Wi-Fi menu: pick `v36`, enter the password; `nmcli con up v36` and the
password confirmed 2026-12-03). The `nmcli dev wifi connect` line below does the same from the terminal.
```bash
nmcli dev wifi list | grep v36
# The robot's Wi-Fi must be listed (robot key ON: the router is on the robot).
nmcli dev wifi connect v36 password 'nexusv36'
# Joins the robot Wi-Fi and saves it as connection "v36": afterwards  nmcli con up v36  is enough.
ip -br addr show wlp4s0
# The laptop's Wi-Fi now has an address 85.85.85.x/24.
```

### A6. Internet over the laptop's Ethernet cable (once)
**Status:** ✅ tested
The laptop's own wired profile `netplan-eno1` only makes a local address and never gives internet. Add a second
profile that asks the wall network for an address:
```bash
nmcli con add type ethernet ifname eno1 con-name wired-dhcp ipv4.method auto ipv6.method auto connection.autoconnect no
# New profile "wired-dhcp" for the Ethernet port (DHCP). autoconnect no = it is only used when you switch it on.
# Undo: nmcli con delete wired-dhcp
```

### A7. PS4 controller
**Status:** ✅ tested (USB 2026-10-12, Bluetooth 2026-10-13 and 2026-12-01)
- **USB (preferred):** nothing to set up; use a data cable.
- **Bluetooth:** pair once with `bluetoothctl`:
  `bluetoothctl` -> `power on`, `agent on`, `default-agent`, `scan on`; hold SHARE + PS until the light bar
  double-flashes; `scan off`, `pair <address>`, `trust <address>`, `connect <address>`, `exit`.

### A8. Scripts the guide uses (in this repository)
| File | What |
|---|---|
| `$REPO/tools/ps4_bridge/ps4_teleop.sh` | **starts the PS4 bridge** (Part B, B3): copies the two Python files below into the container and connects |
| `$REPO/tools/ps4_bridge/ps4_to_fieldpc.py` | laptop side of the PS4 bridge (reads the controller); its control logic also runs in the container |
| `$REPO/tools/ps4_bridge/ps4_bridge_ros1.py` | field side (the control runs here, inside the container) |
| `$REPO/tools/ps4_bridge/plc_read.py` | read-only PLC register read |

---

## Part B. A normal session: start, drive, finish (T1 and T2)

**Once in every new laptop terminal (T1, T2): tell the shell where this repository is cloned** (the commands use `$REPO`):
```bash
export REPO=~/nexus-v36-original-ros1      # change to the folder where you cloned this repository
```

This is all a normal session needs. It records no logs; for logs, or when something does not work, use Part C.

### B0. At the robot, before anything
**Status:** checklist
1. Frame on stands, wheels free (until the drive is checked); lift has room; nobody near wheels, lift or arms.
2. PEAK PCAN-USB adapter plugged **firmly** into the field computer, its CAN cable to the robot (it dropped off USB
   three times on 2026-12-01 when the plug moved).
3. Field computer cabled to the robot network (its port `eno1`) and powered.
4. PLC key switch on **Manual**. Key ON, then wait 2-3 minutes (the field computer
   and the robot Wi-Fi start).

### B1. Laptop on the robot Wi-Fi (T1)
**Status:** ✅ tested
```bash
nmcli con up v36
ssh -n nexus-fieldpc-wifi 'hostname'
```
Expect `Connection successfully activated` and `v36-bcs`. `No route to host` = the field computer is still starting
(wait a minute and try again); `Connection timed out` = the laptop is not on `v36` (run `nmcli con up v36` again;
the robot's Wi-Fi only exists while the key is on).

### B2. Start the original system (T1, one paste, about 1.5 minutes)
**Status:** ✅ tested 2026-12-03 · starts the original software and powers the drives, steering and lift; nothing moves
The six lines below are steps 4-7 of Part C (with step 5b) without their checks, log files and CAN recording. Paste
them all at once. They print the container ID and two harmless `bash: ... no job control` warnings.
```bash
ssh -n nexus-fieldpc-wifi 'cd /srv/robot-bcs && docker-compose run -d --rm --name nexus_rcs_test rcs; sleep 2'
ssh -n nexus-fieldpc-wifi 'docker exec nexus_rcs_test ip link set canslow up type can bitrate 500000'
ssh -n nexus-fieldpc-wifi 'screen -dmS nx_plc docker exec -it nexus_rcs_test bash -ic "roslaunch nexus_launch plc.launch using_amc:=False auto_start:=True"; sleep 15'
ssh -n nexus-fieldpc-wifi 'docker exec nexus_rcs_test bash -ic "rosparam set /nexus/base_controller_node/min_curvature_radius 4.95"'
ssh -n nexus-fieldpc-wifi 'screen -dmS nx_mobility docker exec -it nexus_rcs_test bash -ic "roslaunch nexus_launch bcs-v3-6.launch base_controller:=True base_broadcast_transform:=True wheel_increments:=3 exclusions:=[]"; screen -dmS nx_tf docker exec -it nexus_rcs_test bash -ic "roslaunch nexus_static_transforms tf_tree_v36.launch bed_height:=3"; sleep 20'
ssh -n nexus-fieldpc-wifi 'screen -dmS nx_autostart docker exec -it nexus_rcs_test bash -ic "rosrun nexus_state_machine auto-start.py"; sleep 30'
```
Optional check in T1 that it worked (expect `701 05`, `702 05`, `703 05`, `704 05`):
```bash
ssh -n nexus-fieldpc-wifi 'timeout 2 candump canslow,700:7F0 | awk "{print \$2, \$4}" | sort | uniq -c'
```

If a check or the driving later fails, the start-up did not work: key off at least 10 s, key on, wait 2-3 minutes,
and paste B2 again. **A second start without that key cycle always fails** (section 0).

### B3. Drive with the PS4 controller (T2)
**Status:** ✅ tested: driving (2026-12-01); every control (2026-12-02); the last version, with the control on the
field side, 2026-12-02 23:33-23:40 UTC (CAN recording: 23 steering motions per wheel, each one continuous; lift
stops without coming back) and 2026-12-03 · moves the robot and the lift
**The lift goes to 120 mm when this starts.** Connect the controller to the laptop first (USB cable preferred;
Bluetooth: press PS, it reconnects).
```bash
$REPO/tools/ps4_bridge/ps4_teleop.sh --cs-min-radius 4.95
```
- It first copies the two bridge files into the container (`field side: ... copying` or `... is up to date`), then
  connects. Expect `[field] ps4_bridge running (control here; ...)`, `LINK UP`, `fast path (UDP port 47810): active`
  and a state line such as `counter-steer | level 0.05 m/s | steer to +0.0 deg, wheels +0.0 | lift 120 mm`.
- `NOT ARMED: release both triggers` in the state line = press and release R2 and L2 fully once.
- `--cs-min-radius 4.95` belongs to the `rosparam set` line in B2 (step 5b in Part C). Without that line, leave the
  option out. Other options: `--max-speed 0.2` (lower top speed level); `PS4_HOST=nexus-fieldpc` in front of the
  command for the direct cable (A4). The bridge saves its own two logs in `~/test_logs/<date>_field_pc/`.

#### PS4 controls
| Control | Effect |
|---|---|
| R2 / L2 | drive forward / backward; more trigger = faster, up to the speed level |
| left stick left / right | **hold**: the wheels turn evenly at the steering actuators' own speed (about 4 deg/s); **let go**: they stop within about 1 deg and stay there, also standing still |
| Square | wheels straight again (also leaves spin mode) |
| Triangle | drive mode: counter-steer (front and rear wheels opposite; starts in this mode) <-> Ackermann (car-like: front wheels steer forward, rear wheels steer backward). The wheels go straight on a change |
| L1 / R1 | speed level down / up: 0.05, 0.10, 0.15, 0.20, 0.30, 0.40, 0.50 m/s (starts at 0.05; one step per press) |
| Cross (X) | spin-on-the-spot mode on / off. The wheels turn to 52 deg and wait. It spins only while R2 or L2 is held: stick left / right = direction, trigger = how fast |
| D-pad up / down | **hold**: the lift moves up / down continuously (about 38 mm/s); **let go**: it stops 5-15 mm further (less after a short tap), without springing back. Only while the robot stands still; driving is held while the lift moves |
| Share | lift back to its default height, 120 mm |
| Circle | stop, and stay stopped until both triggers are released |
| PS button | quit the bridge (the robot gets zeros, then the bridge ends) |

The laptop terminal shows the state the robot reports, e.g. `Ackermann | level 0.15 m/s | steer to +10.8 deg front,
wheels +6.3 | lift 120 mm` (where the steering is going, where the wheels are, measured), and
`NOT ARMED: release both triggers` while it waits to be armed. Mode changes, speed levels and lift targets appear as
`[field]` lines (they come from the field side, where the control runs).

Limits that come from the original software and the steering actuators (unchanged): Ackermann steers up to 19 deg;
counter-steer up to about 16 deg (5.5 m smallest turning radius; 18.6 deg with step 5b and --cs-min-radius 4.95). The wheel is straight at 66 mm on a 0-300 mm
actuator, so it turns about 70 deg one way (spin uses that side) but only 19.9 deg the other way, which the inner
wheels need in a turn: at Ackermann full lock the inner actuator was at 3.1 mm on 2026-12-02. For tight turns use
spin mode.
Standing still, counter-steer cannot hold an angle under about 7.8 deg (the original base controller ignores
the small yaw rate this would need): the stick goes from straight directly to 7.8 deg and back (one continuous
wheel motion: the bridge follows the measured wheel angles), smaller angles work only while driving, and if the robot stops with a smaller angle the wheels go straight until it moves again.
The drive mode changes only with Triangle. In Ackermann the axle that leads steers (front wheels forward, rear
wheels backward: original behaviour); after a change of direction with the wheels turned, the bridge waits with the
robot standing until the steering has moved to the other axle (up to 5 s at full lock). To hold the steering at standstill the bridge sends a tiny speed that the CAN node
rounds to 0 rpm, so the wheels do not turn.

**Lift direction:** D-pad **down** lowers the frame (larger mm), D-pad **up** raises it (smaller mm): confirmed on
V3-6 (2026-12-02). If it is the other way round on another robot, add `--lift-invert` to the `ps4_teleop.sh` command.

**If the link to the robot stalls** (Wi-Fi gap): after 0.5 s without input the robot stops driving and the lift
stops; a steering motion with the stick held goes on for up to 2 s, then stops too. The laptop shows `*** LINK LATE`,
and `link OK again` when input arrives. **If the link is lost** (SSH ends, noticed after about 6 s): `*** LINK LOST`,
a new try every 3 s; the drive mode and speed level come back, the steering starts straight, release both triggers to
re-arm. If the laptop side ends, the field side sends zeros and ends; behind it twist_mux drops the input after 0.5 s
and the base controller sets zero after 1 s. **If the controller's Bluetooth link hangs** (it can stay "connected"
while sending nothing): `*** CONTROLLER SILENT` within 0.5 s and the robot stops; press PS on the controller or use its
USB cable.

### B4. Finish
**Status:** ✅ tested
**PS button** (or Ctrl-C in T2): the robot gets zeros and the bridge ends (`bridge ended`). Then **key off**. Nothing
else is needed: the software stops with the power. (Part C, step 11 is the orderly shutdown with copying the logs.)

---

## Part C. Step by step with checks, logs and a CAN recording (optional)

The same start-up as Part B, B2, one command at a time, each with what to expect. Use it when B2 does not work, when
a test should be recorded (CAN recording and every launch's output in `/tmp/nexus_test/` on the field computer, copied
to the laptop in step 11), or the first time on a new laptop. Terminals: T1 for every step, T2 for driving (step 9 or
10), T3 only for step 8. Paste one code block at a time and read its output before the next.

### Step 1. Laptop network: internet on the cable, robot on Wi-Fi (T1)
**Status:** ✅ tested
```bash
nmcli con up wired-dhcp
# Ethernet cable to the wall network -> internet. Expect "Connection successfully activated".
nmcli con up v36
# Laptop Wi-Fi -> robot network. If the robot's Wi-Fi was off, the laptop may have fallen back to eduroam: run it again.
ip -br addr show eno1; ip -br addr show wlp4s0
# eno1: an address from the wall network (e.g. 192.168.50.x); wlp4s0: 85.85.85.x
ip route get 1.1.1.1 | head -1
# Internet goes "dev eno1" (the cable wins: metric 100 against Wi-Fi 600).
ip route get 85.85.85.10 | head -1
# The robot goes "dev wlp4s0".
curl -s -m 8 -o /dev/null -w "internet: HTTP %{http_code}\n" http://connectivity-check.ubuntu.com/
# "internet: HTTP 204" = internet works.
```

### Step 2. Reach the field computer and make a log folder (T1)
**Status:** ✅ tested
```bash
ssh -n nexus-fieldpc-wifi 'hostname; uptime'
# "v36-bcs" and how long it has been on. "No route to host" = the field computer is off or its robot-network cable
# is out; "Connection timed out" = the laptop is not on v36.
mkdir -p ~/test_logs/$(date +%F)_field_pc && cd ~/test_logs/$(date +%F)_field_pc
# Laptop folder for this day's notes and copied logs.
```

### Step 3. Read-only checks (T1). Nothing is changed
**Status:** ✅ tested
```bash
ssh -n nexus-fieldpc-wifi 'lsusb | grep -i peak; ip -br link show type can; docker ps --format "{{.Names}}" | grep nexus_rcs || echo "no test container"; screen -ls | grep nx_ || echo "no nx screens"'
# Expect: "PEAK System PCAN-USB", "canslow ... DOWN", "no test container", "no nx screens".
# If a container or screens are left from before: step 11 first, then a key cycle (section 0).
ssh -n nexus-fieldpc-wifi 'cd /srv/robot-utilities && PLC_ADDRESS=85.85.85.24 PLC_PORT=502 PLC_VERSION_REGISTER=109 bash bin/plc_version_checkup'
# Reads the PLC program version (read-only Modbus). Expect "PLC version: 04.06 ... compatible".
ssh nexus-fieldpc-wifi 'python3 -' < $REPO/tools/ps4_bridge/plc_read.py | tee -a plc_registers.txt
# Reads PLC registers 0-110 (read-only; "x" = not readable on this PLC). Check: 2=1 (Manual), 79-82=1 (48 V at the
# drives, because of the jumpers), 41/44/61/64/65/94 = 0 (PLC outputs off), 100 = state.
```

### Step 4. Start the container, bring up CAN, start the CAN recording (T1)
**Status:** ✅ tested · starts the container and switches the CAN port on
```bash
ssh -n nexus-fieldpc-wifi 'mkdir -p /tmp/nexus_test
  cd /srv/robot-bcs && docker-compose run -d --rm --name nexus_rcs_test rcs
  sleep 2; docker ps --format "{{.Names}} {{.Image}} {{.Status}}" | grep nexus_rcs_test'
# Starts the original software's container (image bcs:2.22.0-rc2 from /srv/robot-bcs/.env) with only a shell in it.
# --rm: it deletes itself when stopped. Expect "nexus_rcs_test registry.../robot/bcs:2.22.0-rc2 Up 2 seconds".
ssh -n nexus-fieldpc-wifi 'docker exec nexus_rcs_test ip link set canslow up type can bitrate 500000
  ip -details link show canslow | grep -o "can state [A-Z-]*"'
# Switches the CAN port on at 500 kbit/s (needs the container's root rights). Expect "can state ERROR-ACTIVE".
ssh -n nexus-fieldpc-wifi 'screen -dmS nx_candump bash -c "candump -L canslow,0:0,#FFFFFFFF > /tmp/nexus_test/candump_$(date +%H%M).log"
  sleep 2; timeout 2 candump canslow | awk "{print \$2}" | sort | uniq -c'
# Records every CAN frame (incl. error frames) on the field computer, in a screen that survives Wi-Fi drops.
# The 2-second count must show 701, 702, 703, 704 (the four wheel drives, about 4 each). The LINAKs send no
# heartbeat: their silence is normal.
```

### Step 5. Start the PLC side (T1). First writes to the PLC
**Status:** ✅ tested · first PLC writes
What it does: connects to the PLC (85.85.85.24), writes 103 = 1 (error reset), starts the heartbeat (86), switches arm
power off and applies the arm brakes (49-54); then waits in STANDBY.
```bash
ssh -n nexus-fieldpc-wifi 'screen -dmS nx_plc -L -Logfile /tmp/nexus_test/plc_$(date +%H%M).log \
  docker exec -it nexus_rcs_test bash -ic "roslaunch nexus_launch plc.launch using_amc:=False auto_start:=True"
  sleep 15; tail -n 8 $(ls -t /tmp/nexus_test/plc_*.log | head -1)'
# Expect: "Connection to PLC established", "Class 2 Error in Manual, Auto start will skip prompting user",
# "State Function: ...ST_STANDBY", "Waiting for BCS sync service to become available...".
# STOP HERE if it shows ST_DISABLED (a Class 3 error such as a pressed E-stop): step 11, then a key cycle.
```

### Step 5b (optional). Larger counter-steer angle (T1). Before step 6
**Status:** ✅ tested 2026-12-02 and 2026-12-03 (still 4.95 after step 6) · changes one setting of the original base controller for this run only
What it does: sets the base controller's smallest counter-steer turning radius from its code default 5.5 m to
4.95 m, so counter-steer reaches 18.6 deg on the inner wheel instead of 16.4 deg (actuator about 4 mm from its fully
retracted end, like Ackermann's 3 mm). No file is changed: the parameter lives in the ROS master inside the test
container and is gone when the container stops. It must be set before step 6, because the base controller reads it
only when it starts.
```bash
ssh -n nexus-fieldpc-wifi 'docker exec nexus_rcs_test bash -ic "rosparam set /nexus/base_controller_node/min_curvature_radius 4.95; rosparam get /nexus/base_controller_node/min_curvature_radius"'
# Expect: 4.95. Then step 6 as usual, and start the bridge (step 10) with --cs-min-radius 4.95.
```

### Step 6. Start the drive software and the robot geometry (T1). Nothing moves yet
**Status:** ✅ tested · nothing moves
```bash
ssh -n nexus-fieldpc-wifi 'T=$(date +%H%M)
  screen -dmS nx_mobility -L -Logfile /tmp/nexus_test/mobility_$T.log docker exec -it nexus_rcs_test bash -ic \
    "roslaunch nexus_launch bcs-v3-6.launch base_controller:=True base_broadcast_transform:=True wheel_increments:=3 exclusions:=[]"
  screen -dmS nx_tf -L -Logfile /tmp/nexus_test/tf_$T.log docker exec -it nexus_rcs_test bash -ic \
    "roslaunch nexus_static_transforms tf_tree_v36.launch bed_height:=3"
  sleep 20; tail -n 2 $(ls -t /tmp/nexus_test/plc_*.log | head -1); grep -a -c -i error $(ls -t /tmp/nexus_test/mobility_*.log | head -1)'
# nx_mobility: CAN software for wheels, steering and lift (bcs_can), base controller, twist_mux, pause server.
# nx_tf: robot geometry, lift height logic (frame_height_*), weeding_manager.
# Expect in the PLC log: "BCS sync service is now available."; error count 0.
```

### Step 7. Enable: auto-start (T1). Powers the drives, steering and lift
**Status:** ✅ tested (ENABLED_MANUAL 19 s after the start) · powers drives, steering, lift
What it does: STARTUP_MANUAL (key on Manual; PLC 64 drive logic, 61 lift, 65 steering), RESET_CAN (drive login, precharge, PLC 94 drive
contactor, enable; steering and lift initialized), then ENABLED_MANUAL. The wheels do not turn.
```bash
ssh -n nexus-fieldpc-wifi 'screen -dmS nx_autostart -L -Logfile /tmp/nexus_test/autostart_$(date +%H%M).log \
  docker exec -it nexus_rcs_test bash -ic "rosrun nexus_state_machine auto-start.py"
  sleep 30; grep -a -e "finished" -e "ST_ENABLED" -e "ST_DISABLED" $(ls -t /tmp/nexus_test/plc_*.log | head -1) | tail -n 12
  timeout 2 candump canslow,700:7F0 | awk "{print \$2, \$4}" | sort | uniq -c'
# Expect: "SEVCON initialize/start/enable/trajectory finished: SUCCEEDED", "LINAK_STEERING ... SUCCEEDED",
# "LINAK_HEIGHT ... SUCCEEDED", "State Function PLCStateMachine::States::ST_ENABLED_MANUAL";
# heartbeats "701 05", "702 05", "703 05", "704 05" (05 = drive operational).
# Two drive messages per drive during start ("Unexpected slave state", "Unit in pre-operational") are normal.
```

### Step 8. Optional: watch the logs while driving (T3)
**Status:** ⚠️ not tested
```bash
ssh -n nexus-fieldpc-wifi 'tail -f $(ls -t /tmp/nexus_test/plc_*.log | head -1) $(ls -t /tmp/nexus_test/mobility_*.log | head -1)'
# Live view of the state machine and the drive software. Ctrl-C only stops the viewing, not the robot.
# Do NOT attach to the screens with "screen -r": a Ctrl-C there would kill that launch.
```

### Step 9. Drive with the KEYBOARD instead (original teleop; T2). Step 9 OR step 10, never both at once
**Status:** ⚠️ not tested · moves the robot and the lift
**The lift goes to 120 mm when this starts.**
```bash
cd ~/test_logs/$(date +%F)_field_pc
ssh -t nexus-fieldpc-wifi 'docker exec -it nexus_rcs_test bash -ic "roslaunch nexus_teleop kb_teleop.launch"' 2>&1 | tee -i kb_teleop_$(date +%H%M).txt
# -t / -it: the keyboard program needs a real terminal. Click into this terminal so it gets the keys.
# Starts at 0.05 m/s and 0.05 rad/s. Publishes /nexus/key_vel, key_lock and outphase_steering (out-of-phase mode).
```
Not yet run on V3-6. At start it also creates a GPS reader for the receiver at 85.85.85.60 (`PiksiHandler`, from the
Python package `nexus_python_common` inside the Docker image; its code is not in this copy). If the keyboard teleop
hangs or stops with an error at start, that is the first suspect: use the PS4 bridge (step 10) instead.
| Key | Effect |
|---|---|
| `i` (hold) / `,` (hold) | forward / backward |
| `j` / `l` | turn on the spot left / right (the steering first turns the wheels about 52 deg) |
| `u` / `o`, `m` / `.` | forward / backward while turning |
| `k` or any other key, or let go | stop (motion also stops 0.5 s after the last key) |
| `q`/`z`, `w`/`x`, `e`/`c` | all / linear / turning speed +-10 %. Avoid on stands |
| **space** | **do not use**: it calls the software E-stop, which acts through the bypassed E-stop contactor |
| Ctrl-C | quit |

### Step 10. Drive with the PS4 CONTROLLER (T2)
**Status:** ✅ tested · moves the robot and the lift
Exactly as in Part B, **B3** (same command; controls and what the terminal shows are there). Give
`--cs-min-radius 4.95` only if step 5b was run.

### Step 11. Shut down, copy the logs, key off (T1). Quit the teleop first (PS button / Ctrl-C)
**Status:** ✅ `shutdown.launch` (reached `ST_SHUTDOWN`) and `docker stop` tested 2026-12-02; ✅ packing and copying the
logs tested 2026-12-02 · ⚠️ the `rm` line not tested. Only after a Part C start (it copies the logs and the CAN recording of steps 4-7); after Part B a key-off alone is enough.
```bash
ssh -n nexus-fieldpc-wifi 'docker exec nexus_rcs_test bash -ic "roslaunch nexus_launch shutdown.launch"; tail -n 6 $(ls -t /tmp/nexus_test/plc_*.log | head -1)'
# Original shutdown: calls /nexus/shutdown_robot (30 s limit): halts lift and steering, disables the drives, PLC
# contactor and drive logic off. Expect "Shutdown Sequence Successful" and a SHUTDOWN/STANDBY state in the PLC log.
ssh -n nexus-fieldpc-wifi 'docker stop nexus_rcs_test; sleep 2; screen -S nx_candump -X quit; screen -ls; docker ps --format "{{.Names}}" | grep nexus_rcs || echo "container gone"'
# Stops every launch in the container (it deletes itself), ends the CAN recording. Expect "No Sockets found" and
# "container gone".
ssh -n nexus-fieldpc-wifi 'cd /tmp && tar czf nexus_test.tgz nexus_test && ls -la nexus_test.tgz'
scp nexus-fieldpc-wifi:/tmp/nexus_test.tgz ~/test_logs/$(date +%F)_field_pc/ && tar tzf ~/test_logs/$(date +%F)_field_pc/nexus_test.tgz
# Packs the CAN recording and all launch logs (2.5 hours on 2026-12-02: 120 MB -> 14 MB) and copies them to the laptop.
# DO THIS BEFORE THE KEY GOES OFF (/tmp is emptied at boot). Over the robot Wi-Fi it can take a few minutes.
ssh -n nexus-fieldpc-wifi 'rm -rf /tmp/nexus_test /tmp/nexus_test.tgz'
# Optional: clears the field computer's log folder once the copy is checked.
ssh nexus-fieldpc-wifi 'python3 -' < $REPO/tools/ps4_bridge/plc_read.py | tee -a plc_registers.txt
# Optional read-only PLC read: 61, 64, 65, 94 should be 0 again.
```
Then turn the **key switch off** (this also switches the field computer off). Reconnect the laptop Wi-Fi to your
normal network if you want: `nmcli con up eduroam`.

---

## Part D. When something goes wrong

| Symptom | What it means | What to do | Seen on the robot? |
|---|---|---|---|
| `ssh: ... No route to host` | the field computer is not on the robot network (off, starting, or its `eno1` cable out) | check its power and cable; wait 1-2 min after a power-up | ✅ yes |
| SSH accepts the key or password, then hangs and drops after 120 s; or the field computer's screen stops at "A start job is running for" Docker / snapd / System Security Services / WireGuard | the field computer's **disk is full** (on 2026-11-27 a container log grew to 657 GB) | `docs/04_field_computer_recovery.md` section 6 | ✅ yes (fixed 2026-12-01; log cap installed) |
| robot devices (PLC, cameras) stop answering from the field computer while a laptop is cabled to it | the field computer has a second address on 85.85.85.0/24 (e.g. from a laptop's internet sharing) and routes the robot network down the laptop cable | `ssh -n nexus-fieldpc 'ip route get 85.85.85.24'` must say `dev eno1`; otherwise switch the sharing off and `sudo ip -4 addr flush dev <that port>` on the field computer (password `nexus`; `docs/04_field_computer_recovery.md` section 7) | ✅ yes |
| `Bad configuration option: warnweakcrypto` | an older OpenSSH that does not know the option | add the line `IgnoreUnknown WarnWeakCrypto` above it in `~/.ssh/config` (part A2), or delete the `WarnWeakCrypto` line | no |
| no `PEAK System PCAN-USB` in step 3, or it shows as `canfast` / `can0` instead of `canslow` | adapter not plugged in, or a different PEAK adapter: the field computer names them by their hardware version (54.01/56.01 = `canslow`, 54.02/56.02 = `canfast`) | plug the original wheel-bus adapter in firmly; with another adapter use its name in the commands, at 500 kbit/s | ✅ yes (adapter not plugged in) |
| `ssh: ... Connection timed out` | the laptop is not on `v36` (Wi-Fi fell back to eduroam) | `nmcli con up v36` | ✅ yes |
| no internet on the laptop | the cable profile is not active | `nmcli con up wired-dhcp` | ✅ yes |
| `canslow ... DOWN` after it was up | the PEAK adapter dropped off USB and came back (`journalctl -k \| grep canslow` on the field computer) | push the plug in; repeat the `ip link set canslow up ...` line of step 4 | ✅ yes |
| `can state BUS-OFF` / `ERROR-PASSIVE` | nobody acknowledges frames (robot not powered, CAN cable) | check key and cable; `ip link set canslow down` then the step 4 line again (inside the container) | no |
| no 701-704 in step 4 | wheel drives not powered or bus wrong | key on? drive-logic jumper? CAN cable? | no |
| `Conflict. The container name "/nexus_rcs_test" is already in use` | a container from before is still running | step 11 (`docker stop nexus_rcs_test`), then step 4 again | no |
| `A screen named nx_... already exists` / two screens with one name | old screens left | `ssh nexus-fieldpc-wifi 'screen -ls'`; `screen -S <name> -X quit` for each, after step 11 | no |
| PLC log shows `ST_DISABLED` | a Class 3 error (e.g. E-stop pressed) or a failed start step | read the lines above it in the log; fix the cause; step 11, then from step 4 | no |
| `Waiting for BCS sync service` never ends | step 6 not running or failed | look at `mobility_*.log` | no |
| step 7 does not reach ENABLED_MANUAL | a drive or LINAK did not start | read `plc_*.log` and `mobility_*.log`; step 11 | no |
| bridge prints `cannot open /dev/input/js0` | controller not connected | USB cable or press PS (Bluetooth); `ls /dev/input/js0` | no |
| the state line says `NOT ARMED: release both triggers` | a trigger is reported as pressed, or the bridge has just (re)connected | press and release R2 and L2 fully | ✅ yes (normal after every start) |
| `*** LINK LATE` now and then | the robot Wi-Fi stalls for 1-2 s; the robot stops driving after 0.5 s and goes on when input arrives | nothing; if it is frequent, check the robot battery and the router | ✅ yes (2026-12-02) |
| `*** LINK LOST`, then `*** NO LINK to the robot` | the robot Wi-Fi is gone (router off or restarting) | `nmcli con up v36`; check the robot battery (a low battery made the router drop on 2026-12-02); the bridge reconnects by itself | ✅ yes (2026-12-02) |
| `*** CONTROLLER SILENT` | the controller's Bluetooth link hangs while it still shows as connected | press PS on the controller, or plug in its USB cable | ✅ yes (2026-12-02) |
| `[field] ... missing or incomplete in the container` | a bridge file in the container is missing or half-copied | start with `ps4_teleop.sh` (it copies both files); check the Wi-Fi | ✅ yes (2026-12-02, older start command) |
| keyboard keys do nothing | the terminal window does not have focus, or the PS4 bridge is also running | click into T2; run only one teleop | no |
| the lift moves when teleop starts | original behaviour (`frame_height_caller` sends it to 120 mm) | expected; keep clear | ✅ yes |
| step 7 ends in `ST_DISABLED` after `LINAK_STEERING ... Runtime Software Error`; `mobility_*.log` shows `bcs_can ... process has died [exit code -11]` | the steering actuators latched **LINAK error 5 (heartbeat lost)** when the previous run stopped while the robot stayed powered (status frames 0x185-0x188, byte 4 = 05); the original software crashes on it | stop the container, **copy the logs**, key off at least 10 s, key on, wait 2 min, start again from step 3. **Every restart of the original system needs this key cycle** | ✅ yes (2026-12-02 20:35) |
| anything unexpected moves | | **key switch off** | - |

---

## Part E. Optional: read-only commands while the system runs (any terminal, e.g. T3)
**Status:** ✅ most of these were used on 2026-12-01

None of these changes anything on the robot.
```bash
RC='docker exec nexus_rcs_test bash -ic'          # shortcut used below (run the command inside the container)
ssh -n nexus-fieldpc-wifi "$RC 'rosnode list'"                       # every ROS node (also the support containers' ones)
ssh -n nexus-fieldpc-wifi "$RC 'rostopic list | grep nexus'"         # topics
ssh -n nexus-fieldpc-wifi "$RC 'timeout 3 rostopic echo -n 1 /nexus/cmd_vel'"   # what the base controller is told
ssh -n nexus-fieldpc-wifi "$RC 'timeout 5 rostopic hz /nexus/key_vel'"  # is the teleop sending? (stops after 5 s)
ssh -n nexus-fieldpc-wifi "$RC 'rosparam get /nexus/twist_mux'"      # velocity sources and priorities
ssh -n nexus-fieldpc-wifi 'timeout 2 candump canslow,700:7F0'        # heartbeats: 70n 05 = drive n operational
ssh -n nexus-fieldpc-wifi 'ip -details -statistics link show canslow' # bus state and error counters
```
