# ROS 1 system overview: the original Nexus software ("BCS"), how it works, module by module

---

**To run it:** every command, in order (drive-only, keyboard and PS4 teleop): `docs/02_operating_guide.md`.

## 1. Where it runs

| What | Value |
|---|---|
| Computer | the robot's field computer, AAEON BOXER, hostname `v36-bcs`, Ubuntu 20.04, robot **V3-6** (`srv/robot-utilities/robot-config.txt`: `robot_id=v36`) |
| Network | `eno1` 85.85.85.10 (robot network; router/Wi-Fi "v36" at 85.85.85.1), PLC 85.85.85.24 (Modbus TCP 502), GPU computers .110/.120/.130, GPS receivers .60/.61/.62, lidars .55/.56 |
| Software | ROS 1 Noetic inside Docker image `registry.digitalocean.com/nexus-robotics/robot/bcs:2.22.0-rc2`, compose service `rcs` (privileged, host network) in `/srv/robot-bcs/docker-compose.yml`; the workspace `/srv/robot-bcs` is mounted as `/work`, so the code that runs is the field computer's own build (`/work/devel`) |
| ROS master | `http://85.85.85.10:11311` (`/srv/robot-bcs/.env`); started by the first `roslaunch` |
| CAN | two PEAK PCAN-USB adapters, named by udev from their `bcdDevice`: **`canslow`** 500 kbit/s (5401/5601) = 4 Sevcon wheel drives (nodes 1-4) + 8 LINAK actuators (steering 5-8, lift 9-12); **`canfast`** 1 Mbit/s (5402/5602) = 12 AMC arm drives (nodes 1-12). The start commands bring the interfaces up (`ip link set ... up` inside the container, `bin/teleop` / `bin/weeding`), not the computer and not this code |
| Start scripts | `/srv/robot-utilities/bin/`: `teleop`, `actuators`, `weeding`, `logic_only`, `test_onestep_controller`, `stop` (section 3) |
| Support containers | about 20 Portainer stacks start at boot (telemetry, logger, watchdogs, cameras, robot-agent, ...). Some of them join the ROS master once it runs (`telemetry`, `snapshot`, `rosout_adapter`, `canbusdumper_*`; seen 2026-12-01) |

### 1.1 Robot facts at a glance

| Item | Value | Source |
|---|---|---|
| Wheel drives | 4 Sevcon Gen4 (supplier Heinzmann), CANopen nodes **1 front-right, 2 front-left, 3 back-left, 4 back-right**, on `canslow`; profile velocity mode (3); login: `SEVCON_LOGIN.md` | `drive.launch`, start-up log |
| Wheel gear / polarity | gear **144**; polarity 1:0, 2:1, 3:1, 4:0 (the right-side wheels are mirrored) | start-up log 2026-12-01 |
| Wheel radius / increments | base controller as started by `bcs-v3-6.launch`: **0.385 m** (default of `base_controller.launch`); `robot-config.txt` has `WHEELRADIUS=0.395`, which only `bin/weeding`'s separate base-controller launch passes on. `wheel_increments` 3 | `nexus_base_controller/launch/base_controller.launch`, `srv/robot-utilities/robot-config.txt` |
| Steering | 4 LINAK actuators, nodes **5-8**, position mode | `drive.launch` |
| Steering travel | 0-300 mm; wheel straight at **66 mm** (mm = 66.055 +- 3.3237 x degrees): each wheel turns about **70 deg one way** (spin on the spot, 52 deg = 239.5 mm) but only **19.9 deg the other way** (0 mm = fully retracted), and in a turn the inner wheels need the short side. A target below 0 mm is refused and the steering controller then skips **every** steering command. Ackermann full lock (0.33 rad) put the inner actuator at **3.1 mm** | `profile_position_linak.cpp`, `steering_controller.cpp:131-145, 205-217`; CAN 2026-12-02 |
| Steering offsets in use | **0 on all four wheels**: the `<rosparam>` block in `drive.launch:141-146` does not fill in `$(arg linak_offset_*)`, so the live parameter is that text and the offsets of `bcs-v3-6.launch:4-7` are not applied | `rosparam get`, CAN 2026-12-02 |
| Actuator speeds | steering about **14 mm/s = 4.2 deg/s** (the actuator furthest from its target at full speed, the others in proportion, `steering_controller.cpp:226-247`); they brake when the target is within about 2-3 mm, so a target that creeps just ahead makes them stop and go. Lift about **38-40 mm/s**. Both report a new position only about **4 times a second** | CAN 2026-12-02 |
| Counter-steer radius | `min_curvature_radius` of the base controller: code default **5.5 m** (inner wheel 16.4 deg), not set by any launch file; a `rosparam set` before `bcs-v3-6.launch` changes it for that run (4.95 m = 18.6 deg, used with the PS4 bridge) | `base_controller_outphase.cpp:12, 124-130` |
| Wheel speed rounding | every wheel speed is rounded to whole motor rpm (gear 144): under about 1.4e-4 m/s it is 0 rpm. The CAN node keeps the last speed it was given (no timeout of its own); the base controller's 1 s timeout is the only stop when commands stop | `profile_velocity.cpp:132-148` |
| Lift | 4 LINAK actuators, nodes **9-12** (9 front-right, 10 front-left, 11 back-left, 12 back-right), stroke **350 mm**; commands below **120 mm** are refused | start-up log, `bcs-v3-6.launch:3` |
| Heartbeats on `canslow` | drives `0x701-0x704` every 0.5 s (`05` = operational, `7F` = pre-operational); the LINAKs send none (only one `00` at power-on); the computer sends `0x745` for the LINAKs | candump 2026-12-01, `linak_driver.cpp:107` |
| Arms | 3 Codian TD4 delta robots, 12 AMC DigiFlex drives, nodes 1-12 on `canfast` (1 Mbit/s), interpolated position (7) | `delta.launch` |
| PLC | Allen-Bradley Micro850, 85.85.85.24, Modbus TCP 502, program **04.06** (register 109) | PLC read 2026-12-01 |
| Stops in software | twist_mux drops an input after **0.5 s**; base controller zeroes after **1 s** without commands; drive heartbeat lost -> error after **6 s** | section 10 |
| Restart | **needs a key cycle** (key off at least 10 s): if the software stops while the robot stays powered, the steering actuators latch LINAK error 5 (heartbeat lost), and the next start crashes `bcs_can` (SIGSEGV) -> `ST_DISABLED` | logs and CAN 2026-12-02 |
| Teleop speeds | keyboard starts at **0.05 m/s, 0.05 rad/s**; PS4 bridge: speed levels 0.05-0.50 m/s (L1/R1), capped at 0.5 | `kb_teleop.launch`, `tools/ps4_bridge` |
| GPS | 3 Swift Navigation RTK receivers: mid 85.85.85.60, left .61, right .62 (TCP 55555) | section 7.1 |
| Lidars | 2 SICK TiM5xx (TiM561 on V3-6): front 85.85.85.55, back .56; pause at < 2.0 m for 2 s, release after 30 s clear; inactive at start on V3-6 | section 7.3 |
| Cameras | 3 overhead Framos (Intel RealSense) cameras, one per arm; detection on 3 GPU computers (.110/.120/.130) | section 8 |
| Autonomous driving speed | 0.05 m/s by default | section 6 |

## 2. The big picture

The diagrams are drawn by GitHub from the text (Mermaid). Colours: **blue** = people and their devices,
**purple** = sensors, **green** = software on the field computer, **orange** = hardware on the CAN buses, **red** = the PLC.

### 2.1 What talks to what (the whole robot)

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 40, "rankSpacing": 70, "curve": "basis"}}}%%
flowchart TB
  subgraph OPS["&nbsp;&nbsp;People&nbsp;&nbsp;"]
    direction LR
    KB["⌨️ Keyboard / 🎮 PS4<br/><i>teleop</i>"]
    UI["🖥️ Operator web interface<br/><i>map, start / pause, ping</i>"]
  end

  subgraph SENS["&nbsp;&nbsp;Sensors on the robot network&nbsp;&nbsp;"]
    direction LR
    GPS["📡 3 RTK GPS<br/><i>.60 mid · .61 left · .62 right</i>"]
    LID["🔦 2 SICK lidars<br/><i>.55 front · .56 back</i>"]
    CAM["📷 3 overhead cameras<br/><i>+ 3 GPU computers</i>"]
  end

  subgraph FPC["&nbsp;&nbsp;Field computer · ROS 1 in Docker&nbsp;&nbsp;"]
    direction TB
    NAV["path follower<br/><i>autonomous driving</i>"]
    LOC["GPS + odometry + EKF<br/><i>robot position</i>"]
    PAUSE["pause server<br/><i>lidars · GPS · diagnostics</i>"]
    TM["twist_mux<br/><i>picks one velocity source</i>"]
    BC["base_controller<br/><i>wheel kinematics</i>"]
    FH["lift logic"]
    WEED["detections · SLAM ·<br/>weed assigners · arm controllers"]
    PLCN["plc_node<br/><i>states + PLC</i>"]
    BCS["bcs_can<br/><i>wheels · steering · lift</i>"]
    DELTA["can_delta<br/><i>arms</i>"]
  end

  PLC["🔌 PLC<br/><i>power · contactors · brakes · air</i>"]
  SLOW["CAN canslow<br/>4 Sevcon · 4 + 4 LINAK"]
  FAST["CAN canfast<br/>12 AMC arm drives"]

  KB -- "key_vel (100)" --> TM
  UI -- "map, start" --> NAV
  GPS --> LOC
  LOC --> NAV
  NAV -- "waypoint_follow_vel (90)" --> TM
  LID -. "pause" .-> PAUSE
  GPS -. "pause if no RTK" .-> PAUSE
  PAUSE -- "zero (95)" --> TM
  FH -- "zero while lifting (105)" --> TM
  TM -- "cmd_vel" --> BC
  BC -- "speeds + angles" --> BCS
  FH -- "height" --> BCS
  CAM -- "detections" --> WEED
  LOC --> WEED
  WEED -- "arm moves" --> DELTA
  WEED -. "grip / blow" .-> PLCN
  PLCN <-- "Modbus TCP" --> PLC
  PLCN -- "start-up actions" --> BCS
  PLCN -- "start-up actions" --> DELTA
  BCS --- SLOW
  DELTA --- FAST

  classDef you fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#0f172a
  classDef sw fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#0f172a
  classDef hw fill:#ffedd5,stroke:#ea580c,stroke-width:2px,color:#0f172a
  classDef plc fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#0f172a
  classDef sens fill:#f3e8ff,stroke:#9333ea,stroke-width:2px,color:#0f172a
  class KB,UI you
  class NAV,LOC,PAUSE,TM,BC,FH,WEED,PLCN,BCS,DELTA sw
  class SLOW,FAST hw
  class PLC plc
  class GPS,LID,CAM sens
```

Numbers in brackets are twist_mux priorities: the highest active source wins (section 5).

### 2.2 Start-up: the PLC state machine

What each state does is in section 3.2; the numbers are PLC registers (section 3.3).

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 50, "rankSpacing": 60, "curve": "basis"}}}%%
flowchart TD
  L(["plc.launch<br/><i>connect · 103 = 1 reset · heartbeat 86</i>"])
  S["<b>STANDBY</b><br/><i>outputs off · arm brakes on</i>"]
  I{"<b>INTERMEDIATE</b><br/><i>stored errors?</i>"}
  SU["<b>STARTUP_MANUAL</b><br/><i>64 logic · 61 lift · 65 steering</i>"]
  R["<b>RESET_CAN</b><br/><i>Sevcon login · 94 contactor · enable<br/>LINAK steering + lift init</i>"]
  E(["<b>ENABLED_MANUAL</b><br/><i>ready to drive</i>"])
  D["<b>DISABLED</b><br/><i>everything halted</i>"]
  SD["<b>SHUTDOWN</b><br/><i>halt · brakes · outputs off</i>"]

  L --> S
  S -- "errors stored" --> I
  I -- "Class 1, or Class 2 accepted:<br/>back to where it came from" --> S
  I -- "Class 3, rejected Class 2,<br/>or any error in Auto" --> D
  S -- "virtual start" --> SU
  SU --> R
  R -- "all OK" --> E
  R -- "a step fails" --> D
  E -- "software error" --> D
  E -. "PLC error" .-> I
  E -- "shutdown_robot" --> SD
  SD -- "virtual start /<br/>power button" --> S
  D -- "virtual start" --> S

  classDef ok fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#0f172a
  classDef step fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#0f172a
  classDef bad fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#0f172a
  classDef neutral fill:#f1f5f9,stroke:#64748b,stroke-width:2px,color:#0f172a
  class L,S,SU,R step
  class E ok
  class D,SD bad
  class I neutral
```

### 2.3 One teleop command, from your hand to the wheels

```mermaid
%%{init: {"sequence": {"mirrorActors": false, "actorMargin": 40, "messageMargin": 30, "boxMargin": 12}}}%%
sequenceDiagram
  autonumber
  actor U as You
  participant T as Teleop / PS4 bridge
  participant F as frame height
  participant M as twist_mux
  participant B as base_controller
  participant C as bcs_can
  participant W as Wheels + steering
  participant L as Lift

  rect rgba(249, 115, 22, 0.15)
    Note over T,L: When teleop starts (once)
    T->>F: outphase_steering = True
    F->>C: lift to 120 mm
    C->>L: move to 120.0 mm
  end

  rect rgba(34, 197, 94, 0.15)
    Note over U,W: Driving
    U->>T: press i / R2
    T->>M: key_vel + key_lock
    M->>B: cmd_vel (keyboard wins)
    B->>C: 4 speeds + 4 angles, 20 Hz
    C->>W: CANopen PDOs
  end

  rect rgba(59, 130, 246, 0.15)
    Note over U,W: Stopping
    U->>T: release
    T->>M: zero velocity
    Note over M,B: link lost? twist_mux drops it after 0.5 s,<br/>base_controller sends zero after 1 s
  end
```

### 2.4 Weeding with the arms (not run on V3-6 so far)

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 40, "rankSpacing": 60, "curve": "basis"}}}%%
flowchart LR
  CAM["📷 Cameras + GPUs<br/><i>weed and crop detections</i>"]
  SLAM["nexus_slam<br/><i>landmarks</i>"]
  WA["weed_assigner<br/><i>target per arm</i>"]
  subgraph ARMS["&nbsp;&nbsp;One controller per arm&nbsp;&nbsp;"]
    direction TB
    OS1["left"]
    OS2["mid"]
    OS3["right"]
  end
  ODOM["odometry / GPS"]
  TC["arm trajectory controller<br/><i>kinematics · path · collision check</i>"]
  AMCS["AMC drives<br/><i>3 motors + gripper axis</i>"]
  GRIP["PLC<br/><i>grippers · blow</i>"]
  PAUSE["pause / slow down<br/><i>→ twist_mux</i>"]

  CAM --> SLAM --> WA --> ARMS
  ODOM -.-> ARMS
  ARMS -- "target x, y, z" --> TC
  TC -- "30 Hz positions" --> AMCS
  ARMS -. "grip / blow" .-> GRIP
  ARMS -. "pause" .-> PAUSE

  classDef sw fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#0f172a
  classDef hw fill:#ffedd5,stroke:#ea580c,stroke-width:2px,color:#0f172a
  classDef plc fill:#fee2e2,stroke:#dc2626,stroke-width:2px,color:#0f172a
  classDef inp fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#0f172a
  class SLAM,WA,OS1,OS2,OS3,TC,PAUSE sw
  class AMCS hw
  class GRIP plc
  class CAM,ODOM inp
```

### 2.5 Autonomous driving (not run on V3-6 so far; section 6)

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 40, "rankSpacing": 60, "curve": "basis"}}}%%
flowchart LR
  UI["🖥️ Operator web interface"] -- "map of rows<br/>(rosbridge)" --> CL["navigation client"]
  UI -. "ping (0.5 s timeout)" .-> CL
  CL -- "rows as paths" --> PM["path follower<br/><i>align → navigate → over crop row</i>"]
  GPS["📡 3 GPS"] --> G3["three-antenna GPS<br/><i>position, heading, front, back</i>"]
  G3 --> PM
  PM -- "waypoint_follow_vel" --> TM["twist_mux"]
  TM --> BC["base_controller"] --> W["wheels + steering"]
  PM -- "is_over_crop, is_in_row" --> WM["weeding manager<br/>+ lift logic"]
  CL -. "no ping: pause" .-> PM

  classDef you fill:#dbeafe,stroke:#2563eb,stroke-width:2px,color:#0f172a
  classDef sw fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#0f172a
  classDef hw fill:#ffedd5,stroke:#ea580c,stroke-width:2px,color:#0f172a
  classDef sens fill:#f3e8ff,stroke:#9333ea,stroke-width:2px,color:#0f172a
  class UI you
  class CL,PM,G3,TM,BC,WM sw
  class W hw
  class GPS sens
```

Three layers:
1. **`plc_node`** (package `nexus_state_machine`) owns the robot's state (STANDBY ... ENABLED) and the PLC: it switches
   power, reads errors, and tells the CAN nodes what to do through ROS actions.
2. **`bcs_can` / `can_delta`** (package `nexus_can`) talk CANopen to the drives and actuators.
3. **Motion software** turns velocity commands and weed positions into wheel, steering, lift and arm commands.

## 3. Start scripts and the start-up sequence

### 3.1 The scripts (`srv/robot-utilities/bin/`; read, not all run)

| Script | Starts | Notes |
|---|---|---|
| `teleop` | `plc.launch using_amc:=False auto_start:=True`, `bcs-v3-6.launch base_controller:=True ...`, `auto-start.py`, `tf_tree_v36.launch`, rosbridge, `kb_teleop.launch` (typed without Enter), camera viewer | drive-only path, **used 2026-12-01 (by hand, without its first steps)** |
| `actuators` | `plc.launch` (defaults: arms and compressor on), `bcs-v3-6.launch base_controller:=False`, **`rcs-v3-6.launch` (arms)**, tf, `virtual_start` | uses `TAG=latest`, an image tag that does not exist on this computer: fails as written |
| `weeding` | everything: PLC, wheels, arms, wheel odometry, tf, SLAM, `test_onestep_controller.launch` (paused), 3 GPS launches, waypoint follow, rosbridge, teleop, lidar, diagnostics, data collector | full field run |
| `test_onestep_controller` | PLC, wheels, arms, tf, arm controller (not paused, `max_acceleration:=5`), `virtual_start` | arm test without driving |
| `logic_only` | `plc.launch initialize_can:=False`, `virtual_start` | `TAG=latest`: fails as written |
| `stop` | `shutdown.launch` in the container, stops Portainer stacks, `docker stop` + **`docker rm`**, `sudo killall screen` | |

All of them except `stop` first run `fetch_config` (logs in to the old cloud and **rewrites `robot-config.txt`**; with no
internet it can overwrite it with empty values) and `docker container prune -f`. **Do not run them as they are; run their
steps by hand** (see `docs/02_operating_guide.md`).

### 3.2 PLC state machine (`nexus_state_machine/PLC/`)

`plc_node` connects to the PLC, writes **103 = 1** ("virtual start", which also resets stored errors) and starts a
**heartbeat** (register 86 = 1, 6 times a second; `ExternalTriggerMonitor.cpp:66-73`, `PLCHelper.cpp:317`). Most states
write a **bit** to register 100 (`writeState(n)` writes `1 << n`, n = the PLC's own state number, `PLCHelper.cpp:234-238`): STANDBY 4, STARTUP 8, ENABLED 32,
STARTUP_MANUAL 128, ENABLED_MANUAL 256, INTERMEDIATE 512, DISABLED 2; RESET_CAN and SHUTDOWN write nothing.

| State | What it does (file) |
|---|---|
| STANDBY | arm power off (49-51 = 0), arm brakes applied (52-54 = 0), lift/steering/drive contactor off (61, 65, 94 = 0). **With arms:** AMC initialize, start, read-and-filter (encoder health, section 9.2), brake services (`ST_Standby.cpp:30-77`). Reads the stored PLC errors: any error -> INTERMEDIATE. Waits for "virtual start" (`/nexus/virtual_start`, `auto-start.py`) or the power button |
| INTERMEDIATE | Class 1 errors ignored; Class 2 accepted automatically with `auto_start` in Manual (otherwise asks the user); Class 3 in Manual, a rejected Class 2, or any error in Auto -> DISABLED; otherwise back to the state it came from (`ST_INTERMEDIATE.cpp:12-79`). Also entered from STARTUP_MANUAL and, through the PLC error monitor, from ENABLED / ENABLED_MANUAL |
| STARTUP / STARTUP_MANUAL | compressor (42), drive logic (64), 3 s, SYNC on, lift (61), steering (65), lights (98); **with arms:** brakes applied, then arm power on (49-51) for the active arms, 2.5 s (`ST_Startup_manual.cpp:17-67`) |
| RESET_CAN | Sevcon initialize / start / enable / trajectory; LINAK steering and lift initialize / trajectory; **with arms:** AMC enable, trajectory controllers, **homing move** (a failure is only logged: `ST_RESET_CAN.cpp:74-101`) |
| ENABLED / ENABLED_MANUAL | normal running; publishes "No_Error"; un-pauses the robot (`ST_Enabled_manual.cpp`) |
| DISABLED | everything halted, contactors off; leaving it writes 103 = 1 again |
| SHUTDOWN | wheel drives, lift and steering halted and disabled; **with arms: homing move, then halt, disable**; arm brakes applied (`ST_Shutdown.cpp:13-50`); contactors and drive logic off |

`auto_start:=True` forces compressor and arms off and drives, steering and lift on (`ST_Standby.cpp:137-145`, comment: "auto_start used in Portainer Stacks").

### 3.3 PLC registers (`nexus_state_machine/PLC/PLCHelper.cpp`; names from the Modbus map V3.0)

The last column says what the code does with each register; some are only seen with `tools/ps4_bridge/plc_read.py`.

| Register | Meaning | In the code |
|---|---|---|
| 0, 1, 2 | power button, shutdown button, **key switch Manual (1) / Auto** | read (button and mode monitors) |
| 4, 5 | E-stop left/right status | **not read by the code** (seen with `plc_read.py`) |
| 6, 7 | front / rear lidar | read by the lidar monitor thread (`PLCHelper.cpp:104-116`, `ExternalTriggerMonitor.cpp:193`) |
| 27-29 | gripper open feedback, arms 1-3 | read functions exist but **nothing calls them** (`PLCHelper.cpp:61-148`); not readable on this PLC (04.06) |
| 42 | compressor (pneumatics) | `enableAirCompressor` (221) |
| 44 | `SCS_SIG_ESTOP_EN`: the **software E-stop** (`/nexus/e_stop`, the keyboard space bar) | `ros_interface.cpp:95-99` |
| 48 | body lights | `enableBodyLights` (226): **no caller in the code** |
| 49-51 | **arm power**, left/mid/right | `enableDeltas` (189-191) |
| 52-54 | **arm brakes**, 0 = applied, 1 = released | `engageDeltaBrakes` / `disengageDeltaBrakes` (10-44), brake services |
| 55-57 | blow (air) valves | blow actions (154-179) |
| 58-60 | grippers (pneumatic), 1 = close | gripper actions (46-142) |
| 61 | lift power | `enableHeight` (196) |
| 64 | drive logic power | `enablePropulsionLogic` (201) |
| 65 | steering power | `enableSteering` (216) |
| 66, 68, 70, 72 | battery 48 V, bus, 24 V, 12 V (x100) | 66 read every 4 s (battery monitor); 68, 70, 72 **not read by the code** |
| 67, 69, 71, 73 | currents | reader thread **commented out** (`ExternalTriggerMonitor.cpp:59`) |
| 79-82 | 48 V present at each wheel drive | **not read by the code** (seen with `plc_read.py`) |
| 86 | heartbeat from the computer | `sendHeartbeat` (317) |
| 87-91, 107, 108 | error registers (Class 1/2/3) | read |
| 94 | **drive contactor CR403-2** (48 V to the wheel drives) | set to 1 only through `engage_contactor`, called by the Sevcon driver after precharge (`PLCStateMachine.cpp:322-327`, `sevcon_driver.cpp:6-28`); set to 0 by STANDBY, DISABLED and SHUTDOWN; `write_plc_register` can write any value |
| 98 | lights | 231 |
| 100 | state number | `writeState` (238) |
| 103 | virtual start / error reset | `virtualStart` (58) |
| 105 | arm logic power | `enableDeltaLogic` (206): **no caller in the code** |
| 109 | PLC program version (04.06 on V3-6) | not read by this code; read by `bin/plc_version_checkup` on the field computer |

### 3.4 Services `plc_node` offers (any computer that reaches the ROS master can call them)

`virtual_start`, `clear_error`, `shutdown_robot`, `engage_contactor`, `enable_deltas`, `delta_brakes`,
`left/mid/right_delta_brake`, `enable_compressor`, `turn_on_lights`, `e_stop`, `enable_slow_can_devices` (61, 65, 64),
`read_plc_register`, **`write_plc_register` (any register, any value, no check: `ros_interface.cpp:79-84`)**; actions
`left/mid/right_gripper_action`, `left/mid/right_blow_action`, `software_error_action`. There is no authentication:
ROS 1 trusts every computer on the network.

## 4. The CAN stack (`nexus_can`, about 25,000 lines)

Built on **KaCanOpen** (`core/`: NMT, SDO, PDO, SYNC, EMCY; `master/`: device dictionaries from the EDS files; `drivers_lgpl/`: CAN hardware drivers from CanFestival) with Nexus code in
`application/`:

| Layer | Files | What it does |
|---|---|---|
| Front end | `frontend/ros_frontend.cpp`, `read_params.cpp`, `action_callbacks.cpp` | one ROS node per bus (`bcs_can` for canslow, `can_delta` for canfast); reads the maps from the launch file (node IDs, modes, gears, polarities, homing); offers the action `initialize_motor_group` with `action` = initialize / start / enable / trajectory / brake / disable for a `group` = SEVCON, LINAK_STEERING, LINAK_HEIGHT, AMC (`action_callbacks.cpp:104+`) |
| Drivers (per group) | `motor_drivers/sevcon_driver.cpp`, `linak_driver.cpp`, `amc_driver.cpp`, `DS402_driver.cpp`, `sync_driver.cpp` | group logic: login, precharge, enable order, brakes, heartbeats, SYNC |
| Nodes (per device) | `motor_nodes/sevcon_node.cpp`, `linak_node.cpp`, `amc_node.cpp`, `DS402_node.cpp` | one CANopen device: PDO mapping, CiA 402 state machine, settings written at start |
| Profiles | `motion_profiles/profile_velocity.cpp` (wheels, mode 3), `profile_position_linak.cpp` (steering, lift), `interpolated_position.cpp` (arms, mode 7) | turn ROS commands into PDOs |
| Controllers | `controllers/trajectory_controller.cpp` (arms), `steering_controller.cpp`, `frame_controller.cpp` (lift) | ROS topics / actions per device group |
| Errors | `sevcon/sevcon_interpret_emcy_code.cpp`, `amc/interpret_system_status.cpp`, `canopen/heartbeat_consumer.cpp` | EMCY decoding, drive heartbeat watch |

**Wheel drives (Sevcon, `bcs-v3-6.launch` -> `drive.launch`).** Mode 3 (profile velocity), gear 144, polarity 1:0 2:1
3:1 4:0, 4-wheel mode (log 2026-12-01). The "start" action: login, producer heartbeat 0x1017 = 500 ms, 0x6083 acceleration 500 (`sevcon_node.cpp:22-50`; 0x6083 in `setup_pdos`, `:84-85`).
The "enable" action: precharge through 0x5180 until the capacitor voltage reaches 0x5821 (5 s limit), then
`engage_contactor` -> PLC 94 = 1, brake 0x6C11/2, CiA 402 enable (`sevcon_driver.cpp:60-200`). With the jumpers fitted the capacitors are already charged:
precharge took 0.008 s on 2026-12-01.

**LINAK steering and lift.** Position mode; the computer sends the LINAK heartbeat **0x745** that the LINAKs need
(`linak_driver.cpp:105-116`; two LINAK groups, so about 80 frames a second). Lift commands below `height_min_limit`
(**120 mm** on V3-6, `bcs-v3-6.launch:3`) are refused with a warning (`profile_position_linak.cpp:237-266`). Lift
target topic `frame_absolute/command` (`frame_controller.cpp:24`).

**Heartbeat watch.** The computer watches each drive's heartbeat and raises a software error after **12 x the producer
time** without one (500 ms x 12 = **6 s**; `heartbeat_consumer.cpp:69`).

## 5. Driving

| Package | Node | What it does |
|---|---|---|
| `nexus_base_controller` | `base_controller_node` | turns `cmd_vel` (Twist) into 4 wheel speeds + 4 steering angles at 20 Hz. Two modes, both reading the same `cmd_vel`: **in-phase** (car-like; the default on V3-6: `control_mode` defaults to `inphase` in `base_controller.launch`) and **out-of-phase** (`linear.x` = speed, `angular.z` = yaw rate, `angular.z` alone = turn on the spot; `base_controller_outphase.cpp`). In-phase reads `angular.z` as a **steering angle** (clamped to 0.33 rad; forward the front wheels steer, backward the rear wheels; `base_controller_inphase.cpp:63-103, 194-198`). Out-of-phase keeps the turning radius at 5.5 m or more (`base_controller_outphase.cpp:12, 124-130`). With a zero command both modes turn the wheels straight. The mode is out-of-phase only while something publishes `/nexus/outphase_steering` = True (the keyboard teleop does, 10 times a second; the PS4 bridge publishes True or False for its two drive modes); 0.5 s after the last message it falls back to in-phase (`base_controller_real.cpp:66-85, 376-380, 578-582`). **No command for 1 s -> zero** (`base_controller_real.cpp:105, 389-393`). Acceleration limit on; wheel radius 0.385 m as launched here (section 1.1) |
| `twist_mux` (config in `nexus_base_controller/config/`) | `twist_mux` | picks one velocity source by priority: frame height 105, telephone 105 (`telephone_vel`: nothing published it on 2026-12-01; its source is not in this code), keyboard 100, pause server 95 (section 7.5), waypoint follow 90 (section 6); each times out after **0.5 s** (`twist_mux_topics.yaml`); locks `key_lock` 100, `waypoint_follow_lock` 90 |
| `nexus_teleop` | `teleop_kb` | keyboard (`teleop_twist_keyboard.py`, `kb_teleop.launch`: 0.05 m/s, 0.05 rad/s): publishes `key_lock` True and **`outphase_steering` True** at 10 Hz, and `/nexus/key_vel` on each key press (no repeat rate set); **space bar = `/nexus/e_stop` true, false after 2 s** (PLC 44 only). `teleop.py` is a second keyboard version. **No joystick teleop exists in this code** |
| `nexus_pause_control` | `robot_pause_server`, `robot_pause_interface` | pause = publish zero velocity for as long as the pause lasts (section 7.5); clients: autonav, plc, gps, arms, diagnostics, lidars |
| `nexus_velocity_manager` | velocity action server | lets the weed assigners switch the robot between a fast and a slow speed while picking (section 8) |
| `nexus_frame_height` | `frame_height_server`, `frame_height_caller`, `weeding_manager` (started by `tf_tree_v36.launch:96`) | **lift height**. "Bed heights" (inches) map to lift stroke: 12 -> 45 mm, 9 -> 120, 6 -> 209, 3 -> 273, 0 -> 347 mm (`frame_height_server.py:40`). **`frame_height_caller` moves the lift by itself:** when `outphase_steering` becomes True (teleop) or the robot leaves a row, it sends the frame to `max_bed_height` (9 = **120 mm**); in a row without teleop it goes to `bed_height` (code default 6 = 209 mm; the start commands pass `bed_height:=3` = 273 mm) (`frame_height_caller.py:38-59`). While moving it publishes zero velocity at priority 105, so the robot stops. **This moved the lift from 300 to 120 mm on 2026-12-01** (seen in the CAN recording: all four lift actuators 300 -> 120 mm in about 5 s) |
| `nexus_waypoint_follow` | waypoint follower | GPS path following for autonomous driving; publishes `waypoint_follow_vel` (section 6) |
| `nexus_localization` | `swiftnav_ros`, GPS 2-antenna / 3-antenna nodes, EKF | Swift Navigation RTK GPS (3 antennas) and the EKF (section 7) |
| `nexus_static_transforms` | `tf_tree_v36.launch`, `transform_interpolator` | robot geometry (frame, arm bases, GPS antennas, front/back 1.3 m), arm base heights per bed height |
| `nexus_lidar` | lidar pauser | SICK lidars: pause the robot when something is close (section 7.3) |
| `nexus_diagnostic` | diagnostics | watches how often key topics arrive and pauses the robot when one stops (section 7.4) |

## 6. Autonomous driving (GPS path following, `nexus_waypoint_follow`)

Not run on V3-6 so far; everything here is read from the code and the `bin/weeding` start script.

| Part | What it does | Where |
|---|---|---|
| Where the path comes from | the operator's web interface sends a **map**: field rows as GPS-based points (north `n`, east `e`, `row` number) plus the rows to drive, `exit` and `backward` options, on `/nexus/navigation/client/start` (`geographic_msgs/GeographicMap`). The web interface reaches ROS through **rosbridge** (started by the start scripts) | `nexus_waypoint_follow/src/uwui/ui_client.cpp:85-141` |
| Client node | `waypoint_follow_client` turns the map into one `nav_msgs/Path` per row and sends it as a goal to the action `navigation/action` (`navigation_task`: paths, row IDs, stop after this row, exit in reverse, extension distance). Also: pause / stop topics, gripper open/close, row offset | `ui_client.cpp`, `action/navigation_task.action` |
| **Operator link check** | the web interface pings `/nexus/navigation/ping`; the client answers on `/nexus/backend/ping`. **No ping for 0.5 s -> navigation is paused** | `uwui/echo_client.cpp:13-16`, `ui_client.cpp` (`feedback_cb`) |
| Path follower | `pathmanager` (`nexus_waypoint_follow_node`): states **IDLE, ALIGNMENT, ALIGNMENT_CTE (precision alignment), NAVIGATING, OVER_CROP_ROW**. Uses three positions on the robot (front, centre, back, from the GPS, section 7) and PID control on the **cross-track error** (sideways distance from the path) and the heading error | `include/StateMachine/states.hpp`, `src/Controller/navigation_controller.cpp` |
| Output | `waypoint_follow_vel` (Twist) into twist_mux at priority **90** (the lowest: keyboard, pauses and lift moves all override it). Nothing in this path publishes `outphase_steering`, so the base controller drives it in its default **in-phase** (car-like) mode | `waypoint_follow_server.cpp:6`, `twist_mux_topics.yaml` |
| Speeds and limits | 0.05 m/s by default (`linear_speed`, `linear_speed_over_croprow`); PID p 2.0, i 0.025, d 2.0 (angle 0.15 / 0 / 0.08); goal thresholds 0.03 m; path tolerance 0.15 m and the safety-zone check exist but are **off by default** | `launch/nexus_waypoint_follow.launch` |
| Row status for other nodes | publishes `is_in_row` and `is_over_crop` (latched): the lift logic (section 5) and the weeding manager (section 8) use them | `waypoint_follow_server.cpp:32-34, 290-305` |
| Errors it reports | path tolerance, orientation, missing odometry, outside safety zone | `states.hpp` |
| How `bin/weeding` starts it | `nexus_waypoint_follow.launch world_frame:=odom odom_topic:=/nexus/gps_position/3d odom_topic_front:=/nexus/gps_position/3d/front odom_topic_back:=/nexus/gps_position/3d/back wheel_increments:=3`. Note: the launch file's argument is `wheel_increment` (no s), so the name does not match; roslaunch ignores an unknown argument given on its command line, so `wheel_increment` would stay 0 (not run) | `srv/robot-utilities/bin/weeding:236`, `nexus_waypoint_follow.launch:17` |

## 7. Position and safety sensors

What the sensors themselves reported on 2026-12-01 (no GPS fix, left GPS antenna not detected, lidars healthy), and a
sensor-only start: `docs/06_sensors_and_gpu_computers.md`.

### 7.1 GPS (`nexus_localization/swiftnav_ros`)
| Part | What it does | Where |
|---|---|---|
| Receivers | **three Swift Navigation RTK receivers**: mid **85.85.85.60**, left **.61**, right **.62**, each on TCP port 55555 | `src/assign_ports_3d.py` |
| Getting the data in | `assign_ports` runs `socat` to turn each TCP stream into a virtual serial port (`/tmp/virtualcom0-2`), restarting it if it drops | `assign_ports_3d.py`, `auto_restarting_process.py` |
| Driver per receiver | `swiftnav_ros_node` x3 publishes `gps_<mid/left/right>/rtkfix` (position), `/fix` (latitude/longitude), `/cov`, `/time`, `/rtk/status` (the IMU topic is commented out) | `launch/launch_gps_drivers.launch`, `launch/gps_position.launch`, `src/swiftnav_ros_driver.cpp:130-137` |
| **Pause on lost RTK** | when a receiver loses its fixed RTK solution (flag bit 0x4), its driver **pauses the robot**, and un-pauses when the fix returns (can be turned off with `disable_pause_gps`) | `src/swiftnav_ros_driver.cpp:310-340` |
| Three-antenna position | `three_antenna_gps` combines left, right and mid into the robot's position and heading `gps_position/3d`, plus points 1.3 m in front and behind (`gps_position/3d/front`, `/back`) used by the path follower | `src/gps_three_antenna.cpp:155-183`, `launch/three_antenna_cosolidate.launch` |
| Antenna positions | fixed transforms from the robot frame to `gps_left`, `gps_mid`, `gps_right` | `nexus_static_transforms/launch/V36/tf_tree_v36.launch:86-88` |
| Indoors | the keyboard teleop also reads the mid receiver (`PiksiHandler`, 85.85.85.60) to tell whether the robot is inside | `nexus_teleop/src/teleop_twist_keyboard.py:187, 214-215` |

### 7.2 Odometry and the EKF (`nexus_localization/nexus_robot_localization`, `nexus_launch/launch/bringup/`)
- **Wheel odometry** `four_wheel/odom`: from the base controller (wheel speeds and steering angles).
- **Visual odometry** `rtabmap/odom`: RTAB-Map `rgbd_odometry` on the **mid overhead camera** (`bringup_rtabmap_vo.launch`).
- **GPS** `gps_position` (section 7.1).
- An **EKF** (`robot_localization`) fuses the three at **15 Hz in 2D** into **`odometry/filtered`**
  (`config/gps_vo_wheel_2d.yaml`: odom0 GPS, odom1 visual odometry, odom2 wheel odometry; chosen by
  `bringup_ekf.launch:13`, `fuse_vo_wo_gps` True). Detections, SLAM and the arm controllers use `odometry/filtered`.

### 7.3 Lidars (`nexus_lidar`)
| Part | What it does | Where |
|---|---|---|
| Sensors | two **SICK TiM5xx** lidars: front **85.85.85.55**, back **85.85.85.56**, scanning about -130 deg to +135 deg; driver `sick_scan_xd` | `launch/lidar_pauser.launch`, `launch/sick_tim_5xx.launch` |
| Lidar pauser | one node per lidar: if anything is closer than **2.0 m** for **2 s** it **pauses the robot**; after **30 s** clear it un-pauses (`is_active` and the two times can be changed at runtime; the 2.0 m distance is fixed at launch) | `src/LidarPauser/LidarPauser.cpp:32-150`, launch defaults |
| **Active or not** | the pauser only acts when `is_active`; it starts active only if `activate_on_start` is True. **On V3-6 `LIDAR_ACTIVATE_ON_START="False"`**, so the lidars do not pause the robot until someone switches them on at runtime | `LidarPauser.cpp:34-37`, `srv/robot-utilities/robot-config.txt` |
| Old lidars | with `is_new_lidars:=False`, `plc_lidar_node` uses the lidar signals the PLC reads (registers 6, 7) instead | `lidar_pauser.launch:51-70`, `src/PLCLidarPauser/` |

### 7.4 Diagnostics (`nexus_diagnostic`)
Watches how often key topics arrive and **pauses the robot** when one is too slow for longer than its timer
(`src/diagnostic.py:26-43`, `config/topics.yaml`). Watched: each arm's `heartbeat`; each overhead camera's `depth`,
`color` and `neural_net` heartbeats; `gps_left/mid/right/rtkfix`; `joint_states`; each wheel's and steering
actuator's `feedback`. Arm and camera topics are only watched for the arms in use; excluded wheel drives are skipped.

### 7.5 How a pause works, and what it cannot stop (`nexus_pause_control`)
- Every pause request (GPS, lidars, diagnostics, arm controllers, path follower, PLC) goes to the pause server
  (`robot_pause_server`). While paused it publishes **zero velocity** on `pause_server_cmd_vel`: first until the robot has
  stopped, then 15 times a second for as long as the pause lasts (C++ node `robot_pause_server_node`,
  `src/robot_pause_server.cpp:52-80`).
- That input has twist_mux priority **95**. It overrides autonomous driving (90), but **not the keyboard / PS4
  teleop (100, plus `key_lock`)**: while someone drives with teleop, lidar, GPS and diagnostics pauses do not stop
  the robot (`nexus_base_controller/config/twist_mux_topics.yaml`, `twist_lock_topics.yaml`).

## 8. Cameras, detection and SLAM (the weeding "eyes")

Not run on V3-6 so far. The cameras are **Framos D435e** (GigE) at 85.85.85.111 (right), .121 (mid), .131 (left), one per
GPU computer; **.110 is gpu-right and .130 is gpu-left**. What runs on the GPU computers (image `ml/aaeon-boxer:3.3.0`:
camera driver + detector) and its probable dependency on the old cloud: `docs/06_sensors_and_gpu_computers.md` section 4.

| Part | What it does | Where |
|---|---|---|
| Cameras | one **overhead camera per arm** (`left_overhead`, `mid_overhead`, `right_overhead`): **Framos network cameras based on Intel RealSense** (colour + depth) | `srv/robot-utilities/bin/framos/get_temperatures.py` (`pyrealsense2`), topic names below |
| Detection (GPU computers) | three GPU computers (85.85.85.110 / .120 / .130) run the camera and weed/crop detection software as Portainer stacks `gpu-left`, `gpu-mid`, `gpu-right` ("weeding"), started by `bin/weeding`. Their code is **not** in this repository. They publish `<camera>/measurements` (detections), `<camera>/low_res/rgb8/compressed` (images), and `color`, `depth`, `neural_net` heartbeats | `bin/weeding:140-159`, `bringup_slam_stack.launch:124-150`, `nexus_diagnostic/config/topics.yaml` |
| Detection sync | `<arm>_detections_sync` matches each set of detections with the robot's position at that moment (`odometry/filtered`) and splits them into weeds and crops; **starts paused** (`detections_paused` True); service `pause_detections/<arm>` | `nexus_utility/src/detections_sync.cpp:33-76`, `launch/synchronize_detections.launch` |
| SLAM | `nexus_slam` (particle filter, one for weeds and one for crops per arm) keeps a map of where each weed and crop is (landmarks), so a weed seen several times is one target. Reset with `reset_particle_filter/<arm>/<weed or crop>` | `nexus_launch/launch/bringup/bringup_slam_stack.launch`, `nexus_slam/` |
| Radius filter | compares each weed with the crops around it (radius 0.1 m by default) and passes on weeds according to `filter_close_to_crop`; off unless enabled (`enable_on_start` False). Robot settings: `FILTER_BY_RADIUS`, `FILTER_RADIUS_THRESHOLD`, `FILTER_CLOSE_TO_CROP` in `robot-config.txt` | `nexus_filters/src/radius_filter.cpp:1-35`, `launch/radius_filter.launch` |
| Weed assigner | per arm: picks the weeds this arm should take, applies the left/right exclusion zones (`*_OBJECT_EXCLUSION` in `robot-config.txt`), publishes `<arm>_delta_weed_landmarks` / `_crop_landmarks`, and can ask the velocity manager to slow the robot | `nexus_controllers/launch/weed_assigner.launch`, `src/weed_assigner.cpp` |
| Velocity manager | the weed assigners (`left/mid/right_velocity_assigner`) can switch the robot between a fast and a slow speed while picking | `nexus_velocity_manager/config/velocity_clients.yaml`, `src/robot_velocity_server.cpp` |
| How `bin/weeding` starts it | `bringup_slam_stack.launch ekf:=True twod_mode:=True` (EKF, visual odometry, sync, SLAM, filter and weed assigner for each arm) | `bin/weeding:174` |

**Weeding on or off (`nexus_frame_height/src/weeding_manager.py:116-128`).** Weeding runs only when **all** of these
hold: arms active, SLAM active, robot over the crop row (`is_over_crop` from the path follower), bed frame at its
working height (`is_bed_frame_default` from the lift logic), and **not** in teleop. Otherwise it pauses every arm
(`<arm>_delta_pause_weeding`) and the detections. When weeding starts again it un-pauses the arms and detections, then clears the SLAM maps
(`weeding_manager.py:100-114`). It publishes `weeding_state`.

## 9. The delta arms (detail)

### 9.1 Hardware as the code describes it
- **Three Codian TD4 delta robots** (left, mid, right). Geometry in `nexus_codian_manager/include/kinematics_constants.hpp`:
  upper arm 0.320 m, forearm 0.750 m, base 0.450 m, platform 0.150 m; joint range **-35.5 deg to +88 deg**; working
  area from 0.566 m below the joints, 0.350 m tall; home pose (0, 0, -0.584 m).
- **Four AMC DigiFlex drives per arm, 12 in all, on `canfast` 1 Mbit/s** (EDS `nexus_can/eds/AMC_Digiflex_1.0.10.eds`):
  nodes 1-4 left, 5-8 mid, 9-12 right (`nexus_can/application/launch/v3/delta.launch`). In each arm: three arm motors
  (gears 31, 35, 31; trajectory indices 2, 0, 1) and a **fourth axis with gear 10, the gripper axis** (index 3, published
  as `*_gripper_pose`, used by the "TWIST" trajectory types).
- **Absolute EnDat 2.1 encoders** on the arm motors. The "homing values" in `nexus_launch/launch/v3-6/rcs-v3-6.launch`
  are each motor's encoder count at the zero angle (calibration offsets for this robot), not a homing search.
- **PLC side:** arm power 49-51, arm brakes 52-54, grippers 58-60 (pneumatic), blow 55-57, compressor 42, gripper
  feedback 27-29, arm logic power 105 (section 3.3).
- `using_amc` / `enable_amc` / `bringup_trajectory_controllers` / `delta_*_active` parameters in `plc.launch` choose
  what is used.

### 9.2 Start-up of the arms (sequence from the code)
1. **STANDBY** (arm power still off): AMC `initialize` and `start`; **read-and-filter**: read each drive's encoder
   health; a motor below 1 - 0.5 = 0.5 is excluded; a bad **arm** motor (1-3, 5-7, 9-11) **disables its whole arm**, a bad gripper axis (4, 8, 12) only itself (`amc_driver.cpp:428-500`); brake
   service clients connected (`ST_Standby.cpp:43-77`).
2. At every start each arm motor gets settings written into the drive (`amc_node.cpp`):
   - position limits = the joint range -35.5 to +88 deg converted with the homing value (`amc_node.cpp:140-230`);
   - sin/cos encoder error window 0.5; **on the gripper axes (4, 8, 12) 0.999** (`temp_fake_window`, `amc_node.cpp:119-131`),
     which in effect turns that encoder check off;
   - **position-following-error action = 0 (no action)** because `disable_position_following_error` defaults to True
     (`amc_node.cpp:21, 261-264`; `rcs-v3-6.launch`).
3. **STARTUP:** brakes applied (52-54 = 0), then arm power on (49-51) for the active arms, wait 2.5 s
   (`ST_Startup_manual.cpp:58-67`).
4. **RESET_CAN:** AMC `enable`: for each node, **the arm's brake is released through the PLC first** (service
   `<arm>_brake` -> register 52/53/54 = 1), then halt, then CiA 402 enable (`amc_driver.cpp:197, 211-213`). Then the
   trajectory controllers start, then **homing** (`ST_RESET_CAN.cpp:74-101`).
5. **Homing** (`nexus_utility/src/home_server.py`, launched by `rcs-v3-6.launch`): each arm is sent straight to
   (0, 0, -0.58 m) with **collision avoidance and the working-area check off**, max velocity and acceleration 5, 3 s
   timeout, then every gripper is opened. If it fails the start-up continues anyway.

### 9.3 Moving an arm
- Each arm has an action server `/nexus/<left|mid|right>_delta_base_frame_trajectory_action`
  (`nexus_action_service_definition/TrajectoryAction`; `trajectory_controller.cpp:1311-1374`). Goal: target x, y, z,
  `sequence` (MOVE, MOVE_GRIPPER, GRIPPER_ONLY), `profile` (STRAIGHT, SPLINE, SPLINE_UP, PARABOLIC, ..._TWIST),
  resolution, max velocity and acceleration (3 values each), `collision_avoidance`, `check_working_area`, control points.
- Checks: velocity/acceleration vectors of 3 values, each > 0, resolution > 2 (`trajectory_controller.cpp:668-727`).
  **There is no upper limit on velocity or acceleration in the action server.**
- The path is planned in `nexus_trajectory` (splines, straight lines, stitching, twist), converted to joint angles by
  the Codian inverse kinematics (`nexus_codian_manager`, results SUCCESS / WALL_VIOLATION / WORKSPACE_VIOLATION /
  KINEMATIC_ERROR), converted to encoder counts (`nexus_trajectory/encoder/enDat21_encoder.cpp`) and streamed to the
  drives in **interpolated position mode (7)** at `loop_rate` 30 Hz (`rcs-v3-6.launch`).
- `nexus_collision_check` checks the three arms against each other; the side arms have virtual walls at
  +-0.88 m (`codian_wall_map` in `delta.launch`).
- Feedback topics per arm (for the left arm; `mid_`, `right_` alike): `left_delta_delta_pose`, `left_delta/heartbeat`,
  `left_delta_j1/j2/j3_encoder_value`, `left_delta_gripper_pose` (`trajectory_controller.cpp:35-47`, prefixes from
  `delta_topic_prefix` in `delta.launch`).

### 9.4 What controls the arms during weeding (detection side: section 8)

One **one-step controller per arm** (`<arm>_delta_onestep_controller`, `nexus_controllers/src/controllers/onestep_controller.cpp`,
shared code in `src/base_controller/`) decides every arm move:

| Step | What happens | Where |
|---|---|---|
| Targets in | weed and crop positions for this arm from its weed assigner: `<arm>_delta_weed_landmarks`, `<arm>_delta_crop_landmarks` | `launch/onestep/onestep_controller.launch:59-60, 105-106` |
| Arm position in | the arm's current position `<arm>_delta_delta_pose`, published by its trajectory controller | `onestep_controller.launch:85` |
| Robot motion in | `odometry/filtered` (the EKF, section 7.2), used to predict where a weed will be when the arm gets there | `onestep_controller.launch:31`, `src/target_projection/target_projection.cpp` |
| Choose | targets are ranked by two scores: `DistanceFromBackFunction` (weight 1.0) and `GripperDistance2DFunction` (1.1, distance from the gripper) | `src/base_controller/controller.cpp:155-156` |
| States | **IDLE** (waiting; stays here while weeding is paused) -> **PROJECT_PULL** (predict the target, move, grip, pull) -> **GO_TO_REST**; **ERROR** on failures. It refuses to start a pull when the arm is outside its working area, and goes to rest when weeding is paused | `onestep_controller.cpp:57-155` |
| Commands out | arm moves: `<arm>_delta_base_frame_trajectory_action` (section 9.3); gripper and air: `<arm>_gripper_action`, `<arm>_blow_action` (on `plc_node` -> PLC 58-60, 55-57); pause or slow the robot: `pause_robot_interface_<arm>_delta`, velocity manager | `onestep_controller.launch:80-83` |
| Counters | commanded, attempted, abandoned, collision errors, errors (weeds and crops) per arm | `controller.cpp:86-96` |
| Settings | rest positions, `max_acceleration` (35 in `bin/weeding`), `go_up_after_pull`, `go_up_height_z` 0.1 m, gripper and blow times, `paused` | `launch/test/test_onestep_controller.launch`, `bin/weeding:196` |

`nexus_gripper_optimization` (optional) chooses the gripper angle. Weeding as a whole is switched on and off by the
weeding manager (section 8).

### 9.5 Stopping the arms
SHUTDOWN: homing move, halt, disable, brakes applied (`ST_Shutdown.cpp:34-50`). STANDBY: arm power off and brakes
applied. The arm drives' heartbeats are watched like the wheel drives' (6 s). Gripper and blow actions refuse to run when
the compressor is not enabled (`PLCStateMachine.cpp:74-96, 168-190`).

## 10. What stops the robot (as the code is written)

| Event | What happens | Where |
|---|---|---|
| Key switch off | all power off (incl. the field computer when it is powered from the robot) | wiring |
| E-stop buttons | open CR401-2A (motor power) through the PLC. **Bypassed on V3-6 by the jumper fitted for the 2026 CAN tests** | drawing sheet 401 |
| Software E-stop (space bar, `/nexus/e_stop`) | writes PLC 44 only; depends on the E-stop contactor (bypassed now) | `ros_interface.cpp:95-99` |
| Velocity source stops publishing | twist_mux drops it after 0.5 s; base controller zeroes after 1 s | `twist_mux_topics.yaml`, `base_controller_real.cpp:389` |
| Drive heartbeat lost | software error after 6 s | `heartbeat_consumer.cpp:69` |
| Drive fault (EMCY) | decoded and logged; state machine goes to DISABLED on errors | `sevcon_interpret_emcy_code.cpp`, PLC states |
| Lidar sees something within 2.0 m for 2 s | pause (zero velocity) until clear for 30 s; **only when the lidar pauser is active (off at start on V3-6)** | section 7.3 |
| GPS loses its RTK fix | pause until the fix returns | section 7.1 |
| A watched topic too slow (arms, cameras, GPS, wheels) | pause | section 7.4 |
| Operator interface stops pinging (0.5 s) | autonomous driving paused | section 6 |
| **Any of these pauses while teleop drives** | **no effect on the keyboard / PS4 input** (priority 100 above the pause server's 95) | section 7.5 |
| Computer / software dies (Manual mode) | PLC keeps its outputs; with the jumpers the drives keep power. Auto mode: the PLC drops outputs after 4 missed heartbeats (86, every 500 ms), as read in the V3-6 PLC program 04.07B (the robot runs 04.06; not tested on the robot) | |

## 11. Weak points found in the code (for the team)

1. `write_plc_register` and all `plc_node` services are open to any computer on the robot network (section 3.4).
2. Teleop moves the lift on its own (`frame_height_caller`, section 5) and its wait loop ends when **any one** actuator is
   within 1 mm (`frame_height_server.py:141-144`, `and` instead of `or`).
3. Arms: following-error fault off by default, gripper-axis encoder check off, homing without collision or working-area
   checks, no upper speed limit in the arm action server, brake released before the drive is enabled (section 9).
4. Start scripts run `fetch_config` (can wipe `robot-config.txt` offline) and `docker container prune`; `actuators` and
   `logic_only` use a missing image tag.
5. A failed arm homing does not stop the start-up (`ST_RESET_CAN.cpp:97-100`).
6. Automatic pauses (lidars, GPS, diagnostics) cannot stop the keyboard / PS4 teleop (section 7.5).
7. On V3-6 the lidar pauser is inactive at start (`LIDAR_ACTIVATE_ON_START="False"`, section 7.3).
8. The path follower's path-tolerance and safety-zone checks are off by default (section 6).
9. `bin/weeding` passes `wheel_increments:=` to `nexus_waypoint_follow.launch`, whose argument is `wheel_increment` (section 6).

## 12. Glossary

| Term | Meaning |
|---|---|
| BCS / RCS | names the original company used: the Docker image and this workspace are "bcs"; `bcs-v3-6.launch` starts the base (wheels, steering, lift), `rcs-v3-6.launch` the arms; the compose service that runs everything is `rcs` |
| field computer | the robot's own computer (AAEON BOXER, `v36-bcs`) that runs the original software |
| ROS master, node, topic, service, action | ROS 1 basics: the master (85.85.85.10:11311) lets nodes find each other; topics stream data, services are one-off calls, actions are long jobs with feedback |
| `cmd_vel`, Twist | a velocity command: `linear.x` (m/s forward) and `angular.z` (rad/s turning) |
| twist_mux | picks one velocity command from several sources by priority, with a timeout per source |
| out-of-phase / in-phase steering | out-of-phase (used by teleop): front and rear wheels steer opposite ways, so the robot turns about its centre and can turn on the spot; in-phase: car-like (the default on V3-6) |
| CAN, SocketCAN, PEAK PCAN-USB | the bus the drives and actuators share; Linux sees the USB adapter as a network port (`canslow`, `canfast`) |
| CANopen node, COB-ID | a device on the bus with a number (1-127); each message type has an ID such as `0x700 + node` |
| NMT | network management messages: start / stop / reset a node |
| SDO | read or write one setting (object) of a device, one at a time; used at start-up and for checks |
| PDO | fast cyclic data: speed or position commands and feedback |
| SYNC | a timing pulse that tells devices when to send and apply PDOs |
| EMCY | a device's emergency (fault) message, `0x80 + node` |
| heartbeat | "I am alive" message, `0x700 + node`, with the node's state |
| CiA 402 | the standard drive state machine (switch on, enable operation, fault reset) used by the Sevcon and AMC drives |
| Sevcon Gen4 | the wheel motor drives |
| LINAK | the electric linear actuators for steering and lift |
| AMC DigiFlex | the arm motor drives |
| Codian TD4 | the delta (parallel) robot type used for the three arms |
| EnDat | the absolute encoder protocol of the arm motors |
| PLC, Modbus TCP, register | the Allen-Bradley Micro850 controller that switches power; the computer reads and writes its numbered registers over the network |
| Manual / Auto | the PLC key switch: in Manual the safety checks of the PLC are relaxed; in Auto the PLC is meant to drop its outputs when the computer's heartbeat stops |
| virtual start | the `/nexus/virtual_start` service (`auto-start.py`): the same as pressing the power button, starts the robot from STANDBY. Separately, PLC register 103 = 1 resets stored errors (written when `plc_node` starts, by `clear_error`, and when leaving DISABLED) |
| contactor, precharge | a power relay; precharge charges the drives' capacitors slowly before the drive contactor closes |
| jumper | the temporary wire on V3-6 that bypasses the E-stop, drive and steering/lift contactors |
| RTK GPS | GPS with real-time corrections, accurate to centimetres when it has a "fixed" solution |
| odometry | the robot's estimate of how it moved (from wheels, camera or GPS) |
| EKF | extended Kalman filter: combines several odometry sources into one best estimate (`odometry/filtered`) |
| cross-track error | how far the robot is sideways from the path it should follow |
| lidar | laser scanner that measures distances around it; used here only to pause the robot when something is close |
| SLAM, landmark, particle filter | building a map of things while moving; here the "landmarks" are weeds and crops, tracked with a particle filter so each is one target |
| pause server | the node that stops the robot (zero velocity) when any part asks for a pause |
| rosbridge | lets a web page talk to ROS over a WebSocket; used by the operator web interface |
| Portainer | the tool that starts the Docker "stacks" on the field computer and the GPU computers |
