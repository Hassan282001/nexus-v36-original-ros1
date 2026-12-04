# Nexus V3-6: the original ROS 1 system ("BCS"), documented and runnable

This Repo collects everything we know about the **original Nexus Robotics software** on our robot **V3-6**: the original ROS 1
source code, how it works module by module, exactly how to run it (drive-only) and drive it with the **keyboard or a
PS4 controller**, and the robot's current PLC jumper set-up with the steps to run everything through the PLC again.

---

## Start here

| I want to ... | Read |
|---|---|
| **understand how the original software works** (state machine, PLC registers, CAN, driving, lift, arms): the **ROS 1 system overview** | [`docs/01_ros1_system_overview.md`](docs/01_ros1_system_overview.md) |
| **run the robot with the original software and drive it** (keyboard or PS4), step by step, with every step flagged tested / not tested: the **operating guide** | [`docs/02_operating_guide.md`](docs/02_operating_guide.md) |
| understand **autonomous driving, GPS, lidars, cameras, detection and SLAM** | [`docs/01_ros1_system_overview.md`](docs/01_ros1_system_overview.md) sections 6-8 |
| understand the **PLC jumper set-up** (what it bypasses, what changes without it) and the **steps to run through the PLC** again | [`docs/03_plc_estop_restore_plan.md`](docs/03_plc_estop_restore_plan.md) |
| set up a **PS4 controller** on a laptop to drive the original system | [`tools/ps4_bridge/README.md`](tools/ps4_bridge/README.md) |
| see the **live state of the GPS, lidars and depth cameras**, what runs on the **GPU computers**, or start the **sensors only** (no motion) | [`docs/06_sensors_and_gpu_computers.md`](docs/06_sensors_and_gpu_computers.md) |
| find **every device on the robot network**, the field computer's containers, the router, and what still calls the old cloud | [`docs/05_robot_network_survey.md`](docs/05_robot_network_survey.md) |
| fix a field computer that **hangs at boot / hangs on SSH login** (full disk), or check the Docker log cap | [`docs/04_field_computer_recovery.md`](docs/04_field_computer_recovery.md) |
| find a **password** (robot Wi-Fi, field computer, router) | [`PASSWORDS.md`](PASSWORDS.md) |
| log in to a **Sevcon drive** | [`SEVCON_LOGIN.md`](SEVCON_LOGIN.md) |
| look up the robot's **key numbers** (node IDs, gear, wheel radius, lift range, timeouts) | [`docs/01_ros1_system_overview.md`](docs/01_ros1_system_overview.md) section 1.1 |
| look up a **term** (BCS, PDO, SDO, EMCY, twist_mux, ...) | [`docs/01_ros1_system_overview.md`](docs/01_ros1_system_overview.md) section 12 (glossary) |
| read the **original source code** | [`robot_bcs/src/`](robot_bcs/src/) (map in the table below) |

## Quick start (details and every command: `docs/02_operating_guide.md`)

Flags: ✅ tested on V3-6 (2026-12-01 to 2026-12-03) · ⚠️ not tested yet. A normal session uses two laptop terminals
(T1 to start, T2 to drive) and is all in the operating guide, **Part B**.

| # | What | Where | Status |
|---|---|---|---|
| 1 | **Once per laptop:** clone this repository, create the SSH key and shortcuts, join the robot Wi-Fi `v36`. Every password: [`PASSWORDS.md`](PASSWORDS.md) | guide Part A | ✅ |
| 2 | **At the robot:** frame on stands, PEAK adapter in the field computer, PLC key switch on Manual, key ON, wait 2-3 minutes | B0 | checklist |
| 3 | **T1:** laptop on `v36`, then start the original system: **one paste** (container + CAN, `plc.launch`, `bcs-v3-6.launch`, `tf_tree_v36.launch`, `auto-start.py` -> ENABLED_MANUAL) | B1, B2 | ✅ |
| 4 | **T2:** drive with the PS4 controller: **one command**, `tools/ps4_bridge/ps4_teleop.sh` (controls in B3). The lift goes to 120 mm when it starts | B3 | ✅ |
| 5 | **Finish:** PS button, key off | B4 | ✅ |
| - | Step by step with checks, logs and a CAN recording (when something fails, or to record a test); keyboard teleop instead of the PS4 controller (step 9) | guide Part C | ✅ (keyboard ⚠️) |
| - | Troubleshooting | guide Part D | |

The guide starts with a diagram of how the laptop, robot network and field computer connect, a diagram of a normal
session, and a status table for every part.

## Read this before touching the robot

- On V3-6 a test **jumper bypasses the E-stop contactor, the drive contactor and the steering/lift contactors**. The
  E-stop buttons and the software E-stop do **not** cut power: **only the key switch does**.
- The **field computer is powered from the robot**: the key switch also switches it off, and it empties `/tmp` at boot
  (copy the logs first).
- **Every restart of the original system needs a key cycle** (key off at least 10 s): a restart with the robot still
  powered fails, because the steering actuators latch an error the original software cannot clear.
- **Starting teleop with the original software moves the lift by itself to 120 mm** (`frame_height_caller`).
- The **arms are off** in everything this repository runs (`using_amc:=False`). The original start scripts `bin/teleop`,
  `bin/weeding` and `bin/actuators` first run `fetch_config` (rewrites the robot configuration from the old cloud) and
  delete stopped containers: the operating guide runs their steps by hand instead.

## What is in this repository

```
.
├── README.md                          this file: overview and map
├── PASSWORDS.md                       every password needed: robot Wi-Fi, field computer, router
├── SEVCON_LOGIN.md                    Sevcon drive login: value, CAN frames, where the code uses it
├── docs/
│   ├── 01_ros1_system_overview.md     how the original ROS 1 code works, module by module (with file:line references),
│   │                                  robot facts, flow diagrams, autonomous driving, GPS, lidars, cameras, arms, glossary
│   ├── 02_operating_guide.md          copy-paste commands in order, each step flagged tested / not tested: laptop
│   │                                  set-up (SSH key, Wi-Fi v36, internet over the cable), start, keyboard and PS4
│   │                                  teleop, shutdown, troubleshooting, diagrams
│   ├── 03_plc_estop_restore_plan.md   the PLC jumper set-up today, what changes without it, steps R1-R6 to run
│   │                                  through the PLC again (incl. our ROS 2 driver)
│   ├── 04_field_computer_recovery.md  the full disk (657 GB container log) that stopped the field computer booting:
│   │                                  cause, fix, the Docker log cap now installed, what to do if it happens again
│   ├── 05_robot_network_survey.md     every device on 85.85.85.0/24, field computer containers, GPU computers,
│   │                                  router, old-cloud dependencies, web pages, security notes
│   └── 06_sensors_and_gpu_computers.md live GPS / lidar / depth-camera status, the GPU computers' camera and
│                                      detection software, configuration gaps, sensor-only start (no motion)
├── tools/
│   └── ps4_bridge/                    PS4 controller (laptop) -> original ROS 1 teleop topics; read-only PLC read
│       ├── README.md
│       ├── ps4_teleop.sh              the one command to start it (copies the files below into the container)
│       ├── ps4_to_fieldpc.py          laptop side (standard library only); its control logic also runs in the container
│       ├── ps4_bridge_ros1.py         field-computer side (runs inside the original Docker container; the control runs here)
│       ├── plc_read.py                read-only Modbus read of PLC registers 0-110
│       └── tests/                     offline tests of the bridge (no robot needed)
└── robot_bcs/                         the ORIGINAL ROS 1 workspace (catkin), source only, commit 7a3843ede (2024-06-20)
```

### The original source code at a glance (`robot_bcs/src/`)

Details and file:line references: [`docs/01_ros1_system_overview.md`](docs/01_ros1_system_overview.md).

| Package | What it does |
|---|---|
| `nexus_launch` | top-level launch files: `plc.launch`, `v3-6/bcs-v3-6.launch` (wheels, steering, lift), `v3-6/rcs-v3-6.launch` (arms), `shutdown.launch` |
| `nexus_state_machine` | `plc_node`: the robot's state machine (STANDBY ... ENABLED), PLC Modbus registers, power sequencing, services (`virtual_start`, `shutdown_robot`, `e_stop`, grippers, brakes, ...), `auto-start.py` |
| `nexus_can` | CANopen stack (KaCanOpen-based): Sevcon wheel drives, LINAK steering/lift, AMC arm drives; start-up actions, heartbeats, EMCY decoding, arm trajectory controllers |
| `nexus_base_controller` | wheel kinematics (in-phase by default, out-of-phase while teleop runs), `twist_mux` priorities, command timeout |
| `nexus_teleop` | keyboard teleop (`kb_teleop.launch`) |
| `nexus_frame_height` | lift height logic (`frame_height_server`, `frame_height_caller`: moves the lift when teleop starts), `weeding_manager` |
| `nexus_pause_control`, `nexus_velocity_manager` | pause the robot (asked by lidars, GPS, diagnostics, arms, path follower, PLC) / slow it while weeding (asked by the weed assigners) |
| `nexus_static_transforms` | robot geometry (`tf_tree_v36.launch`), arm base heights per bed height |
| `nexus_codian_manager`, `nexus_trajectory`, `nexus_collision_check`, `nexus_gripper_optimization` | delta arms: Codian TD4 kinematics, trajectory planning, arm-to-arm collision check, gripper angle |
| `nexus_controllers` | weeding: weed assigner, one-step controller per arm |
| `nexus_slam`, `nexus_localization` (Swift Navigation GPS), `nexus_waypoint_follow` | mapping/landmarks, RTK GPS, autonomous path following |
| `nexus_lidar`, `nexus_diagnostic`, `nexus_filters`, `nexus_radius_calibration`, `nexus_utility`, `nexus_types`, `nexus_tf_broadcaster`, `nexus_record` | lidar pause, diagnostics, filters, calibration and helper tools (incl. `home_server.py` for arm homing) |
| `robot-common-packages/` | shared message, service and action definitions (`nexus_action_service_definition`, `nexus_msgs`) |
| `sick_scan_xd` | third-party SICK lidar driver (Apache 2.0) |

Top level of `robot_bcs/`: `docker-compose.yml` (service `rcs` used to run it), `Dockerfile`, `bin/`, `.nexus-deploy/`,
`README.md` and `CHANGELOG.md` (the original company's). **Not included:** `build/`, `devel/`, `bw-output/` (compiled
output) and the old company's git history. `robot_bcs/.env` (image tag `2.22.0-rc2`, ROS master and IP 85.85.85.10, no
secrets) is included although the original `.gitignore` lists it.

## Where the system runs (short)

- Robot **V3-6**, field computer `v36-bcs` (Ubuntu 20.04), robot network 85.85.85.0/24 (Wi-Fi `v36`, router .1,
  field computer .10, PLC .24).
- ROS 1 Noetic inside Docker image `registry.digitalocean.com/nexus-robotics/robot/bcs:2.22.0-rc2` (present on the
  field computer). The field computer's own build of this code runs in it.
- CAN: PEAK PCAN-USB adapters named by udev: `canslow` 500 kbit/s (wheel drives 1-4, steering 5-8, lift 9-12) and
  `canfast` 1 Mbit/s (12 AMC arm drives).

## Status (as of 2026-12-03)

| Part | Status |
|---|---|
| Original system, drive-only start (PLC, wheels, steering, lift) | ✅ works on V3-6 (ENABLED_MANUAL in 19 s) |
| PS4 teleop through `tools/ps4_bridge` | ✅ works (on stands): both drive modes, steering held at standstill, speed levels, spin on the spot, lift; even steering motion checked in the CAN recording (2026-12-02); rides out short Wi-Fi gaps |
| Keyboard teleop (`kb_teleop.launch`) | ⚠️ in the guide, not yet run |
| Original shutdown (`shutdown.launch`) | ✅ works (2026-12-02, reached `ST_SHUTDOWN`); a restart without a key cycle does not (see above) |
| E-stop / PLC control | ❌ bypassed by the test jumper; steps to run through the PLC again: `docs/03_plc_estop_restore_plan.md` (⚠️ not done yet) |
| Delta arms | ⚠️ not run; how the code drives them: `docs/01_ros1_system_overview.md` section 9 |
| Autonomous driving, GPS, lidars, cameras, weeding | ⚠️ not run; how the code works: `docs/01_ros1_system_overview.md` sections 6-8 |
| Sensor hardware (probed read-only, 2026-12-01) | ✅ lidars and the 3 depth cameras healthy; ⚠️ the 3 GPS receivers have no fix and the left one reports no antenna; RTK corrections came from the old internet service (`docs/06_sensors_and_gpu_computers.md`) |
| Field computer boot | ✅ fixed on 2026-12-01: a 657 GB container log had filled the disk; Docker log cap installed (`docs/04_field_computer_recovery.md`) |
| Old company cloud (VPN, tunnels, telemetry, image registry) | ❌ gone; the services that call it still run and fail (`docs/05_robot_network_survey.md` section 6) |

## How this repository is maintained

The documents and tools here are generated from the maintainer's working copy by a build script (it also removes
personal names and local paths). Changes go in through a pull request: the maintainer checks it, copies it into the
sources and merges it, so it survives the next rebuild (as with pull request #1). Please do not expect a direct edit on
the main branch to stay unless it is also in a pull request or an issue.

## Paths in this repository

Paths in the documents are relative to the root of this repository (`docs/...`, `tools/...`, `robot_bcs/...`);
source-code paths in `docs/01_ros1_system_overview.md` (like `nexus_can/...`) are relative to `robot_bcs/src/`. Commands that need a full path use `$REPO`, set once per terminal:
`export REPO=<folder where you cloned this repository>`. Paths starting with `/srv`, `/tmp` or `/work` are on the
robot's field computer (or inside its Docker container). `~/test_logs/...` is only a suggested folder on your laptop
for logs; other paths in the documents that are not in this repository refer to the development set-up.
