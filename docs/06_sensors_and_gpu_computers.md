# Sensors and GPU computers: live status on 2026-12-01, the camera/ML software, and a sensor-only start (no motion)

What the code does with the GPS, lidars and cameras is in `docs/01_ros1_system_overview.md` sections 7-8. This document adds
**what the hardware reported when probed** on 2026-12-01 (about 16:55-17:15 UTC, field computer clock), **what runs on the GPU computers**
(their code is not in this repository), the gaps found between the configuration and the robot, and a step-by-step
**sensor-only start** that moves nothing.

Probes were passive or read-only: listening to the GPS stream, SICK `sRN` reads, GigE Vision discovery and register reads,
HTTP GET, RTSP OPTIONS and two Modbus FC3 reads. No ROS master, driver or container was started.

---

## 1. Summary

| Sensor | Verdict |
|---|---|
| GPS (3 Piksi) | ⚠️ all three alive and streaming at 10 Hz, **none has a fix** (0 satellites, no time, no corrections). ❌ the **left receiver (.61) reports no antenna**. RTK corrections probably came from an internet service, which is gone |
| Lidars (2 SICK TiM561) | ✅ healthy, ready, scanning at 15 Hz |
| Depth cameras (3 Framos D435e) | ✅ all three answer and are idle; serial numbers match what the GPU computers' configuration expects |
| PTZ camera | ✅ RTSP works; Shinobi records it (not a ROS topic) |
| PLC | ✅ program 04.06 (compatible list 04.03-04.07), battery 49.54 V |
| Front/rear IP cameras .51/.52, generator controller .6, `gpu-support` .140 | ❌ absent |
| CAN adapters | ❌ **neither PEAK PCAN-USB adapter was on USB** during the survey (until about 18:25 UTC); the field computer's kernel logs show none at any boot since 2026-09-25. It was plugged in for the drive tests from 19:28 UTC on 2026-12-01 to 2026-12-03 (`docs/02_operating_guide.md`; it drops off USB when the plug moves) |

## 2. Live status, sensor by sensor

| Sensor | IP | Identity | Live state |
|---|---|---|---|
| Piksi **mid** | .60:55555 | sender 0xCD92, SBP 2.7 | 0 satellites, fix **Invalid**, GPS week 0, no corrections; external antenna **present**; CPU 53.9 °C |
| Piksi **left** | .61:55555 | sender 0x2BF8, SBP 2.7 | 0 satellites, Invalid; external antenna **NOT present**; its log says `No route to Internet` |
| Piksi **right** | .62:55555 | sender 0x008F, SBP 2.7 | 0 satellites, Invalid; external antenna present |
| SICK **front** | .55:2111/2112 | **TiM561**, S/N 22410300, FW V5.0 | device state 1 (ready), status 0/0, 15 Hz, 721 points; median range **0.21 m** (something is very close to it), max 9.0 m; 9,223 operating hours |
| SICK **back** | .56:2111/2112 | TiM561, S/N 22410314, FW V5.0 | ready, status 0/0, 15 Hz, 766 points, median 0.81 m, max 4.3 m |
| D435e **right** | .111 | Framos D435e HW 1.1, FW 1.14.4.0, S/N **6CD14603083B** | no application in control, no stream configured |
| D435e **mid** | .121 | same FW, S/N **6CD14603034C** | idle |
| D435e **left** | .131 | same FW, S/N **6CD146030331** | idle |
| PTZ | .50 | Dahua-style | HTTP 200, RTSP OPTIONS 200 |
| PLC | .24 | register 109 = 60406 -> robot 6, PLC **04.06** | register 66 = 4954 -> **49.54 V** |
| BMS | .15 | "BMS3 MON" (Flask) | HTTP 200 |

## 3. Notes per sensor (beyond `docs/01_ros1_system_overview.md`)

### 3.1 GPS
- **What the receivers send** (observed): about 10 Hz `POS_LLH`, `BASELINE_NED`, `VEL_NED`, `DOPS`, GPS/UTC time and
  `AGE_CORRECTIONS`, plus 1 Hz observations and heartbeats. **`POS_LLH_COV` is not in the stream**, so
  `/nexus/gps_<X>/cov` will stay silent.
- `/nexus/gps_<X>/rtkfix` comes from `BASELINE_NED`, which needs RTK corrections. The three-antenna position, the EKF's GPS input and the path follower all depend on it,
  so **autonomous driving cannot work until there is a new correction source** (a base station or another service).
  The left receiver's `No route to Internet` suggests it fetched corrections itself over the router's LTE.
- 0 satellites on the two receivers that do see an antenna suggests the robot was indoors.
- `/nexus/gps_<X>/fix` uses `frame_id` `base_link` (the parameter default), not `gps_<X>`.
- **To check:** the left receiver's antenna cable, then a test with sky view.

### 3.2 Lidars
- Both are **TiM561** (`docs/01_ros1_system_overview.md` says TiM5xx).
- Scan topics are global: `/sick_tim_5xx_front/scan`, `/sick_tim_5xx_back/scan`. Both nodes also publish a point cloud on
  the same default topic **`/cloud`**, so the two collide.
- `frame_id` is `cloud` (launch default) and **no TF frame exists for the lidars** in `tf_tree_v36.launch`. That is fine
  for the pauser (range only), but RViz and costmaps cannot place the scans.
- On start `sick_scan_xd` logs in with the SICK default client password (in the launch file) and **writes scan settings**
  before streaming. Not motion, but a configuration write.

### 3.3 PTZ and other cameras
- PTZ .50 is recorded by Shinobi on the field computer (`/srv/Shinobi/videos/v36/ptz/`); it is not published to ROS.
- `robot-rtsp-ros-bridge` and `robot-camera-viewer.env.bash` still point at old cameras .31/.32, and
  `robot-telemetry.bash` has `BMS_HOST=85.85.85.106`. All are stale for V3-6 (the BMS is .15, as in `robot-backend/.env`).

## 4. GPU computers: the camera and detection software

Each GPU computer runs **one** container, `ml/aaeon-boxer:3.3.0`, which is both the **depth-camera driver** and the
**weed/crop detector**. Nothing on the field computer talks to the D435e cameras directly.

### 4.1 Portainer stacks (stored on the field computer)

| Stack dir | GPU computer (from `stack.env` `ROS_IP`) | `CAMERA_NAME` | `LAUNCH_PROFILE` |
|---|---|---|---|
| 20 | .110 gpu-right | right | weeding |
| 21 | .120 gpu-mid | mid | weeding |
| 22 | .130 gpu-left | left | weeding |
| 15 / 26 / 18 | .110 / .120 / .130 | right / mid / left | aruco (calibration) |
| 33 | .140 gpu-support (absent) | - | `camera-viewer-gpu` 1.2.13 |

Container settings: `network_mode: host`, `runtime: nvidia`, `privileged`, **`restart: always`**, device
`/dev/gigedrvframos`, volumes `/media/external/{data/workspace,data/.ros,config,save}`, environment
`ROS_MASTER_URI=http://85.85.85.10:11311`, `ROS_IP=<own address>`, `ROBOT_ID=v36` and the Configurator login.

### 4.2 What the image contains
- **Image 3.3.0:** built 2024-06-07, arm64. Entrypoint `/entrypoint.sh`, command `python3 /work/docker-cmd.py`, workdir `/work` (a catkin workspace).
- **Software:** ROS Noetic, CUDA 11.4, cuDNN 8.4, TensorRT 8.4.1, OpenCV 4.2, `FRAMOS_CameraSuite_4.10.1.0`, `FRAMOS-librealsense2-2.50.12`.
- **Host side:** the kernel module `gigedrvframos` 4.1.7.0 is installed and loaded on each GPU computer.
- The files inside 3.3.0 were **not** read: a `docker save` of 11.4 GB timed out. What follows comes from an older copy of
  the same workspace on gpu-mid's SD card (`/media/external/data/workspace`, ML repository v3.0.8, 2023-09). It is
  representative, not identical.

**Launch chain:** `vision/launch/neural_net/neural_net_<S>_overhead.launch V36:=True` -> `neural_net.launch` ->
`bringup/<S>_overhead_bringup.launch` -> `bringup/bringup.launch` -> `realsense2_camera/rs_custom.launch`
(Framos' fork of `realsense-ros`). `<S>` = left / mid / right.
- The camera is chosen **by serial number**: left 6CD146030331, mid 6CD14603034C, right 6CD14603083B. These match
  the live cameras in section 2. `/media/external/config/config.json` holds the same mapping at 848x480.

**Camera node** (namespace `/nexus/<S>_overhead`):
- **Topics:** `color/image_raw`, `depth/image_rect_raw`, `depth/camera_info`, `resized/image_raw`, `resized/camera_info`, `depth_registered/sw_registered/image_rect_raw`.
- **Settings:** 15 fps; filters disparity, spatial, temporal, hole filling; TF frames `<S>_overhead_link` ... `<S>_overhead_color_optical_frame`.

**Detection nodelet** `nexus_vision/VisionInterface`:
- publishes `measurements`, `weed_measurements`, `crop_measurements` and `neural_net/heartbeat`, plus debug images;
- the heartbeat nodelets publish `color/heartbeat` and `depth/heartbeat`;
- TensorRT engine `lettuce-mixed-kingcity-young_v7.engine` (6.3 MB; a copy is in `/srv/models` on the field computer);
- since 3.0.6 it also publishes `low_res/rgb8`, `low_res/aligned_depth16`, `low_fps/rgb8` and `low_fps/aligned_depth16`.

**What the field computer expects** from each GPU computer:
- topics `/nexus/<S>_overhead/color/image_raw`, `aligned_depth_to_color/image_raw` (both also `/compressed`), `color/camera_info`, `measurements`, `low_res/rgb8/compressed`, `neural_net/model_id`;
- the service `/nexus/pause_detections/<S>`;
- the diagnostics heartbeats (`docs/01_ros1_system_overview.md` section 7.4).

### 4.3 It probably needs the old cloud to start
The old start command was `python3 src/vision/src/deploy/deploy_model.py && roslaunch ...`. `deploy_model.py` asks
`http://dev.nexusrobotics.ca:5000/` for the model, and can replace or delete the local engine when a new one arrives.

If `docker-cmd.py` in 3.3.0 keeps that pattern, then **the `weeding` GPU stacks will fail offline**, and with
`restart: always` they will loop. This is ⚠️ not checked for 3.3.0. Section 6 step S5 starts the camera without it.

## 5. Configuration gaps found

| # | Finding |
|---|---|
| 1 | **ROS master address.** The `rcs` service's `.env` and the GPU stacks use `http://85.85.85.10:11311`. In `docker-compose.teleop.yml` the `plc` service (whose `roslaunch` starts the master) sets **no `ROS_IP`**, so the master advertises the hostname `v36-bcs`, which the GPU computers cannot resolve (no DNS). Interactive shells on the field computer (`/srv/.bash/projects/common.bash`) use `http://localhost:11311` with `ROS_IP=85.85.85.10` |
| 2 | **`/srv/.bash/projects/vars.bash` is empty** (0 bytes since 2026-11-27). `pull_env_vars` truncates it whenever the Configurator login fails with anything but a timeout (offline: DNS failure). Every interactive login empties it again. Whatever values the Configurator supplied are gone from this file; an older copy may be in `/srv/nexus_robot_ws.zip` (not checked) |
| 3 | **Clocks:** the GPU computers are stuck at 2024-06-21 and the GPS receivers have no time, so ROS stamps across computers will not line up (TF lookups will reject or extrapolate). Cosmetic for viewing sensors, not for SLAM |
| 4 | `gpu-support` (.140), the front/rear IP cameras (.51/.52) and the generator controller (.6) are configured but absent |
| 5 | The Portainer stack `local:demo` calls `plc-v3-6.launch`, which does not exist, and would run continuous arm trajectories: **do not start it** |

## 6. Sensor-only start (no motion) ⚠️ not tested

Uses the names from `docs/02_operating_guide.md` (shortcut `nexus-fieldpc-wifi`, container `nexus_rcs_test`, `screen`
sessions, log folder `/tmp/nexus_test`). No CAN adapter is needed.

**Never run in this mode:** `plc.launch`, `bcs-v3-6.launch`, `rcs-v3-6.launch`, `auto-start.py`,
`/nexus/virtual_start`, any teleop, `trajectory_caller*`, `test_onestep_controller`, `bin/*`, or the Portainer stacks
`local:teleop`, `local:demo`, `gpu-*:weeding`.

Once a master runs, `telemetry-ros`, `robot-model-updater`, `rosout-adapter`, `robot-odometer` and `telephone` connect
by themselves. None of them can move anything without `bcs_can`, but keep the key switch in reach.

**S0. Routing check** (must say `dev eno1 src 85.85.85.10`; see `docs/04_field_computer_recovery.md` section 7):
```bash
ssh nexus-fieldpc-wifi 'ip route get 85.85.85.60'
```

**S1. Start the container** (as `docs/02_operating_guide.md` Part C step 4, first command only; no CAN):
```bash
ssh nexus-fieldpc-wifi 'mkdir -p /tmp/nexus_test; cd /srv/robot-bcs && docker-compose run -d --rm --name nexus_rcs_test rcs'
```

**S2. GPS drivers, with the pause on fix loss turned off.** This first `roslaunch` also starts the ROS master:
```bash
ssh nexus-fieldpc-wifi 'screen -dmS nx_gps -L -Logfile /tmp/nexus_test/gps_$(date +%H%M).log \
  docker exec -it nexus_rcs_test bash -ic "roslaunch swiftnav_ros launch_gps_drivers.launch disable_pause_gps:=True"'
```

**S3. Lidar drivers without the pauser** (this writes the usual scan settings to the TiM561s, section 3.2):
```bash
ssh nexus-fieldpc-wifi 'for s in front:55 back:56; do n=${s%%:*}; ip=85.85.85.${s##*:}
  screen -dmS nx_lidar_$n -L -Logfile /tmp/nexus_test/lidar_${n}_$(date +%H%M).log docker exec -it nexus_rcs_test bash -ic \
  "roslaunch nexus_lidar sick_tim_5xx.launch nodename:=sick_tim_5xx_$n hostname:=$ip scan_topic:=/sick_tim_5xx_$n/scan cloud_topic:=cloud_$n frame_id:=lidar_$n min_ang:=-2.26893 max_ang:=2.35619449"; done'
```

**S4. Static robot geometry only.** `frame_height_caller:=False` keeps the lift nodes out (`docs/01_ros1_system_overview.md` section 5):
```bash
ssh nexus-fieldpc-wifi 'screen -dmS nx_tf -L -Logfile /tmp/nexus_test/tf_$(date +%H%M).log \
  docker exec -it nexus_rcs_test bash -ic "roslaunch nexus_static_transforms tf_tree_v36.launch bed_height:=3 frame_height_caller:=False"'
```

**S5. One depth camera, driver only, on gpu-mid.** No detector and no model download. First check that 3.3.0 still has
the 2023 launch layout (this runs a throw-away container that only lists files):
```bash
ssh -t nexus-fieldpc-wifi 'ssh gpu-mid "docker run --rm --entrypoint ls registry.digitalocean.com/nexus-robotics/ml/aaeon-boxer:3.3.0 /work/src/vision/launch/bringup"'
```
Then start the camera node. It takes control of D435e .121 and streams. It skips `/entrypoint.sh` and `docker-cmd.py`, so nothing calls the old cloud:
```bash
ssh -t nexus-fieldpc-wifi 'ssh gpu-mid "docker run -d --rm --name sensorcheck-cam-mid --runtime nvidia --network host --privileged \
  --device /dev/gigedrvframos -e ROS_MASTER_URI=http://85.85.85.10:11311 -e ROS_IP=85.85.85.120 \
  --entrypoint bash registry.digitalocean.com/nexus-robotics/ml/aaeon-boxer:3.3.0 \
  -c \"source /opt/ros/noetic/setup.bash && source /work/devel/setup.bash && roslaunch vision mid_overhead_bringup.launch V36:=True color_width:=848 color_height:=480 depth_width:=848 depth_height:=480\""'
# Stop: ssh -t nexus-fieldpc-wifi 'ssh gpu-mid "docker stop sensorcheck-cam-mid"'
```
Image time stamps will carry gpu-mid's 2024 clock.

**S6. Read-only checks:**
```bash
# -n on every ssh line: without it the first ssh reads (and swallows) the lines pasted after it
RC='docker exec nexus_rcs_test bash -ic'
ssh -n nexus-fieldpc-wifi "$RC 'rosnode list; rostopic list'"
ssh -n nexus-fieldpc-wifi "$RC 'timeout 3 rostopic echo -n 1 /nexus/gps_mid/rtk/status'"
ssh -n nexus-fieldpc-wifi "$RC 'timeout 6 rostopic hz /nexus/gps_mid/fix /nexus/gps_left/fix /nexus/gps_right/fix'"
ssh -n nexus-fieldpc-wifi "$RC 'timeout 6 rostopic hz /sick_tim_5xx_front/scan /sick_tim_5xx_back/scan'"
ssh -n nexus-fieldpc-wifi "$RC 'timeout 6 rostopic hz /nexus/mid_overhead/color/image_raw'"
ssh -n nexus-fieldpc-wifi "$RC 'timeout 3 rosrun tf tf_echo calibrate_base_footprint gps_mid'"
```

**Teardown:** stop the camera (S5), then
`ssh nexus-fieldpc-wifi 'docker stop nexus_rcs_test; for s in nx_gps nx_lidar_front nx_lidar_back nx_tf; do screen -S $s -X quit; done'`.
Copy `/tmp/nexus_test` first if the logs are wanted (`docs/02_operating_guide.md` Part C step 11).

## 7. Side effects of the survey

- A `git status` in `/srv/robot-bcs` may have refreshed `.git/index`. Use `git --no-optional-locks status` there.
- A `docker save` of `ml/aaeon-boxer:3.3.0` on gpu-mid timed out. Docker kept exporting into `/media/external/docker/tmp`
  (about 28 -> 29 GB used, 76 GB free) and deletes that export itself when it ends. If the space has not come back,
  `sudo ls -la /media/external/docker/tmp` on gpu-mid shows what is left.
