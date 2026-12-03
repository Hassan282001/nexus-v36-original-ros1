# Robot network survey: every device on 85.85.85.0/24, the field computer's services, the GPU computers and the router

Read-only survey of robot V3-6 on 2026-12-01 (about 16:00-17:30 UTC, field computer clock), after the disk-full recovery in
`docs/04_field_computer_recovery.md`. Methods: SSH, Docker read-only API calls, ping sweep, nmap TCP-connect scans, mDNS,
one GigE Vision discovery packet, and GET requests to the router's web API. Nothing was changed on any device.

Live sensor detail (GPS, lidars, depth cameras) and the GPU computers' camera software: `docs/06_sensors_and_gpu_computers.md`.

---

## 1. Device map

✅ = answered on 2026-12-01 · ❌ = configured somewhere but not answering.

| IP | Device | How it was identified | Open services |
|---|---|---|---|
| .1 ✅ | **Cradlepoint IBR600C** router (section 5) | MAC 00:30:44 range, `CradlepointHTTPService`, mDNS `cp.local.tld` | 22, 53 (dnsmasq), 80/443 -> `/admin/` |
| .6 ❌ | DSE generator controller (the `dse-gen_ctrl_reader` container polls Modbus here) | no ARP reply | - |
| .10 ✅ | **Field computer** `v36-bcs`, port `eno1` | netplan (static) | 22, 9000 Portainer, 8080 Shinobi, 5601 Kibana, 80/8081 Traefik, 4000 NoMachine, 11311 ROS master (only while ROS runs) |
| .15 ✅ | **Battery monitor (BMS)**: Raspberry Pi `dev-bms-mtl-14`, web page "BMS3 MON" | MAC b8:27:eb (Raspberry Pi) | 22, 80 (Flask; no login), 6379 Redis (password protected) |
| .24 ✅ | **Safety PLC**, Allen-Bradley Micro850, program 04.06 | MAC 5c:88:16 (Rockwell) | 502 Modbus TCP, 44818 EtherNet/IP |
| .50 ✅ | **PTZ camera** (Dahua-style web UI) | MAC 6c:1c:71; Shinobi records its RTSP stream | 80, 554 RTSP, 1935, 5000 |
| .51 / .52 ❌ | Front / rear IP cameras (Traefik routes `front-cam.v36`, `rear-cam.v36`) | no ARP reply: off or unplugged | - |
| .55 / .56 ✅ | **SICK TiM561 lidars**, front / back | MAC 00:06:77 (SICK) | 2111, 2112 (CoLa) |
| .60 / .61 / .62 ✅ | **Swift Navigation Piksi** GPS receivers, mid / left / right | code (`assign_ports_3d.py`), SBP stream | 55555, 55556 (SBP) |
| .110 ✅ | GPU computer **`v36-gpu-right`** (Jetson) | MAC 48:b0:2d (NVIDIA), hostname | 22, 111, **2375 Docker API (no auth)**, 9001 Portainer agent |
| .111 ✅ | **Framos D435e** depth camera (right) | GigE Vision discovery | GigE Vision UDP 3956 |
| .120 ✅ | GPU computer **`v36-gpu-mid`** | as .110 | as .110 |
| .121 ✅ | Framos D435e (mid) | GigE Vision | - |
| .130 ✅ | GPU computer **`v36-gpu-left`** | as .110 | as .110 |
| .131 ✅ | Framos D435e (left) | GigE Vision | - |
| .140 ❌ | GPU computer `gpu-support` (Portainer stack `camera-viewer-gpu`) | no reply | - |

**Left/right of the GPU computers:** .110 is **right** and .130 is **left**. The machines' own hostnames, the old
`robot-master-executor` (`gpu-1` .110 -> `neural_net_right_overhead`) and the Portainer `stack.env` files
(`ROS_IP=85.85.85.110` with `CAMERA_NAME=right`) all agree. The older on-robot analysis in `/srv/STACK_ANALYSIS_READONLY/`
(2026-07, documents 11 and 15) has them swapped. Each GPU computer drives the camera at its own address + 1.

**The field computer's third port `enp3s0`** had a link to a Linux machine that announces itself as `buntu.local` by
mDNS (MAC 18:3d:2d:88:d2:8e, IPv6 link-local only, no common TCP port open). That is the **test laptop on the direct
cable** (`docs/02_operating_guide.md` part A4; its Ethernet port has this MAC), not a robot device.

## 2. Field computer hardware and network ports

| Item | Value |
|---|---|
| Computer | AAEON BOXER, Ubuntu 20.04, Docker 26.0.0, disk 915 GB |
| Network ports | `eno1` = robot network (static 85.85.85.10, 1 Gbit/s); `enp1s0`, `enp2s0`, `enp3s0` = other Intel I211 ports (`enp3s0`: the test laptop's direct cable on 2026-12-01, see above). **No Wi-Fi hardware** |
| CAN | no `canslow` / `canfast` unless a PEAK PCAN-USB adapter is plugged in (`docs/01_ros1_system_overview.md` section 1) |
| Biggest folders | `/home/nexus/VirtualBox VMs` 48 GB, `/srv/nexus_robot_ws.zip` 36 GB (a workspace zip from 2026-06-24), `/srv/Shinobi/videos` 23 GB, `/srv/systrace_record` 10 GB, `/srv/recordings` 8.5 GB |
| Transfer speed over a direct Gbit cable | field computer -> laptop about **100 MB/s** (SSH, measured on a 3 GB file): the whole used disk in about 50 min |

## 3. Containers on the field computer (25, all started by Portainer at boot)

Portainer keeps the stack files inside its volume (`/data/compose/<n>`).

| Group | Containers | State on 2026-12-01 |
|---|---|---|
| Local and working | traefik (`:80`, dashboard `:8081`), portainer (`:9000`/`:9443`), ELK (elasticsearch, logstash, kibana `:5601`, rosout-adapter), shinobi + mariadb (`:8080`, records the PTZ camera to `/srv/Shinobi/videos/v36/ptz/`), `dse` gen_ctrl_reader (`:8052`), odometer, telemetry-ros, telephone, 3 watchdogs, master-of-space | up |
| Restart-looping | `robot-systracer` (no CAN ports), `robot-model-updater` (needs the ROS master and the cloud), `telemetry-gps`, `robot-telemetry` (cloud MQTT) | looping |
| Only useful with the old cloud | `robot-agent` (Portainer <-> EMQX bridge; the one that filled the disk), all telemetry, `master-of-space` (`configurator.nexusrobotics.ca`) | failing quietly |
| Not running | the robot software itself: no `rcs` / teleop / ROS master container exists until someone starts one (`docs/02_operating_guide.md`) | - |

**Two watchdogs to know about before any motion test:**
- `watchdog-internet-watchdog` pings 8.8.8.8 and, after failures, POSTs `http://85.85.85.10:5000/task/pause`.
- `watchdog-battery` reads PLC register 66 and can **write the shutdown register 110** when the battery is at or below 47 V
  (it read 49.54 V on 2026-12-01).

Containers that join the ROS master once one runs (the node names seen on 2026-12-01 are in `docs/01_ros1_system_overview.md` section 1): `telemetry-ros`,
`robot-model-updater`, `rosout-adapter`, `robot-odometer` and `telephone` (`telephone` can publish
`/nexus/telephone_vel`, twist_mux priority 105).

## 4. GPU computers (the three Jetsons)

| | gpu-left .130 | gpu-mid .120 | gpu-right .110 |
|---|---|---|---|
| Board | Jetson Xavier NX, 6 CPU, 7 GB | same | same |
| OS | Ubuntu 20.04.4, L4T R35.1 (JetPack 5.0.2) | same | same |
| Root (eMMC 14 GB) used | 53 % | 57 % | 58 % |
| `/media/external` (SD card 109 GB, Docker's data) used | 30 GB | 24 GB | 24 GB |
| Docker | 20.10.21 | 20.10.21 | 24.0.4 |
| Running | `telemetry:1.5.5-arm` (restart-looping: cloud MQTT), `portainer/agent:2.19.0` | same | same |
| Images on disk | `ml/aaeon-boxer:3.3.0` and `3.2.6` (11.4 GB each), telemetry 1.5.4/1.5.5, watchdog 1.0.3 | same | same, no watchdog |
| Clock | **stuck at 2024-06-21** (no time source) | same | same |

- **Access:** from the field computer, `ssh gpu-left` / `gpu-mid` / `gpu-right` (aliases in `~nexus/.ssh/config`, using the field computer's
  own key). From the laptop: `ssh -t nexus-fieldpc-wifi ssh gpu-mid`.
- The ML/camera image `ml/aaeon-boxer` is on disk but **not running**. It is started by `bin/weeding` through the
  Portainer stacks `gpu-{left,mid,right}:weeding`. What is in it and how to start only a camera:
  `docs/06_sensors_and_gpu_computers.md` sections 4 and 6.

## 5. Router: Cradlepoint IBR600C-150M-D

Read through its web interface's status API (GET only) on 2026-12-01.

| Item | Value |
|---|---|
| Model | IBR600C-150M-D: LTE Cat 4, dual SIM, GPS, one 2.4 GHz Wi-Fi radio; firmware 7.22.110 (2022-11) |
| Wi-Fi | access point **`v36`** (WPA2-PSK, 2.4 GHz, channel 11). Guest network `Public-d77` off. The password was changed on 2026-12-01; the current one is in [`PASSWORDS.md`](../PASSWORDS.md). No robot device uses the Wi-Fi |
| Internet (WAN) | **none works**: Ethernet WAN unplugged; SIM 1 slot empty; SIM 2 present but **not registered** (-93 dBm, "no carrier": the account was probably cancelled); a Wi-Fi-as-WAN profile exists for a network that is not in range |
| Router GPS | no fix, 0 satellites |
| DHCP | hands out addresses on 85.85.85.0/24 (a laptop on `v36` gets one); every robot device uses a static address |
| Web interface | `https://85.85.85.1/admin/` from the robot network; login in [`PASSWORDS.md`](../PASSWORDS.md) |

## 6. What still tries to reach the old company's cloud (all failing)

| Component | Destination |
|---|---|
| `wg-quick@wg0` (WireGuard VPN) | `vpn.nexusrobotics.ca:51820` |
| 8 `autossh` units (`ssh`, `shinobi`, `ptz`, `front-cam`, `back-cam`, `cradlepoint`, `portainer`, `nomachine`) | reverse tunnels to `159.203.25.134:22` |
| `tailscaled` | Tailscale control server; the node is **logged out** |
| `robot-agent` | EMQX MQTT :1883 + the local Portainer API |
| telemetry, telemetry-gps (field computer and GPU computers) | `emqx.nexusrobotics.ca` |
| odometer, telemetry-ros | `broker.nexusrobotics.ca:5672` (RabbitMQ) and a MongoDB server |
| master-of-space, Docker's resolver | `configurator.nexusrobotics.ca` |
| watchdogs | Slack API, 8.8.8.8 |
| start scripts (`fetch_config`) | the Configurator: see `docs/01_ros1_system_overview.md` section 3.1 |
| images | `registry.digitalocean.com/nexus-robotics/*` (the images on the robot may be the only copies left) |

**Proposal (⚠️ not done; each step is a change, all reversible):**
1. `sudo systemctl disable --now wg-quick@wg0` and the 8 `autossh*` units (optionally `tailscaled`). The tunnels keep
   dialling a public IP the old company no longer controls.
2. In Portainer, **stop** (do not remove) `robot-agent`, the telemetry containers, `robot-model-updater` and
   `master-of-space`.
3. Back up first: the field computer's disk, and `docker save` of `ml/aaeon-boxer:3.3.0` from one GPU computer.
   Never `docker system prune` on any of these machines.
4. Recreate containers at some point so the Docker log cap (`docs/04_field_computer_recovery.md` section 4) applies.
5. Give the GPU computers a time source (for example the field computer) so their logs and ROS stamps line up.

## 7. Web pages on the robot network

From a laptop on the `v36` Wi-Fi these open directly. The router login is in [`PASSWORDS.md`](../PASSWORDS.md); the other
logins come from the team and are not kept in this repository.

| Page | Address | Login |
|---|---|---|
| Router | https://85.85.85.1/admin/ | yes ([`PASSWORDS.md`](../PASSWORDS.md)) |
| Battery monitor | http://85.85.85.15/ | none |
| PTZ camera | http://85.85.85.50/ | yes |
| Portainer (all stacks, including the GPU computers through their agents) | http://85.85.85.10:9000 | yes |
| Shinobi (camera recordings) | http://85.85.85.10:8080 | yes |
| Kibana (the robot's old logs) | http://85.85.85.10:5601 | yes |
| Traefik dashboard | http://85.85.85.10:8081 | none |

Over the direct cable instead of Wi-Fi, forward them through SSH (⚠️ this exact line not tested; the same forwards were
used from a Windows laptop):
```bash
ssh -N -L 8443:85.85.85.1:443 -L 8015:85.85.85.15:80 -L 8050:85.85.85.50:80 \
  -L 9000:localhost:9000 -L 8080:localhost:8080 -L 5601:localhost:5601 -L 8081:localhost:8081 nexus-fieldpc
# Then https://localhost:8443, http://localhost:8015, ... Ctrl-C closes the forwards.
```

## 8. Security notes (for the team)

- The GPU computers expose the **Docker API on TCP 2375 without authentication**: anyone on the robot network has root
  on them. Keep the robot network isolated (no bridging to other networks).
- NoMachine (`nxserver`, :4000) listens on all interfaces of the field computer.
- Stored credentials (router, Slack, MQTT, RabbitMQ, Portainer API key, Configurator) are in container environment
  variables and in `/srv/.bash/projects/*.credentials.bash`. The PTZ camera's RTSP login is visible in Shinobi's
  `ffmpeg` command line. **Do not copy any of them into this repository.** (Only the router, Wi-Fi and field computer
  logins are published, on purpose, in [`PASSWORDS.md`](../PASSWORDS.md).)
- ROS 1 has no authentication either (`docs/01_ros1_system_overview.md` sections 3.4 and 11).
