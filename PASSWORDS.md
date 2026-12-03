# Passwords for robot V3-6

Everything needed to set up a laptop and run the robot. **This file is public on purpose** (decided by the project
lead, 2026-12-03), so that anyone can run the robot from this repository alone. If one of them is changed on the
robot, change it here too.

| What | Login | Password | Where it is used |
|---|---|---|---|
| Robot Wi-Fi `v36` | - | `nexusv36` | operating guide A5: `nmcli dev wifi connect v36 password 'nexusv36'` (once per laptop; NetworkManager remembers it) |
| Field computer `v36-bcs` (85.85.85.10) | `nexus` | `nexus` | operating guide A3: once per laptop, to install the SSH key (`ssh-copy-id` asks for it); after that every command logs in with the key, no password |
| Robot router (Wi-Fi `v36`, 85.85.85.1) | `admin` | `iL6Tn8jcnQqBwK` | admin page in a browser on a laptop on `v36`: `https://85.85.85.1/admin/` (the router's own certificate: accept the browser warning); not needed to run the robot, only to look at or change it (`docs/05_robot_network_survey.md` section 5) |
| Sevcon wheel drives | - | see [`SEVCON_LOGIN.md`](SEVCON_LOGIN.md) | written by the original software at every start; by hand only for diagnosis |

Not needed: the PLC (Modbus TCP, no password), the PS4 bridge (uses the SSH key), the Docker container (started by
the operating guide's commands).
