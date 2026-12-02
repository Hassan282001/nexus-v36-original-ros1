# Sevcon drive login

> The login value of the robot's Sevcon Gen4 wheel drives (supplier: Heinzmann). Logging in allows writing drive
> settings. Reading objects needs no login (general Sevcon behaviour, not something this code relies on).

## The value

| Item | Value | Where it comes from |
|---|---|---|
| **Password** | **19423** decimal = **0x4BDF** | original code `robot_bcs/src/nexus_can/application/src/motor_nodes/sevcon_node.cpp:28`; also in the config file `wheel_system.yaml` (`sevcon_password`) of our ROS 2 wheel driver (separate repository) |
| Written to | object **0x5000 sub 2** "Password (16 bit)", UNSIGNED16, write-only | `sevcon_node.cpp:29`; Sevcon EDS `robot_bcs/src/nexus_can/eds/SevconEDS.eds` |
| Check | object **0x5000 sub 1** "Access level indication" (0-5); **4** = logged in | `sevcon_node.cpp:24-25, 30-31` |
| User ID | 0x5000 sub 3 is **not** written by the original code | `sevcon_node.cpp:22-32` |

## How the original software uses it
`SEVCONNode::login()` (`sevcon_node.cpp:22-32`): read 0x5000/1; if it is already 4, return; otherwise write the
password to 0x5000/2 and read 0x5000/1 again (`assert` that it is 4). It runs at the very start of the Sevcon "start"
step, before the heartbeat and NMT start. On a failed login there is no retry or message.

## CAN frames (node n = 1-4: front-right, front-left, back-left, back-right; `canslow` / `can0` at 500 kbit/s)
```
60n#4000500100000000   read 0x5000/1 (access level)
58n#4F005001xx000000   reply: xx = level. If 04: already logged in, stop here
60n#2B005002DF4B0000   write 0x5000/2 = 0x4BDF (19423), little-endian, 2-byte expedited SDO
58n#6000500200000000   accepted (a reply starting with 80 = refused; bytes 4-7 = SDO abort code)
60n#4000500100000000   read the level again
58n#4F00500104000000   level 04 = logged in
```
With can-utils, node 1 (with the robot software stopped):
```bash
cansend canslow 601#4000500100000000     # read level (watch the reply with: candump canslow,581:7FF)
cansend canslow 601#2B005002DF4B0000   # log in
```

## Things to know
- The login is **lost at every power cycle or NMT reset**; log in again afterwards. The original software and our
  ROS 2 driver both log in at start.
- Level 4 is the highest level for customers (5 is the manufacturer's), and logins are recorded in the drive's event
  log: both from Sevcon's general documentation, not checked on these drives.
- Generic CANopen tools can **lock themselves out** of a Sevcon (they reset nodes, remap PDOs, write 0x6060/0x1016);
  the original software did none of that.
- If the level stays below 4 after the login frame, the drive may need a user ID (0x5000/3) or another password:
  contact Heinzmann.
