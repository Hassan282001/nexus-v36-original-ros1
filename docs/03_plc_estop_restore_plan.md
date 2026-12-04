# Putting the PLC and E-stop back in control (robot V3-6), plan, 2026-12-01

## 1. What the jumpers do today

One thin red wire is pushed into the **+Vo terminal of the 24 V supply PS402-2** (Busbar 3, +24 V; photo 3). It runs
to alligator clips on **contactor coil terminals**, not on the big power studs:

| Clip on | What it is (drawing) | Normally switched by | Effect of the jumper |
|---|---|---|---|
| CR401-2A coil (photo 1-2) | E-stop contactor, Busbar 1 -> Busbar 2 "Motor Power" (sheet 401) | E-stop loop (E-stop L, E-stop R, both doors) through I/O board CH19, PLC output O:/04 | **Busbar 2 is live whenever the key is on; the E-stops do nothing** |
| CR403-2 coil (photo 1) | propulsion contactor, Busbar 2 -> drive breakers CB403-3/5/11/13 -> 4 drives (sheet 403) | PLC O:/03 = register 94, which the old software sets only after the drives have precharged (`engage_contactor` service, called by `nexus_can/.../sevcon_driver.cpp`) | **all four drives get 48 V the moment the key is turned, with no precharge** |
| wires 412-10 + 412-16 (photo 5) | coil + of steering contactor CR405-1 and lift contactor CR405-8 (sheet 405; 24 V coils, 16-28 V rated, photo 4) | I/O board CH4 / CH6, PLC registers 65 / 61 | steering and lift actuators always powered |

Still working: the **key switch** (ON contactor CR401-2 feeds Busbar 1, and PS402-2 is fed from Busbar 1), so turning
the key off removes everything. Open question: the drive-logic jumper from 2026-11-04 (alligator clip on the
drive-logic relay, I/O board CH14 / register 64) is not in the photos: still fitted or removed?

## 2. What the PLC sees (read only, 17:25)

- Serial code 60406 = robot 6, program 04.06. Key switch **Manual** (reg 2 = 1); PLC state "Enabled Manual".
- 48 V at all four drives (regs 79-82 = 1); battery bus 49.65 V, 24 V 24.33 V, 12 V 12.07 V.
- Every PLC enable is 0 (41, 44, 61, 64, 65, 94): the PLC is switching nothing; the jumper does it all.
- Stored errors: Class 3 **E_STOP_PRESSED**; Class 2 DRIVE_FR/FL/RR/RL_ON_FAIL, DRIVE_LOGIC_ON_FAIL, STEERING_ON_FAIL;
  plus two bits the V3.0 map does not name (reg 88 bit 5, reg 90 bit 7).

## 3. What the original start-up does with the PLC (teleop path, `plc.launch auto_start:=True using_amc:=False`)

1. `plc_node` connects, starts the **heartbeat** (reg 86 = 1, 6 times a second) and writes **reg 103 = 1**
   ("virtual start" = error reset) straight away (`ExternalTriggerMonitor.cpp` initialize).
2. STANDBY (`ST_Standby.cpp`): reads the stored errors. **Any error -> INTERMEDIATE.** In Manual, a **Class 3 error
   -> DISABLED** (stops), Class 2 -> accepted automatically with auto_start, Class 1 -> ignored. In Auto, any error
   -> DISABLED. Otherwise writes 49-51 = 0 (arms off), 52-54 = 0 (arm brakes applied), 61 = 0, 65 = 0, 94 = 0.
3. With auto_start it forces: compressor off, arms off, drives + steering + lift on.
4. STARTUP_MANUAL (key on Manual): **64 = 1 (drive logic)**, wait 3 s, SYNC on, then 64 again, **61 = 1 (lift)** and
   **65 = 1 (steering)** (written twice); 42 and 98 are written only to switch the compressor or lights on, which
   `auto_start` does not do; arms stay off (`ST_Startup_manual.cpp:17-56`). With the key on Auto, STARTUP also writes
   42 = 0 and 98 = 0 (`ST_Startup.cpp:15, 30`).
5. RESET_CAN: drives (login, 0x1017 = 500, 0x6083 = 500, precharge 0x5180 until ready, then the drive driver calls
   `engage_contactor` -> **94 = 1**, brake 0x6C11/2), LINAKs. Ends in ENABLED_MANUAL (Manual) or ENABLED (Auto).
6. DISABLED / SHUTDOWN: drives, steering, lift halted; 61, 65, 94 = 0, 64 = 0 (shutdown), compressor 0, arms 0;
   leaving DISABLED writes 103 = 1 again. With arms off there is no arm homing on shutdown.

All arm-side writes in this path are "off" values (49-54 = 0, 42 = 0). Nothing releases an arm brake.

## 4. What changes when the jumper comes out

| Part | With the jumper (now) | Without the jumper (PLC in control) |
|---|---|---|
| E-stop contactor CR401-2A | always closed: the E-stops do not cut motor power | opened by the E-stop loop: E-stop L / R (and the doors) cut Busbar 2 "Motor Power" |
| Drive contactor CR403-2 | closed at key-on: 48 V at the drives without precharge (precharge took 0.008 s on 2026-12-01) | closed by the PLC (register 94) only after the software has precharged the drives (`engage_contactor`) |
| Steering / lift contactors CR405-1 / CR405-8 | always on | switched by the PLC (registers 65 / 61) during STARTUP |
| Drive logic (register 64) | the 2026-11-04 clip, if it is still fitted | switched by the PLC during STARTUP |
| Stored PLC errors | E_STOP_PRESSED (Class 3) was cleared by the original start-up's reset (103 = 1) on 2026-12-01 at 19:29; the Class 2 ON_FAIL errors stay stored | expected to change once the PLC switches the power itself; read them again in R2 |
| Manual / Auto key | Manual: the PLC's own checks are relaxed ("all system safety measures are disabled", HMI label) | Auto: the PLC drops its outputs when the computer's heartbeat (86) stops: it clears bit 86.0 every 500 ms and after 4 misses DO_04 drops (V3-6 PLC program 04.07B, PROG1.txt 376-429 and 4663; the robot runs 04.06; read in the program, not tested on the robot) |
| Our ROS 2 wheel driver | works, because the jumper powers everything | has no PLC code: something must switch 64, 65, 61 and 94 first (the original `plc_node`, or PLC support added to the driver) |

## 5. Proposed next steps

**R1. Remove the jumper** (key OFF, wait 10 s). Pull the thin red wire out of the PS402-2 +Vo terminal first (that is
its live end), then unclip it at CR401-2A, CR403-2 and 412-10/412-16. Keep it, labelled, so the CAN test set-up can be
restored. Check for the 2026-11-04 drive-logic clip and remove it too. Take a photo afterwards.

**R2. Power on, no software** (key ON, PLC key Manual as now). Read the PLC registers (`plc_read.py`). Expected:
79-82 = 0 (no 48 V at the drives, CR403-2 open), E-stop statuses, stored errors. Steering/lift voltage registers
(34, 25) cannot be read on this PLC: check with a meter, or with a read-only SDO read of object 0x1000 on nodes 5-12
(`cansend canslow 6xx#4000100000000000` with xx = node in hex, 605-60C; no reply 585-58C = no power). LINAKs send no heartbeat, so their silence on
the bus says nothing. No drive heartbeats either while drive logic is off: the PLC only turns it on when told.

**R3. E-stop test, no software.** Press E-stop L, release, then E-stop R (and the doors if fitted). After each, read
registers 4, 5 and 108, and check at the cabinet whether CR401-2A clicks and the Busbar 2 voltage drops (meter on
Busbar 2 to ground). Pass: each E-stop opens CR401-2A and shows in the registers.

**R4. Manual or Auto for the first run.** Auto turns on the PLC's heartbeat check (outputs off if the computer or
software stops). How Auto behaves: the V3-6 PLC program 04.07B is on file in the project's PLC files (not in the public repository;
`MAIN_CS_V3-6_60407B`, logic as text in `PROG1.txt`; this robot runs 04.06, one minor version older): heartbeat watchdog as in the table above. A careful
first try is still needed.

**R5. Run the original system through the PLC** with `docs/02_operating_guide.md` (steps 1-7). This
time the PLC does the switching: in step 7 registers 64, 65, 61 go to 1, the drives precharge for real, then 94 = 1
and 79-82 go to 1. Then drive (step 10) and test the E-stops while the system is enabled.

**R6. Our ROS 2 wheel driver with the PLC.** Choose how the PLC gets switched for it: run the original `plc_node`
(`plc.launch`) next to it, or add the PLC writes (64, 65, 61, 94, heartbeat 86) to the driver.

**Going back to the CAN-test set-up** (our ROS 2 driver) = put the jumper back exactly as in the photos, key OFF first.
