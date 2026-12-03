# Field computer recovery: the full disk that stopped `v36-bcs` booting, 2026-12-01

**In short:** the field computer would not finish booting and SSH logins hung, because **one Docker container log had
filled the whole disk (657 GB)**. The log was emptied, a log size cap was installed, and the field computer now boots
normally with 566 GB free. This document records what happened, what was changed, and what to do if it happens again.

Times are the field computer's clock (UTC; Waterloo local time is 5 hours earlier). Paths starting with `/` are on
the field computer. Passwords (field computer `nexus` for `sudo`, robot Wi-Fi, router): [`PASSWORDS.md`](../PASSWORDS.md).

---

## 1. Symptoms

| Symptom | What it turned out to mean |
|---|---|
| SSH reaches the password / key step in under a second, then hangs and drops after exactly **120 s** (sshd's `LoginGraceTime`) | the login check (PAM -> `sssd`) was blocked waiting for name lookups that could never start |
| On the field computer's screen the boot stops at "A start job is running for ..." **Docker**, **snapd**, **System Security Services** (`sssd`) and **WireGuard** (WireGuard and Docker show "no limit") | every one of them was waiting, directly or indirectly, on `systemd-resolved`, which could not start on a full disk |
| Sharing internet from a laptop to the field computer did **not** help (it got an address and reached the internet, but the boot still hung; a packet capture showed no DNS lookups and no WireGuard traffic at all) | the problem was inside the field computer, not the missing internet |

## 2. Cause

- `/` (915 GB) was **100 % full, 0 bytes free**.
- Almost all of it was one file: `/var/lib/docker/containers/c1fdac11e37b.../c1fdac11e37b...-json.log`, about **657 GB**.
  - It belongs to the container **`robot-agent`**, the old company's bridge between Portainer and their EMQX cloud broker.
  - With the cloud gone, it logged an error about **5,000 times a second**.
  - Docker on this computer had **no log size limit**.
  - The file was last written on **2026-11-27 21:24**, which is presumably when the disk filled.
- With no free space, `systemd-resolved` failed. That left WireGuard (`vpn.nexusrobotics.ca`) and `sssd` waiting forever on lookups, with Docker, snapd, logind, time sync and cloud-init failing or queued behind them. 14 units were marked failed.
- For scale: Shinobi camera video is 57 GB, Docker images 84 GB, all other container logs together about 6 GB.

## 3. How it was fixed

| # | Step | Status |
|---|---|---|
| 1 | One boot with the stuck services masked, to get a working SSH login (GRUB menu: press **Esc once** after the AAEON logo, `e` on Ubuntu, add to the end of the `linux` line, then **Ctrl+X**). This lasts one boot only and changes nothing. Line: `systemd.mask=wg-quick@.service systemd.mask=wg-quick@wg0.service systemd.mask=docker.service systemd.mask=sssd.service` | ✅ done |
| 2 | Saved the last 100 MB of the log to `/home/nexus/c1-container-log-tail.log`, then **truncated the log to 0** (`truncate -s 0`). No image, container, volume, code or recording was touched. Result: **566 GB free** | ✅ done |
| 3 | Installed a log cap (section 4) | ✅ done |
| 4 | Normal reboot, no GRUB edits | ✅ done: boots, SSH login in 0.7 s |

## 4. What now stops it happening again

| File on the field computer | What it does |
|---|---|
| `/etc/docker/daemon.json` | `json-file` logs capped at **100 MB x 3** per container. **Only applies to containers created after the change**: the 25 existing containers still show `LogConfig` without limits until they are recreated |
| `/etc/logrotate.d/docker-containers` | rotates any container log over **500 MB**, keeps 2 compressed copies. This is what protects the disk today |
| `/etc/cron.hourly/logrotate-docker` | runs that rule every hour instead of once a day (at the old rate a day of errors was about 130 GB) |

Staged copies of the three files are in `/home/nexus/log-cap-config/`. `robot-agent` itself now logs about one line
every 5 s (`Error = NetworkTimeout`), so the rotation rule has very little to do.

Check now and then (read-only):
```bash
ssh -t nexus-fieldpc-wifi 'df -h /; sudo du -sh /var/lib/docker/containers 2>/dev/null; ls -laS /var/lib/docker/containers/*/*-json.log 2>/dev/null | head -3'
# Free space, total container log size, and the three biggest container logs. The du/ls lines need sudo (password: nexus).
```

## 5. State of the field computer after the fix (checked 2026-12-01, about 16:30-17:30)

| Check | Result |
|---|---|
| Disk `/` | 303 GB used, **566 GB free** (35 %) |
| `systemctl is-system-running` | `degraded` |
| Failed units | `wg-quick@wg0` (WireGuard: its server `vpn.nexusrobotics.ca` no longer exists) and `sssd-nss.socket`, `sssd-pam-priv.socket`, `sssd-ssh.socket` (a harmless `sssd` misconfiguration: the responders are listed in `services=` **and** socket-activated). Before: 14 failed units |
| `sssd` | active; its LDAP back end is "offline" (server unreachable) but logins work |
| Docker | 26.0.0, active, all 25 containers up (several restart-looping because the cloud is gone: `docs/05_robot_network_survey.md` section 3) |

Still enabled and failing every few seconds (nothing was disabled, because that is a change): WireGuard, 8 `autossh`
tunnels, Tailscale (logged out), and the cloud containers. Proposal in `docs/05_robot_network_survey.md` section 6.

## 6. If it happens again

1. **Symptom check:** SSH hangs 120 s after the key/password, or the boot stops on Docker / snapd / `sssd` / WireGuard.
2. **Get in:** one boot with the line from section 3 step 1 (GRUB). If Esc lands on a `grub>` prompt instead of the
   menu, type `normal` and press Enter, or reboot and press Esc once a little earlier or later. If the boot hangs on "stop jobs" at
   shutdown: Ctrl+Alt+Del seven times within 2 s.
3. **Find the space:**
   ```bash
   df -h /
   sudo du -xh --max-depth=3 /var/lib/docker /srv /home 2>/dev/null | sort -rh | head -20
   sudo ls -laS /var/lib/docker/containers/*/*-json.log | head -5
   ```
4. **Empty a runaway container log** (keeps its last 100 MB; replace `<id>` with the container's full ID from the path):
   ```bash
   d=/var/lib/docker/containers/<id>
   sudo sh -c "grep -o '\"Name\":\"[^\"]*\"' $d/config.v2.json | head -1; tail -c 100M $d/*-json.log > /home/nexus/<id>-tail.log && truncate -s 0 $d/*-json.log; df -h /"
   ```
   Never delete the file or the container directory itself, and never `docker system prune` (the images may be the only
   copies left: the old image registry is gone).
5. Reboot normally.

## 7. Lessons for working on the robot network

- **The field computer must have only one interface on 85.85.85.0/24** (`eno1`, .10). While a laptop's internet sharing
  (Windows ICS) gave its cable port `enp1s0` an 85.85.85.x address, the kernel sent robot traffic down the laptop
  cable: Shinobi lost the PTZ camera and `watchdog-battery` lost the PLC (about 16:50-17:02). The fix was turning ICS
  off and `sudo ip -4 addr flush dev enp1s0`. The direct-cable set-up in `docs/02_operating_guide.md` (part A4, link-local
  only) does not have this problem.
- The SSH stall can also come from the **laptop offering a key the server never answers** (seen before the fix).
  `IdentitiesOnly yes` with one key, as in `docs/02_operating_guide.md` part A2, avoids it.

## 8. Changes made to the field computer on 2026-12-01 (by this recovery)

- `robot-agent` container log truncated (tail kept in `/home/nexus/c1-container-log-tail.log`).
- `/etc/docker/daemon.json`, `/etc/logrotate.d/docker-containers`, `/etc/cron.hourly/logrotate-docker` installed;
  copies in `/home/nexus/log-cap-config/`.
- Two SSH public keys appended to `/home/nexus/.ssh/authorized_keys`, one of them labelled `nexus-robot-claude`.
  Remove the lines when no longer needed.
- Robot-network cable moved from `enp2s0` to `eno1`, so the field computer is at its configured 85.85.85.10.
- IPv4 address on `enp1s0` flushed (temporary; gone at the next DHCP lease or reboot).
- Router: the `v36` Wi-Fi password was changed (the current one is in [`PASSWORDS.md`](../PASSWORDS.md)).

Nothing else was started, stopped, removed or reconfigured. A full backup of the field computer's disk (about 300 GB,
`tar` over SSH to an external drive) was prepared but **has not been taken yet**.
