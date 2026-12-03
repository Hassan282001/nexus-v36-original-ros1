#!/usr/bin/env python3
"""Field-computer side of the PS4 bridge (ROS 1 Noetic, runs INSIDE the bcs container, from /tmp, next to a copy
of ps4_to_fieldpc.py whose control logic it uses).

THE CONTROL RUNS HERE, beside the robot. The laptop sends only what the operator's hands do (stick, triggers,
D-pad, button presses), 20 times a second; this script turns that into commands with ps4_to_fieldpc.Bridge and
the wheel angles and lift heights it measures itself, and publishes, without any change to the original (BCS)
code:
  /nexus/key_vel                 geometry_msgs/Twist 20 Hz (twist_mux input "keyboard", priority 100, timeout 0.5 s)
  /nexus/key_lock                std_msgs/Bool True  10 Hz (False x10 at the end, like the original keyboard teleop)
  /nexus/outphase_steering       std_msgs/Bool       10 Hz: True = counter-steer (out-of-phase, angular = yaw rate),
                                                     False = Ackermann (in-phase, angular = steering angle in rad)
  /nexus/frame_absolute/command  std_msgs/Float64    lift target in mm; bcs_can's frame controller sends it to
                                                     all four lift actuators (nodes 9-12)
Subscribes (read only) /nexus/node_9..12/feedback/mm (measured lift positions, 20 Hz) and
/nexus/{fr,fl,bl,br}_r/feedback (measured wheel steering angles in rad, 20 Hz).

Why here: a steering or lift motion is smooth only if its target is renewed all the time. When the laptop made
the targets, every gap in the Wi-Fi left the actuator with an old target: it reached it, stopped, and went on
when the next one got through (CAN 2026-12-02 23:20:11-18: new steering targets only every 1.2-1.9 s although 20 a
second were sent; 86 of about 200 commands arrived). Now a gap changes nothing as long as the last thing heard
was "stick held".

Input, two ways at the same time, the newest sequence number wins:
  - stdin (the SSH stream): lines "i <seq> <lx> <l2> <r2> <dpad> <held> <inhibit> <restore> <events>". End of
    input = the laptop side is gone: stop and exit.
  - UDP datagrams "i <token> <seq> ..." on --udp-port, accepted only with the --token of this session. A lost
    datagram is replaced by the next one 50 ms later; the SSH stream (TCP) can stall for seconds on a weak Wi-Fi.
  lx, l2, r2, dpad = raw axis values; held = bit mask of buttons held; inhibit 1 = controller silent or lost;
  restore = drive mode and speed level to start with after a reconnect ("-" = none); events = "id:button,..."
  = the last button presses, each acted on once.
Ten times a second a status goes back to the sender (and once a second as "[field] hb ..." on SSH):
  "s <token> <seq> <age ms> <late episodes> <mode> <level> <spin> <armed> <stopped> <target> <wheel> <flags>
   <fr> <fl> <bl> <br> <lift> <4 ages>": state of the control, target and estimated inner wheel angle and the
  measured wheel angles (0.0001 rad), lift height (0.1 mm), ms since each wheel angle last changed; x = unknown.

When input stops arriving:
  - after 0.5 s: triggers and D-pad count as released (speed 0, lift stopped). The steering angle is kept.
  - a held stick counts as held for up to 2 s (so a gap does not interrupt a steering motion), then as released.
  - end of input (laptop side quit, SSH or Wi-Fi lost): zeros for 1 s, key_lock False, exit.
Behind it, twist_mux drops key_vel after 0.5 s and the base controller zeroes after 1 s without commands.
Caps on what is published: 0.5 m/s; counter-steer 0.30 rad/s; Ackermann angle 0.33 rad; lift 120-340 mm (the CAN
node refuses < 120). While the lift moves, every command that would move the robot is replaced by zero.
Lift: while the D-pad is held the target is kept 30 mm ahead (renewed every 0.1 s), so the lift runs
continuously at the actuators' own speed. On release the stop target is put where the lift can stop without
coming back: position now (last reading + speed x age of the reading) + 11.5 mm x speed / 38 mm/s + 2.5 mm, the
speed never taken lower than the time driven implies. "Up" = smaller mm; --lift-invert swaps it.
Written 2026-12-01; extended 2026-12-02 (modes, lift, UDP path, measured angles; control moved here).
"""
import argparse
import math
import os
import socket
import sys
import threading
import time

sys.stderr.write("[field] %s starting (Python %d.%d)\n" % (time.strftime("%H:%M:%S"), *sys.version_info[:2]))
sys.stderr.flush()
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ps4_to_fieldpc as logic  # noqa: E402  the control logic (class Bridge), same file as on the laptop
import rospy  # noqa: E402  (after the first message, so a start is visible even if ROS hangs)
from geometry_msgs.msg import Twist  # noqa: E402
from std_msgs.msg import Bool, Float64  # noqa: E402

VMAX, WMAX_CS, ANGLE_MAX_ACK = 0.5, 0.30, 0.33
STALE_DRIVE = 0.5        # s without input: triggers and D-pad released (= the original twist_mux timeout)
STALE_STICK = 2.0        # s without input: a held stick still counts as held (steering motions ride out a gap)
LIFT_MIN, LIFT_MAX, LIFT_DEFAULT = 120.0, 340.0, 120.0
LIFT_LEAD, LIFT_RESEND_S = 30.0, 0.1
# Stop target (see the text above). Numbers from the CAN recordings of 2026-12-02: the lift runs 38-40 mm/s; at
# full speed it came to rest 11-14.5 mm past the height this script had last read (the spread is the age of the
# reading), so 11.5 mm past its real position; a 0.3 s tap moved it 7 mm in all.
LIFT_V_FULL, LIFT_ACCEL = 40.0, 100.0         # mm/s, mm/s2: speed assumed from the time driven
LIFT_STOP_BASE, LIFT_STOP_MARGIN = 11.5, 2.5  # mm at 38 mm/s, mm
LIFT_DONE_MM, LIFT_STILL_S, LIFT_TIMEOUT_S = 2.0, 1.0, 25.0
MOVE_EPS = 2e-4          # |v| (or |w| when spinning) above this moves the robot; the hold values are below
REL = -32767

inp = {"lx": 0, "l2": REL, "r2": REL, "dy": 0, "held": 0, "inhibit": False, "restore": "-", "events": [],
       "t": 0.0, "eof": False, "n": 0, "n_udp": 0, "seq": -1, "addr": None}
lift_fb = {}             # node -> (mm, time received)
steer_fb = {}            # "fr" / "fl" / "bl" / "br" -> (rad, time received, time the value last changed)
lift_hist = []           # (time received, mean height): one entry per new reading, for the lift speed
lock = threading.Lock()


def accept(parts, via="T", addr=None):
    """One input message from either way in: parts = [seq, lx, l2, r2, dpad, held, inhibit, restore, events].
    An older or repeated one is dropped (the same message comes by both ways)."""
    try:
        seq = int(parts[0])
        lx, l2, r2, dy, held = (int(x) for x in parts[1:6])
        inhibit = parts[6] == "1"
        restore = parts[7]
        events = []
        if parts[8] != "-":
            for item in parts[8].split(","):
                eid, btn = item.split(":")
                events.append((int(eid), int(btn)))
    except (ValueError, IndexError):
        return
    with lock:
        if addr is not None:
            inp["addr"] = addr
        if seq <= inp["seq"]:
            return
        inp.update(seq=seq, lx=max(-32767, min(32767, lx)), l2=max(-32767, min(32767, l2)),
                   r2=max(-32767, min(32767, r2)), dy=max(-32767, min(32767, dy)), held=held, inhibit=inhibit,
                   restore=restore, events=events, t=time.monotonic(), n=inp["n"] + 1)
        if via == "U":
            inp["n_udp"] += 1


def reader():
    for line in sys.stdin:
        parts = line.split()
        if parts and parts[0] == "i":
            accept(parts[1:], "T")
    with lock:
        inp["eof"] = True


def udp_reader(sock, token):
    while True:
        try:
            data, addr = sock.recvfrom(512)
        except OSError:
            return
        parts = data.decode("ascii", "replace").split()
        if len(parts) >= 11 and parts[0] == "i" and parts[1] == token:
            accept(parts[2:], "U", addr)


def open_udp(port):
    """One socket for IPv4 and IPv6 (the direct cable uses an IPv6 link-local address) if possible."""
    try:
        s = socket.socket(socket.AF_INET6, socket.SOCK_DGRAM)
        s.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
        s.bind(("::", port))
        return s
    except OSError:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("0.0.0.0", port))
        return s


def fb_cb(node):
    def cb(msg):
        with lock:
            lift_fb[node] = (msg.data, time.monotonic())
    return cb


def steer_cb(wheel):
    def cb(msg):
        now = time.monotonic()
        with lock:
            old = steer_fb.get(wheel)
            # the topic repeats the last actuator report 20 times a second; the actuators themselves report a
            # new position only about 4 times a second, so the time of the last CHANGE says how old it is
            changed = now if (old is None or abs(msg.data - old[0]) > 2e-4) else old[2]
            steer_fb[wheel] = (msg.data, now, changed)
    return cb


def steer_measured():
    """((fr, fl, bl, br) in rad, (s since each last changed)) or (None, None) if any is missing or stale."""
    now = time.monotonic()
    with lock:
        vals = [steer_fb.get(k) for k in ("fr", "fl", "bl", "br")]
    if any(x is None or now - x[1] > 0.5 or not math.isfinite(x[0]) for x in vals):
        return None, None
    return tuple(x[0] for x in vals), tuple(now - x[2] for x in vals)


def measured_text(height):
    """ "<fr> <fl> <bl> <br> <lift> <age fr> <age fl> <age bl> <age br>" for the status: wheel angles in
    0.0001 rad, lift in 0.1 mm, x = unknown; ages = ms since each wheel angle last changed (at most 999)."""
    ang, ages = steer_measured()
    out = ["x"] * 4 if ang is None else ["%d" % round(a * 1e4) for a in ang]
    out.append("x" if height is None else "%d" % round(height * 10))
    out += ["999"] * 4 if ages is None else ["%d" % min(999, 1000 * a) for a in ages]
    return " ".join(out)


def lift_now():
    """(mean of the four lift positions, mean time they were received), or (None, None) if any is missing or
    older than 1 s."""
    with lock:
        vals = [lift_fb.get(n) for n in (9, 10, 11, 12)]
    if any(x is None or time.monotonic() - x[1] > 1.0 for x in vals):
        return None, None
    return sum(x[0] for x in vals) / 4.0, sum(x[1] for x in vals) / 4.0


def lift_speed():
    """mm/s from the readings of the last 0.35-0.8 s (0 if unknown)."""
    if len(lift_hist) < 2:
        return 0.0
    t1, h1 = lift_hist[-1]
    old = [x for x in lift_hist if 0.35 <= t1 - x[0] <= 0.8]
    if not old:
        old = [x for x in lift_hist[:-1] if t1 - x[0] <= 0.8]
        if not old:
            return 0.0
        t0, h0 = old[0]
    else:
        t0, h0 = old[-1]
    return (h1 - h0) / (t1 - t0) if t1 - t0 > 0.05 else 0.0


def lift_stop_target(height, t_rx, direction, driven_s, now):
    """Where to send the lift so that it stops without coming back; also returns the speed used."""
    measured = max(0.0, lift_speed() * direction)
    assumed = min(LIFT_V_FULL, LIFT_ACCEL * max(0.0, driven_s))
    v = min(50.0, max(measured, assumed))
    here = height + direction * v * min(0.3, max(0.0, now - t_rx))      # the reading is a little old
    return here + direction * (LIFT_STOP_BASE * v / 38.0 + LIFT_STOP_MARGIN), v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lift-invert", action="store_true", help="lift up = larger mm instead of smaller")
    ap.add_argument("--udp-port", type=int, default=0, help="also take input as UDP datagrams on this port")
    ap.add_argument("--token", default="", help="session word every UDP datagram must carry")
    ap.add_argument("--max-speed", type=float, default=0.5, help="highest speed level, m/s")
    ap.add_argument("--cs-min-radius", type=float, default=logic.CS_MIN_RADIUS_DEFAULT,
                    help="counter-steer smallest radius = the base controller's min_curvature_radius")
    a = ap.parse_args()
    up_sign = 1.0 if a.lift_invert else -1.0

    def log(text):
        sys.stderr.write("[field] %s %s\n" % (time.strftime("%H:%M:%S"), text))
        sys.stderr.flush()

    br = logic.Bridge(a.max_speed, log, max(a.cs_min_radius, logic.CS_MIN_RADIUS_LOWEST))
    rospy.init_node("ps4_bridge", anonymous=False, disable_signals=True)
    pub_vel = rospy.Publisher("/nexus/key_vel", Twist, queue_size=1)
    pub_lock = rospy.Publisher("/nexus/key_lock", Bool, queue_size=1)
    pub_out = rospy.Publisher("/nexus/outphase_steering", Bool, queue_size=1)
    pub_lift = rospy.Publisher("/nexus/frame_absolute/command", Float64, queue_size=1)
    for n in (9, 10, 11, 12):
        rospy.Subscriber("/nexus/node_%d/feedback/mm" % n, Float64, fb_cb(n))
    for wheel in ("fr", "fl", "bl", "br"):
        rospy.Subscriber("/nexus/%s_r/feedback" % wheel, Float64, steer_cb(wheel))
    threading.Thread(target=reader, daemon=True).start()
    udp = None
    if a.udp_port and a.token:
        try:
            udp = open_udp(a.udp_port)
            threading.Thread(target=udp_reader, args=(udp, a.token), daemon=True).start()
        except OSError as exc:
            log("UDP port %d not opened (%s): input by SSH only" % (a.udp_port, exc))
            udp = None
    rate = rospy.Rate(20)
    n = 0
    last = None
    last_mode_pub = None
    lift = {"target": None, "busy_since": None, "dir": 0.0, "sent": 0.0, "still_h": None, "still_t": 0.0,
            "start": 0.0}
    last_lift_print = None
    stale_logged = False
    stale_since = 0.0
    stale_count = 0
    last_h = None
    applied = 0              # id of the last button press acted on
    restored = False
    was_inhibit = False
    warned = set()
    log("ps4_bridge running (control here; caps %.2f m/s, %.2f rad/s, angle %.2f rad; lift %g-%g mm, up = %s mm; "
        "counter-steer radius >= %.2f m; %s)"
        % (VMAX, WMAX_CS, ANGLE_MAX_ACK, LIFT_MIN, LIFT_MAX, "smaller" if up_sign < 0 else "larger",
           max(a.cs_min_radius, logic.CS_MIN_RADIUS_LOWEST), "UDP port %d open" % a.udp_port if udp else "SSH input only"))

    def lift_send(target, why, height):
        target = max(LIFT_MIN, min(LIFT_MAX, target))
        lift["target"] = target
        lift["busy_since"] = lift["sent"] = time.monotonic()
        lift["still_h"] = None
        pub_lift.publish(Float64(target))
        if why:
            log("lift: %s -> target %.0f mm (now %.1f mm)" % (why, target, height))

    def lift_stop(height, t_rx):
        if lift["dir"] != 0.0:
            if height is not None:
                t_now = time.monotonic()
                target, v = lift_stop_target(height, t_rx, lift["dir"], t_now - lift["start"], t_now)
                lift_send(target, "STOP (%.0f mm/s, reading %.0f ms old)" % (v, 1000 * (t_now - t_rx)), height)
            else:
                log("lift: no position feedback, cannot send a stop (it ends at most 30 mm further)")
            lift["dir"] = 0.0

    try:
        while not rospy.is_shutdown():
            with lock:
                lx, l2, r2, dy, held_mask = inp["lx"], inp["l2"], inp["r2"], inp["dy"], inp["held"]
                inhibit, restore, ev, t, eof = inp["inhibit"], inp["restore"], list(inp["events"]), inp["t"], inp["eof"]
                n_acc, n_udp, seq, addr = inp["n"], inp["n_udp"], inp["seq"], inp["addr"]
            if eof:
                log("input ended: stopping")
                break
            now = time.monotonic()
            age = now - t if t > 0 else 1e9
            if age > STALE_DRIVE:                    # nothing heard: hands off the triggers and the D-pad ...
                l2 = r2 = REL
                dy = held_mask = 0
                if age > STALE_STICK:                # ... and after 2 s off the stick too
                    lx = 0
                if not stale_logged and t > 0:
                    log("input late (Wi-Fi?): speed 0, steering goes on for up to %.0f s if the stick was held"
                        % STALE_STICK)
                    stale_logged, stale_since = True, t
                    stale_count += 1
            elif stale_logged:
                log("input back after %.1f s" % (now - stale_since))
                stale_logged = False
            pressed = set()
            for eid, btn in sorted(ev):
                if eid > applied:
                    applied = eid
                    pressed.add(btn)
            if restore != "-" and not restored and t > 0:
                restored = True
                try:
                    br.mode = "A" if restore[0] == "A" else "C"
                    br.level_i = max(0, min(len(br.levels) - 1, int(restore[1:])))
                    log("restored after the reconnect: mode %s, speed level %.2f m/s"
                        % (br.mode_name(), br.levels[br.level_i]))
                except (ValueError, IndexError):
                    pass
            stop_all = inhibit or t == 0             # controller silent / lost, or nothing received yet
            if stop_all and not was_inhibit and t > 0:
                br.disarm()
                log("controller silent or lost: stopped until it sends again")
            was_inhibit = stop_all
            br.inhibit = stop_all
            br.meas, br.meas_age = steer_measured()
            axes = {} if t == 0 else {logic.A_LX: lx, logic.A_L2: l2, logic.A_R2: r2, logic.A_DPAD_Y: dy}
            buttons = {b: 1 for b in range(16) if held_mask >> b & 1}
            out = br.step(axes, buttons, 0.05, pressed)
            if out is None:                          # PS button
                break
            v, w, mode, lift_cmd = out
            v = max(-VMAX, min(VMAX, v))
            cap = ANGLE_MAX_ACK if mode == "A" else WMAX_CS
            w = max(-cap, min(cap, w))
            held = lift_cmd if lift_cmd in ("U", "D") else "-"
            events = ["R"] if lift_cmd == "R" else []

            # lift: continuous while held (target kept ahead), stop on release; R = default height
            height, t_rx = lift_now()
            if height is not None and (last_h is None or abs(height - last_h) > 0.02):
                lift_hist.append((t_rx, height))
                del lift_hist[:-40]
                last_h = height
            want = 0.0 if held == "-" else (up_sign if held == "U" else -up_sign)
            if "R" in events:
                lift["dir"] = 0.0
                if height is None:
                    log("lift: no position feedback from nodes 9-12, reset ignored")
                else:
                    lift_send(LIFT_DEFAULT, "DEFAULT", height)
            elif want != lift["dir"]:
                lift_stop(height, t_rx)
                if want != 0.0:
                    if height is None:
                        if "nofb" not in warned:
                            log("lift: no position feedback from nodes 9-12, not moved")
                            warned.add("nofb")
                    else:
                        lift["dir"] = want
                        lift["start"] = time.monotonic()
                        lift_send(height + want * LIFT_LEAD, "UP" if held == "U" else "DOWN", height)
            elif want != 0.0 and height is not None and now - lift["sent"] >= LIFT_RESEND_S:
                new = max(LIFT_MIN, min(LIFT_MAX, height + want * LIFT_LEAD))
                if abs(new - lift["target"]) > 0.5:
                    lift_send(new, None, height)
                elif abs(new - height) < 1.0 and "limit%g" % want not in warned:
                    log("lift: at the %s limit (%.0f mm)" % ("upper" if held == "U" else "lower", height))
                    warned.add("limit%g" % want)
            if want == 0.0:
                warned.discard("limit1")
                warned.discard("limit-1")

            lift_busy = lift["dir"] != 0.0
            if not lift_busy and lift["busy_since"] is not None:
                if height is not None and (lift["still_h"] is None or abs(height - lift["still_h"]) > 0.3):
                    lift["still_h"], lift["still_t"] = height, now
                done = height is not None and abs(height - lift["target"]) <= LIFT_DONE_MM
                still = (now - lift["busy_since"] > 1.5 and now - lift["still_t"] > LIFT_STILL_S)
                if done or still:
                    log("lift: stopped at %s" % ("?" if height is None else "%.1f mm" % height))
                    lift["busy_since"] = None
                elif now - lift["busy_since"] > LIFT_TIMEOUT_S:
                    log("lift: target %.0f mm not reached after %.0f s (now %s)" % (
                        lift["target"], LIFT_TIMEOUT_S, "?" if height is None else "%.1f mm" % height))
                    lift["busy_since"] = None
                else:
                    lift_busy = True
            moves = abs(v) > MOVE_EPS or (mode == "C" and abs(v) <= MOVE_EPS and abs(w) > MOVE_EPS)
            if lift_busy and moves:
                v = w = 0.0
                if last_lift_print is None or time.monotonic() - last_lift_print > 1.0:
                    log("lift moving: driving held at zero")
                    last_lift_print = time.monotonic()

            if t > 0:                    # nothing is published before the first input (and its restore) is in
                if n % 2 == 0 or mode != last_mode_pub:  # mode first, so a new command meets the right mode
                    pub_out.publish(Bool(mode == "C"))
                    last_mode_pub = mode
                if n % 2 == 0:
                    pub_lock.publish(Bool(True))
                msg = Twist()
                msg.linear.x, msg.angular.z = v, w
                pub_vel.publish(msg)
            cur = (round(v, 3), round(w, 3), mode)
            if cur != last:
                log("key_vel v=%+.4f %s=%+.4f mode %s, %s" % (
                    v, "angle" if mode == "A" else "w", w, "Ackermann" if mode == "A" else "counter-steer",
                    br.steer_text()))
                last = cur
            n += 1
            age_ms = int(1000 * age) if t > 0 else 99999
            waiting = br.wait_kind == "swap" and br.t < br.wait_until
            flags = (1 if br.hidden else 0) | (2 if waiting else 0) | (4 if br.axle < 0 else 0) | (8 if lift_busy else 0)
            state = "%d %d %d %s %d %d %d %d %d %d %d %s" % (
                seq, age_ms, stale_count, br.mode, br.level_i, br.spin, br.armed, br.stopped,
                round(br.angle * 1e4), round(br.est * 1e4), flags, measured_text(height))
            if udp is not None and addr is not None and n % 2 == 0:          # 10 times a second, to the sender
                try:
                    udp.sendto(("s %s %s" % (a.token, state)).encode(), addr)
                except OSError:
                    pass
            if n % 20 == 0:          # once a second: a sign of life for the laptop side (not shown there)
                sys.stderr.write("[field] hb %s %d %d\n" % (state, n_acc, n_udp))
                sys.stderr.flush()
            rate.sleep()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            lift_stop(*lift_now())
        except Exception:
            pass
        for _ in range(20):
            pub_vel.publish(Twist())
            time.sleep(0.05)
        for _ in range(10):
            pub_lock.publish(Bool(False))
            time.sleep(0.1)
        if udp is not None:
            udp.close()
        log("ps4_bridge ended")


if __name__ == "__main__":
    main()
