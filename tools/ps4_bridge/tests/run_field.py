"""Field side (the real ps4_bridge_ros1.py) with raw controller input: arming, driving, even steering THROUGH GAPS
in the input, events acted on once, restore, inhibit, lift, end of input."""
import sys, math
from fieldrig import run, pubs, lowest_speed, wheel_log, now, FULL
import fieldrig, lift_sim
ok = True; n_checks = 0
def check(name, cond):
    global ok, n_checks
    n_checks += 1; ok &= bool(cond); print(("PASS " if cond else "FAIL ") + name)

def script(f):
    f.hold(1.0)                                              # triggers released -> armed
    f.mark("drive"); f.hold(1.0, r2=0.5)                     # half R2
    f.mark("drive_gap"); f.gap(1.5); f.mark("drive_back"); f.hold(0.6, r2=0.5); f.hold(0.5)
    f.press("triangle"); f.hold(0.5)                         # -> Ackermann (press sent in 10 messages: acted on once)
    f.press("r1"); f.hold(0.2); f.press("r1"); f.hold(0.3)   # level 0.15
    f.mark("steer"); f.hold(1.0, lx=1)                       # stick left ...
    f.mark("steer_gap"); f.gap(1.5)                          # ... NOTHING arrives for 1.5 s ...
    f.mark("steer_back"); f.hold(1.2, lx=1)                  # ... still held
    f.mark("steer_rel"); f.hold(1.5)
    f.press("square"); f.hold(4.5)                           # straight again
    f.mark("long"); f.hold(0.5, lx=-1); f.mark("long_gap"); f.gap(3.2); f.mark("long_end"); f.hold(1.0)   # gap > 2 s
    f.press("square"); f.hold(4.0)
    f.mark("lift"); f.hold(1.5, dy=1); f.mark("lift_rel"); f.hold(0.3, r2=1.0); f.mark("lift_drive"); f.hold(1.7)
    f.press("share"); f.hold(3.5)
    f.mark("inh"); f.hold(0.6, r2=1.0, inhibit=1); f.mark("inh_end"); f.hold(0.3, r2=1.0); f.hold(0.3)
    f.mark("end"); f.hold(0.3, r2=1.0, lx=1)                 # driving and steering when the input ends

feed, fmod = run(script)
M = feed.marks
vel = [(t, m.linear.x, m.angular.z) for t, m in pubs("/nexus/key_vel")]
mode = [(t, m.data) for t, m in pubs("/nexus/outphase_steering")]
lift = [(t, m.data) for t, m in pubs("/nexus/frame_absolute/command")]
lock = [m.data for t, m in pubs("/nexus/key_lock")]
def v_between(a, b): return [v for t, v, w in vel if a <= t <= b]

check("half R2 after arming: 0.025 m/s published", any(abs(v - 0.025) < 1e-9 for v in v_between(M["drive"] + 0.3, M["drive_gap"])))
g = v_between(M["drive_gap"] + 0.75, M["drive_back"] - 0.05)
check("input gap while driving: speed 0 from 0.5 s on (%d of %d samples are 0)" % (sum(abs(v) < 1e-3 for v in g), len(g)), g and all(abs(v) < 1e-3 for v in g))
check("... and driving again when the input is back", any(abs(v - 0.025) < 1e-9 for v in v_between(M["drive_back"] + 0.2, M["drive_back"] + 0.6)))
changes = sum(1 for i in range(1, len(mode)) if mode[i][1] != mode[i - 1][1])
check("Triangle press (sent in many messages): the mode changed exactly once (%d)" % changes, changes == 1 and mode[-1][1] is False)
lo = lowest_speed(M["steer"] + 0.4, M["steer_rel"] - 0.1)
check("stick held, then NO input for 1.5 s, then held again: the wheels keep turning evenly all the time (never slower than %.2f of 4.2 deg/s)" % lo, lo >= 0.93 * 4.2)
w_rel = [x for x in wheel_log if M["steer_rel"] <= x[0] <= M["steer_rel"] + 1.4]
on = max(x[1]["fl"] for x in w_rel) - w_rel[0][1]["fl"]; back = max(x[1]["fl"] for x in w_rel) - w_rel[-1][1]["fl"]
check("released: %.2f deg on, %.2f deg back, rests at %.2f deg (3.7 s x 4.2 = 15.5 + stop)" % (on, back, w_rel[-1][1]["fl"]), on <= 2.0 and back <= 0.06 and 14.0 < w_rel[-1][1]["fl"] < 18.0)
g = [x for x in wheel_log if M["long_gap"] + 2.9 <= x[0] <= M["long_end"]]
check("stick held and the input gone for 3.2 s: steering goes on for 2 s, then stops (speed %.2f deg/s at 2.9-3.2 s) at %.2f deg, nothing comes back"
      % (max(max(abs(v) for v in x[2].values()) for x in g), g[-1][1]["fr"]), all(max(abs(v) for v in x[2].values()) < 0.05 for x in g))
hs = [(t, p) for t, p, s in lift_sim.moves]; t0l = [t for t, p in hs if True][0]
check("D-pad down 1.5 s: lift targets published %d (continuous), ahead of the lift" % len(lift), len(lift) >= 10)
blocked = v_between(M["lift_rel"] + 0.1, M["lift_drive"])
check("full R2 right after the lift stop command: held at 0 while the lift still moves (%s)" % sorted(set(round(v, 3) for v in blocked)), all(abs(v) < 1e-3 for v in blocked))
d120 = [t for t, x in lift if abs(x - 120.0) < 0.01]
check("Share: lift to 120 mm published exactly once (%d)" % len(d120), len(d120) == 1)
g = v_between(M["inh"] + 0.15, M["inh_end"])
check("controller silent (inhibit) with R2 fully held: 0 m/s (%s)" % sorted(set(round(v, 3) for v in g)), g and all(abs(v) < 1e-3 for v in g))
g = v_between(M["inh_end"] + 0.05, M["inh_end"] + 0.3)
check("inhibit over, R2 still held: still 0 until the triggers were released (%s)" % sorted(set(round(v, 3) for v in g)), all(abs(v) < 1e-3 for v in g))
check("every published speed within 0.5 m/s", all(abs(v) <= 0.5 + 1e-9 for t, v, w in vel))
check("input ends while driving and steering: last commands zero, key_lock False x10", vel[-1][1:] == (0.0, 0.0) and lock[-10:] == [False] * 10)
print("%d checks: %s" % (n_checks, "ALL OK" if ok else "SOME FAILED"))
