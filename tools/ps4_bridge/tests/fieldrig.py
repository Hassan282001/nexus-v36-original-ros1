"""Runs the REAL field script (ps4_bridge_ros1.py) with stand-ins: ROS (stub/rospy.py), the lift (stub/lift_sim.py)
and four steering actuators like the robot's (4.2 deg/s, braking when the target is within 0.7 deg, speeds scaled
like the original steering controller, a new position reported only 4 times a second)."""
import os, sys, threading, time, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "stub")); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import rospy, lift_sim, bcmodel as bc
from std_msgs.msg import Float64
REL, FULL = -32767, 32767
B = dict(cross=0, circle=1, triangle=2, square=3, l1=4, r1=5, share=8, ps=10)

class Actuator:
    def __init__(self): self.pos = 0.0; self.v = 0.0; self.vmax = 4.2
    def step(self, target, dt):
        for _ in range(5):
            rem = target - self.pos; h = dt / 5
            want = 0.0 if abs(rem) < 0.03 else math.copysign(min(self.vmax, max(0.25, abs(rem) / 0.7 * self.vmax)), rem)
            self.v += max(-40 * h, min(40 * h, want - self.v)); self.pos += self.v * h

act = {k: Actuator() for k in ("fr", "fl", "bl", "br")}
wheel_log = []          # (time, {wheel: pos}, {wheel: speed}, published v, published w, mode)
T0 = time.monotonic()
def now(): return time.monotonic() - T0

def _steer_sim(radius):
    rep = {k: (0.0, 0.0) for k in act}
    while True:
        kv = [m for t, tp, m in rospy.PUBS[-80:] if tp == "/nexus/key_vel"]
        op = [m for t, tp, m in rospy.PUBS[-80:] if tp == "/nexus/outphase_steering"]
        t = now()
        if kv and op:
            mode = "C" if op[-1].data else "A"
            A = bc.wheels(kv[-1].linear.x, kv[-1].angular.z, mode, radius)[0]
            diff = {k: abs(A[k] - act[k].pos) for k in act}; big = max(diff.values())
            for k in act:
                act[k].vmax = 4.2 * (diff[k] / big if big > 0.05 else 1.0)
                act[k].step(A[k], 0.05)
            wheel_log.append((t, {k: a.pos for k, a in act.items()}, {k: a.v for k, a in act.items()},
                              kv[-1].linear.x, kv[-1].angular.z, mode))
        for k in act:
            if t - rep[k][1] >= 0.25 and abs(act[k].pos - rep[k][0]) > 0.02:
                rep[k] = (act[k].pos, t)
            cb = rospy.SUBS.get("/nexus/%s_r/feedback" % k)
            if cb: cb(Float64(math.radians(rep[k][0])))
        time.sleep(0.05)

class Feed:
    """Writes input lines to the field script's stdin. hold(...) keeps sending one state for some seconds;
    gap(s) sends nothing; press(name) adds a button press (sent with the following messages, acted on once)."""
    def __init__(self, wf): self.wf = wf; self.seq = 0; self.ev = []; self.ev_id = 0; self.marks = {}
    def mark(self, name): self.marks[name] = now()
    def press(self, name):
        self.ev_id += 1; self.ev = (self.ev + [(self.ev_id, B[name])])[-8:]
    def hold(self, secs, lx=0.0, r2=0.0, l2=0.0, dy=0, held=(), inhibit=0, restore="-"):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            self.seq += 1
            self.wf.write("i %d %d %d %d %d %d %d %s %s\n" % (
                self.seq, int(-lx * FULL), int(REL + l2 * 65534), int(REL + r2 * 65534), dy * FULL,
                sum(1 << B[h] for h in held), inhibit, restore,
                ",".join("%d:%d" % e for e in self.ev) if self.ev else "-"))
            time.sleep(0.05)
    def gap(self, secs): time.sleep(secs)

def run(script, args=(), radius=4.95, lift_start=200.0):
    """script(feed) runs in a thread and ends by closing the input (or pressing PS)."""
    global T0
    lift_sim.pos = lift_start; lift_sim.target = lift_start
    r, w = os.pipe(); rf = os.fdopen(r); wf = os.fdopen(w, "w", buffering=1)
    sys.stdin = rf; sys.argv = ["x", "--cs-min-radius", str(radius)] + list(args)
    import ps4_bridge_ros1 as f
    feed = Feed(wf); T0 = time.monotonic()
    threading.Thread(target=_steer_sim, args=(radius,), daemon=True).start()
    def go():
        script(feed)
        try: wf.close()
        except OSError: pass
    threading.Thread(target=go, daemon=True).start()
    f.main()
    return feed, f

def pubs(topic):
    return [(t - T0, m) for t, tp, m in rospy.PUBS if tp == topic]

def lowest_speed(t0, t1):
    """lowest speed of the fastest actuator between t0 and t1 (deg/s)"""
    sp = [max(abs(v) for v in x[2].values()) for x in wheel_log if t0 <= x[0] <= t1]
    return min(sp) if sp else None
