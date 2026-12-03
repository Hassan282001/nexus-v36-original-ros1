# the REAL field script with stand-ins for ROS, the lift and the four steering actuators
import sys, os, time, threading, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "stub")); sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, os.path.join(HERE, "..", ".."))
import rospy, lift_sim, bcmodel as bc
from std_msgs.msg import Float64
lift_sim.pos = 200.0; lift_sim.target = 200.0
# four steering actuators like the robot's: ~4.2 deg/s, braking when the target is within ~0.7 deg, speeds in
# proportion to the distance to go (original steering controller), a new position reported only 4 times a second
class Actuator:
    def __init__(self): self.pos = 0.0; self.v = 0.0; self.vmax = 4.2
    def step(self, target, dt):
        for _ in range(5):
            rem = target - self.pos; h = dt / 5
            want = 0.0 if abs(rem) < 0.03 else math.copysign(min(self.vmax, max(0.25, abs(rem) / 0.7 * self.vmax)), rem)
            self.v += max(-40 * h, min(40 * h, want - self.v)); self.pos += self.v * h
act = {k: Actuator() for k in ("fr", "fl", "bl", "br")}
rep = {k: (0.0, 0.0) for k in act}
wheel_log = []
def steer_sim():
    t0 = time.monotonic()
    while True:
        kv = [m for t, tp, m in rospy.PUBS[-60:] if tp == "/nexus/key_vel"]
        op = [m for t, tp, m in rospy.PUBS[-60:] if tp == "/nexus/outphase_steering"]
        now = time.monotonic() - t0
        if kv and op:
            A = bc.wheels(kv[-1].linear.x, kv[-1].angular.z, "C" if op[-1].data else "A", 4.95)[0]
            diff = {k: abs(A[k] - act[k].pos) for k in act}; big = max(diff.values())
            for k in act:
                act[k].vmax = 4.2 * (diff[k] / big if big > 0.05 else 1.0)
                act[k].step(A[k], 0.05)
            wheel_log.append((now, act["fl"].pos, act["fl"].v, A["fl"]))
        for k in act:
            if now - rep[k][1] >= 0.25 and abs(act[k].pos - rep[k][0]) > 0.02:
                rep[k] = (act[k].pos, now)
            cb = rospy.SUBS.get("/nexus/%s_r/feedback" % k)
            if cb: cb(Float64(math.radians(rep[k][0])))
        time.sleep(0.05)
threading.Thread(target=steer_sim, daemon=True).start()
import ps4_bridge_ros1 as f
# E2E_DROP="4.0-5.5,9-10": nothing gets through (neither SSH nor UDP) in these seconds after the start
_drops = [tuple(float(x) for x in w.split("-")) for w in os.environ.get("E2E_DROP", "").split(",") if w]
_t_start = time.monotonic(); _orig_accept = f.accept
def _accept(parts, via="T", addr=None):
    t = time.monotonic() - _t_start
    if not any(lo <= t < hi for lo, hi in _drops):
        _orig_accept(parts, via, addr)
f.accept = _accept
t0 = time.monotonic()
try:
    f.main()
finally:
    with open(os.environ["E2E_DUMP"], "w") as out:
        for t, tp, m in rospy.PUBS:
            if tp == "/nexus/key_vel": out.write("%.2f v %.6f %.6f\n" % (t - t0, m.linear.x, m.angular.z))
            elif tp == "/nexus/outphase_steering": out.write("%.2f m %s\n" % (t - t0, "C" if m.data else "A"))
            elif tp == "/nexus/frame_absolute/command": out.write("%.2f l %.1f\n" % (t - t0, m.data))
    with open(os.environ["E2E_DUMP"] + ".wheels", "w") as out:
        for row in wheel_log: out.write("%.2f %.3f %.3f %.3f\n" % row)
