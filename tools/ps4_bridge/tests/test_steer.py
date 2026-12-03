"""Steering smoothness tests: the bridge commands go through bcmodel (original base controller) to four
ACTUATOR models that behave like the LINAK steering actuators on the robot (CAN 2026-12-02): top speed ~4.2 deg/s,
braking when the target is closer than ~0.7 deg (2-3 mm), position reported only about 4 times a second.
A target that creeps just ahead of such an actuator makes it stop and go; these tests measure that."""
import os, sys, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import ps4_to_fieldpc as m, bcmodel as bc
REL, FULL, DT = -32767, 32767, 0.05
ok = True; n_checks = 0
def check(name, cond):
    global ok, n_checks
    n_checks += 1; ok &= bool(cond)
    print(("PASS " if cond else "FAIL ") + name)

class Actuator:
    def __init__(self, vmax): self.pos = 0.0; self.v = 0.0; self.vmax = vmax
    def step(self, target, dt):
        for _ in range(5):                                    # 10 ms sub-steps
            rem = target - self.pos; h = dt / 5
            want = 0.0 if abs(rem) < 0.03 else math.copysign(min(self.vmax, max(0.25, abs(rem) / 0.7 * self.vmax)), rem)
            self.v += max(-40 * h, min(40 * h, want - self.v))
            self.pos += self.v * h

class Rig:
    """Bridge + base controller model + four actuators. meas: None = the bridge gets no measurements (estimate
    only); "4hz" = it gets the wheel angles as the robot would report them (new value 4 times a second, 0.1 s
    under way, with their age)."""
    def __init__(self, vmax=4.2, meas="4hz", radius=4.95):
        self.b = m.Bridge(0.5, lambda t: None, radius); self.radius = radius; self.meas = meas
        self.ax = {m.A_R2: REL, m.A_L2: REL, m.A_LX: 0, m.A_DPAD_Y: 0}; self.bt = {}
        self.act = {k: Actuator(vmax) for k in ("fr", "fl", "bl", "br")}; self.vmax0 = vmax
        self.rep = {k: (0.0, 0.0) for k in self.act}          # last reported (value, time)
        self.q = []; self.t = 0.0; self.trace = []; self.out = None
        self.step()
    def step(self, n=1, press=()):
        for i in range(n):
            self.out = self.b.step(self.ax, self.bt, DT, set(press) if i == 0 else set())
            v, w, mode, lift = self.out
            A, rpm, mm = bc.wheels(v, w, mode, self.radius)
            # like the original steering controller (steering_controller.cpp:226-247): every actuator's speed
            # in proportion to how far it has to go, so that all four arrive together
            diff = {k: abs(A[k] - self.act[k].pos) for k in self.act}; big = max(diff.values())
            for k in self.act:
                self.act[k].vmax = self.vmax0 * (diff[k] / big if big > 0.05 else 1.0) if big > 0 else self.vmax0
                self.act[k].step(A[k], DT)
            self.t += DT
            for k in self.act:                                # actuator reports: on change, at most 4 a second
                if self.t - self.rep[k][1] >= 0.25 and abs(self.act[k].pos - self.rep[k][0]) > 0.02:
                    self.rep[k] = (self.act[k].pos, self.t)
            self.q.append((self.t, dict(self.rep)))
            if self.meas and len(self.q) >= 3:
                tq, rp = self.q[-3]                           # 0.1 s under way
                self.b.meas = tuple(math.radians(rp[k][0]) for k in ("fr", "fl", "bl", "br"))
                self.b.meas_age = tuple(tq - rp[k][1] for k in ("fr", "fl", "bl", "br"))
            self.trace.append((self.t, self.ax[m.A_LX], dict(A), {k: a.pos for k, a in self.act.items()},
                               {k: a.v for k, a in self.act.items()}, rpm, mode, v))
        return self.out
    def tap(self, b): return self.step(1, (b,))
    def stick(self, x, secs): self.ax[m.A_LX] = int(-x * FULL); self.step(int(round(secs / DT))); self.ax[m.A_LX] = 0
    def trig(self, r2=0.0, l2=0.0): self.ax[m.A_R2] = int(REL + r2 * 65534); self.ax[m.A_L2] = int(REL + l2 * 65534)
    def wheel(self, k="lead"):
        P = self.trace[-1][3]
        return max(P.values(), key=abs) if k == "lead" else P[k]

def analyse(r, i0, i1, k):
    """between trace indices i0..i1 (stick held): the lowest speed of the FASTEST actuator (deg/s), once under
    way and until wheel k is 0.6 deg before where it ends. Full speed all the time = one even motion."""
    seg = r.trace[i0:i1]; end = seg[-1][3][k]; d = 1 if end > seg[0][3][k] else -1
    sp = [max(abs(v) for v in x[4].values()) for x in seg if x[0] - seg[0][0] > 0.35 and (end - x[3][k]) * d > 0.6]
    return min(sp) if sp else None

def release_test(r, k, n_after=60):
    """after the stick is released: (how far the wheel still goes, how far it comes back)"""
    p0 = r.trace[-1][3][k]; v0 = r.trace[-1][4][k]; d = 1 if v0 >= 0 else -1
    i = len(r.trace); r.step(n_after)
    ps = [(x[3][k] - p0) * d for x in r.trace[i:]]
    return max(ps), max(ps) - ps[-1]

cases = [("no measurements (estimate only)", None, 4.2), ("measured angles, actuators 4.2 deg/s", "4hz", 4.2),
         ("measured, slow actuators 3.0 deg/s", "4hz", 3.0), ("measured, fast actuators 5.0 deg/s", "4hz", 5.0)]

print("== A. Ackermann, robot standing: hold the stick, let go")
for name, meas, vmax in cases:
    r = Rig(vmax, meas); r.tap(m.B_TRIANGLE); i0 = len(r.trace)
    r.stick(+1, 2.5); lo = analyse(r, i0, len(r.trace), "fl"); at = r.wheel("fl")
    on, back = release_test(r, "fl")
    rpm_ok = all(all(x == 0 for x in t[5].values()) for t in r.trace)
    check("%-38s wheel never slower than %.2f of %.1f deg/s while held; after release %.2f deg on, %.2f deg back; 0 rpm throughout"
          % (name + ":", lo, vmax, on, back), lo >= 0.93 * vmax and on <= 2.0 and back <= 0.06 and rpm_ok)
r = Rig(); r.tap(m.B_TRIANGLE); r.stick(+1, 6.0); r.step(40)
check("full lock: wheel %.2f deg (18.9), target %.2f, actuator %.1f mm from its end" % (r.wheel("fl"), math.degrees(r.b.angle), 66.055 - 3.3237 * r.wheel("fl")),
      abs(r.wheel("fl") - 18.91) < 0.05 and abs(math.degrees(r.b.angle) - 18.91) < 0.01)
r.step(100); check("... and it stays there (target = wheel, nothing creeps)", abs(r.wheel("fl") - 18.91) < 0.05)
r = Rig(); r.tap(m.B_TRIANGLE); r.stick(+1, 0.1); on, back = release_test(r, "fl")
check("a short tap (0.1 s) moves the wheel %.2f deg and it does not come back (%.2f)" % (r.wheel("fl"), back), 0.8 < r.wheel("fl") < 2.2 and back <= 0.06)
r = Rig(); r.tap(m.B_TRIANGLE); r.stick(+1, 2.0); r.step(40); a1 = r.wheel("fl"); r.tap(m.B_SQUARE); r.step(120)
check("Square from %.1f deg: back to straight (%.2f deg)" % (a1, r.wheel("fl")), abs(r.wheel("fl")) < 0.05)

print("== B. Counter-steer, robot standing")
for name, meas, vmax in cases:
    r = Rig(vmax, meas); i0 = len(r.trace)
    r.stick(+1, 18.6 / vmax + 0.6); lo = analyse(r, i0, len(r.trace), "fl")
    check("%-38s straight -> full lock in one even motion (never slower than %.2f of %.1f deg/s), ends at %.2f deg"
          % (name + ":", lo, vmax, r.wheel("fl")), lo >= 0.93 * vmax and abs(r.wheel("fl") - 18.62) < 0.1)
    i0 = len(r.trace); r.stick(-1, 37.3 / vmax + 0.8); lo = analyse(r, i0, len(r.trace), "fr")
    pat = set(bc.pattern(t[2]) for t in r.trace)
    check("%-38s full lock left -> full lock right through straight, even (%.2f deg/s), ends at %.2f deg; only counter-steer patterns %s"
          % ("", lo, r.wheel("fr"), sorted(pat)), lo >= 0.93 * vmax and abs(r.wheel("fr") + 18.62) < 0.1 and pat <= {"straight", "counter"})
    r2 = Rig(vmax, meas); r2.stick(+1, 12.0 / vmax); on, back = release_test(r2, "fl")
    check("%-38s released at about 12 deg: %.2f deg on, %.2f deg back, holds at %.2f deg with 0 rpm"
          % ("", on, back, r2.wheel("fl")), on <= 2.0 and back <= 0.06 and all(x == 0 for x in r2.trace[-1][5].values()))
r = Rig(); r.stick(+1, 0.1); r.step(80)
check("a short tap from straight: on to the smallest angle %.2f deg and stays" % r.wheel("fl"), abs(r.wheel("fl") - math.degrees(r.b.cs_min_angle)) < 0.05)
r.stick(-1, 0.1); r.step(80); check("a short tap back: straight (%.2f deg)" % r.wheel("fl"), abs(r.wheel("fl")) < 0.05)
r = Rig(); r.stick(+1, 3.5); r.step(40); a = r.wheel("fl"); r.stick(-1, 0.6); on, back = release_test(r, "fl")
check("from %.1f deg, stick back 0.6 s and release: stops at %.2f deg (not below the smallest angle), %.2f deg back" % (a, r.wheel("fl"), back),
      r.wheel("fl") >= math.degrees(r.b.cs_min_angle) - 0.05 and back <= 0.06)

print("== C. Steering while driving (both modes)")
for md in ("A", "C"):
    for name, meas, vmax in cases[1:3]:
        r = Rig(vmax, meas)
        if md == "A": r.tap(m.B_TRIANGLE)
        r.trig(r2=0.5); r.step(10); i0 = len(r.trace); r.stick(+1, 2.5); lo = analyse(r, i0, len(r.trace), "fl")
        on, back = release_test(r, "fl")
        check("%s driving, %-36s even (%.2f of %.1f deg/s), after release %.2f deg on, %.2f back, speed command kept %.3f"
              % (md, name + ":", lo, vmax, on, back, r.out[0]), lo >= 0.93 * vmax and on <= 2.0 and back <= 0.06 and abs(r.out[0] - 0.025) < 1e-9)
r = Rig(); r.trig(r2=0.5); r.step(10); r.stick(+1, 0.5); r.step(40); a = r.wheel("fl")
check("counter-steer while driving: small angles work (%.2f deg)" % a, 1.5 < a < 4.5)
r.trig(); r.step(60); check("stop with %.1f deg: wheels straight (%.2f), mode still C" % (a, r.wheel("fl")), abs(r.wheel("fl")) < 0.05 and r.out[2] == "C")
r.trig(r2=0.5); r.step(60); check("drive again: back at %.2f deg" % r.wheel("fl"), abs(r.wheel("fl") - a) < 0.1)

print("== D. Ackermann: change of direction with the wheels turned")
for name, meas, vmax in cases:
    r = Rig(vmax, meas); r.tap(m.B_TRIANGLE); r.stick(-1, 12.0 / vmax); r.step(60); a = r.wheel("fr")
    r.trig(r2=1.0); r.step(20); fwd = r.out[0]
    r.trig(l2=1.0); t0 = r.t; n = 0
    while abs(r.step()[0]) < 0.04 and n < 400: n += 1
    P = r.trace[-1][3]
    check("%-38s %.1f deg right, forward %.2f m/s at once; reverse: drives after %.1f s with the rear at %.1f deg and the front at %.1f deg"
          % (name + ":", a, fwd, r.t - t0, min(P["bl"], P["br"]), max(abs(P["fr"]), abs(P["fl"]))),
          fwd > 0.04 and abs(min(P["bl"], P["br"]) - a) < 1.6 and max(abs(P["fr"]), abs(P["fl"])) < 1.6 and r.t - t0 < abs(a) / vmax + 3.6)
print("== E. Spin on the spot")
for name, meas, vmax in cases[:2]:
    r = Rig(vmax, meas); i0 = len(r.trace); r.tap(m.B_CROSS); r.step(int(13.5 / DT))
    lo = analyse(r, i0, len(r.trace), "fr"); P = r.trace[-1][3]
    check("%-38s Cross: wheels to 52 deg in one even motion (never slower than %.2f of %.1f deg/s), end %.2f / %.2f / %.2f / %.2f deg, 0 rpm all the way"
          % (name + ":", lo, vmax, P["fr"], P["fl"], P["bl"], P["br"]),
          lo >= 0.93 * vmax and all(abs(abs(x) - 52.19) < 0.06 for x in P.values()) and all(all(x == 0 for x in t[5].values()) for t in r.trace[i0:]))
    i1 = len(r.trace); r.ax[m.A_LX] = -FULL; r.trig(r2=1.0); r.step(40)       # spin left
    r.ax[m.A_LX] = FULL; r.step(40)                                           # reverse while spinning
    r.trig(r2=0.4); r.step(20); r.trig(); r.ax[m.A_LX] = 0; r.step(20)
    moved = max(abs(abs(t[3][k]) - 52.19) for t in r.trace[i1:] for k in t[3])
    ws = [t[7] for t in r.trace[i1:]]
    check("%-38s spinning left, right, slower, stop: the wheels stay at 52 deg (largest move %.3f deg), mode C, pattern spin"
          % ("", moved), moved < 0.08 and all(t[6] == "C" for t in r.trace[i1:]) and all(bc.pattern(t[2]) == "spin" for t in r.trace[i1:]))
    i2 = len(r.trace); r.tap(m.B_CROSS); r.step(int(13.5 / DT)); lo = analyse(r, i2, len(r.trace), "fr")
    check("%-38s Cross again: back to straight in one even motion (%.2f deg/s), ends at %.2f deg" % ("", lo, r.wheel()), lo >= 0.93 * vmax and abs(r.wheel()) < 0.06)
r = Rig(); r.tap(m.B_CROSS); r.step(20); r.trig(r2=1.0); w_seq = []
for i in range(200):                                    # the stick wobbles around its rest edge while R2 is held
    r.ax[m.A_LX] = int(-FULL * (0.5 if i < 5 else 0.20 + 0.06 * math.sin(i * 1.7))); w_seq.append(r.step()[1])
drops = sum(1 for i in range(6, 200) if abs(w_seq[i]) < 1e-3)
check("stick pushed, then wobbling between 14 and 26 %% while R2 is held: the spin command never drops out (%d drops in 10 s)" % drops, drops == 0 and min(w_seq[6:]) > 0.02)
r.ax[m.A_LX] = 0; r.step(3); check("stick let go: spin stops (R2 alone does not spin)", abs(r.out[1]) < 1e-3)
r = Rig(); r.tap(m.B_TRIANGLE); seq = []
for i in range(200):                                    # same wobble while steering in Ackermann
    r.ax[m.A_LX] = int(-FULL * (0.5 if i < 5 else 0.20 + 0.06 * math.sin(i * 1.7))); r.step(); seq.append(max(abs(v) for v in r.trace[-1][4].values()))
stops = sum(1 for i in range(12, 85) if seq[i] < 3.9)
check("same wobble while steering: the wheel keeps running evenly until full lock (%d slow samples)" % stops, stops == 0)
print("%d checks: %s" % (n_checks, "ALL OK" if ok else "SOME FAILED"))
