import os
"""Specification tests for ps4_to_fieldpc.Bridge, checked through the model of the original chain (bcmodel):\nmode changes, 0-rpm holds, limits, speed levels, spin, lift, latches. Steering motion itself: test_steer.py."""
import sys, math, random
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import ps4_to_fieldpc as m, bcmodel as bc
REL, FULL, DT = -32767, 32767, 0.05
ok = True; n_checks = 0
def check(name, cond):
    global ok, n_checks
    n_checks += 1
    if not cond: ok = False
    print(("PASS " if cond else "FAIL ") + name)

class Rig:
    def __init__(self, radius=4.95, max_speed=0.5):
        self.logs = []; self.b = m.Bridge(max_speed, self.logs.append, radius); self.radius = radius
        self.ax = {m.A_R2: REL, m.A_L2: REL, m.A_LX: 0, m.A_DPAD_Y: 0}; self.bt = {}; self.out = None
        self.step()
    def step(self, n=1, press=()):
        for i in range(n):
            self.out = self.b.step(self.ax, self.bt, DT, set(press) if i == 0 else set())
        return self.out
    def tap(self, b): return self.step(1, (b,))
    def stick(self, x, secs): self.ax[m.A_LX] = int(-x * FULL); o = self.step(int(round(secs / DT))); self.ax[m.A_LX] = 0; return o
    def trig(self, r2=0.0, l2=0.0): self.ax[m.A_R2] = int(REL + r2 * 65534); self.ax[m.A_L2] = int(REL + l2 * 65534)
    def w(self):
        v, w, mode, lift = self.out; return bc.wheels(v, w, mode, self.radius)
    def pat(self): return bc.pattern(self.w()[0])
    def rpm0(self): return all(r == 0 for r in self.w()[1].values())
    def inner(self):
        A = self.w()[0]; f = max((A["fr"], A["fl"]), key=abs)      # front pair: + = left
        return f if abs(f) > 1e-9 else -max((A["bl"], A["br"]), key=abs)

print("== 3. The drive mode changes ONLY with Triangle (random use, 200000 cycles)")
random.seed(7)
for radius in (5.5, 4.95):
    r = Rig(radius); expect = "C"; bad_mode = bad_rpm = bad_mm = bad_rate = bad_speed = bad_pat = 0; changes = 0
    prev_inner = None; prev_key = None
    for i in range(100000):
        if random.random() < 0.02: r.ax[m.A_LX] = random.choice([0, 0, FULL, -FULL, 12000, -9000, 30000])
        if random.random() < 0.01: r.trig(random.choice([0, 0, 0.3, 1.0]), random.choice([0, 0, 0, 0.6, 1.0]))
        if random.random() < 0.002: r.ax[m.A_DPAD_Y] = random.choice([0, FULL, -FULL])
        press = set()
        if random.random() < 0.004: press.add(random.choice([m.B_CROSS, m.B_SQUARE, m.B_L1, m.B_R1, m.B_SHARE, m.B_CIRCLE, m.B_OPTIONS]))
        tri = random.random() < 0.0008
        if tri: press.add(m.B_TRIANGLE)
        r.bt[m.B_CIRCLE] = 0
        o = r.step(1, press)
        if tri and not r.b.spin and m.B_CROSS not in press and not (m.B_CROSS in press): expect = "A" if expect == "C" else "C"; changes += 1
        elif tri and (r.b.spin or m.B_CROSS in press):
            expect = r.b.mode
        v, w, mode, lift = o
        if r.b.mode != expect: bad_mode += 1
        if mode != ("C" if r.b.spin else expect): bad_mode += 1
        A, rpm, mm = bc.wheels(v, w, mode, radius)
        drive_req = (r.ax[m.A_R2] != REL or r.ax[m.A_L2] != REL)
        level = r.b.levels[r.b.level_i]
        if abs(v) > level + 1e-9 or abs(v) > 0.5 + 1e-9: bad_speed += 1
        moving_cmd = abs(v) > 2e-4 or (abs(v) <= 1e-5 and abs(w) > 2e-4)
        if not moving_cmd and any(x != 0 for x in rpm.values()): bad_rpm += 1
        if any(x < 0.0 or x > 300.0 for x in mm.values()): bad_mm += 1
        p = bc.pattern(A)
        okp = {"spin"} if r.b.spin else ({"straight", "front", "rear"} if expect == "A" else {"straight", "counter"})
        if p not in okp: bad_pat += 1
    check("radius %.2f: mode never differs from the Triangle presses (%d real changes), wrong: %d" % (radius, changes, bad_mode), bad_mode == 0 and changes > 20)
    check("radius %.2f: wheel pattern always belongs to the mode (counter-steer never front-only etc.), wrong: %d" % (radius, bad_pat), bad_pat == 0)
    check("radius %.2f: every standing command gives 0 rpm on all four wheels, wrong: %d" % (radius, bad_rpm), bad_rpm == 0)
    check("radius %.2f: steering actuators always inside 0-300 mm, wrong: %d" % (radius, bad_mm), bad_mm == 0)
    check("radius %.2f: speed never above the level / 0.5 m/s, wrong: %d" % (radius, bad_speed), bad_speed == 0)

print("== 5. Speed levels on L1 / R1, top speed")
r = Rig(); lv = []
for _ in range(8): r.tap(m.B_R1); lv.append(r.b.levels[r.b.level_i])
check("R1 x8: %s" % lv, lv == [0.10, 0.15, 0.20, 0.30, 0.40, 0.50, 0.50, 0.50])
r.trig(r2=1.0); r.step(2); check("full R2 at the top level = 0.50 m/s", abs(r.out[0] - 0.5) < 1e-9)
r.trig(l2=1.0); r.step(2); check("full L2 = -0.50 m/s", abs(r.out[0] + 0.5) < 1e-9)
r.trig(); r.tap(m.B_L1); check("L1: 0.40", r.b.levels[r.b.level_i] == 0.40)
r = Rig(max_speed=0.2); [r.tap(m.B_R1) for _ in range(9)]; check("--max-speed 0.2: top level 0.20", r.b.levels[r.b.level_i] == 0.20)
r = Rig(); r.bt[m.B_R1] = 0; r.step(1, (m.B_R1,)); check("a tap shorter than one cycle (press + release between two cycles) still counts", r.b.levels[r.b.level_i] == 0.10)

print("== 6. Spin on the spot (Cross)")
r = Rig(); r.tap(m.B_CROSS)
check("Cross: spin mode on, wheels to 52 deg, 0 rpm", r.b.spin and r.pat() == "spin" and r.rpm0())
r.trig(r2=1.0); r.step(3); check("R2 alone: still 0 rpm", r.rpm0())
r.trig(); r.ax[m.A_LX] = -FULL; r.step(3); check("stick alone: still 0 rpm", r.rpm0())
r.trig(r2=1.0); r.step(3); wl = r.out[1]; check("stick left + R2: spins left (w=%+.4f rad/s, wheels %s rpm)" % (wl, sorted(set(abs(x) for x in r.w()[1].values()))), wl > 0 and not r.rpm0())
r.ax[m.A_LX] = FULL; r.step(3); check("stick right + R2: spins right", r.out[1] < 0)
r.trig(l2=0.5); r.step(3); check("L2 works too, half trigger = half rate", abs(r.out[1] + wl / 2) < 1e-6)
r.trig(); r.ax[m.A_LX] = 0; r.step(2); check("let go: 0 rpm, wheels stay at 52 deg", r.rpm0() and r.pat() == "spin")
r.tap(m.B_TRIANGLE); check("Triangle ignored in spin mode", r.b.mode == "C" and r.b.spin)
r.tap(m.B_CROSS); check("Cross again: spin off, wheels straight", not r.b.spin and r.pat() == "straight")
r.tap(m.B_CROSS); r.tap(m.B_SQUARE); check("Square also leaves spin mode", not r.b.spin and r.pat() == "straight")

print("== 7. Lift (D-pad hold, Share)")
r = Rig(); r.ax[m.A_DPAD_Y] = -FULL; ups = [r.step()[3] for _ in range(10)]; r.ax[m.A_DPAD_Y] = 0; rel = r.step()[3]
check("D-pad up held: U on every line; released: -", ups == ["U"] * 10 and rel == "-")
r.ax[m.A_DPAD_Y] = FULL; check("D-pad down: D", r.step()[3] == "D"); r.ax[m.A_DPAD_Y] = 0; r.step()
check("Share: R once", r.tap(m.B_SHARE)[3] == "R" and r.step()[3] == "-")
r.trig(r2=1.0); r.ax[m.A_DPAD_Y] = -FULL; r.step(3); check("no lift while driving", r.out[3] == "-")
r.trig(); r.step(3); check("still held after stopping: stays off until released and pressed again", r.out[3] == "-")
r.ax[m.A_DPAD_Y] = 0; r.step(); r.ax[m.A_DPAD_Y] = -FULL; check("pressed again: U", r.step()[3] == "U")

print("== 9. Safety latches and re-arming")
r = Rig(); r.trig(r2=1.0); r.step(2); r.bt[m.B_CIRCLE] = 1; r.step(); r.bt[m.B_CIRCLE] = 0; r.step(2)
check("Circle: zero while R2 still held", r.out[0] == 0.0)
r.trig(); r.step(); r.trig(r2=1.0); r.step(); check("triggers released, R2 again: drives", r.out[0] > 0)
r = Rig(); r.tap(m.B_TRIANGLE); r.tap(m.B_R1); r.tap(m.B_R1); r.stick(+1, 2.0); r.trig(r2=1.0); r.step(2)
r.b.disarm(); r.step(3)
check("link lost / back (disarm): zero although R2 is still held; mode Ackermann and level 0.15 kept; steering straight",
      r.out[:2] == (0.0, 0.0) and r.b.mode == "A" and r.b.levels[r.b.level_i] == 0.15 and r.b.angle == 0.0)
r.trig(); r.step(); r.trig(r2=1.0); r.step(2); check("after releasing the triggers: drives again, still Ackermann", r.out[0] > 0 and r.out[2] == "A")
b = m.Bridge(0.5, lambda t: None); o = b.step({m.A_LX: FULL}, {}, DT)
check("not armed before the triggers were seen released: zero", o[:2] == (0.0, 0.0) and not b.armed)
check("PS: quit", Rig().tap(m.B_PS) is None)
print("%d checks: %s" % (n_checks, "ALL OK" if ok else "SOME FAILED"))
