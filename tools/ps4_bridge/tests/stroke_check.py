import os
# Steering actuator mm for each bridge case, replicating the original code:
# base_controller_inphase.cpp / _outphase.cpp angles, steering_controller.cpp:124-127 (pos - offset),
# profile_position_linak.cpp convertToMM (polarity), bcs-v3-6.launch offsets, drive.launch polarity 5-8.
import math, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import ps4_to_fieldpc as m
OX, OY = m.OX, m.OY; D = OX*2; B2 = OY
OFF = {"fr": 0.0, "fl": 0.0, "bl": 0.0, "br": 0.0}   # LIVE original system 2026-12-02 (launch offsets not applied)
POL = {"fr": True, "fl": False, "bl": True, "br": False}
def mm(wheel, a):
    deg = math.degrees(a - OFF[wheel]); return (3.3237*deg if POL[wheel] else -3.3237*deg) + 66.055
def inphase(v, ang):
    ang = max(-0.33, min(0.33, ang)); A = {}
    R = D/math.tan(abs(ang)) + B2
    if v > 0:
        if ang < 0: A = dict(fr=ang, fl=-math.atan(D/(R+B2)), bl=0.0, br=0.0)
        else: A = dict(fl=ang, fr=math.atan(D/(R+B2)), bl=0.0, br=0.0)
    else:
        if ang < 0: A = dict(bl=ang, br=-math.atan(D/(R+B2)), fr=0.0, fl=0.0)
        else: A = dict(br=ang, bl=math.atan(D/(R+B2)), fr=0.0, fl=0.0)
    return A
def outphase(vx, w, rmin=5.5):
    if abs(vx) <= 1e-5:
        fl = math.atan(-OX/OY) * (1 if w > 0 else 1); return dict(fl=fl, bl=-fl, br=fl, fr=-fl)
    while vx/abs(w) < rmin: w *= 0.9
    fl = math.atan(OX*w/(vx-OY*w)); br = math.atan(-OX*w/(vx+OY*w))
    return dict(fl=fl, bl=-fl, br=br, fr=-br)
ok = True
def show(name, A):
    global ok
    vals = {k: mm(k, a) for k, a in A.items()}
    good = all(0 <= x <= 300 for x in vals.values())
    ok &= good
    print("%-4s %-44s %s" % ("OK" if good else "BAD", name, "  ".join("%s %5.1f deg %6.1f mm" % (k, math.degrees(A[k]), vals[k]) for k in ("fr","fl","bl","br"))))
for ang in (0.33, -0.33):
    show("Ackermann fwd %+.2f" % ang, inphase(1, ang))
show("Ackermann back +0.33", inphase(-1, 0.33))
show("Ackermann back -0.33", inphase(-1, -0.33))
for rmin in (5.5, 4.95):
    br = m.Bridge(0.5, lambda t: None, rmin)
    for c in (br.cs_max_curv, -br.cs_max_curv):
        show("counter-steer R>=%.2f, bridge c=%+.3f" % (rmin, c), outphase(1.0, c, rmin))
    for c in (5.0, -5.0):   # any other source (keyboard etc.): base controller limit alone
        show("counter-steer R>=%.2f, any command (limit only)" % rmin, outphase(1.0, c, rmin))
for c in (0.06, -0.06):
    show("front-only hold c=%+.2f (in-phase fwd)" % c, inphase(1, m.cs_inner_angle(c)))
show("spin (w>0)", outphase(0.0, 1e-4)); show("spin (w<0)", outphase(0.0, -1e-4))
print("ALL OK" if ok else "SOME OUTSIDE 0-300 mm")
