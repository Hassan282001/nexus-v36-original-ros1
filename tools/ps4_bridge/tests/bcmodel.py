"""Model of the ORIGINAL chain for one cmd_vel: base_controller_inphase.cpp / base_controller_outphase.cpp
(angles, wheel speeds, 0.33 rad clamp, min_curvature_radius loop), profile_velocity.cpp:145 (rpm rounding,
gear 144), profile_position_linak.cpp convertToMM + steering_controller.cpp (offsets 0 as live, 0-300 mm)."""
import math
OX, OY, RADIUS = 1.32898775148, 1.03132070412, 0.385
D, B2 = OX * 2.0, OY                    # inphase_multiplier 2 -> D = L
RPM_PER_RADS = 144 / 0.104719755
POL = {"fr": True, "fl": False, "bl": True, "br": False}

def inphase(v, ang):
    lin, angu = abs(v) > 1e-5, abs(ang) > 1e-5
    A = dict(fr=0.0, fl=0.0, bl=0.0, br=0.0); V = dict(A)
    if angu and not lin:                 # spin
        fl = math.atan(-OX / OY); A = dict(fl=fl, bl=-fl, br=fl, fr=-fl)
        s = -OY * ang / math.cos(fl); V = dict(fl=s, bl=s, br=-s, fr=-s)
    elif angu and lin:
        ang = max(-0.33, min(0.33, ang)); R = D / math.tan(abs(ang)) + B2
        if v > 0:
            if ang < 0: A.update(fr=ang, fl=-math.atan(D / (R + B2)))
            else: A.update(fl=ang, fr=math.atan(D / (R + B2)))
        else:
            if ang < 0: A.update(bl=ang, br=-math.atan(D / (R + B2)))
            else: A.update(br=ang, bl=math.atan(D / (R + B2)))
        V = {k: v / math.cos(A[k]) for k in A}
    elif lin:
        V = {k: v for k in A}
    return A, V

def outphase(vx, w, rmin):
    lin, angu = abs(vx) > 1e-5, abs(w) > 1e-5
    A = dict(fr=0.0, fl=0.0, bl=0.0, br=0.0); V = dict(A)
    if angu and not lin:
        fl = math.atan(-OX / OY); A = dict(fl=fl, bl=-fl, br=fl, fr=-fl)
        s = -OY * w / math.cos(fl); V = dict(fl=s, bl=s, br=-s, fr=-s)
    elif lin or angu:
        if lin and angu:
            while abs(vx) / abs(w) < rmin: w *= 0.9
        fl = math.atan(OX * w / (vx - OY * w)); br = math.atan(-OX * w / (vx + OY * w))
        A = dict(fl=fl, bl=-fl, br=br, fr=-br)
        vl = (vx - OY * w) / math.cos(fl); vr = (vx + OY * w) / math.cos(br)
        V = dict(fl=vl, bl=vl, br=vr, fr=vr)
    return A, V

def wheels(v, w, mode, rmin=5.5):
    """-> (angles deg, motor rpm, actuator mm) per wheel for one bridge line."""
    A, V = inphase(v, w) if mode == "A" else outphase(v, w, rmin)
    rpm = {k: int(round(V[k] / RADIUS * RPM_PER_RADS)) for k in V}
    mm = {k: (3.3237 if POL[k] else -3.3237) * math.degrees(A[k]) + 66.055 for k in A}
    return {k: math.degrees(a) for k, a in A.items()}, rpm, mm

def pattern(Adeg):
    f = max(abs(Adeg["fr"]), abs(Adeg["fl"])); r = max(abs(Adeg["bl"]), abs(Adeg["br"]))
    if f < 0.05 and r < 0.05: return "straight"
    if abs(abs(Adeg["fl"]) - 52.19) < 0.1: return "spin"
    if r < 0.05: return "front"
    if f < 0.05: return "rear"
    return "counter" if Adeg["fl"] * Adeg["bl"] < 0 else "other"
