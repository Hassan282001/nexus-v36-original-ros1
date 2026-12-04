#!/usr/bin/env python3
"""PS4 controller on the laptop -> commands for the ORIGINAL ROS 1 system on the field computer.

Laptop side (standard library only). Reads /dev/input/js0 (DualShock 4, Linux hid-playstation numbering as
jstest shows it). With --ssh (the normal way, via ps4_teleop.sh) it sends the RAW controller state as numbered
input lines "i <seq> ..." to ps4_bridge_ros1.py inside the field computer's bcs container, over the SSH link and
as UDP datagrams; the CONTROL LOGIC (class Bridge below) runs there: ps4_bridge_ros1.py imports this file from
the container's /tmp and publishes like the original keyboard teleop. The field side sends a status line back
10 times a second, shown here. Nothing in the original (BCS) code is changed.
This file must stay Python 3.8 compatible: the Noetic container runs it with Python 3.8.

The commands the Bridge computes (one set per 50 ms tick; printed as lines in the no --ssh mode):
  <linear>   m/s for the base controller (cmd_vel linear.x)
  <angular>  mode C: yaw rate in rad/s; mode A: steering angle in rad (the base controller reads it that way)
  <mode>     C = counter-steer (out-of-phase), A = Ackermann (in-phase). It changes ONLY with Triangle.
  <lift>     - = nothing, U / D = lift moving up / down (sent on every line while the D-pad is held),
             R = lift back to its default height (once)

Two ways to run it:
  --ssh HOST   (normal, used by ps4_teleop.sh) this script starts the SSH link to the field side itself, shows
               when the link is late or lost, and reconnects every 3 s. Drive mode and speed level are kept
               over a reconnect; the steering starts straight and both triggers must be released to re-arm.
  no --ssh     command lines go to stdout (for tests only; the field side does not accept them). Exit code 3 = pipe closed, 4 = controller lost.

Controls
  R2 / L2            drive forward / backward; more trigger = faster, up to the speed level
  left stick L/R     hold = the wheels turn evenly at the steering actuators' own speed (about 4 deg/s); let go
                     = they stop within about 1 deg and STAY there, also with the robot standing still
  Square             wheels straight again (also leaves spin mode)
  Triangle           drive mode: counter-steer <-> Ackermann (wheels go straight on a change)
  L1 / R1            speed level down / up (0.05 ... 0.50 m/s)
  Cross (X)          spin-on-the-spot mode on/off. The wheels turn to 52 deg and wait; the robot spins only
                     while R2 or L2 is held: stick left/right = direction, trigger = how fast
  D-pad up / down    hold: the lift moves up / down continuously; let go: it stops (only while standing still)
  Share              lift back to its default height (120 mm)
  Circle             stop; stays stopped until both triggers are released
  PS button          quit (sends zeros, the field side then stops)

How the steering is held at standstill without the original code changed: the original base controller turns
the wheels straight whenever the command is zero, and steers only when the command has a speed. The bridge
therefore sends a tiny speed together with the angle. The CAN node rounds every wheel speed to whole motor rpm
(profile_velocity.cpp:145) and these speeds round to 0 rpm. Checked on the robot 2026-12-02: in 12 minutes of
use no drive ever got a target of 1-5 rpm.

What the original code and the steering actuators fix:
  - Ackermann (in-phase): angle up to 0.33 rad = 18.9 deg (base_controller_inphase.cpp:194-198). The axle
    that leads in the direction of travel steers: forward the FRONT wheels, backward the REAR wheels
    (base_controller_inphase.cpp:63-103). When the direction changes with the wheels turned, the bridge
    first lets the steering move to the other axle with the robot standing (angle / 4 deg/s + 0.3 s, or as soon as the measured wheel angles show it is done) and
    only then drives: otherwise the robot would start with both axles half way (CAN 21:52:29).
  - Counter-steer (out-of-phase): the base controller keeps the turning radius at min_curvature_radius or
    more (code default 5.5 m = 16.4 deg; 4.95 m = 18.6 deg when the parameter is set before the base
    controller starts and --cs-min-radius 4.95 is given here). STANDING STILL it cannot hold an angle under
    about 7.8 deg (with --cs-min-radius 4.95; printed at start): it ignores yaw rates of 1e-5 rad/s or less,
    and a larger one would turn the wheels. So, standing still, the stick goes from straight directly to that
    angle and from it directly back to
    straight; while driving every angle works. If the robot stops with a smaller angle, the wheels go
    straight and the angle comes back when it moves again. These steps are steps of the target only: the
    wheels travel them at their own 4 deg/s and the target moves on as soon as the (estimated) wheel position
    has caught up (measured wheel angles from the field side), so pushing the stick from straight gives one continuous motion. The bridge NEVER changes the drive mode to work
    around this (a version of 2026-12-02 did, and the wheels switched between front-only and counter-steer).
  - Straight = 66 mm on a 0-300 mm actuator: each wheel turns about 70 deg one way (spin uses this side) but
    only 19.9 deg the other way, and in a turn the inner wheels need the short side.
Not armed (only zeros) until both triggers have been seen fully released. Status goes to the terminal (at most
3 status lines a second) and, complete, to the log file.
Written 2026-12-01; extended 2026-12-02 (steering hold, modes, speed levels, spin mode, lift, 4 deg/s
steering); reworked 2026-12-02 evening after the audit of the robot runs (no automatic mode change, link
handling with state kept, button presses taken from the events, axle change at standstill).
"""
import argparse
import fcntl
import math
import os
import select
import socket
import struct
import subprocess
import sys
import threading
import time

FMT = "IhBB"
SIZE = struct.calcsize(FMT)
BTN, AXIS, INIT = 0x01, 0x02, 0x80
B_CROSS, B_CIRCLE, B_TRIANGLE, B_SQUARE, B_L1, B_R1, B_SHARE, B_OPTIONS, B_PS = 0, 1, 2, 3, 4, 5, 8, 9, 10
EDGE_BUTTONS = (B_CROSS, B_CIRCLE, B_TRIANGLE, B_SQUARE, B_L1, B_R1, B_SHARE, B_OPTIONS, B_PS)
A_LX, A_L2, A_R2, A_DPAD_Y = 0, 2, 5, 7
REL_AXIS = -32767             # a trigger fully released

# robot V3-6 geometry, read live from /nexus/base_controller_node 2026-12-02 (caster_x, caster_y)
OX, OY = 1.32898775148, 1.03132070412
SPEED_LEVELS = (0.05, 0.10, 0.15, 0.20, 0.30, 0.40, 0.50)   # m/s
ACK_MAX_ANGLE = 0.33          # rad, the base controller clamps to this (base_controller_inphase.cpp:194-198)
CS_MIN_RADIUS_DEFAULT = 5.5   # m, base controller code default (base_controller_outphase.cpp:12)
CS_MIN_RADIUS_LOWEST = 4.95   # m: inner wheel 18.7 deg, actuator 3.8 mm (0 mm = refused, steering frozen)
STEER_DEG_PER_S = 4.15        # deg/s of the inner wheel: what the steering actuators do (CAN 2026-12-02: 13.7 and
                              # 14.1 mm/s = 4.12 and 4.24 deg/s). They run at this speed or stand; nothing between
LEAD = math.radians(3.0)      # while the stick is held the target is kept this far AHEAD of the wheel, so the
                              # actuator runs at full speed without braking. A target that creeps just ahead of it
                              # makes it brake, stop and start again and again (CAN 23:04:42-48: targets 2-4 mm
                              # ahead, wheel speed 0 / 7 / 0 / 9 mm/s); 26 mm ahead it ran evenly at 14 mm/s
STOP_LEAD = math.radians(1.2) # on release the target is put this far ahead of the wheel: it brakes in about 0.7 deg
                              # (2-3 mm), so it stops once and does not come back
STICK_ON, STICK_OFF = 0.30, 0.12   # the stick counts from 30 % deflection and until it is back under 12 %: a
                                   # single threshold lets a stick resting near it switch on and off many times a
                                   # second (2026-12-02 16:50:27, spinning: the command fell to 0 and came back)
TRIG_DEAD = 0.05
HOLD_V = 5e-5                 # m/s: above the base controller's 1e-5 threshold, rounds to 0 motor rpm
CS_HOLD_WHEEL_V = 1.25e-4     # m/s at the fastest wheel of a counter-steer hold = 0.446 motor rpm, rounds to 0
                              # (0.5 rpm = 1.4e-4 m/s)
MIN_W = 1.05e-5               # rad/s: the base controller ignores |angular| <= 1e-5
SPIN_HOLD_W = 5e-5            # rad/s: wheels go to 52 deg, wheel speed rounds to 0 rpm
SPIN_WHEEL_FACTOR = OY / math.cos(math.atan(OX / OY))     # wheel m/s per rad/s when spinning (1.68)
SWAP_MIN_ANGLE = math.radians(0.5)    # Ackermann: under this the axle change needs no waiting
SWAP_EXTRA_S = 0.3                    # added to angle / STEER_DEG_PER_S for an Ackermann axle change
MEAS_ANCHOR = math.radians(0.6)       # the wheel estimate may be this far AHEAD of the measured wheel angle
MEAS_BEHIND = math.radians(0.15)      # ... but only this far BEHIND it: a stop target behind the wheel makes it
                                      # come back, one a little too far ahead only lets it run on a little
MEAS_DELAY_S = 0.10                   # a measured angle is this old when it gets here, plus the age the robot
                                      # reports (the actuators send a new position only about 4 times a second)
ARRIVED = math.radians(1.0)           # Ackermann axle change: both axles this close to where they should be


def cs_front_angle(c):
    """Front-left wheel angle (rad) for counter-steer curvature c (base_controller_outphase.cpp:140)."""
    return math.atan(OX * c / (1.0 - OY * c))


def cs_inner_angle(c):
    """Inner front wheel angle (rad, signed like c) for counter-steer curvature c."""
    return math.copysign(cs_front_angle(abs(c)), c)


def cs_curv_from_inner(ang):
    """Counter-steer curvature (1/m, signed like ang) for an inner wheel angle: inverse of cs_inner_angle."""
    t = math.tan(min(abs(ang), math.pi / 2 - 0.01))
    return math.copysign(t / (OX + OY * t), ang)


def cs_hold(c):
    """(v, w) that holds counter-steer curvature c with the robot standing: the fastest wheel gets
    CS_HOLD_WHEEL_V (0 rpm after rounding). None when the yaw rate would be too small for the base controller."""
    ac = abs(c)
    outer = math.atan(OX * ac / (1.0 + OY * ac))
    vx = CS_HOLD_WHEEL_V * math.cos(outer) / (1.0 + OY * ac)
    w = ac * vx
    if w < MIN_W:
        return None
    return vx, math.copysign(w, c)


class Bridge:
    """All decisions, no device and no link: feed axes/buttons, call step(), read the command."""

    def __init__(self, max_speed=0.5, log=print, cs_min_radius=CS_MIN_RADIUS_DEFAULT):
        self.levels = [s for s in SPEED_LEVELS if s <= max_speed + 1e-9] or [SPEED_LEVELS[0]]
        self.level_i = 0
        self.cs_max_curv = 0.995 / max(CS_MIN_RADIUS_LOWEST, cs_min_radius)   # just inside the base controller limit
        self.cs_max_angle = cs_front_angle(self.cs_max_curv)
        lo, hi = 0.0, self.cs_max_curv                 # smallest curvature that can be held standing still
        for _ in range(60):
            mid = (lo + hi) / 2.0
            lo, hi = (mid, hi) if cs_hold(mid) is None else (lo, mid)
        self.cs_min_angle = cs_front_angle(hi) + math.radians(0.02)
        self.mode = "C"                 # C counter-steer, A Ackermann. Changed only by Triangle
        self.spin = False
        self.angle = 0.0                # held steering = inner wheel angle, rad, + = left
        self.axle = 1.0                 # Ackermann: +1 the front wheels steer, -1 the rear wheels
        self.spin_sign = 1.0
        self.armed = self.stopped = False
        self.inhibit = False            # True while the controller is silent: no arming
        self.t = 0.0                    # own clock (sum of dt)
        self.wait_until = 0.0           # Ackermann axle change: no driving until then
        self.wait_kind = None           # "swap" or None
        self.wait_start = self.wait_max = 0.0
        self.est = 0.0                  # where the inner wheel is estimated to be, rad: follows the angle that
                                        # is being commanded at STEER_DEG_PER_S, like the actuators
        self.hidden = False             # counter-steer angle kept but not shown (standing, under the minimum)
        self.meas = None                # MEASURED wheel angles (fr, fl, bl, br) in rad from the robot, or None
        self.meas_age = None            # how long ago each of them last changed, s (or None)
        self.stick_dir = 0.0            # stick direction of the last cycle (to see the release)
        self.stick_on = False           # stick deflected (with the on / off thresholds)
        self.prev = {}                  # previous button states (only used when no press events are given)
        self.warned = set()
        self.lift_dir = "-"
        self.log = log

    # ---- helpers
    def _once(self, key, text):
        if key not in self.warned:
            self.warned.add(key)
            self.log(text)

    def max_angle(self):
        return ACK_MAX_ANGLE if self.mode == "A" else self.cs_max_angle

    def _straight(self):
        self.angle = 0.0
        self.axle = 1.0
        self.wait_until = 0.0
        self.wait_kind = None                       # self.est stays: the wheels still have to travel back
        self.stick_dir = 0.0

    def disarm(self):
        """Link lost or back, or controller lost: nothing moves until both triggers have been released again.
        Drive mode and speed level stay; steering straight, spin mode off."""
        self.armed = self.stopped = False
        self.spin = False
        self.lift_dir = "-"
        self._straight()

    def _steer(self, stick, cs_standing=False):
        """Stick held: keep the target LEAD ahead of the wheel, so the actuator runs evenly at its own speed.
        Stick released: put the target STOP_LEAD ahead of the wheel, so it stops once without coming back.
        cs_standing: counter-steer with the robot standing, where only straight or angles from cs_min_angle up
        can be held; the wheel runs through the range between them without stopping."""
        d = 0.0 if (stick == 0.0 or not self.armed) else (1.0 if stick > 0 else -1.0)
        was, self.stick_dir = self.stick_dir, d
        if d == 0.0 and was == 0.0:
            return
        m, e = self.max_angle(), self.est
        amin = self.cs_min_angle if cs_standing else 0.0
        if d != 0.0:                                 # held
            tgt = max(-m, min(m, e + d * LEAD))
            if abs(tgt) < amin - 1e-9:               # the target would lie where nothing can be held
                tgt = d * amin if d * e >= -LEAD else 0.0     # start out on this side / first back to straight
                if tgt != 0.0:
                    self._once("csmin", "counter-steer, standing still: the smallest angle is %.1f deg (smaller "
                               "angles only while driving)" % math.degrees(amin))
        else:                                        # just released: stop here
            tgt = max(-m, min(m, e + was * STOP_LEAD))
            if abs(tgt) < amin - 1e-9:
                if abs(e) >= amin - math.radians(0.3):
                    tgt = math.copysign(amin, e)     # was coming in and is still outside: the smallest angle
                elif was * e > 0 or abs(e) < math.radians(0.3):
                    tgt = was * amin                 # was going out from straight: on to the smallest angle
                else:
                    tgt = 0.0                        # was coming in, already inside: on to straight
        self.angle = tgt

    def _wait(self, kind, d, seconds):
        self.wait_kind, self.wait_until = kind, self.t + seconds
        self.wait_start, self.wait_max = self.t, seconds + 3.0

    def _pair(self, front):
        """Measured angle of the wheel that carries the steering angle on one axle (the one turned most)."""
        fr, fl, bl, br = self.meas
        return max((fr, fl) if front else (bl, br), key=abs)

    def measured_inner(self):
        """Measured inner wheel angle for the present mode (rad, + = left), or None without measurements."""
        if self.meas is None or self.spin:
            return None
        return self._pair(self.mode == "C" or self.axle > 0)

    def _track(self, shown, dt):
        """Move the wheel estimate toward the angle that is being commanded now, and keep it close to the
        measured wheel angle when the robot reports one (brought forward by its age)."""
        step = math.radians(STEER_DEG_PER_S) * dt
        self.est += max(-step, min(step, shown - self.est))
        if self.meas is None or self.spin:
            return
        front = self.mode == "C" or self.axle > 0
        pair = (0, 1) if front else (2, 3)
        i = max(pair, key=lambda k: abs(self.meas[k]))
        m = self.meas[i]
        age = MEAS_DELAY_S + (self.meas_age[i] if self.meas_age else 0.0)
        go = shown - m                               # the wheel has moved on toward the target since then
        m += max(-abs(go), min(abs(go), math.copysign(math.radians(STEER_DEG_PER_S) * min(age, 0.45), go)))
        d = 0.0 if abs(shown - m) < math.radians(0.2) else math.copysign(1.0, shown - m)   # direction of travel
        ahead = (self.est - m) * d if d else abs(self.est - m)
        if d and ahead < -MEAS_BEHIND:
            self.est = m - d * MEAS_BEHIND
        elif ahead > MEAS_ANCHOR:
            self.est = m + (d if d else math.copysign(1.0, self.est - m)) * MEAS_ANCHOR

    # ---- one cycle
    def step(self, axes, buttons, dt, pressed=None):
        """Returns (v, w, mode, lift) for this cycle, or None to quit.
        pressed: buttons pressed since the last call (from the events, so that a short tap between two cycles
        is not lost); None = work the presses out from the button states."""
        self.t += dt
        if pressed is None:
            pressed = {b for b in EDGE_BUTTONS if buttons.get(b) and not self.prev.get(b, False)}
        self.prev = {b: bool(buttons.get(b)) for b in EDGE_BUTTONS}
        r2 = (axes.get(A_R2, 0) + 32767) / 65534.0
        l2 = (axes.get(A_L2, 0) + 32767) / 65534.0
        r2 = 0.0 if r2 < TRIG_DEAD else min(1.0, r2)
        l2 = 0.0 if l2 < TRIG_DEAD else min(1.0, l2)
        lx = axes.get(A_LX, 0) / 32767.0
        self.stick_on = abs(lx) > (STICK_OFF if self.stick_on else STICK_ON)
        stick = max(-1.0, min(1.0, -lx)) if self.stick_on else 0.0             # stick left = +
        dpad = axes.get(A_DPAD_Y, 0)
        dpad = -1 if dpad < -16000 else (1 if dpad > 16000 else 0)    # -1 = up (Linux hat: up is negative)
        lift = "-"

        if buttons.get(B_PS) or B_PS in pressed:
            self.log("PS button: quit")
            return None
        if not self.armed and not self.inhibit:
            if A_R2 in axes and A_L2 in axes and r2 == 0.0 and l2 == 0.0:
                self.armed = True
                self.log("ARMED. Speed level %.2f m/s, mode %s" % (self.levels[self.level_i], self.mode_name()))
        if buttons.get(B_CIRCLE) or B_CIRCLE in pressed:
            if not self.stopped:
                self.log("Circle: STOP (release both triggers to continue)")
            self.stopped = True
        elif self.stopped and r2 == 0.0 and l2 == 0.0:
            self.stopped = False
            self.log("stop cleared")

        for b, change in ((B_L1, -1), (B_R1, +1)):            # L1 / R1: speed level down / up
            if b in pressed:
                self.level_i = max(0, min(len(self.levels) - 1, self.level_i + change))
                self.log("speed level %.2f m/s" % self.levels[self.level_i])
        level = self.levels[self.level_i]

        if B_CROSS in pressed:                                # Cross: spin mode on / off
            self.spin = not self.spin
            self._straight()
            self.log("SPIN mode ON: wheels to 52 deg; hold R2 or L2 and push the stick left/right to spin"
                     if self.spin else "SPIN mode OFF: wheels straight, mode %s" % self.mode_name())
        if B_SQUARE in pressed:
            self._straight()
            if self.spin:
                self.spin = False
                self.log("Square: SPIN mode OFF, wheels straight")
            else:
                self.log("Square: wheels straight")
        if B_TRIANGLE in pressed:
            if self.spin:
                self.log("Triangle ignored in spin mode (Cross to leave it first)")
            else:
                self.mode = "A" if self.mode == "C" else "C"
                self._straight()
                self.log("drive mode: %s (wheels straight)" % self.mode_name())

        v = w = 0.0
        moving = False
        self.hidden = False
        if self.spin:
            trig = max(r2, l2)
            if stick != 0.0:
                self.spin_sign = 1.0 if stick > 0 else -1.0
            w = self.spin_sign * SPIN_HOLD_W
            if self.armed and not self.stopped and trig > 0.0 and stick != 0.0:
                w = (1.0 if stick > 0 else -1.0) * trig * level / SPIN_WHEEL_FACTOR
                moving = True
            self.est = 0.0
        elif self.mode == "A":
            drive = (r2 - l2) * level if (self.armed and not self.stopped) else 0.0
            self._steer(stick)
            if drive != 0.0:
                want = 1.0 if drive > 0 else -1.0
                if want != self.axle:                          # direction change: the other axle will steer
                    self.axle = want
                    if abs(self.angle) > SWAP_MIN_ANGLE:
                        secs = math.degrees(abs(self.angle)) / STEER_DEG_PER_S + SWAP_EXTRA_S
                        self._wait("swap", 0.0, secs)
                        self.log("Ackermann %s: the steering moves to the %s wheels first, driving starts in "
                                 "%.1f s (keep the trigger held)" % ("backward" if want < 0 else "forward",
                                                                      "REAR" if want < 0 else "FRONT", secs))
            if self.wait_kind == "swap" and self.t < self.wait_until:
                if stick != 0.0:
                    self.wait_until += dt                      # still being steered: the wait does not run
                if self.meas is not None and self.t - self.wait_start > 0.4:
                    # measured: done as soon as the new axle is there and the other one is straight again
                    there = abs(self._pair(self.axle > 0) - self.angle) <= ARRIVED
                    cleared = abs(self._pair(self.axle < 0)) <= ARRIVED
                    if there and cleared:
                        self.wait_until = self.t
                    elif self.wait_until - self.t < 0.1 and self.t - self.wait_start < self.wait_max:
                        self.wait_until = self.t + 0.1          # not there yet: keep waiting (up to wait_max)
            if self.wait_kind == "swap" and self.t < self.wait_until:
                drive = 0.0
            if drive != 0.0:
                moving = True
            if abs(self.angle) < 1e-4:
                v, w = drive, 0.0
            elif drive != 0.0:
                v, w = drive, self.angle
            else:
                v, w = self.axle * HOLD_V, self.angle          # standing: the axle chosen by the last direction
            self._track(self.angle, dt)
        else:
            drive = (r2 - l2) * level if (self.armed and not self.stopped) else 0.0
            if drive != 0.0:
                moving = True
                self._steer(stick)
                c = max(-self.cs_max_curv, min(self.cs_max_curv, cs_curv_from_inner(self.angle)))
                v, w = drive, c * drive
                self._track(self.angle, dt)
            else:
                self._steer(stick, cs_standing=True)
                c = max(-self.cs_max_curv, min(self.cs_max_curv, cs_curv_from_inner(self.angle)))
                hold = cs_hold(c) if abs(self.angle) >= self.cs_min_angle - 1e-9 else None
                if hold:
                    v, w = hold
                elif abs(self.angle) > math.radians(0.05):
                    self.hidden = True                         # kept; the wheels are straight while standing
                self._track(self.angle if hold else 0.0, dt)

        # lift: moves while the D-pad is held, only while the robot stands still
        want = "U" if dpad < 0 else ("D" if dpad > 0 else "-")
        if want != "-" and moving:
            if self.lift_dir != "blocked":
                self.log("lift ignored: the robot is moving")
            self.lift_dir = "blocked"
        elif want == "-" or self.lift_dir != "blocked":
            if want != self.lift_dir:
                if want != "-":
                    self.log("lift moving %s (let go to stop)" % ("UP" if want == "U" else "DOWN"))
                elif self.lift_dir in ("U", "D"):
                    self.log("lift: stop")
            self.lift_dir = want
            lift = want
        if B_SHARE in pressed:
            if moving:
                self.log("lift reset ignored: the robot is moving")
            elif lift == "-":
                lift = "R"
                self.log("lift: back to default")
        # spin mode always goes out as type C (yaw rate): the field side's caps and holds read it that way
        return v, w, ("C" if self.spin else self.mode), lift

    def mode_name(self):
        return "Ackermann" if self.mode == "A" else "counter-steer"

    def steer_text(self):
        if self.spin:
            return "spin"
        deg = math.degrees(self.angle)
        m = self.measured_inner()
        seen = ", wheels %+.1f%s" % (math.degrees(self.est if m is None else m), " (estimated)" if m is None else "")
        if self.mode == "A":
            waiting = self.wait_kind == "swap" and self.t < self.wait_until
            return "steer to %+.1f deg %s%s%s" % (deg, "front" if self.axle > 0 else "rear", seen,
                                                " (axle change, waiting)" if waiting else "")
        return "steer to %+.1f deg%s%s" % (deg, seen, " (kept, wheels straight while standing)" if self.hidden else "")


# ---------------------------------------------------------------------------------------------------------------
# is a Bluetooth controller still sending?

class BtWatch:
    """A DualShock 4 on Bluetooth sends reports all the time (about 800 a second, also untouched). When its radio
    link hangs, Linux keeps the device and the last values: no error, no event (2026-12-02 16:53:51: the
    controller went silent, the bridge kept sending the last command for 26 minutes). This reads the Bluetooth
    adapter's received-packet counter (HCIGETDEVINFO, no special rights): no new packet for SILENT_S = silent.
    Not used for a USB controller (unplugging it removes the device, which the read notices)."""
    HCIGETDEVINFO = 0x800448D3
    FMT = "=H8s6sIB8s3xIIIHHHH10I"
    SILENT_S = 0.5

    def __init__(self, device):
        self.sock = None
        self.count = None
        self.t0 = self.last_change = time.monotonic()
        self.seen_stream = False        # the counter has been seen running
        try:
            js = os.path.basename(os.path.realpath(device))
            with open("/sys/class/input/%s/device/id/bustype" % js) as f:
                if f.read().strip() != "0005":
                    return                              # not Bluetooth
            self.sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_RAW, socket.BTPROTO_HCI)
            self.count = self._read()
        except (OSError, AttributeError, ValueError):
            self.sock = None

    def _read(self):
        buf = bytearray(struct.calcsize(self.FMT))
        fcntl.ioctl(self.sock.fileno(), self.HCIGETDEVINFO, buf)      # adapter hci0
        return struct.unpack(self.FMT, bytes(buf))[-10:][5]          # stat.acl_rx

    def active(self):
        return self.sock is not None

    def silent(self, now):
        """True when the controller has sent nothing for SILENT_S (only after it was seen sending)."""
        if self.sock is None:
            return False
        try:
            c = self._read()
        except OSError:
            return False
        if c != self.count:
            if c - self.count >= 5:
                self.seen_stream = True
            self.count, self.last_change = c, now
        if not self.seen_stream:                        # connected but never sent since the start
            return now - self.t0 > 1.5
        return now - self.last_change > self.SILENT_S

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None


# ---------------------------------------------------------------------------------------------------------------
# link to the field side (only with --ssh)

FIELD_SCRIPT = "/tmp/ps4_bridge_ros1.py"
FIELD_LOGIC = "/tmp/ps4_to_fieldpc.py"
# Both files must be complete in the container (the last line of each is the call of main()): a copy still in
# progress is refused with a message instead of running half a file (2026-12-02 21:36).
FIELD_CMD = ("docker exec -i nexus_rcs_test bash -c 'for f in %(f)s %(l)s; do if ! tail -n 1 $f 2>/dev/null | "
             "grep -q \"main()\"; then echo \"[field] $f missing or incomplete in the container: start with "
             "ps4_teleop.sh (it copies both files)\"; exit 9; fi; done; "
             "source /work/devel/setup.bash && exec python3 -u %(f)s %(args)s'")
RETRY_S = 3.0
UDP_PORT = 47810       # the field side listens here (inside the container, host network) while it runs
INFO_LATE_S = 1.5      # nothing heard from the field side (status 10/s by UDP, 1/s by SSH) for this long
ROBOT_LATE_S = 0.6     # the field side reports that its newest input is older than this


class Link:
    """The connection to the field side, started and restarted here.

    SSH starts the field script, carries its messages back and tells it when this side is gone. The controller
    input goes out twice with the same sequence number: as a line into SSH and as a UDP datagram straight to
    the field script, which uses whichever comes first. SSH is one TCP stream: on a weak Wi-Fi a few lost
    packets make it wait longer and longer before retrying, and everything behind waits too (2026-12-02: up to
    28 s). A lost datagram is just replaced by the next one 50 ms later. If UDP does not get through (a
    firewall), everything still works through SSH."""

    def __init__(self, host, say, field_log, field_args=""):
        self.host, self.say, self.field_log, self.field_args = host, say, field_log, field_args
        self.proc = None
        self.next_try = 0.0
        self.running = False       # the field side has said "ps4_bridge running"
        self.up_since = 0.0
        self.last_info = 0.0       # last sign of life (SSH hb or UDP status)
        self.robot_age = None      # s: age of the field side's newest input when it reported
        self.state = None          # dict from the last status
        self.late = False
        self.late_since = 0.0
        self.seq = 0
        self.token = ""
        self.udp = None
        self.udp_addr = None
        self.udp_rx = 0
        self.udp_reported = False
        self.fails = 0             # connection attempts in a row that never got to "running"

    def _resolve(self):
        """(family, address) of the field computer for UDP, from the SSH host name."""
        try:
            out = subprocess.run(["ssh", "-G", self.host], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                 timeout=5).stdout.decode()
            name = [ln.split(None, 1)[1] for ln in out.splitlines() if ln.startswith("hostname ")][0].strip()
            fam, _typ, _pro, _cn, addr = socket.getaddrinfo(name, UDP_PORT, type=socket.SOCK_DGRAM)[0]
            return fam, addr
        except (OSError, IndexError, subprocess.SubprocessError):
            return None, None

    def _note(self, p, fast):
        """A status from the field side. p = [seq, age ms, late, mode, level, spin, armed, stopped, target,
        wheel, flags, fr, fl, bl, br, lift, 4 ages]; fast = by UDP (10 a second)."""
        try:
            st = {"mode": p[3], "level": int(p[4]), "spin": p[5] == "1", "armed": p[6] == "1",
                  "stopped": p[7] == "1", "target": int(p[8]) / 1e4, "wheel": int(p[9]) / 1e4,
                  "flags": int(p[10]), "late_count": int(p[2]),
                  "meas": None if "x" in p[11:15] else tuple(int(x) / 1e4 for x in p[11:15]),
                  "lift": None if p[15] == "x" else int(p[15]) / 10.0}
            age = int(p[1]) / 1000.0
        except (ValueError, IndexError):
            return
        self.last_info = time.monotonic()
        self.robot_age = age
        self.state = st

    def _reader(self, proc):
        for raw in proc.stdout:
            line = raw.decode("utf-8", "replace").rstrip("\n")
            self.field_log.write(line + "\n")
            self.field_log.flush()
            if line.startswith("[field] hb"):
                self._note(line.split()[2:], False)
                continue
            if "ps4_bridge running" in line:
                self.running, self.last_info, self.up_since = True, time.monotonic(), time.monotonic()
                self.robot_age = None
            if " key_vel " not in line:                 # the published commands go to the log file only
                self.say(line, raw=True)

    def _udp_reader(self, sock, token):
        while True:
            try:
                data, _addr = sock.recvfrom(512)
            except OSError:
                return
            p = data.decode("ascii", "replace").split()
            if len(p) >= 18 and p[0] == "s" and p[1] == token:
                self._note(p[2:], True)
                self.udp_rx += 1

    def start(self):
        if self.fails == 0:
            self.say("connecting to the field side on %s ..." % self.host)
        self.running = self.late = self.udp_reported = False
        self.robot_age = self.state = None
        self.udp_rx = 0
        self.token = os.urandom(8).hex()
        fam, self.udp_addr = self._resolve()
        if self.udp is not None:
            self.udp.close()
        self.udp = None
        if fam is not None:
            try:
                self.udp = socket.socket(fam, socket.SOCK_DGRAM)
                threading.Thread(target=self._udp_reader, args=(self.udp, self.token), daemon=True).start()
            except OSError:
                self.udp = None
        args = "--udp-port %d --token %s %s" % (UDP_PORT, self.token, self.field_args)
        self.proc = subprocess.Popen(
            ["ssh", "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=3", "-o", "ConnectTimeout=5",
             "-o", "BatchMode=yes", self.host,
             FIELD_CMD % {"f": FIELD_SCRIPT, "l": FIELD_LOGIC, "args": args.strip()}],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, bufsize=0)
        os.set_blocking(self.proc.stdin.fileno(), False)
        threading.Thread(target=self._reader, args=(self.proc,), daemon=True).start()

    def up(self):
        return self.proc is not None and self.proc.poll() is None

    def send(self, text):
        """Send one input message (without the leading "i" and sequence number) both ways.
        False = SSH has ended (the caller reports it)."""
        if not self.up():
            return False
        self.seq += 1
        try:
            os.write(self.proc.stdin.fileno(), ("i %d %s\n" % (self.seq, text)).encode())
        except BlockingIOError:
            pass                                      # SSH stream stalled: the datagram below still goes
        except OSError:
            return False
        if self.udp is not None:
            try:
                self.udp.sendto(("i %s %d %s" % (self.token, self.seq, text)).encode(), self.udp_addr)
            except OSError:
                pass
        return True

    def drop(self):
        if self.proc is not None:
            try:
                self.proc.kill()
            except OSError:
                pass
        self.proc = None
        self.running = False
        self.next_try = time.monotonic() + RETRY_S

    def close(self):
        """Orderly end: closing stdin makes the field side send zeros, key_lock False and exit."""
        if self.proc is not None:
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            try:
                self.proc.wait(timeout=6)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        if self.udp is not None:
            self.udp.close()


def state_text(st, levels):
    """One line for the terminal from the field side's status."""
    mode = "spin" if st["spin"] else ("Ackermann" if st["mode"] == "A" else "counter-steer")
    level = levels[min(st["level"], len(levels) - 1)]
    fl = st["flags"]
    if st["spin"]:
        steer = "wheels at 52 deg"
    else:
        m = st["meas"]
        if m is not None:
            pair = (m[2], m[3]) if (st["mode"] == "A" and fl & 4) else (m[0], m[1])
            seen = "wheels %+.1f" % math.degrees(max(pair, key=abs))
        else:
            seen = "wheels %+.1f (estimated)" % math.degrees(st["wheel"])
        steer = "steer to %+.1f deg%s, %s%s%s" % (
            math.degrees(st["target"]), (" rear" if fl & 4 else " front") if st["mode"] == "A" else "", seen,
            " (axle change, waiting)" if fl & 2 else "", " (kept, wheels straight while standing)" if fl & 1 else "")
    extra = ("" if st["armed"] else " | NOT ARMED: release both triggers") + (" | STOPPED (Circle)" if st["stopped"] else "")
    lift = "" if st["lift"] is None else " | lift %.0f mm%s" % (st["lift"], " moving" if fl & 8 else "")
    return "%s | level %.2f m/s | %s%s%s" % (mode, level, steer, lift, extra)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="/dev/input/js0")
    ap.add_argument("--max-speed", type=float, default=0.5, help="highest speed level, m/s (field side caps 0.5)")
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--cs-min-radius", type=float, default=CS_MIN_RADIUS_DEFAULT,
                    help="counter-steer smallest radius, m; must equal the base controller's min_curvature_radius "
                         "(default 5.5 = original; lowest allowed 4.95)")
    ap.add_argument("--ssh", metavar="HOST", help="start and keep the link to the field side on HOST (e.g. "
                    "nexus-fieldpc-wifi): the control then runs there. Without it the control runs here and "
                    "command lines \"v w mode lift\" go to stdout (for checking)")
    ap.add_argument("--log-dir", default=None, help="with --ssh: folder for the two log files "
                                                    "(default ~/test_logs/<date>_field_pc)")
    ap.add_argument("--lift-invert", action="store_true", help="with --ssh: lift up = larger mm (field side)")
    a = ap.parse_args()
    if a.cs_min_radius < CS_MIN_RADIUS_LOWEST:
        sys.stderr.write("--cs-min-radius below %.2f m would drive the inner steering actuator to its end\n"
                         % CS_MIN_RADIUS_LOWEST)
        return 2

    managed = bool(a.ssh)
    lap_log = field_log = None
    if managed:
        log_dir = a.log_dir or os.path.expanduser(time.strftime("~/test_logs/%Y-%m-%d_field_pc"))
        os.makedirs(log_dir, exist_ok=True)
        stamp = time.strftime("%H%M%S")
        lap_log = open(os.path.join(log_dir, "ps4_laptop_%s.txt" % stamp), "w")
        field_log = open(os.path.join(log_dir, "ps4_field_%s.txt" % stamp), "w")
    out_lock = threading.Lock()

    def say(text, raw=False, term=True):
        """One line to the terminal (stderr) and to the laptop log; raw = a line of the field side."""
        line = text if raw else time.strftime("%H:%M:%S ") + text
        with out_lock:
            if term:
                sys.stderr.write(line + "\n")
                sys.stderr.flush()
            if lap_log is not None and not raw:
                lap_log.write(line + "\n")
                lap_log.flush()

    def open_controller():
        return os.open(a.device, os.O_RDONLY | os.O_NONBLOCK)

    try:
        fd = open_controller()
    except OSError as exc:
        say("cannot open %s: %s" % (a.device, exc.strerror))
        return 2
    br = Bridge(a.max_speed, say, a.cs_min_radius)       # here only without --ssh; with it the field side runs one
    btw = BtWatch(a.device)
    silent_flag = False
    field_args = "--max-speed %g --cs-min-radius %g%s" % (a.max_speed, a.cs_min_radius,
                                                         " --lift-invert" if a.lift_invert else "")
    link = Link(a.ssh, say, field_log, field_args) if managed else None
    axes, buttons, pressed = {}, {}, set()
    events, ev_id = [], 0           # the last button presses with a running number (sent with every message)
    keep = None                     # (mode, level) the field side last reported
    restore_val = None              # what to restore in a new session = keep at the moment the link was lost
    last_status = None
    last_term = 0.0
    period = 1.0 / a.rate
    next_t = time.monotonic()
    say("controller %s open; speed levels %s m/s; counter-steer radius >= %.2f m (%.1f to %.1f deg standing "
        "still, 0 to %.1f deg driving)%s"
        % (a.device, ", ".join("%.2f" % s for s in br.levels), a.cs_min_radius, math.degrees(br.cs_min_angle),
           math.degrees(br.cs_max_angle), math.degrees(br.cs_max_angle),
           "; the control runs on the field side" if managed else "; release both triggers to arm"))
    say("controller on %s" % ("Bluetooth: watched, the robot is stopped if it sends nothing for 0.5 s"
                                if btw.active() else "USB (or not Bluetooth): no radio watch needed"))
    if managed:
        link.start()
    rc = 0
    was_running = False
    quit_at = None
    try:
        while True:
            timeout = max(0.0, next_t - time.monotonic())
            ready, _, _ = select.select([fd], [], [], timeout) if fd is not None else ([], [], [])
            if fd is None and timeout:
                time.sleep(timeout)
            if ready:
                try:
                    data = os.read(fd, SIZE * 64)
                except BlockingIOError:
                    data = b"x"
                except OSError:
                    data = b""
                if not data:
                    if not managed:
                        raise OSError("controller disconnected")
                    say("*** CONTROLLER LOST: the robot is stopped. Reconnect it (USB cable or PS button); then "
                        "release both triggers to re-arm")
                    os.close(fd)
                    fd = None
                    axes.clear()
                    buttons.clear()
                    br.disarm()
                elif data != b"x":
                    for i in range(0, len(data) - SIZE + 1, SIZE):
                        _t, value, typ, num = struct.unpack(FMT, data[i:i + SIZE])
                        if typ & ~INIT == BTN:
                            if value and not typ & INIT and not buttons.get(num):
                                pressed.add(num)
                                ev_id += 1
                                events = (events + [(ev_id, num)])[-8:]
                            buttons[num] = value
                        elif typ & ~INIT == AXIS:
                            axes[num] = value
                if time.monotonic() < next_t:
                    continue
            now = time.monotonic()
            next_t += period
            if next_t < now:
                next_t = now + period
            if fd is None and int(now) != int(now - period):       # controller gone: try once a second
                try:
                    fd = open_controller()
                    btw.close()
                    btw = BtWatch(a.device)                 # it may have come back on the other connection
                    silent_flag = br.inhibit = False
                    say("controller is back (%s): release both triggers to arm"
                        % ("Bluetooth" if btw.active() else "USB"))
                except OSError:
                    pass

            if btw.active() and fd is not None:
                quiet = btw.silent(now)
                if quiet and not silent_flag:
                    say("*** CONTROLLER SILENT: connected, but nothing is arriving from it over Bluetooth. The "
                        "robot is stopped. Press the PS button on the controller or plug in its USB cable")
                    br.disarm()
                elif silent_flag and not quiet:
                    say("controller is sending again: release both triggers to arm")
                silent_flag = quiet
                if quiet:
                    br.disarm()

            if not managed:                              # the control runs here; command lines to stdout
                br.inhibit = silent_flag
                out = br.step(axes, buttons, period, pressed)
                pressed = set()
                if out is None:
                    break
                v, w, mode, lift = out
                sys.stdout.write("%.6f %.6f %s %s\n" % (v, w, mode, lift))
                sys.stdout.flush()
                status = (round(v, 3), round(w, 3), mode, br.steer_text(), br.levels[br.level_i])
                if status != last_status:
                    show = now - last_term >= 0.33
                    say("cmd v=%+.3f m/s  %s  [%s, %s, level %.2f]" % (
                        v, ("angle=%+.3f rad" % w) if mode == "A" else ("w=%+.3f rad/s" % w),
                        "spin" if br.spin else br.mode_name(), br.steer_text(), br.levels[br.level_i]), term=show)
                    last_status = status
                    last_term = now if show else last_term
                continue

            # ---- with --ssh: send what the hands do, show what the field side reports
            if B_PS in pressed and quit_at is None:
                say("PS button: quit")
                quit_at = now + 0.4                      # let the press reach the field side first
            pressed = set()
            if quit_at is not None and now >= quit_at:
                break
            if link.running and not was_running:
                was_running = True
                link.fails = 0
                say("LINK UP%s. Release both triggers to arm" % (
                    "" if restore_val is None else ": back in mode %s, speed level %.2f"
                    % ("Ackermann" if restore_val[0] == "A" else "counter-steer",
                       br.levels[min(restore_val[1], len(br.levels) - 1)])))
            lost = fd is None or silent_flag
            held = sum(1 << b for b, val in buttons.items() if val and b < 16)
            restore = "-" if (restore_val is None or not link.running or now - link.up_since > 2.0) \
                else "%s%d" % restore_val
            text = "%d %d %d %d %d %d %s %s" % (
                0 if lost else axes.get(A_LX, 0), REL_AXIS if lost else axes.get(A_L2, REL_AXIS),
                REL_AXIS if lost else axes.get(A_R2, REL_AXIS), 0 if lost else axes.get(A_DPAD_Y, 0),
                0 if lost else held, 1 if (lost or A_R2 not in axes or A_L2 not in axes) else 0, restore,
                ",".join("%d:%d" % e for e in events) if events else "-")
            if link.proc is None:
                if now >= link.next_try:
                    events = []                          # presses made without a link are not replayed
                    link.start()
            elif not link.send(text):
                code = link.proc.poll()
                if was_running:
                    say("*** LINK LOST%s: the robot stops by itself. Trying again every %.0f s; the drive mode "
                        "and speed level come back, the steering starts straight"
                        % ("" if code is None else " (ssh ended, code %s)" % code, RETRY_S))
                    link.fails = 1
                else:
                    link.fails += 1
                    if link.fails in (1, 2) or link.fails % 10 == 0:
                        say("*** NO LINK to the robot (ssh ended, code %s; tried %d time%s). Still trying "
                            "every %.0f s: is the robot Wi-Fi up (nmcli con up v36)?"
                            % (code, link.fails, "" if link.fails == 1 else "s", RETRY_S))
                link.drop()
                restore_val = keep if keep is not None else restore_val
                was_running = False
                last_status = None
                continue
            if link.running:
                gap = now - link.last_info
                age = link.robot_age
                behind = age is not None and age > ROBOT_LATE_S and now - link.up_since > 2.0
                if (gap > INFO_LATE_S or behind) and not link.late:
                    link.late, link.late_since = True, now - (gap if gap > INFO_LATE_S else age)
                    say("*** LINK LATE: %s. The robot goes on with a steering motion for up to 2 s and stops "
                        "driving after 0.5 s" % ("nothing heard from the robot for %.1f s" % gap
                                                 if gap > INFO_LATE_S else "the robot has had no input for %.1f s" % age))
                elif link.late and gap < 0.8 and not behind:
                    link.late = False
                    say("link OK again (after %.1f s)" % (now - link.late_since))
                if not link.udp_reported and now - link.up_since > 3.0:
                    link.udp_reported = True
                    say("fast path (UDP port %d): %s" % (UDP_PORT, "active" if link.udp_rx > 0 else
                        "NOT available: input goes through SSH only (slower to recover on a weak Wi-Fi)"))
                st = link.state
                if st is not None:
                    keep = (st["mode"], st["level"])
                    text = state_text(st, br.levels)
                    key = (text.split(" | steer")[0], round(math.degrees(st["target"]), 1),
                           None if st["lift"] is None else round(st["lift"]), text.split("|")[-1])
                    if key != last_status:
                        show = now - last_term >= 0.33 or last_status is None or key[0] != last_status[0]
                        say(text, term=show)
                        last_status = key
                        last_term = now if show else last_term
    except BrokenPipeError as exc:
        say("ending: link to the field computer lost (%s)" % exc)
        rc = 3
    except OSError as exc:
        say("ending: %s" % exc)
        rc = 4
    except KeyboardInterrupt:
        say("Ctrl-C: quit")
    finally:
        if managed:
            try:
                for _ in range(4):                        # hands off, so that nothing is held while it ends
                    link.send("0 %d %d 0 0 1 - -" % (REL_AXIS, REL_AXIS))
                    time.sleep(0.05)
            except Exception:
                pass
            link.close()
            say("bridge ended")
        else:
            try:
                for _ in range(5):
                    sys.stdout.write("0.000000 0.000000 %s -\n" % br.mode)
                    sys.stdout.flush()
                    time.sleep(0.05)
            except Exception:
                pass
        if fd is not None:
            os.close(fd)
    return rc


if __name__ == "__main__":
    sys.exit(main())
