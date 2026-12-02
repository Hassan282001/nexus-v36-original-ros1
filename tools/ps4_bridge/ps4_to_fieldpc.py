#!/usr/bin/env python3
"""PS4 controller on the laptop -> speed commands for the ORIGINAL ROS 1 system on the field computer.

Laptop side (standard library only). Reads /dev/input/js0 (DualShock 4, Linux hid-playstation numbering
as jstest shows it: buttons 0 Cross, 1 Circle, 10 PS; axes 0 left stick X, 2 L2, 5 R2) and writes
one line "<linear m/s> <angular rad/s>" to stdout 20 times a second. stdout is piped over SSH into
ps4_bridge_ros1.py inside the field computer's bcs container, which publishes /nexus/key_vel exactly
like the original keyboard teleop (out-of-phase mode: angular = yaw rate).

Controls (nothing held = 0):
  R2           forward, proportional, up to --vmax
  L2           backward, proportional, up to --vmax
  left stick   turn left/right while R2 or L2 is pressed (yaw rate up to --wmax)
  Cross + left stick   spin on the spot (no forward speed)
  Circle       stop; stays stopped until both triggers are released
  PS button    quit (sends zeros, the field side then stops)

Not armed (only zeros) until both triggers have been seen fully released after start.
Status goes to stderr. Written 2026-12-01 for the first run of the original system on robot V3-6.
"""
import argparse
import os
import select
import struct
import sys
import time

FMT = "IhBB"
SIZE = struct.calcsize(FMT)
BTN, AXIS, INIT = 0x01, 0x02, 0x80
B_CROSS, B_CIRCLE, B_PS = 0, 1, 10
A_LX, A_L2, A_R2 = 0, 2, 5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="/dev/input/js0")
    ap.add_argument("--vmax", type=float, default=0.1, help="m/s at full trigger (field side caps 0.15)")
    ap.add_argument("--wmax", type=float, default=0.1, help="rad/s at full stick (field side caps 0.15)")
    ap.add_argument("--rate", type=float, default=20.0)
    a = ap.parse_args()

    def log(text):
        sys.stderr.write(time.strftime("%H:%M:%S ") + text + "\n")
        sys.stderr.flush()

    def send(v, w):
        sys.stdout.write("%.4f %.4f\n" % (v, w))
        sys.stdout.flush()

    try:
        fd = os.open(a.device, os.O_RDONLY | os.O_NONBLOCK)
    except OSError as exc:
        log("cannot open %s: %s" % (a.device, exc.strerror))
        return 2
    axes, buttons = {}, {}
    armed = stopped = False
    last_status = None
    period = 1.0 / a.rate
    next_t = time.monotonic()
    log("controller %s open; vmax %.2f m/s, wmax %.2f rad/s; release both triggers to arm" % (a.device, a.vmax, a.wmax))
    try:
        while True:
            timeout = max(0.0, next_t - time.monotonic())
            ready, _, _ = select.select([fd], [], [], timeout)
            if ready:
                try:
                    data = os.read(fd, SIZE * 64)
                except BlockingIOError:
                    data = b"x"
                if not data:
                    raise OSError("controller disconnected")
                if data != b"x":
                    for i in range(0, len(data) - SIZE + 1, SIZE):
                        _t, value, typ, num = struct.unpack(FMT, data[i:i + SIZE])
                        if typ & ~INIT == BTN:
                            buttons[num] = value
                        elif typ & ~INIT == AXIS:
                            axes[num] = value
                if time.monotonic() < next_t:
                    continue
            next_t += period
            if next_t < time.monotonic():
                next_t = time.monotonic() + period

            r2 = (axes.get(A_R2, 0) + 32767) / 65534.0     # 0 released .. 1 full
            l2 = (axes.get(A_L2, 0) + 32767) / 65534.0
            lx = axes.get(A_LX, 0) / 32767.0                # left = -1
            r2 = 0.0 if r2 < 0.05 else min(1.0, r2)
            l2 = 0.0 if l2 < 0.05 else min(1.0, l2)
            turn = 0.0 if abs(lx) < 0.1 else -lx            # stick left = turn left = +yaw

            if buttons.get(B_PS):
                log("PS button: quit")
                break
            if not armed:
                if A_R2 in axes and A_L2 in axes and r2 == 0.0 and l2 == 0.0:
                    armed = True
                    log("ARMED")
            if buttons.get(B_CIRCLE):
                if not stopped:
                    log("Circle: STOP (release both triggers to continue)")
                stopped = True
            elif stopped and r2 == 0.0 and l2 == 0.0:
                stopped = False
                log("stop cleared")

            v = w = 0.0
            if armed and not stopped:
                if buttons.get(B_CROSS):
                    w = turn * a.wmax                       # spin on the spot
                else:
                    v = (r2 - l2) * a.vmax
                    w = turn * a.wmax if v != 0.0 else 0.0
            send(v, w)
            status = (round(v, 3), round(w, 3), armed, stopped)
            if status != last_status:
                log("cmd v=%+.3f m/s  w=%+.3f rad/s" % (v, w))
                last_status = status
    except (OSError, BrokenPipeError) as exc:
        log("ending: %s" % exc)
    except KeyboardInterrupt:
        log("Ctrl-C: quit")
    finally:
        try:
            for _ in range(5):
                send(0.0, 0.0)
                time.sleep(0.05)
        except Exception:
            pass
        os.close(fd)
    return 0


if __name__ == "__main__":
    sys.exit(main())
