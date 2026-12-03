# Lift stand-in: moves toward the target at up to VMAX with braking ACC, and reports its position LAG late and
# only every FB_PERIOD (stepped readings, like the real feedback). Set the numbers before the first target.
import threading, time, rospy
pos = 120.0; target = None; speed = 0.0; moves = []
VMAX, ACC, LAG, FB_PERIOD, DT = 38.0, 150.0, 0.08, 0.10, 0.01
def run():
    global pos, speed
    from std_msgs.msg import Float64
    hist = []; last_fb = 0.0
    while True:
        now = time.monotonic()
        if target is not None:
            d = target - pos
            stop_dist = speed * speed / (2 * ACC)
            want = 0.0 if abs(d) < 0.2 else (VMAX if d > 0 else -VMAX)
            if abs(d) <= stop_dist + 0.2 and (d > 0) == (speed > 0):
                want = 0.0
            speed += max(-ACC * DT, min(ACC * DT, want - speed))
            pos += speed * DT
            moves.append((now, pos, speed))
        hist.append((now, pos)); del hist[:-200]
        if now - last_fb >= FB_PERIOD:
            last_fb = now
            old = [h for h in hist if now - h[0] >= LAG]
            rep = old[-1][1] if old else hist[0][1]
            for n in (9, 10, 11, 12):
                cb = rospy.SUBS.get("/nexus/node_%d/feedback/mm" % n)
                if cb: cb(Float64(rep))
        time.sleep(DT)
threading.Thread(target=run, daemon=True).start()
