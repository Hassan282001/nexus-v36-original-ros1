"""60 random D-pad holds (0.05-3 s, up and down) against the stepped-feedback lift: never a move back after the
release, and how far it runs on. Usage: run_lift_random.py ACC LAG FB_PERIOD"""
import sys, random, time
import fieldrig, lift_sim
cfg = [float(x) for x in sys.argv[1:4]]
lift_sim.ACC, lift_sim.LAG, lift_sim.FB_PERIOD = cfg
random.seed(11); marks = []
def script(f):
    f.hold(1.0)
    for i in range(60):
        hold = random.choice([0.05, 0.1, 0.15, 0.2, 0.3, 0.5, 0.8, 1.2, 2.0, 3.0]) * random.uniform(0.8, 1.2)
        d = 1 if (lift_sim.pos < 180 or (lift_sim.pos < 290 and random.random() < 0.5)) else -1
        t0 = time.monotonic(); f.hold(hold, dy=d); t1 = time.monotonic(); f.hold(1.6)
        marks.append((d, hold, t0, t1, time.monotonic()))
sys.argv = sys.argv[:1]
fieldrig.run(script, lift_start=230.0)
mv = lift_sim.moves; worst_back = 0.0; worst_on = 0.0; n_back = 0; rows = []
for d, hold, t0, t1, t2 in marks:
    after = [(t, p) for t, p, s in mv if t1 <= t <= t2]
    if not after: continue
    ext = max((p - after[0][1]) * d for t, p in after); rest = (after[-1][1] - after[0][1]) * d
    back = ext - rest
    worst_back = max(worst_back, back); worst_on = max(worst_on, ext); n_back += back > 0.5
    rows.append((hold, ext, back))
print("ACC %s LAG %s FB %s: %d holds, came back > 0.5 mm: %d, worst come-back %.2f mm, longest run-on after release %.1f mm"
      % (cfg[0], cfg[1], cfg[2], len(rows), n_back, worst_back, worst_on))
print("RESULT", "OK" if n_back == 0 and worst_on <= 24 else "FAILED")
