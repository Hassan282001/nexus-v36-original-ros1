#!/usr/bin/env python3
# fake ssh: "-G host" -> hostname 127.0.0.1; otherwise run the real field script locally and relay stdin to it,
# FREEZING the relay between E2E_STALL_FROM and E2E_STALL_TO seconds (like a TCP stream waiting to retransmit).
import sys, os, re, subprocess, threading, time
if "-G" in sys.argv:
    print("hostname 127.0.0.1"); sys.exit(0)
cmd = sys.argv[-1]
m = re.search(r"--udp-port (\d+) --token (\w+)(.*?)'", cmd)
port, token, rest = int(m.group(1)), m.group(2), m.group(3).split()
if os.environ.get("E2E_NO_UDP"): port += 1            # the laptop's datagrams go nowhere = a firewall
child = subprocess.Popen([sys.executable, "-u", os.path.join(os.path.dirname(os.path.realpath(__file__)), "field_runner.py"), "--udp-port", str(port), "--token", token] + rest,
                         stdin=subprocess.PIPE, stdout=sys.stdout, stderr=subprocess.STDOUT, bufsize=0)
t0 = time.monotonic(); a, b = float(os.environ.get("E2E_STALL_FROM", 1e9)), float(os.environ.get("E2E_STALL_TO", 0))
# E2E_DIE_FIRST=<seconds> with E2E_COUNT=<file>: the first connection dies after that time (a lost link)
die = None
if os.environ.get("E2E_DIE_FIRST") and os.environ.get("E2E_COUNT"):
    cf = os.environ["E2E_COUNT"]; n = int(open(cf).read()) + 1 if os.path.exists(cf) else 1
    open(cf, "w").write(str(n))
    if n == 1: die = float(os.environ["E2E_DIE_FIRST"])
if die is not None:
    def killer():
        time.sleep(die); child.kill(); os._exit(255)
    threading.Thread(target=killer, daemon=True).start()
while True:
    data = os.read(0, 65536)
    while a <= time.monotonic() - t0 < b: time.sleep(0.02)   # stalled: hold everything
    if not data: break
    child.stdin.write(data)
child.stdin.close(); child.wait()
