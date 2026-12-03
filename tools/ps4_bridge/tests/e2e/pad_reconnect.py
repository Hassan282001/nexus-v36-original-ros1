"""Controller script for the reconnect test: Ackermann, level 0.15; the link dies and comes back; drive; PS."""
import struct, sys, time, os
fd = os.open(sys.argv[1], os.O_WRONLY); t0 = time.time()
def ev(v, typ, num): os.write(fd, struct.pack("IhBB", 0, v, typ, num))
def at(t): time.sleep(max(0, t0 + t - time.time()))
ev(-32767, 0x82, 2); ev(-32767, 0x82, 5); ev(0, 0x82, 0); ev(0, 0x82, 7)
at(2.0); ev(1, 1, 2); time.sleep(0.02); ev(0, 1, 2)        # Triangle -> Ackermann
at(2.5); ev(1, 1, 5); time.sleep(0.02); ev(0, 1, 5)        # R1
at(3.0); ev(1, 1, 5); time.sleep(0.02); ev(0, 1, 5)        # R1 -> 0.15
at(13.0); ev(0, 2, 5); at(14.5); ev(-32767, 2, 5)          # after the reconnect: R2 half
at(15.5); ev(1, 1, 10)                                     # PS
time.sleep(2); os.close(fd)
