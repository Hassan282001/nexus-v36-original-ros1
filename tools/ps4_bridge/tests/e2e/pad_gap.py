"""Controller script for the gap test: Ackermann, stick held 5 s, later R2 held, then PS."""
import struct, sys, time, os
fd = os.open(sys.argv[1], os.O_WRONLY); t0 = time.time()
def ev(v, typ, num): os.write(fd, struct.pack("IhBB", 0, v, typ, num))
def at(t): time.sleep(max(0, t0 + t - time.time()))
ev(-32767, 0x82, 2); ev(-32767, 0x82, 5); ev(0, 0x82, 0); ev(0, 0x82, 7)
at(2.0); ev(1, 1, 2); time.sleep(0.02); ev(0, 1, 2)        # Triangle -> Ackermann
at(3.0); ev(-32767, 2, 0); at(7.3); ev(0, 2, 0)            # stick left for 4.3 s  (link cut 4.5-6.0 s)
at(9.0); ev(0, 2, 5); at(12.0); ev(-32767, 2, 5)           # R2 half for 3 s       (link cut 10.0-11.0 s)
at(13.0); ev(1, 1, 10)                                     # PS
time.sleep(2); os.close(fd)
