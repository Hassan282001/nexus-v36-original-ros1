import struct, sys, time, os
fd = os.open(sys.argv[1], os.O_WRONLY); t0 = time.time()
def ev(v, typ, num): os.write(fd, struct.pack("IhBB", 0, v, typ, num))
def at(t): time.sleep(max(0, t0 + t - time.time()))
ev(-32767, 0x82, 2); ev(-32767, 0x82, 5); ev(0, 0x82, 0); ev(0, 0x82, 7)
at(2.0); ev(1, 1, 2); time.sleep(0.02); ev(0, 1, 2)        # Triangle -> Ackermann
at(3.0); ev(-32767, 2, 0); at(5.0); ev(0, 2, 0)            # stick left 2 s -> 8 deg
at(6.0); ev(0, 2, 5)                                       # R2 half: drive
at(14.0); ev(-32767, 2, 5)                                 # release
at(15.0); ev(1, 1, 8); time.sleep(0.02); ev(0, 1, 8)       # Share: lift to default
at(19.0); ev(1, 1, 10)                                     # PS
time.sleep(2); os.close(fd)
