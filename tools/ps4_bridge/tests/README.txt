Offline tests of the PS4 bridge (no robot, no ROS, no CAN device needed). Run from this folder.

  python3 test_steer.py           43 checks of the steering MOTION: the bridge commands go through bcmodel.py (a
                                  model of the original base controller + CAN node rounding) to four actuator
                                  models that behave like the robot's (4.2 deg/s, braking when the target is
                                  within 0.7 deg, speeds scaled like the original steering controller, a new
                                  position only 4 times a second). Measures: the fastest actuator never slows
                                  while the stick is held (Ackermann, counter-steer, through straight, spin),
                                  one stop without coming back, with actuators from 3 to 5 deg/s and with or
                                  without measured angles. The version of 2026-12-02 18:04 fails it (counter-
                                  steer down to 0.6 deg/s), as on the robot.
  python3 test_spec.py            38 checks of everything else: mode only by Triangle and 0 rpm on every standing
                                  command (2 x 100000 random cycles), speed levels, spin, lift, latches, re-arming
  python3 run_field.py            14 checks of the real field script (ps4_bridge_ros1.py) through fieldrig.py
                                  (stand-ins for ROS, the lift and four steering actuators): raw input in,
                                  arming, driving, EVEN STEERING THROUGH A 1.5 s GAP in the input, stop after
                                  a 3.2 s gap, presses acted on once, inhibit, lift, end of input
  python3 run_lift_random.py 150 0.08 0.10     60 random D-pad holds; arguments = lift braking mm/s2, feedback
                                  delay s, feedback period s (also tried: 100 0.15 0.10 and 150 0.05 0.05)
  python3 stroke_check.py         steering actuator mm for every full-lock case (0-300 mm)

  e2e/  end to end: the real laptop script with --ssh against the real field script. fake_ssh.py must be first
        in PATH under the name "ssh" (a link to it): it answers "ssh -G", runs e2e/field_runner.py (field script +
        stand-ins) and relays the input. Environment: E2E_DUMP = file for the published commands (+ ".wheels");
        E2E_STALL_FROM / E2E_STALL_TO = freeze the SSH stream; E2E_NO_UDP=1 = block the UDP path; E2E_DROP="4.5-6,
        10-11" = nothing gets through at all in these seconds; E2E_DIE_FIRST=6 with E2E_COUNT=<file> = the first
        connection dies after 6 s. pad.py / pad_gap.py / pad_reconnect.py write controller events into a FIFO
        given as --device. Results 2026-12-02: link cut 1.5 s inside a 4.3 s stick hold -> wheel at 4.20 deg/s
        throughout; link cut 1 s while driving -> speed 0 after 0.5 s, then on; link lost and back -> Ackermann
        and level 0.15 restored.
Results 2026-12-02 evening: all pass.
