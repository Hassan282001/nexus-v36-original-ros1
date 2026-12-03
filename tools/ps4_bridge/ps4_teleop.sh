#!/bin/bash
# PS4 teleop for the ORIGINAL ROS 1 system. One command for everything:
#   1. copies the two bridge files into the test container's /tmp (only if they differ from what is there),
#   2. starts the laptop side, which opens and keeps the link to the field side (ps4_to_fieldpc.py --ssh).
#
#   ps4_teleop.sh [options of ps4_to_fieldpc.py]        e.g.  ps4_teleop.sh --cs-min-radius 4.95
#   PS4_HOST=nexus-fieldpc ps4_teleop.sh ...             (direct cable instead of the robot Wi-Fi)
#
# Needs: the original system ENABLED_MANUAL (container nexus_rcs_test running).
# The control runs on the field side (ps4_bridge_ros1.py with the logic of ps4_to_fieldpc.py), next to the robot;
# the laptop sends what the hands do and shows what the field side reports. Both files are copied under a
# temporary name and renamed, so they are never half-written; missing or incomplete files are refused.
#
# Link: "*** LINK LATE" = the robot has had no input for 0.6 s (it goes on with a steering motion for up to 2 s
# and stops driving after 0.5 s); "*** LINK LOST" = SSH ended (noticed after about 6 s): a new try every 3 s, the
# drive mode and speed level come back, the steering starts straight, both triggers must be released to re-arm.
# PS button or Ctrl-C ends it. Logs: ~/test_logs/<date>_field_pc/ps4_{laptop,field}_<time>.txt
# Written 2026-12-02.

HOST=${PS4_HOST:-nexus-fieldpc-wifi}
DIR=$(dirname "$(readlink -f "$0")")
for f in ps4_to_fieldpc.py ps4_bridge_ros1.py; do
    want=$(md5sum < "$DIR/$f" | cut -d' ' -f1)
    for try in 1 2 3; do
        have=$(ssh -n -o ConnectTimeout=8 "$HOST" "docker exec nexus_rcs_test md5sum /tmp/$f 2>/dev/null" | cut -d' ' -f1)
        if [ "$have" = "$want" ]; then
            echo "$(date +%T) field side: $f is up to date"
            continue 2
        fi
        echo "$(date +%T) field side: copying $f (try $try) ..."
        ssh -o ConnectTimeout=8 "$HOST" "docker exec -i nexus_rcs_test sh -c 'cat > /tmp/$f.new && mv /tmp/$f.new /tmp/$f'" < "$DIR/$f"
    done
    echo "$(date +%T) could not copy $f into the container on $HOST. Is the robot Wi-Fi up (nmcli con up v36) and"
    echo "         the original system running (docker ps on the field computer shows nexus_rcs_test)?"
    exit 1
done
exec python3 -u "$DIR/ps4_to_fieldpc.py" --ssh "$HOST" "$@"
