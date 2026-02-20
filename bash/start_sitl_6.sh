#!/usr/bin/env bash
set -e

ARDUPILOT_DIR="$HOME/ardupilot"
SIMVEH="$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py"

# Eski instance'ları kapat
killall -9 arducopter mavproxy.py 2>/dev/null || true
sleep 2

# Lider (sysid 1) -> 14550
gnome-terminal --tab --title="SITL LIDER (sysid=1)" -- bash -c \
"$SIMVEH -v ArduCopter -f gazebo-iris -I0 --sysid 1 --out=udp:127.0.0.1:14550 --no-rebuild; exec bash"
sleep 2

# Takipçiler -> 14560,14570,14580,14590,14600
for i in {1..5}; do
  sysid=$((i+1))
  outport=$((14550 + i*10))
  gnome-terminal --tab --title="SITL DRONE $sysid (I=$i)" -- bash -c \
  "$SIMVEH -v ArduCopter -f gazebo-iris -I$i --sysid $sysid --out=udp:127.0.0.1:$outport --no-rebuild; exec bash"
  sleep 2
done

echo "OK) 6 SITL başlatıldı (14550..14600)."

