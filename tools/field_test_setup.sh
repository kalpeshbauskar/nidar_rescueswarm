#!/bin/bash
# Prepares a two-drone simulator test from a folder made by the Plan page.
#   bash field_test_setup.sh ~/sim_test/irregular
F=$(realpath "${1:-$HOME/sim_test/irregular}"); R=~/nidar_rescueswarm
for f in search_drone1.plan search_drone2.plan survivors.txt; do
  [ -s "$F/$f" ] || { echo "STOP: $F/$f is missing"; exit 1; }
done
pkill -f bin/arducopter; pkill -f mavproxy.py; pkill -f sim_survivors.py; sleep 2
for d in 1 2; do
  i=$((d - 1)); p=57$((6 + i)); out=$((14600 + 10 * i)); mkdir -p "$F/drone$d"
  read -r home alt < <(python3 -c "
import json,sys
m=json.load(open(sys.argv[1]))['mission']
h=m['plannedHomePosition']
a=max(x['Altitude'] for x in m['items'] if x['command']==16)
print('%.7f,%.7f'%(h[0],h[1]),int(a))" "$F/search_drone$d.plan") || exit 1
  [ -n "$alt" ] || { echo "STOP: could not read plan $d"; exit 1; }
  if [ "$d" -eq 1 ]; then
    printf '%s\n' "WPNAV_SPEED 500" "WPNAV_ACCEL 150" "BATT_CAPACITY 22000" "RTL_ALT $((alt * 100))" "RTL_LOIT_TIME 5000" "DISARM_DELAY 60" "FENCE_TYPE 5" "FENCE_ACTION 1" "FENCE_ALT_MAX 50" "FENCE_ENABLE 1" > "$F/d$d.parm"
  else
    printf '%s\n' "WPNAV_SPEED 500" "WPNAV_ACCEL 150" "BATT_CAPACITY 22000" "RTL_ALT $((alt * 100))" "RTL_LOIT_TIME 60000" "RALLY_INCL_HOME 0" "RALLY_LIMIT_KM 0.3" "DISARM_DELAY 60" "FENCE_TYPE 5" "FENCE_ACTION 1" "FENCE_ALT_MAX 50" "FENCE_ENABLE 1" > "$F/d$d.parm"
  fi
  cat > "$F/sim$d.sh" <<EOF
echo "=== DRONE $d SIMULATOR: $alt m ==="
cd ~/ardupilot/ArduCopter && ../Tools/autotest/sim_vehicle.py -v ArduCopter -N -w -I $i --sysid $d --use-dir "$F/drone$d" --add-param-file "$F/d$d.parm" --custom-location=$home,584,0 --out=127.0.0.1:$out --console --map
EOF
  cat > "$F/soft$d.sh" <<EOF
echo "=== DRONE $d MISSION SOFTWARE ==="
cd $R && python3 nidar_ardupilot/upload_plan.py "$F/search_drone$d.plan" --port tcp:127.0.0.1:${p}2 && python3 tools/sim_survivors.py --port tcp:127.0.0.1:${p}2 --truth-port tcp:127.0.0.1:${p}3 --survivors "$F/survivors.txt" --log "$F/drone$d/nidar_logs" --allow-delivery
EOF
  echo "Drone $d: home $home, height $alt m"
done
cat > "$F/screen.sh" <<EOF
cd $R && python3 control_centre.py --source mavlink --drone1 udpin:127.0.0.1:14600 --drone2 udpin:127.0.0.1:14610 --plan1 "$F/search_drone1.plan" --plan2 "$F/search_drone2.plan"
EOF
cat > "$F/report.sh" <<EOF
cd $R && python3 tools/two_drone_report.py --log1 "$F/drone1/mav.tlog" --log2 "$F/drone2/mav.tlog" --survivors "$F/survivors.txt" --nidar-log1 "$F/drone1/nidar_logs" --nidar-log2 "$F/drone2/nidar_logs"
EOF
echo "SETUP DONE"
