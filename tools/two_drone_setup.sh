pkill -f bin/arducopter; pkill -f mavproxy.py; pkill -f sim_survivors.py; sleep 2
S=~/sim_test; R=~/nidar_rescueswarm; mkdir -p $S/drone1 $S/drone2
for d in 1 2; do
  if [ $d = 1 ]; then rtl=2500; lon=149.165237; i=0; p=576; else rtl=3000; lon=149.165270; i=1; p=577; fi
  printf '%s\n' "WPNAV_SPEED 500" "WPNAV_ACCEL 150" "BATT_CAPACITY 22000" "RTL_ALT $rtl" "DISARM_DELAY 60" "FENCE_TYPE 5" "FENCE_ACTION 1" "FENCE_ALT_MAX 50" "FENCE_ENABLE 1" > $S/d$d.parm
  (cd $R && python3 nidar_ardupilot/make_search_plan.py $S/field_10ha.txt --home=-35.363262,$lon --out $S/search_d$d)
  cat > $S/sim$d.sh <<EOF
echo "=== DRONE $d SIMULATOR ==="
cd ~/ardupilot/ArduCopter && ../Tools/autotest/sim_vehicle.py -v ArduCopter -N -w -I $i --sysid $d --use-dir $S/drone$d --add-param-file $S/d$d.parm --custom-location=-35.363262,$lon,584,0 --console --map
EOF
  cat > $S/soft$d.sh <<EOF
echo "=== DRONE $d MISSION SOFTWARE ==="
cd $R && python3 nidar_ardupilot/upload_plan.py $S/search_d${d}_drone$d.plan --port tcp:127.0.0.1:${p}2 && python3 tools/sim_survivors.py --port tcp:127.0.0.1:${p}2 --truth-port tcp:127.0.0.1:${p}3 --survivors $S/survivors_10.txt --log $S/drone$d/nidar_logs --allow-delivery
EOF
done
cat > $S/report.sh <<EOF
cd $R && python3 tools/two_drone_report.py --log1 $S/drone1/mav.tlog --log2 $S/drone2/mav.tlog --survivors $S/survivors_10.txt --nidar-log1 $S/drone1/nidar_logs --nidar-log2 $S/drone2/nidar_logs
EOF
echo "SETUP DONE"
