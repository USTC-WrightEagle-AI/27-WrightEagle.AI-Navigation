# UI7 Read-Only Diagnostic Recording

[Chinese](readme_zh.md)

Run in a terminal configured with navigation's ROS domain/environment:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1
bash /home/rpp/r1_navigation/tools/diagnostics/record_ui7.sh /absolute/new-recording
# After observation, press Ctrl-C and await complete rosbag exit; never analyze an actively written database.
/usr/bin/python3 /home/rpp/r1_navigation/tools/diagnostics/analyze_ui7_bag.py \
  /absolute/new-recording/bag --output /absolute/new-recording/analysis.json
```

The recorder subscribes only and publishes no control commands. Scan, TF, and joint data can consume substantial disk/CPU;
check available space/load on site. Topic discovery is dynamic; missing recordings do not establish node health.
The sqlite3 rosbag analyzer records receive gaps, state changes, odometry, and zero-to-nonzero velocity timing;
at NeuPAN stops/goal/direction transitions it records gear, raw/output velocities, DUNE distances,
obstacle counts, and scan-filter statistics. Reception time is not
sensor sampling time, and correlation is not root cause. Physical stopping requires odometry/hardware observation. Empty bags or
missing types are explicitly reflected, not counted as passes. For identity, scheduling, and solve timing beyond devices, use
Worker `/neupan_timing` and logs. This tool changes no velocity thresholds.
