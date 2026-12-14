# 6. Reproduction (Unity simulation only)

Prerequisites: Ubuntu 22.04, ROS 2 Humble, AutoDRIVE Track 3 Unity simulator and matching ROS bridge, Python environment with NumPy, SciPy, Pillow and ROS Python dependencies. The original workspace path is `~/autodrive_ws`; the source scripts use this path. Exact bridge package and simulator distribution must be provided or installed separately. Do not run on a physical vehicle.

Copy the final `scripts/`, `maps/`, `waypoints/` files into a separately prepared compatible workspace (do not overwrite a working installation without backup). Start Unity, the ROS bridge, map server, static transform, then the map lifecycle and Path publisher. Use the following environment in each ROS terminal:

```bash
cd ~/autodrive_ws
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/venv/bin/activate
source ~/autodrive_ws/install/setup.bash
export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1
```

Separate terminals:

```bash
# Bridge
ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py
# Map server
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$HOME/autodrive_ws/maps/Track3_FBX_Map_candidate.yaml -p frame_id:=track3_map -p use_sim_time:=false
# Lifecycle (configure only if unconfigured; activate only if inactive)
ros2 lifecycle get /map_server
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
# Static map transform
ros2 run tf2_ros static_transform_publisher --x 0 --y -0.001 --z -0.007 --roll -0.031398 --pitch 0 --yaw 0 --frame-id track3_map --child-frame-id map
# Path publisher
python3 -u scripts/track3_rosbag_path_publisher_v848.py
```

Reset Unity to the original spawn before each test. Check that no previous controller or recorder is active and that the map and Path topic are ready. Run one test at a time in a controller terminal with the above environment. RViz may remain off for endurance. Start screen recording before motion.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
# Test 1: endurance with automatic bag recording
python3 -u scripts/run_track3_v848_10laps_stable.py
```

```bash
# Test 2: fastest race, original V848 and timer (after resetting)
set -o pipefail
python3 -u scripts/track3_integrated_controller_v848.py 2>&1 | python3 -u scripts/track3_race_timer_v76.py v848 | tee "track3_v848_final_$(date +%Y%m%d_%H%M%S).log"
```

Do not start standalone acquisition or full-lap controllers concurrently. Preserve the original successful data before running another test. These instructions are based on the recorded project environment; clean-machine reproduction has not been independently tested.
