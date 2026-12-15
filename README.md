# AutoDRIVE Track 3 — Autonomous Racing

**Final University Project | ROS 2 Humble | Ubuntu 22.04 | Unity Simulation**

## 1. Project Overview

This project presents a complete autonomous racing system developed for the AutoDRIVE Track 3 simulator.

The system integrates occupancy-grid mapping, clearance-aware global path planning, periodic path smoothing, velocity profiling, autonomous trajectory tracking, sensor synchronization, collision prediction and automatic race timing.

Two final controller configurations were evaluated:

- **V848:** Fastest completed race.
- **V848_10LAPS_STABLE:** Ten-lap endurance and tracking stability.

## 2. Professor's Assessment Guide

| Submission | Points | Review Material |
|---|---:|---|
| ROSbag | 10 | [01_ROSbag](01_ROSbag/) |
| Experimental videos | Evidence | [02_Videos](02_Videos/) |
| Mapping | 10 | [Mapping](Code%20and%20Explanation%20of%20Code/01_Mapping/) |
| Path Planning | 10 | [Path Planning](Code%20and%20Explanation%20of%20Code/02_Path_Planning/) |
| Path Smoothing | 10 | [Path Smoothing](Code%20and%20Explanation%20of%20Code/03_Path_Smoothing/) |
| Autonomous Control | 10 | [Autonomous Control](Code%20and%20Explanation%20of%20Code/04_Autonomous_Control/) |
| Experimental results | Evidence | [04_Experimental Results](04_Experimental%20Results/) |
| **Total** | **50** | |

[Complete Code and Explanation of Code](03_Code%20and%20Explanation%20of%20Code/)

## 3. Experimental Demonstration

### [Watch Both Experimental Tests on YouTube](https://youtu.be/VM9BlMPs33A)

### [Download Original ROSbag — approximately 41 MB](rosbag/track3_test1_rosbag.zip)

## 4. Final Experimental Results

| Metric | Test 1 — Endurance | Test 2 — Fastest Race |
|---|---:|---:|
| Controller | V848_10LAPS_STABLE | V848 |
| Completion | 10/10 laps | PASS |
| Best recorded time | 72.876381 s | 68.39 s |
| Total timed duration | 733.324314 s | 68.39 s |
| Peak velocity | 0.848 m/s | 1.142 m/s |
| Maximum CTE | 0.0176 m | 0.0129 m |
| Sensor pauses | 0 | 0 |
| Automatic recoveries | 0 | 0 |
| Final velocity | 0 m/s | 0 m/s |
| Brake faults | None reported | None reported |

### Individual Endurance Lap Times

| Lap | Time (seconds) |
|---:|---:|
| 1 | 73.889447 |
| 2 | 73.196390 |
| 3 | 74.251688 |
| 4 | 73.210829 |
| 5 | 73.150014 |
| **6 — Fastest** | **72.876381** |
| 7 | 73.000253 |
| 8 | 73.243190 |
| 9 | 73.120698 |
| 10 | 73.385423 |

- Mean lap time: 73.332431 s.
- Population standard deviation: 0.399474 s.
- Coefficient of variation: 0.545%.
- Post-finish stopping distance: 0.192 m.

[Original lap-time CSV](results/test1_endurance/lap_times.csv)

Endurance timing uses closed WP25-to-WP25 loops.
The fastest-race timer starts during acquisition and ends at WP695.
The two timing definitions are therefore not directly comparable.

Controller-reported PASS does not independently establish absence of wall contact. The demonstration video provides additional visual evidence for review.

## 5. System Architecture

```mermaid
flowchart TD
    A[FBX-Derived Occupancy Map] --> B[Clearance and Safe Grid]
    B --> C[Dijkstra Path Planning]
    C --> D[Periodic PCHIP Smoothing]
    D --> E[Archived Optimized Trajectory]
    E --> F[Velocity Profile and Final Path]
    F --> G[Autonomous Controller]
    H[Unity Simulator] <--> I[ROS 2 Bridge]
    I --> J[Sensor Synchronization]
    J --> G
    G --> K[Collision Prediction and Safety]
    K --> L[Steering and Throttle]
    L --> I
    I --> M[ROSbag Recorder]
    G --> N[Race Timing and Telemetry]
```

## 6. Mapping Methodology

The archived occupancy map represents the Track 3 environment using a two-dimensional metric grid.

| Parameter | Value |
|---|---|
| Resolution | 0.05 m/pixel |
| Width | 237 pixels |
| Height | 382 pixels |
| Map origin | (-5.95, -9.35) m |
| Obstacle inflation | 0.25 m |
| Total grid cells | 90,534 |
| Safe cells | 36,181 |
| Reference frame | track3_map |

### Coordinate Transformation

World coordinates are converted to image-grid coordinates:

$$
c=\left\lfloor\frac{x-o_x}{r}\right\rfloor
$$

$$
i=H-1-\left\lfloor\frac{y-o_y}{r}\right\rfloor
$$

The inverse transformation returns the center of each grid cell.

### Euclidean Distance Transform

$$
D(i,j)=r\min_{(a,b)\in O}\sqrt{(i-a)^2+(j-b)^2}
$$

A planning cell is classified as safe when:

$$
S(i,j)=[D(i,j)\geq 0.25]
$$

An additional virtual-wall mask constrains the global route.

The archived grid reconstruction checks report PASS.

- [Original map files](maps/)
- [Mapping verification code](mapping/)
- [Detailed mapping explanation](Code%20and%20Explanation%20of%20Code/01_Mapping/)

The original FBX rasterization source was not recovered. The grid reconstruction utility verifies the archived occupancy-grid processing rather than the original FBX conversion.

## 7. Global Path Planning

The Dijkstra planner searches an eight-connected grid with nonnegative clearance-weighted edge costs.

### Edge Cost Function

$$
w(u,v)=r\ell(u,v)
\left[1+3\left(\frac{0.25}{\max(d,0.05)}\right)^2\right]
$$

Here, r is map resolution, d is obstacle clearance, and the movement factor is 1 or square root of 2.

The relaxation operation is:

$$
D(v)=\min(D(v),D(u)+w(u,v))
$$

The planner prevents diagonal corner cutting and uses nine ordered checkpoints to generate the full route.

- Raw path: 693 waypoints.
- Open polyline length: 38.639 m.
- Priority-queue Dijkstra complexity: O((V+E) log V).

![Dijkstra Global Path](figures/Track3_FBX_Dijkstra_Full_Preview.png)

- [Path planning source code](path_planning/)
- [Detailed path planning explanation](Code%20and%20Explanation%20of%20Code/02_Path_Planning/)

The earlier offline review reproduced the archived full Dijkstra CSV byte-for-byte.

## 8. Path Smoothing and Velocity Profiling

Periodic PCHIP interpolation reduces abrupt changes in the grid-based trajectory.

### Arc-Length Parameterization

$$
s_i=\sum_{k=0}^{i-1}\|p_{k+1}-p_k\|_2
$$

### Path Curvature

$$
\kappa=
\frac{|x'y''-y'x''|}
{\max((x'^2+y'^2)^{3/2},10^{-9})}
$$

Candidate knot spacings are evaluated according to clearance and peak curvature. The selected path is resampled at approximately 0.05 m intervals.

### Curvature-Based Velocity

$$
v_{curve}=\sqrt{\frac{a_{lat}}{\max(|\kappa|,10^{-6})}}
$$

### Ackermann Steering

$$
\delta=\arctan(L\kappa)
$$

### Acceleration and Braking Constraints

$$
v_{i+1}^2\leq v_i^2+2a_{acc}\Delta s_i
$$

$$
v_i^2\leq v_{i+1}^2+2a_{dec}\Delta s_i
$$

| Parameter | Value |
|---|---:|
| Selected knot spacing | 0.8 m |
| Resampling distance | Approximately 0.05 m |
| Smoothed waypoints | 753 |
| Smoothed loop length | 37.616 m |
| Final waypoints | 714 |
| Final closed path length | 35.677 m |
| Wheelbase | 0.324 m |
| Offline maximum velocity | 1.0 m/s |
| Lateral acceleration limit | 0.50 m/s² |
| Acceleration limit | 0.30 m/s² |
| Deceleration limit | 0.60 m/s² |

![Path Smoothing](figures/Track3_FBX_Smoothed_Preview.png)

[Source code](path_smoothing/) |
[Waypoints](waypoints/) |
[Detailed explanation](Code%20and%20Explanation%20of%20Code/03_Path_Smoothing/)

The optimized-loop generation and final trajectory correction are not fully recovered. Their archived outputs are preserved. The initial trajectory optimizer is an acquisition diagnostic, not the global optimized-loop generator.

## 9. Autonomous Vehicle Control

The controller integrates two-stage initial acquisition, adaptive Pure Pursuit, velocity regulation, actuator feedback and collision prediction.

### Adaptive Lookahead

$$
L_d=\operatorname{clip}(0.40+0.60v,0.40,0.50)
$$

### Pure Pursuit Steering

$$
\delta=\operatorname{atan2}(2Ll_y,l_x^2+l_y^2)
$$

### Conservative Velocity Estimation

$$
v_g=\max(|v_L|,|v_R|,v_{TF})
$$

### Longitudinal Feedforward and Proportional Control

$$
u_0=\operatorname{clip}(0.030v_t+0.010(v_t-v_g),0,u_{max})
$$

The actual command is further constrained by steering feedback, velocity governor, preview and safety logic.

### Collision Prediction Horizon

$$
H(v)=\max(0.30,0.75v+\frac{v^2}{2(0.70)}+0.12)
$$

This is a provisional stopping model, not a certified physical stopping bound.

### Stable Throttle Envelope

$$
u_{cap}=\min(0.022,\max(0,\frac{v_t-0.08}{43}))
$$

| Runtime Parameter | Value |
|---|---|
| Wheelbase | 0.324 m |
| Steering limit | ±18 degrees |
| Steering rate | 18 degrees/s |
| Adaptive lookahead | 0.40–0.50 m |
| Sensor timeout | 0.35 s |
| Synchronization interval | 0.03–0.35 s |
| Emergency speed threshold | 1.25 m/s |
| V848 maximum throttle | 0.042 |
| Stable maximum throttle | 0.022 |
| Stable spatial throttle cap | 0.0185 |

The stable controller reduces propulsion in selected track sections while retaining collision guards and sensor validation.

[Original controller source code](scripts/) |
[Detailed control explanation](Code%20and%20Explanation%20of%20Code/04_Autonomous_Control/)

## 10. Installation and Environment

### Prerequisites

- Ubuntu 22.04 LTS.
- ROS 2 Humble.
- AutoDRIVE Track 3 Unity simulator.
- Compatible AutoDRIVE ROS 2 bridge.
- Python virtual environment.
- NumPy, SciPy, Pillow and Matplotlib.
- Nav2 Map Server, TF2 and RViz2.

The original workspace is located at ~/autodrive_ws.
The simulator and complete ROS bridge installation must be obtained separately. The bridge snapshots in this repository are not a complete installable ROS package.

### Common ROS Environment

Run the following in every ROS terminal (T2–T8):

```bash
cd ~/autodrive_ws
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/venv/bin/activate
source ~/autodrive_ws/install/setup.bash
export ROS_DOMAIN_ID=10
export ROS_LOCALHOST_ONLY=1
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
```

## 11. Eight-Terminal System Setup

| Terminal | Function |
|---|---|
| T1 | Unity Simulator |
| T2 | ROS Bridge |
| T3 | Map Lifecycle |
| T4 | Static TF |
| T5 | Map Server |
| T6 | RViz Visualization |
| T7 | Global Path Publisher |
| T8 | Autonomous Controller and Recording |

Start T1, T2 and T5 before activating the map in T3.
Then ensure T4 and T7 are ready before running T8.

### Terminal 1 — AutoDRIVE Simulator

```bash
cd ~/Downloads/AutoDRIVE_Track3
export ROS_DOMAIN_ID=10
export ROS_LOCALHOST_ONLY=1

./AutoDRIVE_Track3.x86_64 \
-screen-fullscreen 0 \
-screen-width 1280 \
-screen-height 720 \
-logFile "$HOME/Downloads/AutoDRIVE_Track3/simulator.log"
```

### Terminal 2 — ROS Bridge

```bash
ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py
```

### Terminal 3 — Map Lifecycle

Start Terminal 5 before executing lifecycle transitions.

```bash
ros2 lifecycle get /map_server
```

If unconfigured:

```bash
ros2 lifecycle set /map_server configure
```

If inactive:

```bash
ros2 lifecycle set /map_server activate
ros2 lifecycle get /map_server
```

Expected final state: active [3].

### Terminal 4 — Static TF

```bash
ros2 run tf2_ros static_transform_publisher \
--x 0 \
--y -0.001 \
--z -0.007 \
--roll -0.031398 \
--pitch 0 \
--yaw 0 \
--frame-id track3_map \
--child-frame-id map
```

### Terminal 5 — Map Server

```bash
ros2 run nav2_map_server map_server \
--ros-args \
-p yaml_filename:=$HOME/autodrive_ws/maps/Track3_FBX_Map_candidate.yaml \
-p frame_id:=track3_map \
-p use_sim_time:=false
```

### Terminal 6 — RViz

```bash
rviz2 -d ~/autodrive_ws/config/track3_fbx.rviz
```

RViz is optional. Keep it disabled during the endurance experiment to match the original experimental setup and reduce computational load.

### Terminal 7 — Global Path Publisher

```bash
python3 -u scripts/track3_rosbag_path_publisher_v848.py
```

Expected output:

```text
V848 PATH READY
/track3/endurance/global_path
nav_msgs/msg/Path
714 poses
frame=track3_map
1 Hz
```

The publisher checks the archived final trajectory hash before publishing.

For the historical RViz visualization workflow, the separate track3_final_path_publisher.py publishes /track3/global_path. Do not unnecessarily run both publishers during endurance recording.

### Terminal 8 — Autonomous Controller

Before starting motion:

```bash
ros2 node list
ros2 topic list -t
ros2 lifecycle get /map_server
ros2 topic info /track3/endurance/global_path
```

Reset Unity to the original spawn using its interface.
Stop previous controllers and recorders before starting either test.
Start video recording before vehicle motion.

## 12. Test 1 — Ten-Lap Endurance

Run the following command in Terminal 8:

```bash
python3 -u scripts/run_track3_v848_10laps_stable.py
```

The launcher starts ROSbag recording, verifies topic discovery and then starts the integrated endurance controller.

The first WP25 crossing starts the timer. The following ten complete loops are measured without resetting the vehicle between laps.

Expected final controller result:

```text
10 LAPS COMPLETED: PASS
```

After the run:

```bash
RUN=$(ls -td ~/autodrive_ws/endurance_runs/v848_10laps_stable_* | head -n 1)

cat "$RUN/lap_times.csv"
tail -n 50 "$RUN/controller.log"
ros2 bag info "$RUN/rosbag"
```

## 13. Test 2 — Fastest Race

Reset Unity before starting the second experiment.

In Terminal 8:

```bash
set -o pipefail

python3 -u scripts/track3_integrated_controller_v848.py \
2>&1 | python3 -u scripts/track3_race_timer_v76.py v848 \
| tee "track3_v848_final_$(date +%Y%m%d_%H%M%S).log"
```

Best recorded successful race: **68.39 seconds**.

Do not run both controller configurations simultaneously. Preserve existing telemetry before running another experiment.

## 14. ROSbag Recording and Replay

| Recording Parameter | Result |
|---|---:|
| Storage backend | SQLite3 |
| Total messages | 92,909 |
| Topics | 13 |
| Duration | 759.442468 s |
| Original bag size | Approximately 96 MiB |

The recording includes map, TF, static TF, LiDAR, encoders, IMU, global path, steering feedback, throttle feedback, command copies, endurance events and ROS logs.

- [Download ROSbag](rosbag/track3_test1_rosbag.zip)
- [Checksums](rosbag/SHA256SUMS.txt)
- [Topic counts](results/test1_endurance/rosbag_topic_counts.json)
- [Recording information](results/test1_endurance/rosbag_info.txt)

From a cloned repository:

```bash
cd rosbag
sha256sum -c SHA256SUMS.txt
unzip track3_test1_rosbag.zip
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=77
export ROS_LOCALHOST_ONLY=1
ros2 bag info rosbag
```

To replay on an isolated ROS domain:

```bash
ros2 bag play rosbag
```

Never replay the ROSbag into the live driving domain.

## 15. Troubleshooting

| Problem | Recommended Check |
|---|---|
| Map not available | Confirm T5 is running and T3 reports active |
| Missing global path | Check T7 and ROS domain |
| TF unavailable | Check T2 and T4 |
| Simulator disconnected | Check Unity and ROS bridge |
| Stale sensor data | Stop the test and inspect sensor freshness |
| ROSbag readiness failure | Inspect rosbag_record.log and required topics |
| CSV hash mismatch | Restore the verified original trajectory |
| High computational load | Disable optional RViz visualization |

Do not bypass collision prediction or sensor validation to force a successful run.

## 16. Repository Organization

| Priority Folder | Purpose |
|---|---|
| [01_ROSbag](01_ROSbag/) | Recorded ROS data and replay instructions |
| [02_Videos](02_Videos/) | Experimental video demonstration |
| [03_Code and Explanation of Code](03_Code%20and%20Explanation%20of%20Code/) | Four technical assessment categories |
| [04_Experimental Results](04_Experimental%20Results/) | Logs, telemetry and timing results |

Supporting directories preserve the original implementation, map data, trajectory files, ROS bridge and documentation.

## 17. Limitations and Conclusion

The final experiments demonstrate successful controller-reported ten-lap endurance and a completed fastest race in the Unity simulation environment.

The archived Dijkstra and PCHIP stages were independently reproduced offline. Original mapping rasterization and some intermediate trajectory-generation steps remain incompletely recovered.

Clean-machine reproduction, independent video collision verification and physical-vehicle safety certification have not been established.

The original source files, experimental recordings and final trajectories are preserved for academic review.

[Full Reproduction Guide](docs/06-runbook.md)
