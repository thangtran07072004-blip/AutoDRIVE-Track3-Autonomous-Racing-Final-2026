# AutoDRIVE Track 3 — Autonomous Racing Project Report

**Final project documentation | ROS 2 Humble | AutoDRIVE Unity Simulator**

This report documents the Track 3 autonomous racing project using the implementation and experimental records in this repository. The system is organized as a complete pipeline: occupancy-map preparation, global path planning, path smoothing and velocity profiling, autonomous control, evaluation, and ROS 2 data recording.

> **Scope:** All reported experiments are from the Unity-based AutoDRIVE simulation. They are not real-vehicle tests or a safety certification.

## 1. Project overview

The objective is to make the simulated F1TENTH vehicle follow a closed racing trajectory while balancing two different evaluation goals:

1. **Endurance test:** complete ten consecutive laps with stable trajectory tracking.
2. **Fastest-run test:** complete the timed course as quickly as possible using a separate controller configuration.

The project uses a Track 3 map and a 714-waypoint final reference trajectory. The software stack includes ROS 2 Humble, the AutoDRIVE Unity simulator, a ROS bridge, Python-based planning and control scripts, and RViz configuration files.

### Main pipeline

```mermaid
flowchart LR
    A[Track 3 FBX-derived map] --> B[Occupancy and clearance grids]
    B --> C[Checkpoint-constrained Dijkstra]
    C --> D[Periodic PCHIP smoothing]
    D --> E[Velocity profile and final trajectory]
    E --> F[Acquisition and path-tracking controller]
    U[AutoDRIVE Unity] <--> R[ROS 2 bridge]
    R <--> F
    F --> L[Logs, telemetry and ROS bag]
```

## 2. Repository structure

| Directory / file | Purpose |
|---|---|
| `maps/` | Occupancy map, YAML metadata and planning-grid archives |
| `mapping/` | Planning-grid reconstruction and verification utility |
| `path_planning/` | Dijkstra global path-planning implementations |
| `path_smoothing/` | PCHIP smoothing, trajectory optimization utility and velocity-profile code |
| `waypoints/` | Raw, smoothed, optimized and final trajectory CSV files |
| `scripts/` | Integrated controllers, acquisition, timer, path publisher and test runners |
| `bridge/` | ROS 2 communication bridge and simulator launch support |
| `config/` | RViz configuration |
| `results/` | Lap times, telemetry, diagnostics, logs and verification outputs |
| `rosbag/` | Recorded endurance-test ROS bag and checksum file |
| `docs/` | Reproduction instructions and technical notes |
| `Code and Explanation of Code/` | Detailed code walkthroughs grouped by assessment category |

For the code-by-code explanation, see [Code and Explanation of Code](Code%20and%20Explanation%20of%20Code/README.md).

## 3. Mapping

### 3.1 Purpose

The occupancy map provides a metric representation of the simulated track. Global planning uses the free-space grid and a clearance field to avoid planning too close to occupied cells.

### 3.2 Map configuration

| Parameter | Archived value |
|---|---:|
| Map image | 237 columns × 382 rows |
| Total cells | 90,534 |
| Resolution | 0.05 m/pixel |
| World origin | (-5.95, -9.35) m |
| Planning inflation radius | 0.25 m |
| Safe cells in reconstructed grid | 36,181 |

The mapping utility applies a Euclidean distance transform to the free-space mask. Cells with clearance of at least 0.25 m are retained in the planning-safe mask. A stored virtual-wall mask is then applied to form the loop-planning grid.

### 3.3 Verification and limitation

The archived reconstruction check reports **90,534 total cells**, **36,181 safe cells**, and **PASS**. The reconstructed clearance and safe-cell arrays match the archived planning grids.

The original FBX-to-occupancy-image rasterization source was not recovered. Therefore, the verification demonstrates consistency of the archived grid-processing stage; it does not independently reproduce the original FBX rasterization.

**Files:** [Mapping explanation](docs/01-mapping.md) · [Occupancy map](maps/Track3_FBX_Map_candidate.pgm) · [Map YAML](maps/Track3_FBX_Map_candidate.yaml) · [Grid reconstruction result](results/grid_reconstruction_check.txt)

## 4. Global path planning

### 4.1 Algorithm

The global planner uses **Dijkstra's algorithm** on an eight-connected occupancy grid. Cardinal and diagonal moves are considered. Diagonal corner-cutting is rejected when either adjacent cardinal cell is unsafe.

The planner assigns a higher cost to cells with low obstacle clearance:

[
w(u,v)=r\,\ell(u,v)\left[1+3\left(\frac{0.25}{\max(d,0.05)}\right)^2\right]
]

where:

- (r) is the grid resolution;
- (ell(u,v)) is the step length (1 for cardinal movement and (sqrt{2}) for diagonal movement);
- (d) is the destination cell's obstacle clearance in metres.

This weighted cost encourages the route to keep more distance from obstacles. Nine intermediate checkpoints define the intended route around the circuit.

### 4.2 Recorded output

| Metric | Result |
|---|---:|
| Raw path waypoints | 693 |
| Raw open-polyline length | 38.639 m |
| Grid resolution | 0.05 m |
| Intermediate checkpoints | 9 |

The archived full planner reproduced the raw CSV byte-for-byte in an offline comparison.

![Full Dijkstra route](figures/Track3_FBX_Dijkstra_Full_Preview.png)

**Files:** [Path-planning explanation](docs/02-path-planning.md) · [Dijkstra implementation](path_planning/track3_fbx_dijkstra_full.py) · [Raw path CSV](waypoints/Track3_FBX_Dijkstra_Full_Raw.csv)

## 5. Path smoothing and velocity profile

### 5.1 Smoothing method

A grid-based path can contain sharp heading changes and discretization artifacts. The smoothing stage uses periodic **Piecewise Cubic Hermite Interpolation (PCHIP)** to generate a continuous closed trajectory.

The script evaluates candidate knot spacings, checks curvature and obstacle clearance, selects the safe candidate with the lowest peak curvature among the tested candidates, and resamples the resulting curve at approximately 0.05 m spacing.

| Parameter / output | Archived value |
|---|---:|
| Selected knot spacing | 0.8 m |
| Smoothed-loop waypoints | 753 |
| Smoothed-loop length | 37.616 m |
| Final controller waypoints | 714 |
| Final closed trajectory length | 35.677 m |
| Median final waypoint spacing | 0.049947 m |

![Smoothed trajectory](figures/Track3_FBX_Smoothed_Preview.png)

### 5.2 Velocity profile

The velocity-profile code calculates curvature and steering demand, applies curvature-based and clearance-based speed limits, and uses forward and backward acceleration constraints to limit speed changes along the trajectory.

The final controller trajectory is stored in [Track3_FBX_Corrected_Velocity_Profile.csv](waypoints/Track3_FBX_Corrected_Velocity_Profile.csv).

### 5.3 Reproducibility note

The archived PCHIP script reproduced the original smoothed CSV byte-for-byte. However, the generation of the intermediate optimized loop and the later final trajectory correction are not fully recovered. The repository includes the archived outputs and recovered scripts; it does not claim that every historical transformation can currently be regenerated from scratch.

**Files:** [Path-smoothing explanation](docs/03-path-smoothing.md) · [PCHIP implementation](path_smoothing/track3_fbx_smoothing.py) · [Velocity-profile implementation](path_smoothing/track3_velocity_profile.py) · [Final path statistics](results/path_statistics.json)

## 6. Autonomous control

### 6.1 Controller architecture

The control system first moves the vehicle from its simulator spawn pose to the global trajectory using a bounded acquisition maneuver. It then transfers command ownership to the global path-following controller.

The main tracking method is adaptive **Pure Pursuit**. The vehicle is projected onto nearby path segments to estimate cross-track and heading errors. A speed-dependent lookahead is used to calculate the steering command. Steering is limited and rate-limited to avoid abrupt actuator requests.

The controller also includes:

- LiDAR and map-based obstacle checks;
- oriented vehicle-footprint clearance checks;
- collision prediction for candidate steering and speed choices;
- sensor freshness and encoder/transform consistency checks;
- speed governing and actuator-aware throttle limiting;
- finish-line detection, braking and stop verification.

The archived wheelbase is 0.324 m. The tracking implementation limits steering to approximately ±18 degrees and applies a steering-rate limit of 18 degrees per second. The detailed equations and implementation references are in the [control chapter](docs/04-control.md).

### 6.2 Two test configurations

| Setting | Fastest-run configuration | Endurance configuration |
|---|---:|---:|
| Controller | V848 | V848_10LAPS_STABLE |
| Maximum throttle parameter | 0.042 | 0.022 |
| Objective | Timed completion | Ten-lap stability |
| Finish condition | WP695 | Ten WP25-to-WP25 loops |

The endurance configuration adds a reduction-only throttle envelope and spatial throttle caps. These limits are intended to make the ten-lap run more conservative; they do not constitute a formal safety guarantee.

## 7. Experimental results

### 7.1 Test 1 — Ten-lap endurance

The recorded endurance run completed **10 of 10 laps** with a controller-reported PASS.

| Lap | Time (s) | Lap | Time (s) |
|---:|---:|---:|---:|
| 1 | 73.889447 | 6 | **72.876381** |
| 2 | 73.196390 | 7 | 73.000253 |
| 3 | 74.251688 | 8 | 73.243190 |
| 4 | 73.210829 | 9 | 73.120698 |
| 5 | 73.150014 | 10 | 73.385423 |

| Metric | Result |
|---|---:|
| Completed laps | 10/10 |
| Best lap | 72.876381 s |
| Total duration | 733.324314 s |
| Mean lap time | 73.332431 s |
| Peak measured velocity | 0.848 m/s |
| Maximum cross-track error | 0.0176 m |
| Sensor pauses | 0 |
| Path recoveries | 0 |
| Final velocity / throttle | 0 / 0 |

The lap times are measured between successive WP25 finish-line crossings. The controller log reports no sensor pauses or path recoveries. The available records support the controller-reported PASS; a claim of zero physical contact should also be checked against the demonstration video or simulator ground truth.

**Evidence:** [Lap-time CSV](results/test1_endurance/lap_times.csv) · [Controller log](results/test1_endurance/controller.log) · [Endurance telemetry](results/test1_endurance/telemetry.csv)

### 7.2 Test 2 — Fastest run

The archived V848 fastest-run diagnostics report:

| Metric | Result |
|---|---:|
| Controller result | PASS |
| Recorded full-run time | 68.39 s |
| Peak measured velocity | 1.142 m/s |
| Maximum cross-track error | 0.0129 m |
| Sensor pauses / path recoveries | 0 / 0 |
| Final velocity | 0 m/s |

**Timing interpretation:** the 68.39-second timer starts at the first acquisition movement and stops at WP695. It is a timed full-run result, not a like-for-like flying-lap time. It should therefore not be directly compared with the WP25-to-WP25 endurance lap times.

**Evidence:** [Fastest-run diagnostics](results/test2_fastest/diagnostics.txt) · [Fastest-run telemetry](results/test2_fastest/telemetry.csv)

### 7.3 Demonstration video

[Watch the recorded endurance and fastest-run tests](https://youtu.be/VM9BlMPs33A).

The video should be used alongside the lap-time CSV and controller logs when reviewing the visible vehicle behavior and displayed timing.

## 8. ROS 2 bag recording

The endurance experiment was recorded in an SQLite3 ROS 2 bag.

| Recording metric | Result |
|---|---:|
| Duration | 759.442 s |
| Messages | 92,909 |
| Non-empty topics | 13 |
| Reported bag size | 96.0 MiB |
| Compressed archive in repository | approximately 40.96 MB |

The recorded topics include the occupancy map, TF and static TF, global path, LiDAR, IMU, left and right encoders, steering and throttle feedback, command-copy messages, endurance events and ROS logs. Command-copy messages are not the same as measured actuator feedback.

**Files:** [ROS bag archive](rosbag/track3_test1_rosbag.zip) · [SHA256 checksums](rosbag/SHA256SUMS.txt) · [ROS bag information](results/test1_endurance/rosbag_info.txt) · [Topic counts](results/test1_endurance/rosbag_topic_counts.json) · [Replay instructions](docs/05-rosbag.md)

Replay the bag in an isolated ROS domain with the live simulator and controller stopped. Do not replay recorded command topics into an active driving session.

## 9. Running the project

The recorded environment used Ubuntu 22.04, ROS 2 Humble, the AutoDRIVE Track 3 Unity simulator and a compatible ROS bridge. Python dependencies include NumPy, SciPy and Pillow, together with the required ROS 2 Python packages.

The original scripts expect the workspace path `~/autodrive_ws`. The repository contains a runbook with the launch order, environment variables, map-server setup, path publication and commands for the two tests.

1. Prepare a compatible Ubuntu 22.04 and ROS 2 Humble environment.
2. Install or prepare the matching AutoDRIVE Unity simulator and ROS bridge.
3. Prepare the workspace and Python dependencies described in the [runbook](docs/06-runbook.md).
4. Start the simulator, ROS bridge, map server and final path publisher.
5. Reset the simulator to the original spawn before each test.
6. Run only one controller at a time.
7. Save the logs, telemetry and video for evaluation.

A clean-machine installation has not been independently verified. The runbook describes the recorded project environment; simulator and bridge versions must match the project setup.

## 10. Limitations and future work

- The original FBX rasterization script was not recovered; the mapping verification checks the archived grid processing.
- The generation of the archived optimized loop and final trajectory correction is not fully reproducible from the recovered scripts.
- The fastest-run timer includes acquisition and ends at WP695, so it is not directly comparable with a closed endurance lap.
- Collision and stopping checks are simulation-oriented heuristics, not formal proofs or real-vehicle safety validation.
- A clean installation on a separate computer has not yet been independently tested.
- Future work should preserve the exact simulator/bridge versions, automate a clean-machine reproduction, and add independent collision-ground-truth verification.

## 11. Assessment mapping

| Assessment item | Points | Documentation / evidence |
|---|---:|---|
| Mapping | 10 | [Mapping method](docs/01-mapping.md), map files and reconstruction result |
| Path planning | 10 | [Dijkstra method](docs/02-path-planning.md), raw path and preview |
| Path smoothing | 10 | [PCHIP and velocity profile](docs/03-path-smoothing.md), smoothed and final trajectory |
| Controller | 10 | [Controller explanation](docs/04-control.md), scripts, logs and test results |
| ROS bag | 10 | [Recording and replay guide](docs/05-rosbag.md), archive and checksums |

---

**Project repository:** [AutoDRIVE Track 3 — Autonomous Racing](https://github.com/thangtran07072004-blip/AutoDRIVE-Track3-Autonomous-Racing-Final-2026)

**Reproduction guide:** [docs/06-runbook.md](docs/06-runbook.md)
