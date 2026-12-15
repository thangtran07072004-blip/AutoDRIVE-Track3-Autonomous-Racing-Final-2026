# AutoDRIVE Track 3 — Autonomous Racing

Final project · ROS 2 Humble · Unity simulator only

This project combines an occupancy map, global path planning, path smoothing and an autonomous path-following controller. Two independently configured tests assess endurance and fastest completion time.

**[Read the full technical project report](PROJECT_REPORT.md)** — project overview, mapping, Dijkstra planning, PCHIP smoothing, autonomous control, test results, ROS bag and reproduction notes.

## Evaluation results

| Metric | Test 1 — 10-lap endurance | Test 2 — fastest lap |
|---|---:|---:|
| Controller | V848_10LAPS_STABLE | V848 |
| Completion | 10/10, PASS | 1/1, PASS |
| Best lap / full race time | 72.876381 s | 68.39 s |
| Total timed duration | 733.324314 s | 68.39 s |
| Peak measured velocity | 0.848 m/s | 1.142 m/s |
| Maximum cross-track error | 0.0176 m | 0.0129 m |
| Sensor pauses / path recoveries | 0 / 0 | 0 / 0 |
| Final velocity | 0 m/s | 0 m/s |
| Brake faults | None reported | None reported |

Endurance timing covers ten closed loops from WP25 to WP25; fastest-race timing starts at the first acquisition movement and ends at WP695. The times are not directly comparable. Controller logs report successful completion; absence of wall contact requires separate visual or simulator ground-truth verification. The fastest-race result is the best recorded completed result, not a theoretical optimum.

## Assessment guide

| Criterion | Points | Review material |
|---|---:|---|
| Mapping | 10 | [Method and evidence](docs/01-mapping.md) |
| Path planning | 10 | [Method and evidence](docs/02-path-planning.md) |
| Path smoothing | 10 | [Method and evidence](docs/03-path-smoothing.md) |
| Control | 10 | [Control explanation](docs/04-control.md), [source scripts](scripts/), [results](results/) |
| ROS bag | 10 | [Recording, download and replay guide](docs/05-rosbag.md) |

## Experimental Demonstration

**[Watch the project demonstration on YouTube](https://youtu.be/O_Qx3UI3dBI)**

- Test 1: 10/10 laps, PASS.
- Best endurance lap: 72.876381 seconds.
- Total endurance time: 733.324314 seconds.
- Test 2: Fastest full race, 68.39 seconds.

### Recorded data

**[Open the ROS bags Google Drive folder](https://drive.google.com/drive/u/2/folders/1F7oqfcxfNYQXqNkDvdumoMUDKBw46IeZ)**

**[Download ROS Bag directly from repository](rosbag/track3_test1_rosbag.zip)**

- [ROS Bag folder](rosbag/)
- [SHA256 verification](rosbag/SHA256SUMS.txt)
- Original recording: 92,909 messages, 13 topics.
- Compressed archive: 40.96 MB.


- [Download ROS bag and checksums](../../releases/tag/final-submission)
- [Endurance lap times](results/test1_endurance/lap_times.csv)
- [Endurance controller log](results/test1_endurance/controller.log)
- [Fastest race diagnostics](results/test2_fastest/diagnostics.txt)

## Global Path Planning

![Dijkstra path](figures/Track3_FBX_Dijkstra_Full_Preview.png)

## Path Smoothing

![Smoothed path](figures/Track3_FBX_Smoothed_Preview.png)

## Additional ROS 2 PID / Pure Pursuit controller (v5.2)

An additional ROS 2 Humble implementation is included at [`ros2_ws/src/track3_pid_controller`](ros2_ws/src/track3_pid_controller/README.md). It contains the uploaded PID/Pure Pursuit node, v5.2 parameter profile, keyboard teleoperation, and an optional IPS/IMU TF broadcaster. It uses the existing 714-point corrected Track 3 velocity-profile CSV in a packaged copy.

![Track 3 corrected velocity profile](figures/Track3_Corrected_Velocity_Profile.png)

This is a separate controller implementation; the V848 evaluation results above do not validate PID v5.2. The project runtime uses one vehicle only: `f1tenth_1`. The multi-vehicle sample is archived under [`bridge/reference_multi_vehicle`](bridge/reference_multi_vehicle/README.md) for reference only and is not part of the single-vehicle launch.

A separate PID v5.2 10-lap rosbag has now been analyzed and documented at [`results/test1_pid_v5_2`](results/test1_pid_v5_2/README.md). IPS reconstruction finds 10 lap crossings, a fastest interval of approximately 68.646 s, and zero throttle/steering commands after the tenth crossing. This is separate from the V848 evaluation table above. The supplied bag does not contain collision ground truth, LiDAR, camera, map or ROS logs, so it cannot independently establish collision-free completion.

## System architecture

```mermaid
flowchart LR
    M[Occupancy map] --> P[Global path planning]
    P --> S[Path smoothing and velocity profile]
    S --> C[Acquisition and V848 controller]
    U[AutoDRIVE Unity] <--> B[ROS 2 bridge]
    B --> C
    C --> B
    B --> R[ROS bag]
    S --> R
    C --> R
```

The repository contains a curated final implementation rather than the entire development workspace. Original planning and smoothing scripts are included. The original FBX map-generation source and final trajectory correction have not been independently reproduced. The mapping verification code was added after the experiments. No real-vehicle safety certification or clean-machine reproduction is claimed.
