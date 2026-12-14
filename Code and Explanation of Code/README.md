# Code and Explanation of Code
**AutoDRIVE Track 3 — Final project | ROS 2 Humble | Unity simulation**

This companion is organized around the four 10-point software assessment categories. Each chapter combines the engineering rationale, equations, original implementation, parameter tables, function walkthroughs, figures and measured evidence. The copied Python files are exact Git blobs from the submitted implementation, not rewritten examples. The existing repository layout remains the authoritative execution layout; copies here are for review.

## Review guide

| Assessment | Chapter | Main evidence |
|---|---|---|
| Mapping (10) | [01 — Mapping](01_Mapping/README.md) | Occupancy map, safe grid reconstruction, coordinate conversion |
| Path planning (10) | [02 — Path Planning](02_Path_Planning/README.md) | Clearance-weighted Dijkstra, raw trajectory and preview |
| Path smoothing (10) | [03 — Path Smoothing](03_Path_Smoothing/README.md) | Periodic PCHIP, velocity profile, intermediate and final CSVs |
| Autonomous control (10) | [04 — Autonomous Control](04_Autonomous_Control/README.md) | Acquisition, V848, endurance variant, safety and measured performance |
| ROS bag (10; existing deliverable) | [Direct archive](../rosbag/track3_test1_rosbag.zip) · [Replay guide](../docs/05-rosbag.md) | Original recording, 92,909 messages on 13 topics |

**[Watch both experimental tests on YouTube](https://youtu.be/VM9BlMPs33A)** · [Original submission](../README.md) · [Run instructions](../docs/06-runbook.md)

## System overview

```mermaid
flowchart LR
 M[FBX-derived occupancy map] --> G[Clearance and safe grid]
 G --> D[Checkpoint Dijkstra]
 D --> S[Periodic PCHIP]
 S --> O[Archived optimized loop]
 O --> V[Velocity profile and archived corrections]
 V --> P[714-point final trajectory]
 P --> C[V848 tracking and safety]
 U[Unity ROS bridge] <--> C
 C --> R[Logs and ROS bag]
```

The optimized-loop generation and final correction are not fully recovered; their archived outputs, rather than an invented implementation, are included in the original repository. The initial trajectory optimizer is an acquisition diagnostic, not the producer of the optimized global loop. The map-grid reconstruction is a post-experiment verification utility, not the original FBX rasterizer.

## Recorded results

| Metric | Test 1 — 10 laps | Test 2 — fastest race |
|---|---:|---:|
| Controller | V848_10LAPS_STABLE | V848 |
| Controller-reported result | 10/10 PASS | PASS |
| Best timed lap / full-race time | 72.876381 s | 68.39 s |
| Total timed duration | 733.324314 s | 68.39 s |
| Peak velocity | 0.848 m/s | 1.142 m/s |
| Maximum cross-track error | 0.0176 m | 0.0129 m |
| Sensor pauses / path recoveries | 0 / 0 | 0 / 0 |
| Final velocity | 0 m/s | 0 m/s |

Endurance times are closed WP25-to-WP25 loops; fastest-race timing includes acquisition and ends at WP695, so the values are not like-for-like lap times. [Ten-lap times](../results/test1_endurance/lap_times.csv) · [Endurance log](../results/test1_endurance/controller.log) · [Fastest diagnostics](../results/test2_fastest/diagnostics.txt). These are simulator results, not real-vehicle safety validation. The video is author-provided; independent visual confirmation of collision absence and on-screen timing was not performed here.

## Reading the source

Each chapter links the relevant files in its own directory and original data in the parent repository. For exact provenance see [source-copy manifest](SOURCE_MANIFEST.md). Do not execute the review copies as an isolated ROS package. Use the original scripts and compatible workspace described in the run instructions.
