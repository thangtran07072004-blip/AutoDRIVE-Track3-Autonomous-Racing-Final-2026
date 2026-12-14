# 04 — Autonomous Control (10 points)

## Objective and architecture

The controller drives the Unity vehicle from its original spawn into the archived 714-waypoint reference trajectory, follows the path with feedback, regulates propulsion, checks collision risk, records timing and stops automatically. Two configurations share the underlying controller: V848 for the fastest completed race and V848_10LAPS_STABLE for ten continuous laps.

```mermaid
flowchart TD
 A[Unity spawn] --> B[Acquisition arc 1]
 B --> C[Stationary verification and arc 2]
 C --> D[Validated join and command handover]
 D --> E[DRY_RUN preflight]
 E --> F[PRE_STEER]
 F --> G[DRIVE: path tracking and safety]
 G --> H{Sensor fault or finish?}
 H -->|Recoverable sensor fault| I[SENSOR_PAUSE]
 I -->|Fresh stationary validation| G
 I -->|Failure or timeout| J[BRAKE]
 H -->|Terminal fault or final crossing| J
 H -->|Continue| G
 J --> K[DONE: zero throttle and stop checks]
```

This is a conceptual summary of the state machines; consult the source for exact transitions. Endurance intermediate crossings do not stop the car or reset planner history.

## Code inventory and relationships

All Python source copies below are unchanged from the submitted Git tree.

| Source | Responsibility |
|---|---|
| [track3_controller_v848.py](track3_controller_v848.py) | Shared sensing, path tracking, collision prediction, speed and steering regulation |
| [track3_acquisition_stage1_v848.py](track3_acquisition_stage1_v848.py) | First maneuver plus UnifiedAcquisition implementing both arcs |
| [track3_acquisition_stage2_v848.py](track3_acquisition_stage2_v848.py) | Separate historical second-stage implementation retained in archive; integrated runner uses UnifiedAcquisition |
| [track3_full_lap_v848.py](track3_full_lap_v848.py) | Fastest-race live-control wrapper, preflight, recovery, finish and brake state |
| [track3_integrated_controller_v848.py](track3_integrated_controller_v848.py) | Single-threaded acquisition/fastest-race orchestration |
| [track3_full_lap_v848_10laps_stable.py](track3_full_lap_v848_10laps_stable.py) | Endurance wrapper, reduction-only torque limit and lap events |
| [track3_integrated_controller_v848_10laps_stable.py](track3_integrated_controller_v848_10laps_stable.py) | Endurance orchestration and acquisition command copies |
| [run_track3_v848_10laps_stable.py](run_track3_v848_10laps_stable.py) | ROSbag readiness, subprocess lifecycle and final recording checks |
| [track3_race_timer_v76.py](track3_race_timer_v76.py) | Fastest-race timing from controller output |
| [track3_final_path_publisher.py](track3_final_path_publisher.py) | ROS Path publisher |
| [track3_rosbag_path_publisher_v848.py](track3_rosbag_path_publisher_v848.py) | Final path publication for endurance recording |
| [track3_initial_trajectory_optimizer.py](track3_initial_trajectory_optimizer.py) | Historical two-arc diagnostic; not used to generate global optimized CSV; imports older V2 controller not included here |
| [autodrive_incoming_bridge.py](autodrive_incoming_bridge.py) / [autodrive_outgoing_bridge.py](autodrive_outgoing_bridge.py) | Simulator/ROS communication |

## 1. Initial acquisition and command handover

The spawn is not necessarily aligned with the reference line. The archived acquisition design uses two bounded arcs, approximately -12° over 0.56 m followed by +12° over 0.47 m. The kinematic bicycle model has $\kappa=\tan\delta/L$, $\Delta\psi=\kappa s$. For constant curvature, body-frame displacement is $(\sin(\kappa s)/\kappa,(1-\cos(\kappa s))/\kappa)$, with straight-line limit $(s,0)$. This is the explicit model used by the historical acquisition diagnostic's advance() function.

The diagnostic also checks oriented core and outer footprint clearances, transformed LiDAR points, waypoint error and heading error. It searches first-arc lengths 0.36–0.60 m and countersteering candidates 4/8/12/16/20 degrees. It ranks acceptable candidates by error + 0.005 × absolute heading error in degrees + 0.01 × total distance. It prints the best result; it is not an online global planner or a producer of waypoint CSVs.

In the final implementation, [UnifiedAcquisition](track3_acquisition_stage1_v848.py#L1246) reuses the same ROS subscriptions, publishers and sensor history between arcs. start_second_arc() sends zero throttle, changes the arc target/goal, resets stationary readiness and requires fresh sensor data. control_arc2() drives the second stage and validates the join. FirstManeuver.control(), snapshot(), footprint_safe(), brake/recovery helpers implement the first-stage checks.

The integrated runner preloads a WARMUP full-lap node with no live publishers, executes acquisition, removes the acquisition callback from the executor, then calls activate_handover(). The latter checks acquisition state, join index/stamp and publisher ownership, transfers existing publishers and held steering, and enters DRY_RUN for fresh validation. The acquisition node stays alive as publisher owner until shutdown. This avoids two independent live command producers.

## 2. Sensor synchronization and pose tracking

[Track3ControllerV2](track3_controller_v848.py#L28) subscribes to left/right encoders, LiDAR, steering/throttle feedback and TF. It stores timestamped packet histories; read_measurements() finds common stamps, selects a valid motion interval (0.03–0.35 s) or validated historical motion fallback, then rejects stale or non-finite samples. TF displacement gives $v_{TF}=\|p_2-p_1\|/\Delta t$. Encoder motion uses wheel geometry and aligned samples. The conservative guard speed is

$$v_g=\max(|v_L|,|v_R|,v_{TF}),\quad e_v=\big||v_{enc}|-v_{TF}\big|.$$

A wheel reporting zero does not by itself prove the vehicle is stationary. Sensor faults can trigger bounded SENSOR_PAUSE, brake validation and resume checks; other faults latch braking.

| Source function | Purpose |
|---|---|
| [store_packet / callbacks](track3_controller_v848.py#L241) | Maintain histories and incoming data |
| [read_measurements](track3_controller_v848.py#L373) | Align measurements, check freshness and compute guard velocity |
| [nearest_index](track3_controller_v848.py#L620) | Find nearest reference point; local window -20…+40 indices after initialization |
| [ahead](track3_controller_v848.py#L636) | Walk forward by accumulated waypoint distance |
| [sensor_pause_control](track3_full_lap_v848_10laps_stable.py#L351) | Validate braking and bounded resume |
| [control](track3_full_lap_v848_10laps_stable.py#L722) | Live-state supervision, progress, recovery and stop logic |

## 3. Lateral control: adaptive Pure Pursuit

For local target coordinates $(l_x,l_y)$, wheelbase $L$, the Pure Pursuit curvature is $2l_y/(l_x^2+l_y^2)$. The steering demand is $\delta=\operatorname{atan2}(2Ll_y,l_x^2+l_y^2)$. Lookahead is clipped to $[0.40,0.50]$ m using $0.40+0.60v$. Signed cross-track error is the path-frame lateral component; heading error is the wrapped difference between path tangent and vehicle heading. The runtime control uses nearby path-segment projection and waypoint lookahead rather than assuming the car exactly occupies a waypoint.

Steering is limited and slew-limited. synchronized_steering() rejects held-command tracking error above 5°, prevents a new command worsening a gap above 3°, and steering_throttle_cap() further limits propulsion as the gap increases. During pre-steer the wrapper holds zero throttle until steering settles and stationary readiness is verified.

| Parameter | Final driving configuration |
|---|---:|
| Wheelbase / wheel radius | 0.324 / 0.059 m |
| Lookahead | 0.40–0.50 m |
| Driving steering limit | ±18° |
| Steering rate | 18°/s |
| Hard steering tracking gap | 5° |
| Normal / hard recovery CTE limits | 0.05 / 0.08 m |
| Recovery exit error | 0.04 m |
| Maximum recovery travel | 0.75 m |

See [control()](track3_controller_v848.py#L2643), [synchronized_steering()](track3_controller_v848.py#L1835), [steering_throttle_cap()](track3_controller_v848.py#L1875) and the [full-lap wrapper](track3_full_lap_v848.py).

## 4. Longitudinal control and velocity governor

The corrected trajectory supplies curvature and offline velocity, but planned_speed() previews future segments, applies local/approach constraints and bounds the target. choose_safe_speed() reduces unsafe requested speeds after collision prediction. The feedforward/proportional starting demand is

$$u_0=\operatorname{clip}(0.030v_t+0.010(v_t-v_g),0,u_{max}).$$

update_longitudinal() then applies governor, spatial/section and steering limits, predictive demand, ramp timing and cut logic. It immediately reduces throttle for unsafe/non-finite state, zero target, non-DRIVE phase or speed cutoff. This is a piecewise feedback controller, not a single fixed PID or a guarantee that commanded throttle equals physical acceleration.

| Function | Role |
|---|---|
| [planned_speed](track3_controller_v848.py#L1023) | Preview at least 0.65 m or speed-dependent horizon |
| [choose_safe_speed](track3_controller_v848.py#L1056) | Authorize only explicitly collision-checked speed levels |
| [governor_cap](track3_controller_v848.py#L1299) | Calculate actuator-aware speed cap |
| [acceleration_interval](track3_controller_v848.py#L1826) | Determine ramp update interval |
| [update_longitudinal](track3_controller_v848.py#L2487) | Feedforward/P command, reductions, ramp and cut |
| [endurance_torque_limit](track3_full_lap_v848_10laps_stable.py#L150) | Additional stable reduction-only envelope |
| [stable update_longitudinal](track3_full_lap_v848_10laps_stable.py#L165) | Apply cap after base controller |

The stable cap is $\min(0.022,\max(0,(v_t-0.08)/43))$ for valid positive targets. Additional smooth spatial caps reduce maximum throttle to 0.0185 at WP118–155 and WP620–650, with shoulders WP100–175 and WP605–665. The shoulder uses $w^2(3-2w)$ where w is the clipped minimum of the two linear ramps. The stable override never increases the base command.

## 5. Collision prediction and fail-safe behavior

The runtime clearance grid differs from offline planning: the controller thresholds image pixels >=250, pads with occupied cells and computes a metric EDT. footprint_safe() transforms a grid of local footprint points to world coordinates (front 0.45 m, rear 0.20 m, half width 0.20 m, sampling 0.01 m), rejects outside-map samples and requires minimum clearance > one grid cell. predicted_safe() evaluates future footprint/map and LiDAR clearance for steering candidates.

The provisional stopping horizon is

$$H(v)=\max(0.30,0.75v+v^2/(2\cdot0.70)+0.12)\ \mathrm{m}.$$

The 0.75 s response budget, 0.70 m/s² assumed deceleration and 0.12 m reserve are model parameters, not certified physical stopping bounds. choose_safe_speed() uses a measured-speed floor $H(v_g+0.18)$ and candidate horizon at least that floor. It checks requested speed first; if even the lowest level fails it rejects propulsion. Otherwise it searches speed levels down to 0.10 m/s in 0.05 m/s steps, returning an explicitly tested level. Stationary preflight has a separate 0.30 m check. The emergency speed threshold is 1.25 m/s; the nominal max_speed setting 4.00 m/s is not an achieved or certified speed.

| Function | Safety responsibility |
|---|---|
| [footprint_safe](track3_controller_v848.py#L651) | Oriented map footprint clearance |
| [predicted_safe](track3_controller_v848.py#L684) | Predictive geometry and LiDAR tests |
| [stopping_horizon](track3_controller_v848.py#L893) | Compute provisional distance |
| [brake](track3_full_lap_v848_10laps_stable.py#L507) | Latch stop and zero propulsion |
| [check_finish_crossing](track3_full_lap_v848_10laps_stable.py#L607) | Validate gate geometry and progression |
| [control](track3_full_lap_v848_10laps_stable.py#L722) | Monitor readiness, speed, sensor health and brake confirmation |

The safety logic reduces risk in this Unity configuration. It is not a formal collision-free proof.

## 6. Race timing and experimental evidence

| Setting | Fastest V848 | Endurance Stable |
|---|---|---|
| Max throttle | 0.042 | 0.022 |
| Timing | First acquisition motion to WP695 | Ten WP25-to-WP25 loops |
| Additional spatial limit | Original V848 caps | Stable reduction-only envelope |
| Finish | WP695 | WP25 after ten laps |

endurance_crossing() uses strictly increasing aligned sensor stamps, geometrically validated gate crossing and interpolation between signed gate distances. For distances $d_0,d_1$ on opposite sides of the gate, $t_c=t_0+(t_1-t_0)(-d_0)/(d_1-d_0)$. It records elapsed and best lap times, pause/recovery counts and events, increments the next finish threshold by the waypoint count, and continues without resetting control until lap 10. The final crossing cuts throttle and verifies stationary state. The separate fastest timer processes controller output.

| Lap | Time (s) | Sensor pauses | Recoveries |
|---:|---:|---:|---:|
| 1 | 73.889447 | 0 | 0 |
| 2 | 73.196390 | 0 | 0 |
| 3 | 74.251688 | 0 | 0 |
| 4 | 73.210829 | 0 | 0 |
| 5 | 73.150014 | 0 | 0 |
| 6 | 72.876381 (best) | 0 | 0 |
| 7 | 73.000253 | 0 | 0 |
| 8 | 73.243190 | 0 | 0 |
| 9 | 73.120698 | 0 | 0 |
| 10 | 73.385423 | 0 | 0 |

![Individual recorded lap times](lap_times.svg)

The sum reported by the crossing stamps is 733.324314 s; the mean from the rounded CSV values is 73.332431 s, population standard deviation 0.399474 s and coefficient of variation 0.545%. The maximum cross-track error was 0.0176 m, peak velocity 0.848 m/s, final velocity and throttle zero, post-finish stopping distance 0.192 m, and no brake faults were reported. The fastest race completed in 68.39 s with 0.0129 m maximum CTE and 1.142 m/s peak velocity according to its archived diagnostics. The original endurance development run stopped on lap 8 at WP144 after stopping-horizon rejection; the stable run completed 10/10 with no sensor pauses or path recoveries. This comparison supports the selected conservative configuration but does not isolate causality or demonstrate universal reliability.

[Endurance CSV](../../results/test1_endurance/lap_times.csv) · [Endurance telemetry](../../results/test1_endurance/telemetry.csv) · [Endurance controller log](../../results/test1_endurance/controller.log) · [Fastest diagnostics](../../results/test2_fastest/diagnostics.txt) · [Fastest telemetry](../../results/test2_fastest/telemetry.csv) · [Rosbag](../../rosbag/track3_test1_rosbag.zip) · [Video of both tests](https://youtu.be/VM9BlMPs33A).

The launcher records the map, TF, static TF, path, sensors, actuator feedback and distinct command-copy and event messages. It waits for recorder discovery, stops the controller if recording dies early, saves bag metadata and topic counts, and checks required topics. The released bag contains 92,909 messages over 13 nonempty topics. The code and measured data support controller-reported PASS, not independent video-based collision verification.

## Reproduction

Use the original [runbook](../../docs/06-runbook.md) and original scripts directory, not these review copies. Run only one controller on the isolated simulation ROS domain. Keep the original CSVs, sensor rates, guard logic and simulation configuration unchanged. No clean-machine or real-vehicle test is claimed.
