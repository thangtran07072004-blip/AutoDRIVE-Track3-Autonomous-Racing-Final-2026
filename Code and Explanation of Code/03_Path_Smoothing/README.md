# 03 — Path Smoothing and Velocity Profile (10 points)

## Objective and pipeline

The raw grid polyline is unsuitable for direct continuous steering because its heading may change abruptly at cell boundaries. The implementation constructs a periodic piecewise cubic Hermite interpolant (PCHIP), searches several knot spacings, rejects unsafe candidates, and resamples an accepted closed curve at near-uniform arc-length intervals. A subsequent archived optimized loop and velocity profile support the final runtime trajectory.

```mermaid
flowchart LR
 R[Raw full Dijkstra CSV] --> P[Close loop and cumulative distance]
 P --> K[Sample knots and periodic PCHIP]
 K --> V[Clearance and curvature validation]
 V --> S[Arc-length resample]
 S --> O[Archived optimized loop; generation not recovered]
 O --> Q[Velocity profile script]
 Q --> F[Archived corrected profile]
```

## PCHIP and curvature

For consecutive raw points $p_i$, the cumulative distance is $s_i=\sum_{k<i}\|p_{k+1}-p_k\|_2$. The script explicitly appends the first point to close the loop. It samples equal parameter intervals, linearly interpolates knot coordinates, then fits PCHIP separately to X and Y. For smooth seam behavior the knots and values are repeated at $s-L,s,s+L$. This periodic extension is not a claim of global second-derivative continuity.

For each interpolated curve, curvature is evaluated using first and second derivatives:

$$\kappa(t)=\frac{|x'(t)y''(t)-y'(t)x''(t)|}{\max((x'(t)^2+y'(t)^2)^{3/2},10^{-9})}.$$

The code tests a dense grid of approximately 0.01 m in the raw arc-length parameter, selects the safe candidate with minimum peak curvature among the tested spacings, then recomputes geometric cumulative length and resamples at approximately 0.05 m. Every final line segment is also sampled at intervals no larger than 0.01 m for grid safety. This is sampled centerline validation, not a swept-volume guarantee.

| Setting | Value |
|---|---|
| Candidate knot spacings | 1.0, 0.8, 0.6, 0.4, 0.25 m |
| Selected spacing (archived result) | 0.8 m |
| Dense parameter spacing | Approximately 0.01 m |
| Final waypoint spacing | Approximately 0.05 m |
| Safety mask | original_free (physical map, not virtual-wall restricted mask) |
| Selection criterion | Minimum peak curvature among safe candidates |

## Source-code walkthrough: smoothing

[track3_fbx_smoothing.py](track3_fbx_smoothing.py)

| Function / block | Role |
|---|---|
| validate(path) | Convert coordinates to grid indices, reject out-of-bounds points, verify original_free and report minimum clearance |
| Candidate loop | Resample knots, repeat them over three periods, construct PchipInterpolator for X/Y |
| Derivative evaluation | Calculate peak curvature; retain lowest-curvature valid candidate |
| Arc-length resampling | Interpolate equally spaced points on dense closed curve |
| Segment validation | Sample each segment, including closure, and reject unsafe output |
| Save and preview | Export CSV and overlay raw/smoothed routes |

![Original raw versus smoothed path](Track3_FBX_Smoothed_Preview.png)

## Velocity profile

[track3_velocity_profile.py](track3_velocity_profile.py) reads the archived optimized loop (not the initial acquisition optimizer). It computes signed three-point curvature using adjacent edge vectors $a=p_i-p_{i-1}$, $b=p_{i+1}-p_i$, $c=p_{i+1}-p_{i-1}$:

$$\kappa_i=\frac{2(a_xb_y-a_yb_x)}{\max(\|a\|\|b\|\|c\|,10^{-12})},\quad \delta_i=\arctan(L\kappa_i).$$

Yaw is atan2 of the central chord. Steering exceeding the configured limit is rejected. The profile validates waypoint occupancy and computes lateral-acceleration-limited speed $v_c=\sqrt{A_{lat}/\max(|\kappa|,10^{-6})}$. Clearance-based speed is piecewise-linear through the following points:

| Wall clearance (m) | Speed (m/s) |
|---:|---:|
| 0.25 | 0.40 |
| 0.35 | 0.60 |
| 0.50 | 0.85 |
| 0.75 | 1.00 |

The initial speed is the minimum of the global, curvature and clearance limits. Circular forward and backward passes enforce $v_{i+1}^2\leq v_i^2+2A_{acc}\Delta s_i$ and $v_i^2\leq v_{i+1}^2+2A_{dec}\Delta s_i$. The implementation iterates up to N times or convergence below $10^{-8}$ and verifies acceleration afterwards. The estimated time uses $\sum_i \Delta s_i/\max((v_i+v_{i+1})/2,10^{-6})$; this is not the measured race time.

| Offline profile parameter | Value |
|---|---:|
| Wheelbase L | 0.324 m |
| Steering limit | 0.4189 rad (about 24°) |
| V_MAX | 1.0 m/s |
| A_LAT | 0.50 m/s² |
| A_ACCEL | 0.30 m/s² |
| A_DECEL | 0.60 m/s² |

These offline values are distinct from the runtime V848 limits.

## Archived data and limitations

| Stage | Evidence |
|---|---|
| Raw Dijkstra | [693 points; 38.639 m open polyline](../../waypoints/Track3_FBX_Dijkstra_Full_Raw.csv) |
| Smoothed loop | [753 points; 37.616 m closed length](../../waypoints/Track3_FBX_Smoothed_Loop.csv) |
| Intermediate geometry | [Archived optimized loop](../../waypoints/Track3_FBX_Optimized_Loop.csv) |
| Initial velocity profile | [CSV](../../waypoints/Track3_FBX_Velocity_Profile.csv) |
| Final runtime trajectory | [714 points; 35.677083 m closed length](../../waypoints/Track3_FBX_Corrected_Velocity_Profile.csv) |

The [final path statistics](../../results/path_statistics.json) report median spacing 0.049947 m, curvature range -0.656220 to +0.307912 1/m, and archived velocity range 0.465685 to 1.0 m/s. The earlier offline review reproduced the original PCHIP CSV byte-for-byte. The optimized geometry generation and later corrected-profile generation are not fully recovered. The recovered `track3_initial_trajectory_optimizer.py` is instead an initial acquisition diagnostic (see the control chapter); it searches two arcs against live pose/LiDAR, prints a candidate, and has no CSV export. It is not evidence of how the optimized global loop was generated.

The final controller consumes the corrected CSV directly. Do not overwrite it while reproducing the earlier stages. Both offline scripts use ~/autodrive_ws and should be run only in a separate compatible workspace.
