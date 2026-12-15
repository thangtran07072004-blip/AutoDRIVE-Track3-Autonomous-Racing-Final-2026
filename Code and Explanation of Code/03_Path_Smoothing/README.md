# 3. Path Smoothing (10 points)

The original smoothing algorithm uses periodic PCHIP
interpolation, curvature evaluation, obstacle-clearance checks
and approximately 0.05 m waypoint resampling.

The selected smoothing knot spacing is 0.8 m.
The smoothed loop contains 753 waypoints over 37.616 m.

## Source code and data

- [PCHIP smoothing](../../path_smoothing/track3_fbx_smoothing.py)
- [Trajectory optimizer](../../path_smoothing/track3_initial_trajectory_optimizer.py)
- [Velocity profile](../../path_smoothing/track3_velocity_profile.py)
- [Smoothed loop](../../waypoints/Track3_FBX_Smoothed_Loop.csv)
- [Intermediate optimized loop](../../waypoints/Track3_FBX_Optimized_Loop.csv)
- [Final controller trajectory](../../waypoints/Track3_FBX_Corrected_Velocity_Profile.csv)

![Smoothed trajectory](../../figures/Track3_FBX_Smoothed_Preview.png)

The final controller trajectory contains 714 waypoints and
has a closed length of approximately 35.677 m.

The archived PCHIP script reproduced the original smoothed
CSV byte-for-byte. The recovered optimizer is included,
but its execution and the final correction remain unverified.

## Original source code and function index

### [track3_fbx_smoothing.py](track3_fbx_smoothing.py)
- [`validate()`](track3_fbx_smoothing.py#L34)

### [track3_initial_trajectory_optimizer.py](track3_initial_trajectory_optimizer.py)
- [`__init__()`](track3_initial_trajectory_optimizer.py#L12)
- [`clearance()`](track3_initial_trajectory_optimizer.py#L16)
- [`control()`](track3_initial_trajectory_optimizer.py#L49)
- [`advance()`](track3_initial_trajectory_optimizer.py#L176)
- [`check()`](track3_initial_trajectory_optimizer.py#L202)
- [`path_error()`](track3_initial_trajectory_optimizer.py#L249)
- [`show()`](track3_initial_trajectory_optimizer.py#L387)

### [track3_velocity_profile.py](track3_velocity_profile.py)

![Experimental figure](Track3_FBX_Smoothed_Preview.png)
