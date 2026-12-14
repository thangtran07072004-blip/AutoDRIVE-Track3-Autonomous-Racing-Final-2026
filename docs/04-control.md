# 4. Autonomous control (10 points)

## Architecture

The V848 integrated controller runs unified acquisition, a validated handover near WP20, then the global controller with a single live command owner. Acquisition uses two bounded arcs (-12° steering, 0.56 m; +12°, 0.47 m) with sensor/actuator and stationary checks. The global path controller uses adaptive Pure Pursuit, curvature preview, feedforward/proportional speed control, a throttle governor and a collision predictor. Sensor freshness, encoder/TF agreement and steering feedback are checked before propulsion is allowed.

## Path tracking

The vehicle is projected onto nearby path segments to obtain signed cross-track error and heading error. Lookahead is `clip(0.40 + 0.60*v, 0.40, 0.50)` m. For lookahead coordinates `(lx, ly)` in the vehicle frame and wheelbase `L=0.324 m`, steering is calculated by `atan2(2*L*ly, lx²+ly²)`, limited to ±18° and slew-limited to 18°/s. Steering feedback is used to limit lag and propulsion.

## Velocity and safety

The conservative speed estimate is `v_guard=max(abs(v_left), abs(v_right), v_TF)`. The provisional stopping horizon is `H(v)=max(0.30, 0.75*v + v²/(2*0.70) + 0.12)` m. The predictor checks map and LiDAR footprint clearance for candidate steering angles and explicitly tested speed levels, preserving the floor based on measured guard speed. Collision rejection causes a terminal safety stop. Synchronized sensor samples use a 0.03–0.35 s interval and freshness checks. The emergency speed limit is 1.25 m/s; the nominal 4 m/s parameter is not a demonstrated safe speed.

Longitudinal demand begins with feedforward/proportional control, `clip(0.030*target + 0.010*(target-v), 0, max_throttle)`. Governor, steering feedback, preview and actuator-aware ramp/cut logic further constrain the command. See `scripts/track3_controller_v848.py` for the complete piecewise implementation.

## Two final configurations

- **Fastest race:** V848, maximum throttle 0.042, finish WP695, 68.39 s recorded PASS. The timer starts at the first acquisition motion and freezes when the finish line is crossed.
- **Endurance:** V848_10LAPS_STABLE, maximum throttle 0.022, 10 complete WP25-to-WP25 loops. A reduction-only envelope `min(0.022, max(0, (target-0.08)/43))` and smooth spatial caps of 0.0185 at WP118–155 and WP620–650 reduce propulsion. Collision guard, acquisition, sensor checks and finish logic are retained. Original endurance testing stopped safely at WP144 on lap 8; the final stable test completed 10/10 without sensor pauses or path recoveries. This experiment supports the stability improvement but does not establish universal reliability or prove the exact cause of the prior rejection.

The stable run finished at 733.324314 s total with 72.876381 s best lap, 0.848 m/s peak speed, 1.76 cm maximum CTE, and zero final velocity/throttle. See [lap times](../results/test1_endurance/lap_times.csv) and [fastest diagnostics](../results/test2_fastest/diagnostics.txt).

These are Unity simulation results, not safety validation for a real vehicle.
