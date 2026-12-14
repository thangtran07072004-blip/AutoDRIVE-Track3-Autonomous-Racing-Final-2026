# 2. Global Path Planning (10 points)

The original Dijkstra planner searches an eight-connected
occupancy grid using clearance-weighted movement costs.

Edge cost:

    step * resolution * (1 + 3*(0.25/max(clearance,0.05))**2)

Diagonal corner cutting is prohibited. Nine intermediate
checkpoints define the ordered route.

The full raw path contains 693 waypoints and measures 38.639 m.

## Original implementation

- [Dijkstra planner](../path_planning/track3_fbx_dijkstra.py)
- [Full planner](../path_planning/track3_fbx_dijkstra_full.py)
- [Raw trajectory](../waypoints/Track3_FBX_Dijkstra_Full_Raw.csv)

![Dijkstra route](../figures/Track3_FBX_Dijkstra_Full_Preview.png)

The archived full planner reproduced the original raw CSV
byte-for-byte in an independent offline test.
