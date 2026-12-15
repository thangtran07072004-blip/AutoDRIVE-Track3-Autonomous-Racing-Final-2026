# 1. Mapping (10 points)

The archived occupancy map uses a resolution of 0.05 m/pixel
and dimensions of 237 x 382 pixels.

The planning grid uses Euclidean distance-transform clearance
and an inflation radius of 0.25 m.

## Files

- [Occupancy map](../../maps/Track3_FBX_Map_candidate.pgm)
- [Map configuration](../../maps/Track3_FBX_Map_candidate.yaml)
- [Planning grid](../../maps/Track3_FBX_Planning_Grid.npz)
- [Loop grid](../../maps/Track3_FBX_Planning_Loop.npz)
- [Grid reconstruction code](../../mapping/rebuild_planning_grid.py)
- [Verification results](../../results/grid_reconstruction_check.txt)

The reconstructed clearance array and safe-cell masks match
the archived planning grids exactly.

The original FBX-to-occupancy-image generator was not recovered.
The reconstruction utility was added after the experiments
and verifies occupancy-grid processing, not FBX rasterization.

## Original source code and function index

### [rebuild_planning_grid.py](rebuild_planning_grid.py)
