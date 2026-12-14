# 01 — Mapping (10 points)

## Purpose and system role

The occupancy map provides a common metric reference for global planning and vehicle-footprint checking. The archived map is derived from the Track 3 FBX geometry. The planner needs not only occupied/free classification but a clearance field and a safe-cell mask; a virtual wall restricts the route search without being treated as a physical obstacle during final smoothing. The original FBX rasterization source and the virtual-wall construction script have not been recovered. The code here reconstructs and verifies the archived planning grids from the PGM and the stored virtual-wall mask.

## Inputs and outputs

| Input / output | Value or source |
|---|---|
| Occupancy image | [PGM](../../maps/Track3_FBX_Map_candidate.pgm) |
| ROS map description | [YAML](../../maps/Track3_FBX_Map_candidate.yaml) |
| Resolution | 0.05 m/pixel |
| Image size | 237 columns × 382 rows (90,534 cells) |
| World origin | (-5.95, -9.35) m; yaw 0 |
| ROS map mode | trinary, negate 0, occupied threshold 0.65, free threshold 0.25 |
| Planning inflation | 0.25 m |
| Outputs | [Planning Grid](../../maps/Track3_FBX_Planning_Grid.npz), [Loop Grid](../../maps/Track3_FBX_Planning_Loop.npz) |

The ROS map YAML thresholds describe map-server interpretation. The offline reconstruction instead uses the explicit image test `image >= 254`; these are distinct operations.

## Mathematical background

For grid resolution $r$, map origin $(o_x,o_y)$, image height $H$, row $i$ and column $j$, the planner converts world points to grid indices:

$$j=\left\lfloor(x-o_x)/r\right\rfloor,\quad i=H-1-\left\lfloor(y-o_y)/r\right\rfloor.$$

Cell-center coordinates are $x=o_x+(j+0.5)r$ and $y=o_y+(H-i-0.5)r$. The row reversal accounts for top-down image indexing versus upward world Y.

Let $F$ be the binary white-pixel mask. The Euclidean distance transform yields the distance to the nearest non-free cell, scaled to metres:

$$D(i,j)=r\min_{(a,b):F(a,b)=0}\sqrt{(i-a)^2+(j-b)^2}.$$

The safety mask is $S(i,j)=[D(i,j)\geq 0.25]$. For the loop search, $S_{loop}=S\land\neg W$ where $W$ is the archived virtual-wall mask. This conservatively restricts centerline planning but is not a complete continuous vehicle-footprint collision certificate.

## Code walkthrough

[rebuild_planning_grid.py](rebuild_planning_grid.py) is the complete verification code. It executes sequentially rather than exposing separate functions.

| Code block | Responsibility |
|---|---|
| Resolve maps path | Locate archived PGM and NPZ inputs relative to the original repository |
| Pillow image read / NumPy conversion | Load the grayscale occupancy grid |
| distance_transform_edt | Compute Euclidean clearance in pixels, multiply by stored resolution |
| Threshold clearance | Reconstruct the original safe mask |
| assert_array_equal | Compare clearance and safe mask exactly to the first archive |
| Loop grid checks | Compare original_free, clearance and free after applying virtual_wall |
| Final print | Report total cells, safe cells, PASS |

The runtime controller uses a separate padded EDT with image threshold >=250 and samples an oriented rectangular footprint. See [control chapter](../04_Autonomous_Control/README.md) for why that differs from the offline centerline mask.

## Pipeline and visual evidence

```mermaid
flowchart LR
 A[Archived PGM and YAML] --> B[Binary free mask]
 B --> C[Euclidean distance transform]
 C --> D[0.25 m safe mask]
 D --> E[Apply stored virtual wall]
 E --> F[Dijkstra planning grid]
```

![Map background with virtual wall and planned route](../02_Path_Planning/Track3_FBX_Dijkstra_Full_Preview.png)

The figure is the original planner preview; the map is shown as its background. It is not a new screenshot of FBX rasterization.

## Verification and deployment

The [archived reconstruction result](../../results/grid_reconstruction_check.txt) reports 90,534 cells, 36,181 safe cells and PASS (exact array checks). This verifies the grid processing, not original FBX generation.

From the original repository root, with NumPy, SciPy and Pillow installed, run `python3 mapping/rebuild_planning_grid.py`. The [runbook](../../docs/06-runbook.md) describes publishing the PGM/YAML through Nav2 Map Server in frame track3_map and the static transform to map. The ROS bridge supplies vehicle pose information; RViz can visualize map, TF and path. Map registration, footprint dimensions and simulator geometry are assumptions of the experimental setup. No new mapping run or ground-truth reconstruction was performed for this chapter.
