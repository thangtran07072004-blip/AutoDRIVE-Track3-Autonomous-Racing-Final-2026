# 02 — Global Path Planning (10 points)

## Objective and algorithm choice

The planner converts the safe grid into an eight-connected weighted graph. Dijkstra is a suitable deterministic shortest-path algorithm because the movement costs are nonnegative and the map is static. Here “shortest” means minimum weighted cost within each checkpoint segment, not minimum geometric distance or a globally optimal racing line. Checkpoints impose the desired lap order and the virtual wall prevents taking an unintended shortcut.

## Mathematical formulation

Nodes are safe grid cells. Cardinal moves have step length 1 and diagonal moves have length $\sqrt{2}$. For a destination cell with clearance $d$ metres, the actual implementation uses:

$$w(u,v)=r\,\ell(u,v)\left[1+3\left(\frac{0.25}{\max(d,0.05)}\right)^2\right].$$

For example, at $d=0.25$ m the penalty is 4; at $d=0.50$ m it is 1.75. This encourages more wall clearance without imposing an infinite cost on every narrow passage. Distance relaxation is $D(v)\leftarrow\min(D(v),D(u)+w(u,v))$. A binary heap selects the lowest cumulative cost; the parent map reconstructs the route.

With $V$ reachable cells and at most $8V$ directed neighbor edges, a heap-based segment search has typical worst-case time $O((V+E)\log V)$ and $O(V+E)$ storage including queue entries. The full planner performs ten segment searches for nine intermediate checkpoints.

## Actual parameters

| Parameter | Value |
|---|---|
| Grid resolution | 0.05 m |
| Clearance inflation | 0.25 m |
| Neighbor topology | 4 cardinal + 4 diagonal |
| Clearance weight | 3.0 |
| Clearance floor in denominator | 0.05 m |
| Number of intermediate checkpoints | 9 |
| Corner-cut prevention | Both adjacent cardinal cells must be safe |

| Checkpoint | X (m) | Y (m) |
|---|---:|---:|
| CP1 | 2.50 | 0.50 |
| CP2 | 3.35 | -4.00 |
| CP3 | 3.10 | -6.00 |
| CP4 | 0.00 | -7.80 |
| CP5 | -3.60 | -6.40 |
| CP6 | -3.60 | -2.20 |
| CP7 | -3.80 | 3.60 |
| CP8 | -2.40 | 6.00 |
| CP9 | 1.50 | 6.10 |

Start and goal are read from the loop-grid NPZ; intermediate points are hardcoded and validated.

## Source-code walkthrough

- [track3_fbx_dijkstra.py](track3_fbx_dijkstra.py): single source-to-target search and preview.
- [track3_fbx_dijkstra_full.py](track3_fbx_dijkstra_full.py): checkpoint-constrained full route and exported CSV.

| Function / block | Implementation and role |
|---|---|
| to_pixel | Convert metric coordinates to image row/column using floor and row reversal |
| to_world | Return the center of each cell in world metres |
| dijkstra | Allocate infinite cost array, initialize heap, skip stale entries, expand safe neighbors and relax weighted edges |
| Diagonal check | Reject a diagonal if either of its adjacent cardinal cells is unsafe |
| Parent reconstruction | Backtrack from target to source, then reverse |
| Checkpoint loop | Validate nine cells and solve each consecutive segment |
| Concatenation | Remove duplicate junction nodes; reject path if any pixel is revisited |
| Export | Save X,Y columns to six decimal places; report length/clearance statistics and plot map |

Core relaxation from the original implementation:

```python
d = clearance[nr, nc]
penalty = 1.0 + 3.0*(0.25/max(d, 0.05))**2
new_cost = cost + step*res*penalty
if new_cost < dist[nr, nc]:
    dist[nr, nc] = new_cost
    parent[(nr, nc)] = current
    heappush(queue, (new_cost, (nr, nc)))
```

## Data flow and recorded evidence

```mermaid
flowchart TD
 A[Loop NPZ] --> B[Validate endpoints and checkpoints]
 B --> C[Heap search on safe cells]
 C --> D[Parent reconstruction per segment]
 D --> E[Concatenate and check repeated cells]
 E --> F[Raw metric CSV]
 F --> G[PCHIP smoothing]
```

![Full Dijkstra path, start/goal and checkpoints](Track3_FBX_Dijkstra_Full_Preview.png)

![Single search preview](Track3_FBX_Dijkstra_Preview.png)

The full raw output contains 693 points, with reported open polyline length 38.639 m. The source calculates the sum of consecutive segment lengths, excluding the closing edge. [Full raw CSV](../../waypoints/Track3_FBX_Dijkstra_Full_Raw.csv) · [Single-search CSV](../../waypoints/Track3_FBX_Dijkstra_Raw.csv) · [Loop grid](../../maps/Track3_FBX_Planning_Loop.npz). The earlier offline review reproduced the full raw CSV byte-for-byte; see [original planning documentation](../../docs/02-path-planning.md).

Grid paths can contain abrupt heading changes and quantization artifacts. Dijkstra here does not enforce curvature, steering dynamics, or actuator limits; the next chapter processes the path before runtime control. The scripts use ~/autodrive_ws for inputs/outputs and may overwrite their generated CSV/PNG; reproduce only in a separate compatible workspace.
