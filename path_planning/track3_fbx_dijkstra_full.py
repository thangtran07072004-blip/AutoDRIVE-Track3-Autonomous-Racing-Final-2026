from pathlib import Path
from heapq import heappush, heappop
from math import sqrt

import numpy as np
import matplotlib.pyplot as plt
from PIL import Image

ROOT = Path.home() / "autodrive_ws"

data = np.load(ROOT / "maps/Track3_FBX_Planning_Loop.npz")

free = data["free"]
clearance = data["clearance"]
wall = data["virtual_wall"]

res = float(data["resolution"])
ox, oy = data["origin"]

start = data["start"]
goal = data["goal"]

h, w = free.shape

def to_pixel(x, y):
    c = int(np.floor((x-ox)/res))
    r = h-1-int(np.floor((y-oy)/res))
    return r, c

def to_world(r, c):
    return (
        ox+(c+0.5)*res,
        oy+(h-r-0.5)*res
    )

source = to_pixel(*start)
target = to_pixel(*goal)

if not free[source] or not free[target]:
    raise SystemExit("START OR GOAL IS NOT SAFE")

moves = [
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, sqrt(2)),
    (-1, 1, sqrt(2)),
    (1, -1, sqrt(2)),
    (1, 1, sqrt(2))
]

def dijkstra(source, target):

    dist = np.full((h, w), np.inf)
    dist[source] = 0.0

    parent = {}
    queue = [(0.0, source)]

    while queue:

        cost, current = heappop(queue)

        if cost > dist[current]:
            continue

        if current == target:

            path = [current]

            while current != source:
                current = parent[current]
                path.append(current)

            return path[::-1]

        r, c = current

        for dr, dc, step in moves:

            nr = r+dr
            nc = c+dc

            if not (0 <= nr < h and 0 <= nc < w):
                continue

            if not free[nr, nc]:
                continue

            # Prevent diagonal corner cutting
            if dr != 0 and dc != 0:
                if not free[r, nc] or not free[nr, c]:
                    continue

            d = clearance[nr, nc]

            # Prefer greater wall clearance
            penalty = 1.0 + 3.0*(0.25/max(d, 0.05))**2

            new_cost = cost + step*res*penalty

            if new_cost < dist[nr, nc]:

                dist[nr, nc] = new_cost
                parent[(nr, nc)] = current

                heappush(queue, (new_cost, (nr, nc)))

    raise RuntimeError("NO VALID PATH FOUND")

print("Running FBX Dijkstra Planner...")


checkpoints = [
    (2.50, 0.50),
    (3.35, -4.00),
    (3.10, -6.00),
    (0.00, -7.80),
    (-3.60, -6.40),
    (-3.60, -2.20),
    (-3.80, 3.60),
    (-2.40, 6.00),
    (1.50, 6.10),
]

targets = [source]

for i, point in enumerate(checkpoints, 1):
    r, c = to_pixel(*point)

    if not (0 <= r < h and 0 <= c < w):
        raise RuntimeError(f"CP{i} outside map")

    if not free[r, c]:
        raise RuntimeError(f"CP{i} is not safe: {point}")

    print(f"CP{i}: {point} | Clearance: {clearance[r,c]:.3f} m")

    targets.append((r, c))

targets.append(target)

pixels = []

for i in range(len(targets)-1):
    segment = dijkstra(targets[i], targets[i+1])

    if i == 0:
        pixels.extend(segment)
    else:
        pixels.extend(segment[1:])

    print(f"Segment {i+1}: OK")

if len(set(pixels)) != len(pixels):
    raise RuntimeError("Path overlaps itself. Checkpoints need adjustment.")


path = np.array([
    to_world(r, c) for r, c in pixels
])

length = np.linalg.norm(
    np.diff(path, axis=0), axis=1
).sum()

distances = np.array([
    clearance[r, c] for r, c in pixels
])

output = ROOT / "waypoints/Track3_FBX_Dijkstra_Full_Raw.csv"

np.savetxt(
    output,
    path,
    delimiter=",",
    fmt="%.6f"
)

print("===== FBX DIJKSTRA RESULT =====")
print("Path found: YES")
print("Path points:", len(path))
print("Path length:", round(length, 3), "m")
print("Minimum clearance:", round(distances.min(), 3), "m")
print("Average clearance:", round(distances.mean(), 3), "m")
print("Maximum clearance:", round(distances.max(), 3), "m")
print("Saved:", output)

img = np.array(Image.open(
    ROOT / "maps/Track3_FBX_Map_candidate.pgm"
).convert("L"))

preview = np.stack([img]*3, axis=-1)
preview[wall] = [180, 0, 255]

extent = [
    ox, ox+w*res,
    oy, oy+h*res
]

plt.figure(figsize=(11, 14))

plt.imshow(preview, extent=extent)

plt.plot(
    path[:, 0],
    path[:, 1],
    color="blue",
    linewidth=2,
    label="Dijkstra Path"
)

plt.scatter(*start, c="blue", s=80, label="START")
plt.scatter(*goal, c="green", s=80, label="GOAL")

plt.arrow(
    start[0], start[1],
    0, -0.6,
    color="red",
    width=0.04,
    head_width=0.2
)


for i, (x, y) in enumerate(checkpoints, 1):
    plt.scatter(x, y, color="orange", s=45)
    plt.text(x+0.12, y+0.12, f"CP{i}", fontsize=9)

plt.xlabel("X (m)")

plt.ylabel("Y (m)")
plt.title("Track 3 FBX - Full Lap Dijkstra")
plt.grid(alpha=0.25)
plt.legend()
plt.axis("equal")
plt.tight_layout()

plt.savefig(
    ROOT / "waypoints/Track3_FBX_Dijkstra_Full_Preview.png",
    dpi=200
)

plt.show()
