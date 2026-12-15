from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from scipy.interpolate import PchipInterpolator
from PIL import Image

ROOT = Path.home() / "autodrive_ws"

data = np.load(ROOT / "maps/Track3_FBX_Planning_Loop.npz")

safe = data["original_free"]
clearance = data["clearance"]
res = float(data["resolution"])
ox, oy = data["origin"]
h, w = safe.shape

raw = np.loadtxt(
    ROOT / "waypoints/Track3_FBX_Dijkstra_Full_Raw.csv",
    delimiter=","
)

# Close the loop
loop = np.vstack([raw, raw[0]])

s = np.concatenate([
    [0.0],
    np.cumsum(
        np.linalg.norm(np.diff(loop, axis=0), axis=1)
    )
])

length = s[-1]

def validate(path):
    cols = np.floor((path[:,0]-ox)/res).astype(int)
    rows = h-1-np.floor((path[:,1]-oy)/res).astype(int)

    inside = (
        (rows >= 0) & (rows < h) &
        (cols >= 0) & (cols < w)
    )

    if not inside.all():
        return False, 0.0

    return (
        bool(safe[rows, cols].all()),
        float(clearance[rows, cols].min())
    )

best = None

# Test multiple smoothing distances
for spacing in [1.0, 0.8, 0.6, 0.4, 0.25]:

    n = int(np.ceil(length / spacing))
    knots = np.linspace(0, length, n, endpoint=False)

    x = np.interp(knots, s, loop[:,0])
    y = np.interp(knots, s, loop[:,1])

    # Periodic extension for a smooth loop connection
    ts = np.concatenate([
        knots-length, knots, knots+length
    ])

    fx = PchipInterpolator(ts, np.tile(x, 3))
    fy = PchipInterpolator(ts, np.tile(y, 3))

    t = np.linspace(
        0, length,
        int(np.ceil(length/0.01)),
        endpoint=False
    )

    dense = np.column_stack([fx(t), fy(t)])

    valid, minimum = validate(dense)

    dx, dy = fx(t, 1), fy(t, 1)
    ddx, ddy = fx(t, 2), fy(t, 2)

    denominator = np.maximum(
        (dx*dx + dy*dy)**1.5, 1e-9
    )

    curvature = np.abs(
        dx*ddy - dy*ddx
    ) / denominator

    peak = float(curvature.max())

    print(
        f"Spacing={spacing:.2f} m | "
        f"Safe={valid} | "
        f"Clearance={minimum:.3f} m | "
        f"Max curvature={peak:.3f} 1/m"
    )

    if valid and (best is None or peak < best[0]):
        best = (peak, minimum, dense, spacing)

if best is None:
    raise SystemExit("No safe smoothed path found")

peak, minimum, dense, spacing = best

# Resample at approximately 5 cm intervals
closed = np.vstack([dense, dense[0]])

arc = np.concatenate([
    [0.0],
    np.cumsum(
        np.linalg.norm(np.diff(closed, axis=0), axis=1)
    )
])

total = arc[-1]

samples = np.linspace(
    0, total,
    int(np.ceil(total/0.05)),
    endpoint=False
)

path = np.column_stack([
    np.interp(samples, arc, closed[:,0]),
    np.interp(samples, arc, closed[:,1])
])

# Validate all final waypoint segments
final_loop = np.vstack([path, path[0]])
edges = np.diff(final_loop, axis=0)

checks = []

for p, edge in zip(final_loop[:-1], edges):
    n = max(1, int(np.ceil(np.linalg.norm(edge)/0.01)))
    checks.extend(
        p + edge * u
        for u in np.linspace(0, 1, n+1)
    )

valid, minimum = validate(np.asarray(checks))

if not valid:
    raise SystemExit("Final waypoint validation failed")

output = ROOT / "waypoints/Track3_FBX_Smoothed_Loop.csv"

np.savetxt(output, path, delimiter=",", fmt="%.6f")

print("\n===== SMOOTHING RESULT =====")
print("Selected spacing:", spacing, "m")
print("Loop length:", round(total, 3), "m")
print("Waypoints:", len(path))
print("Minimum grid clearance:", round(minimum, 3), "m")
print("Maximum curvature:", round(peak, 3), "1/m")
print("Closed loop: YES")
print("Grid collision check: PASS")
print("Saved:", output)

img = np.array(Image.open(
    ROOT / "maps/Track3_FBX_Map_candidate.pgm"
))

extent = [ox, ox+w*res, oy, oy+h*res]

plt.figure(figsize=(11, 14))
plt.imshow(img, cmap="gray", extent=extent)

plt.plot(
    loop[:,0], loop[:,1],
    color="blue", alpha=0.5,
    linewidth=1.5,
    label="Raw Dijkstra"
)

plt.plot(
    final_loop[:,0], final_loop[:,1],
    color="limegreen",
    linewidth=2.5,
    label="PCHIP Smoothed Loop"
)

plt.scatter(2.701, 1.659, color="red", s=60, label="START")

plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("Track 3 - Closed-loop Path Smoothing")
plt.legend()
plt.grid(alpha=0.25)
plt.axis("equal")
plt.tight_layout()

plt.savefig(
    ROOT / "waypoints/Track3_FBX_Smoothed_Preview.png",
    dpi=200
)

plt.show()
