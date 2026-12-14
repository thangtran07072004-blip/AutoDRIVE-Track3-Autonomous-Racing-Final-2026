from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from PIL import Image

ROOT = Path.home() / "autodrive_ws"

# Vehicle parameters
L = 0.324
MAX_STEERING = 0.4189

# Initial speed parameters
V_MAX = 1.0
A_LAT = 0.50
A_ACCEL = 0.30
A_DECEL = 0.60

path = np.loadtxt(
    ROOT / "waypoints/Track3_FBX_Optimized_Loop.csv",
    delimiter=","
)

data = np.load(
    ROOT / "maps/Track3_FBX_Planning_Loop.npz"
)

clearance = data["clearance"]
safe = data["original_free"]

res = float(data["resolution"])
ox, oy = data["origin"]

h, w = safe.shape
N = len(path)

# =====================================
# 1. Path geometry
# =====================================

prev = np.roll(path, 1, axis=0)
next_p = np.roll(path, -1, axis=0)

a = path - prev
b = next_p - path
c = next_p - prev

ds = np.linalg.norm(b, axis=1)

cross = a[:,0]*b[:,1] - a[:,1]*b[:,0]

den = (
    np.linalg.norm(a, axis=1)
    * np.linalg.norm(b, axis=1)
    * np.linalg.norm(c, axis=1)
)

kappa = 2*cross/np.maximum(den, 1e-12)

steering = np.arctan(L*kappa)

yaw = np.arctan2(c[:,1], c[:,0])

if np.any(np.abs(steering) > MAX_STEERING):
    raise SystemExit("STEERING LIMIT FAILED")

# =====================================
# 2. Clearance verification
# =====================================

cols = np.floor((path[:,0]-ox)/res).astype(int)
rows = h-1-np.floor((path[:,1]-oy)/res).astype(int)

if not (
    (rows >= 0).all() and (rows < h).all()
    and (cols >= 0).all() and (cols < w).all()
):
    raise SystemExit("PATH OUTSIDE MAP")

if not safe[rows, cols].all():
    raise SystemExit("UNSAFE WAYPOINT DETECTED")

wall_distance = clearance[rows, cols]

# =====================================
# 3. Curvature-based speed limit
# =====================================

v_curve = np.sqrt(
    A_LAT / np.maximum(np.abs(kappa), 1e-6)
)

# =====================================
# 4. Clearance-based speed limit
# =====================================

v_clearance = np.interp(
    wall_distance,
    [0.25, 0.35, 0.50, 0.75],
    [0.40, 0.60, 0.85, V_MAX]
)

v = np.minimum.reduce([
    np.full(N, V_MAX),
    v_curve,
    v_clearance
])

# =====================================
# 5. Acceleration and braking limits
# =====================================

for _ in range(N):

    old = v.copy()

    # Forward acceleration pass
    for i in range(N):
        j = (i+1) % N

        v[j] = min(
            v[j],
            np.sqrt(v[i]**2 + 2*A_ACCEL*ds[i])
        )

    # Backward braking pass
    for i in range(N-1, -1, -1):
        j = (i+1) % N

        v[i] = min(
            v[i],
            np.sqrt(v[j]**2 + 2*A_DECEL*ds[i])
        )

    if np.max(np.abs(v-old)) < 1e-8:
        break

# Verify acceleration constraints
acc = (
    np.roll(v, -1)**2 - v**2
) / np.maximum(2*ds, 1e-9)

if (
    acc.max() > A_ACCEL + 1e-5
    or acc.min() < -A_DECEL - 1e-5
):
    raise SystemExit("ACCELERATION CHECK FAILED")

# =====================================
# 6. Estimated lap time
# =====================================

v_avg = 0.5*(v + np.roll(v, -1))

lap_time = np.sum(
    ds / np.maximum(v_avg, 1e-6)
)

# =====================================
# 7. Save velocity profile
# =====================================

result = np.column_stack([
    path[:,0],
    path[:,1],
    yaw,
    kappa,
    v,
    steering,
    wall_distance
])

output = ROOT / "waypoints/Track3_FBX_Velocity_Profile.csv"

np.savetxt(
    output,
    result,
    delimiter=",",
    fmt="%.6f",
    header="x,y,yaw,curvature,velocity,steering,clearance",
    comments=""
)

print("===== VELOCITY PROFILE RESULT =====")
print("Waypoints:", N)
print("Loop length:", round(ds.sum(),3), "m")
print("Maximum curvature:", round(np.abs(kappa).max(),4), "1/m")
print("Maximum steering:", round(np.degrees(np.abs(steering).max()),3), "deg")
print("Minimum clearance:", round(wall_distance.min(),3), "m")
print("Minimum velocity:", round(v.min(),3), "m/s")
print("Maximum velocity:", round(v.max(),3), "m/s")
print("Mean waypoint velocity:", round(v.mean(),3), "m/s")
print("Maximum acceleration:", round(acc.max(),3), "m/s^2")
print("Maximum deceleration:", round(abs(acc.min()),3), "m/s^2")
print("Estimated lap time:", round(lap_time,2), "s")
print("STEERING CHECK: PASS")
print("ACCELERATION CHECK: PASS")
print("Saved:", output)

# =====================================
# 8. Visualization
# =====================================

img = np.array(Image.open(
    ROOT / "maps/Track3_FBX_Map_candidate.pgm"
))

extent = [ox, ox+w*res, oy, oy+h*res]

fig, ax = plt.subplots(figsize=(11,14))

ax.imshow(img, cmap="gray", extent=extent)

sc = ax.scatter(
    path[:,0], path[:,1],
    c=v,
    cmap="turbo",
    s=12,
    vmin=0,
    vmax=V_MAX
)

ax.scatter(
    2.701, 1.659,
    color="black", s=70,
    label="START"
)

fig.colorbar(
    sc, ax=ax,
    label="Target Velocity (m/s)"
)

ax.set_title("Track 3 - Adaptive Velocity Profile")
ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_aspect("equal")
ax.grid(alpha=0.2)
ax.legend()

plt.tight_layout()

plt.savefig(
    ROOT / "waypoints/Track3_Velocity_Profile.png",
    dpi=200
)

plt.show()
