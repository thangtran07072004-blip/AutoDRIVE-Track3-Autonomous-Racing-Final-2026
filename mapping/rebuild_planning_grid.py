from pathlib import Path
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

maps = Path(__file__).resolve().parents[1] / "maps"

image = np.asarray(
    Image.open(maps / "Track3_FBX_Map_candidate.pgm")
)

with np.load(maps / "Track3_FBX_Planning_Grid.npz") as g:
    clearance = distance_transform_edt(image >= 254) * float(g["resolution"])
    free = clearance >= float(g["inflation_radius"])
    np.testing.assert_array_equal(clearance, g["clearance"])
    np.testing.assert_array_equal(free, g["free"])

with np.load(maps / "Track3_FBX_Planning_Loop.npz") as g:
    np.testing.assert_array_equal(free, g["original_free"])
    np.testing.assert_array_equal(clearance, g["clearance"])
    np.testing.assert_array_equal(free & ~g["virtual_wall"], g["free"])

print("Total cells:", free.size)
print("Safe cells:", free.sum())
print("PLANNING GRID RECONSTRUCTION: PASS")
