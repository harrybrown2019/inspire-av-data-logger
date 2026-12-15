import sys, math, bisect, rosbag2_py
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FormatStrFormatter
bag, out = sys.argv[1], sys.argv[2]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
pos, vel, eng = [], [], []
while r.has_next():
    tp, raw, t = r.read_next()
    if tp == "/filter/positionlla":
        m = deserialize_message(raw, types[tp]); pos.append((t, m.vector.x, m.vector.y))
    elif tp == "/filter/velocity":
        m = deserialize_message(raw, types[tp]); vel.append((t, math.hypot(m.vector.x, m.vector.y) / 0.44704))
    elif tp == "/dbw/engaged":
        eng.append((t, deserialize_message(raw, types[tp]).data))
pos = [p for p in pos if abs(p[1]) > 1e-6 and abs(p[2]) > 1e-6]      # drop no-fix zeros
vt = [v[0] for v in vel]; et = [e[0] for e in eng]
lat, lon, mph, en = [], [], [], []
for t, la, lo in pos:
    i = min(bisect.bisect_left(vt, t), len(vt) - 1)
    lat.append(la); lon.append(lo); mph.append(vel[i][1])
    j = bisect.bisect_right(et, t) - 1
    en.append(eng[j][1] if j >= 0 else False)
lat, lon, mph, en = map(np.array, (lat, lon, mph, en))
print(f"{len(lat)} points  lat {lat.min():.6f}..{lat.max():.6f}  lon {lon.min():.6f}..{lon.max():.6f}  "
      f"max {mph.max():.1f} mph  span {(lat.max()-lat.min())*111320:.0f} m N-S x "
      f"{(lon.max()-lon.min())*111320*math.cos(math.radians(lat.mean())):.0f} m E-W")

INK, MUTED = "#2b2b29", "#6b6a63"
BLUE, ORANGE, SHADOW = "#2a78d6", "#eb6834", "#b9b8b0"
fig = plt.figure(figsize=(11, 8.5))
ax = fig.add_subplot(projection="3d")
ax.plot(lat, lon, np.zeros_like(mph), color=SHADOW, lw=1.5, label="Ground track (speed = 0 plane)")
# speed trace, split by DBW engaged / manual
for flag, col, lab in ((True, BLUE, "Speed, DBW engaged"), (False, ORANGE, "Speed, manual")):
    z = np.where(en == flag, mph, np.nan)
    if np.isfinite(z).any():
        ax.plot(lat, lon, z, color=col, lw=2, label=lab)
ax.scatter([lat[0]], [lon[0]], [mph[0]], color=INK, s=30); ax.text(lat[0], lon[0], mph[0] + 3.5, "start", color=INK)
ax.scatter([lat[-1]], [lon[-1]], [mph[-1]], color=INK, s=30, marker="s"); ax.text(lat[-1], lon[-1], mph[-1] + 1, "end", color=INK, va="top")
ax.set_xlabel("Latitude (°)", labelpad=14); ax.set_ylabel("Longitude (°)", labelpad=14); ax.set_zlabel("Speed (mph)")
ax.xaxis.set_major_formatter(FormatStrFormatter("%.4f")); ax.yaxis.set_major_formatter(FormatStrFormatter("%.4f"))
ax.set_zlim(0, max(5, mph.max() * 1.1))
ax.view_init(elev=28, azim=-60)
ax.legend(loc="upper left", frameon=False)
fig.suptitle(f"Speed along the route — {bag.rstrip('/').split('/')[-1]}", x=0.02, ha="left", color=INK, fontsize=12)
fig.tight_layout(); fig.savefig(out, dpi=130)
