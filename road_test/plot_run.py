import sys, re
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
src, out, title = sys.argv[1], sys.argv[2], sys.argv[3]
vt, vv, at, av, bt, bv, tt, tv, eng = [], [], [], [], [], [], [0.0], [None], []
for l in open(src):
    p = l.split(None, 2)
    if len(p) < 3: continue
    t, tp, v = float(p[0]), p[1], p[2].strip()
    if tp == "/filter/velocity": vt.append(t); vv.append(float(v))
    elif tp in ("/dbw/accel_cmd", "/dbw/accel"): at.append(t); av.append(100 * float(v))
    elif tp in ("/dbw/brake_cmd", "/dbw/brake"): bt.append(t); bv.append(100 * float(v))
    elif tp == "/dbw/engaged": eng.append((t, v == "True"))
    elif tp == "/rosout":
        m = re.search(r"target ([\d.]+) mph", v)
        if m: tt.append(t); tv.append(float(m.group(1)))
tv[0] = tv[1] if len(tv) > 1 else 0.0
tt.append(max(vt)); tv.append(tv[-1])
spans, s0 = [], None                     # engaged intervals
for t, e in eng:
    if e and s0 is None: s0 = t
    if not e and s0 is not None: spans.append((s0, t)); s0 = None
if s0 is not None: spans.append((s0, eng[-1][0]))

INK, MUTED, GRID = "#2b2b29", "#6b6a63", "#e4e3dd"
BLUE, ORANGE, GRAY = "#2a78d6", "#eb6834", "#55544e"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": MUTED, "axes.labelcolor": INK,
                     "xtick.color": MUTED, "ytick.color": MUTED, "axes.spines.top": False,
                     "axes.spines.right": False})
fig, (a1, a2) = plt.subplots(2, 1, sharex=True, figsize=(13, 7.5), height_ratios=[3, 2])
for ax in (a1, a2):
    for s, e in spans:
        ax.axvspan(s, e, color="#f1f0eb", zorder=0, lw=0)
    ax.grid(True, color=GRID, lw=0.8); ax.set_axisbelow(True)
a1.plot(tt, tv, drawstyle="steps-post", color=GRAY, lw=2, ls=(0, (5, 3)), label="Target speed")
a1.plot(vt, vv, color=BLUE, lw=2, label="Actual speed (Xsens)")
a1.set_ylabel("Speed (mph)"); a1.set_ylim(bottom=0)
from matplotlib.patches import Patch
h, lb = a1.get_legend_handles_labels()
a1.legend(h + [Patch(color="#f1f0eb")], lb + ["DBW engaged"], loc="lower center", bbox_to_anchor=(0.5, 1.0), frameon=False, ncol=3)
fig.suptitle(title, x=0.01, ha="left", color=INK, fontsize=12)
a2.plot(at, av, color=BLUE, lw=2, label="Accelerator pedal")
a2.plot(bt, bv, color=ORANGE, lw=2, label="Brake pedal")
a2.set_ylabel("Pedal command (%)"); a2.set_xlabel("Time since bag start (s)"); a2.set_ylim(bottom=0)
a2.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), frameon=False, ncol=2)
fig.tight_layout(); fig.savefig(out, dpi=130)
print(out, "engaged spans", [(round(s,1), round(e,1)) for s, e in spans])
