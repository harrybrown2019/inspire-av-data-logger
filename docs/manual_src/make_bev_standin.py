"""Stand-in for the BEV window in the manual's BEV view screenshot: the BEV's own dashboard
(compose_dashboard, side-by-side layout) made from three recorded camera frames and an empty BEV.
Run with the BEV's Python:  ~/data_acquisition/code/CamBEV/.venv/bin/python make_bev_standin.py
"""
import os
import sys

import cv2

BEV = os.path.expanduser("~/data_acquisition/code/CamBEV")
sys.path.insert(0, BEV)
from bev_depth import multicam_infer as m  # noqa: E402
from bev_depth.config import load_config  # noqa: E402
from bev_depth.render import render_bev  # noqa: E402

RUN = os.path.expanduser("~/data_acquisition/data/2026-12-12_01-09_road_test")
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "shots", "bev_standin.png")
cfg_path = os.path.join(BEV, "configs", "three_camera_bev_local.yaml")
cfg = load_config(cfg_path)
specs = m.load_camera_specs(cfg_path, cfg)
frames = {}
for spec, side in zip(specs, ("left", "middle", "right")):
    d = os.path.join(RUN, "ros", f"camera_{side}")
    files = sorted(os.listdir(d))
    frames[spec.name] = cv2.imread(os.path.join(d, files[len(files) // 2]))
dash = m.compose_dashboard(frames, specs, render_bev(cfg.bev, []), "side")
os.makedirs(os.path.dirname(OUT), exist_ok=True)
cv2.imwrite(OUT, dash)
print("wrote", OUT, dash.shape, [s.name for s in specs])
