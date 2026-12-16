# Rebuilding the user manual

`../INSPIRE_AV_Data_Logger_Manual.pdf` is made in two steps. Nothing touches the car, tmux or
your screen: the screenshots are taken on a virtual display, and the Road test tab is fed
example values.

1. **Screenshots** (`shoot.py`, run with the GUI's Python on a virtual X display):

       Xvfb :77 -screen 0 1920x1200x24 -nolisten tcp &      # apt install xvfb, or unpack it with apt-get download
       DISPLAY=:77 DBW_SESSION=manualdemo-none SPEED_PID_STATE=/tmp/none.json \
         DBW_BRIDGE_STATE=/tmp/none.json DBW_BRIDGE_SOCK=/tmp/none.sock \
         ~/data_acquisition/code/gui/.venv/bin/python shoot.py      # -> shots/*.png, shots/boxes.json

   It uses the run `2026-12-12_01-09_road_test` for the Data control and View data screenshots.

   Before it, make the BEV view's stand-in picture (the BEV's own dashboard from three recorded camera
   frames) with the BEV's Python: `~/data_acquisition/code/CamBEV/.venv/bin/python make_bev_standin.py`
   (-> shots/bev_standin.png). The Speed view screenshot uses example values made in `shoot.py`.

2. **PDF** (`build_manual.py`, needs `pip install reportlab pillow`):

       python3 build_manual.py ../INSPIRE_AV_Data_Logger_Manual.pdf

The text of the manual is in `build_manual.py`; update it when the GUI changes.
