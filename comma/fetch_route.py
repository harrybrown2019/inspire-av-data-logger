#!/usr/bin/env python3
"""Download a comma route's segment files from comma connect into a run folder.

    python3 fetch_route.py <run> <dongle>/<route>[/<seg>[:<seg>]] [--no-driver] [--no-cameras]

    <run>   run name under $DRIVE_DATA (default ~/data_acquisition/data) or a run folder path
    route   e.g. 2d316dc7e5754b05/00000003--abd4d49a2a       every uploaded segment
                 2d316dc7e5754b05/00000003--abd4d49a2a/1     segment 1
                 2d316dc7e5754b05/00000003--abd4d49a2a/1:3   segments 1-3
            ("|" may replace the first "/")

Writes <run>/comma/realdata/<route>--<seg>/{rlog.zst, fcamera.hevc, ecamera.hevc, dcamera.hevc},
the layout comma_export.py / run_comma.sh read. Files already there with the
right size are skipped, so an interrupted download can simply be re-run.

Access: a route marked public in connect.comma.ai needs no login. For a
private route, log in once with openpilot's tool (it saves ~/.comma/auth.json,
which this script then uses):
    cd ~/openpilot && source .venv/bin/activate && python -m openpilot.tools.lib.auth google
Only files the device has uploaded are available: rlogs upload on Wi-Fi; the
camera files (fcamera/ecamera/dcamera) upload only after you ask for them in
connect ("Upload all files" on the route).
"""
import argparse
import json
import os
import re
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

DATA_ROOT = os.path.expanduser(os.environ.get("DRIVE_DATA", "~/data_acquisition/data"))
API = "https://api.comma.ai/v1/route/{}/files"
KINDS = [("logs", "rlog"), ("cameras", "fcamera"), ("ecameras", "ecamera"), ("dcameras", "dcamera")]
ROUTE_RE = re.compile(r"^([0-9a-fA-F]{16})[/|]([^/|]+--[^/|]+?)(?:/(\d+)(?::(\d+))?)?$")


def run_dir(run):
    path = os.path.expanduser(run)
    if os.sep not in run and not os.path.isdir(path):
        path = os.path.join(DATA_ROOT, run)
    if not os.path.isdir(path):
        sys.exit(f"run folder not found: {path}")
    return path


def auth_header():
    p = os.path.expanduser("~/.comma/auth.json")
    try:
        with open(p) as f:
            tok = json.load(f).get("access_token")
        return {"Authorization": f"JWT {tok}"} if tok else {}
    except (OSError, ValueError):
        return {}


def get_json(url, headers):
    req = urllib.request.Request(url, headers={**headers, "User-Agent": "route-fetch"})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.load(r)


def seg_of(url):
    # .../<dongle>/<route>/<seg>/<file>?sig
    return int(urllib.parse.urlparse(url).path.rstrip("/").split("/")[-2])


def download(url, dest):
    req = urllib.request.Request(url, headers={"User-Agent": "route-fetch"})
    with urllib.request.urlopen(req, timeout=60) as r:
        size = int(r.headers.get("Content-Length") or 0)
        if size and os.path.exists(dest) and os.path.getsize(dest) == size:
            return "kept", size
        tmp = dest + ".part"
        done, t0, last = 0, time.time(), 0.0
        with open(tmp, "wb") as f:
            while True:
                chunk = r.read(1 << 20)
                if not chunk:
                    break
                f.write(chunk)
                done += len(chunk)
                if time.time() - last > 2:
                    last = time.time()
                    pct = f"{100 * done / size:3.0f}%" if size else ""
                    print(f"    {os.path.basename(dest)} {pct} {done / 1e6:.0f} MB "
                          f"({done / 1e6 / max(time.time() - t0, 1e-3):.1f} MB/s)", flush=True)
    if size and done != size:
        os.remove(tmp)
        raise IOError(f"incomplete download ({done} of {size} bytes)")
    os.replace(tmp, dest)
    return "downloaded", done


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("route", help="<dongle>/<route>[/<seg>[:<seg>]]")
    ap.add_argument("--no-driver", action="store_true", help="skip dcamera.hevc (driver camera)")
    ap.add_argument("--no-cameras", action="store_true", help="rlog only (no video files)")
    a = ap.parse_args()

    m = ROUTE_RE.match(a.route.strip())
    if not m:
        sys.exit(f"not a full route ID: {a.route}  (expected e.g. 2d316dc7e5754b05/00000003--abd4d49a2a[/1])")
    dongle, route = m.group(1).lower(), m.group(2)
    lo = int(m.group(3)) if m.group(3) else None
    hi = int(m.group(4)) if m.group(4) else lo
    real = os.path.join(run_dir(a.run), "comma", "realdata")

    headers = auth_header()
    try:
        files = get_json(API.format(urllib.parse.quote(f"{dongle}|{route}")), headers)
    except urllib.error.HTTPError as e:
        sys.exit(f"comma API refused the route ({e.code}). Check the route ID; for a private route "
                 "mark it public in connect.comma.ai or log in (see --help).")
    except urllib.error.URLError as e:
        sys.exit(f"cannot reach api.comma.ai: {e.reason}")
    if not any(files.get(k) for k, _ in KINDS):
        sys.exit("comma API lists no files for this route: it is private (mark it public in "
                 "connect.comma.ai or log in, see --help) or nothing was uploaded yet.")

    kinds = [k for k in KINDS if not (a.no_cameras and k[0] != "logs")
             and not (a.no_driver and k[0] == "dcameras")]
    todo = {}
    for key, name in kinds:
        for url in files.get(key) or []:
            s = seg_of(url)
            if lo is None or lo <= s <= hi:
                todo.setdefault(s, {})[name] = url
    if not todo:
        sys.exit(f"no uploaded files for segment(s) {lo}:{hi}" if lo is not None else "no files")

    print(f"route {dongle}/{route}: segments {sorted(todo)} -> {real}" + ("" if headers else "  (no login)"))
    missing = []
    for s in sorted(todo):
        seg_dir = os.path.join(real, f"{route}--{s}")
        os.makedirs(seg_dir, exist_ok=True)
        for key, name in kinds:
            url = todo[s].get(name)
            if not url:
                missing.append(f"{s}/{name}")
                continue
            ext = os.path.splitext(urllib.parse.urlparse(url).path)[1]   # .zst / .bz2 / .hevc
            dest = os.path.join(seg_dir, name + ext)
            what, n = download(url, dest)
            print(f"  seg {s}: {name + ext:14s} {what} ({n / 1e6:.1f} MB)", flush=True)
    if missing:
        print("not uploaded (skipped): " + ", ".join(missing)
              + "\n  camera files upload only after 'Upload all files' in connect.comma.ai")
    print("done")


if __name__ == "__main__":
    main()
