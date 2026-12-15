#!/usr/bin/env bash
# Build the comma 20 Hz table for one run folder.
#
#   ./run_comma.sh <run> [route_id] [comma_export.py options]
#
#   <run>       run name under $DRIVE_DATA (default ~/data_acquisition/data) or a run folder path
#   [route_id]  the full route ID, as comma connect shows it:
#                 2d316dc7e5754b05/00000003--abd4d49a2a       all segments in realdata/
#                 2d316dc7e5754b05/00000003--abd4d49a2a/1     segment 1 only
#                 2d316dc7e5754b05/00000003--abd4d49a2a/1:3   segments 1-3
#               "|" may replace the first "/" (2d316dc7e5754b05|00000003--abd4d49a2a),
#               and the dongle ID may be left out (00000003--abd4d49a2a).
#               Optional if <run>/comma/realdata/ holds one route.
#               When the dongle ID is given, the script checks that the log was
#               recorded by that device (initData.dongleId) before building.
#   options     passed to comma_export.py (default: --fps 0 --narrow --driver, i.e.
#               every wide/narrow/driver frame)
#
#   e.g. ./run_comma.sh 2026-12-08_test_mixed 2d316dc7e5754b05/00000003--abd4d49a2a/1
#
# Input : <run>/comma/realdata/<route>--<seg>/   rlog.zst (or qlog), fcamera/ecamera/dcamera.hevc
# Output: <run>/comma/<route>_export.zip         comma_export.py result (CSVs + frames)
#         <run>/comma/<route>_export/            the zip unpacked, plus
#             comma_data_20hz_<dongle>_<route>--<seg>.csv   (build_20hz.py; frame paths relative to this folder)
#
# comma_export.py needs openpilot's python (capnp, LogReader, av): it is run with
# $OPENPILOT_DIR/.venv/bin/python and PYTHONPATH=$OPENPILOT_DIR (default ~/openpilot).
# densify_gps.py must stay next to comma_export.py (it is imported from there).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DATA_ROOT="${DRIVE_DATA:-$HOME/data_acquisition/data}"
OP="${OPENPILOT_DIR:-$HOME/openpilot}"
PY="$OP/.venv/bin/python"

[ $# -ge 1 ] || { sed -n '2,30p' "$0"; exit 1; }
RUN="$1"; shift
if [[ "$RUN" != */* && ! -d "$RUN" ]]; then RUN="$DATA_ROOT/$RUN"; fi
ABS="$(cd "$RUN" 2>/dev/null && pwd)" || { echo "run folder not found: $RUN"; exit 1; }
RUN="$ABS"
REAL="$RUN/comma/realdata"
[ -d "$REAL" ] || { echo "no $REAL -- put the route's segment folders there"; exit 1; }
[ -x "$PY" ] || { echo "openpilot python not found: $PY (set OPENPILOT_DIR)"; exit 1; }

ROUTE=""; DONGLE=""; SEGS=""
if [ $# -ge 1 ] && [[ "$1" != -* ]]; then
  ID="${1/|//}"; shift
  # [dongle/]route[/seg[:seg]]   route = <counter>--<hash>, dongle = 16 hex chars
  if [[ "$ID" =~ ^(([0-9a-fA-F]{16})/)?([^/]+--[^/]+)(/([0-9]+)(:([0-9]+))?)?$ ]]; then
    DONGLE="${BASH_REMATCH[2],,}"; ROUTE="${BASH_REMATCH[3]}"
    if [ -n "${BASH_REMATCH[5]}" ]; then SEGS="${BASH_REMATCH[5]}:${BASH_REMATCH[7]:-${BASH_REMATCH[5]}}"; fi
  else
    echo "not a route ID: $ID  (expected e.g. 2d316dc7e5754b05/00000003--abd4d49a2a[/1])"; exit 1
  fi
  if [[ "$ROUTE" =~ --[0-9]+$ ]] && ! ls -d "$REAL/$ROUTE"--* >/dev/null 2>&1; then
    echo "route '$ROUTE' looks like it includes a segment; write it as <route>/<seg>"; exit 1
  fi
  ls -d "$REAL/$ROUTE"--* >/dev/null 2>&1 || { echo "no segment folders $REAL/$ROUTE--*"; exit 1; }
fi
if [ -z "$ROUTE" ]; then
  mapfile -t ROUTES < <(ls "$REAL" | sed -n 's/^\(.*--.*\)--[0-9]\+$/\1/p' | sort -u)
  if [ "${#ROUTES[@]}" -ne 1 ]; then
    echo "found ${#ROUTES[@]} routes in $REAL: ${ROUTES[*]:-none}; pass the route"; exit 1
  fi
  ROUTE="${ROUTES[0]}"
fi
OPTS=("$@"); [ ${#OPTS[@]} -gt 0 ] || OPTS=(--fps 0 --narrow --driver)
if [ -n "$SEGS" ]; then
  [[ " ${OPTS[*]} " != *" --segments "* ]] || { echo "segments given twice (route ID and --segments)"; exit 1; }
  OPTS+=(--segments "$SEGS")
fi

ZIP="$RUN/comma/${ROUTE}_export.zip"
OUT="$RUN/comma/${ROUTE}_export"
# work under temporary names; the previous export is only replaced once the new one checks out
TZIP="$ZIP.partial.zip"; TOUT="$OUT.partial"
trap 'rm -rf "$TZIP" "$TOUT"' EXIT
rm -rf "$TZIP" "$TOUT"
echo "== comma_export: ${DONGLE:+$DONGLE/}$ROUTE  (${OPTS[*]})"
REALDATA="$REAL" PYTHONPATH="$OP" "$PY" "$HERE/comma_export.py" "$ROUTE" "${OPTS[@]}" --out "$TZIP"

mkdir -p "$TOUT"
(cd "$TOUT" && unzip -q "$TZIP")
if [ -n "$DONGLE" ]; then
  GOT="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1])).get("dongle_id") or "")' "$TOUT/meta.json")"
  if [ -z "$GOT" ]; then
    echo "WARNING: the log has no dongle ID, so $DONGLE could not be checked"
  elif [ "$GOT" != "$DONGLE" ]; then
    echo "ERROR: route ID says dongle $DONGLE, but the log was recorded by $GOT -- wrong files in $REAL?"
    echo "       nothing was changed in $RUN/comma/"; exit 1
  fi
fi
echo "== unpack -> $OUT"
rm -rf "$OUT"; mv "$TOUT" "$OUT"; mv -f "$TZIP" "$ZIP"

echo "== build_20hz"
python3 "$HERE/build_20hz.py" "$OUT"
ls "$OUT"/comma_data_20hz_*.csv
