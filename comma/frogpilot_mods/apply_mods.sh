#!/usr/bin/env bash
# Re-apply the INSPIRE GPS-desires changes to a stock FrogPilot install on the comma 3X.
# Run on the Jetson. See README.md in this folder.
#
#   ./apply_mods.sh            check, then apply
#   ./apply_mods.sh --check    check only, change nothing
#
# Override the SSH host with COMMA_HOST=comma@<ip> ./apply_mods.sh
set -euo pipefail

HOST="${COMMA_HOST:-comma}"
OP=/data/openpilot
STOCK_COMMIT=1e23dec6352cef5a36a87be0af7d7a082b7c48a4   # tag "July-4th,-2026"
HERE="$(cd "$(dirname "$0")" && pwd)"
CHECK_ONLY=0
[[ "${1:-}" == "--check" ]] && CHECK_ONLY=1

echo "== Device: $HOST"
HEAD=$(ssh "$HOST" "cd $OP && git rev-parse HEAD")
echo "   FrogPilot commit: $HEAD"
if [[ "$HEAD" != "$STOCK_COMMIT" ]]; then
  echo "!! The device is not on $STOCK_COMMIT (tag July-4th,-2026)."
  echo "   The patch was made against that commit. Try anyway with a 3-way merge:"
  echo "   see 'Different FrogPilot version' in README.md."
  exit 1
fi

echo "== Copying the patch and new files to the device"
ssh "$HOST" "mkdir -p /tmp/frogpilot_mods"
scp -q "$HERE/frogpilot_mods.patch" "$HERE/files/selfdrive/modeld/gps_desires.py" "$HOST:/tmp/frogpilot_mods/"
# The route CSV holds GPS positions of real drives, so it is kept out of git: copied only if it is here.
CSV="$HERE/files/selfdrive/modeld/gps_desires.csv"
if [[ -f "$CSV" ]]; then
  scp -q "$CSV" "$HOST:/tmp/frogpilot_mods/"
else
  echo "   (no gps_desires.csv here, it is not in git: load a route afterwards with the GUI's"
  echo "    Lateral control > Load GPS navigation route, which puts it in /data/gps_desires.csv)"
fi

echo "== Checking the patch"
if ssh "$HOST" "cd $OP && git apply --reverse --check /tmp/frogpilot_mods/frogpilot_mods.patch" 2>/dev/null; then
  echo "   The patch is already applied. Nothing to do for the 4 modified files."
  PATCHED=1
else
  ssh "$HOST" "cd $OP && git apply --check /tmp/frogpilot_mods/frogpilot_mods.patch"
  echo "   Patch applies cleanly."
  PATCHED=0
fi

if (( CHECK_ONLY )); then
  echo "== --check: no changes made"
  exit 0
fi

if (( ! PATCHED )); then
  echo "== Applying the patch"
  ssh "$HOST" "cd $OP && git apply /tmp/frogpilot_mods/frogpilot_mods.patch"
fi

echo "== Installing new files"
ssh "$HOST" "cp /tmp/frogpilot_mods/gps_desires.py $OP/selfdrive/modeld/ && \
  if [ -f /tmp/frogpilot_mods/gps_desires.csv ]; then cp /tmp/frogpilot_mods/gps_desires.csv $OP/selfdrive/modeld/; fi"

echo "== Result"
ssh "$HOST" "cd $OP && git status --short && python3 -m py_compile selfdrive/modeld/gps_desires.py selfdrive/modeld/modeld.py \
  selfdrive/controls/lib/desire_helper.py frogpilot/classic_modeld/classic_modeld.py frogpilot/tinygrad_modeld/tinygrad_modeld.py \
  && echo '   Python syntax OK'"
echo
echo "Done. Reboot the comma (Settings -> Device -> Reboot, or: ssh $HOST sudo reboot) while parked."
