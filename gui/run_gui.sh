#!/usr/bin/env bash
# Start the road-test data acquisition GUI (see acquisition_gui.py for what it does).
# Started from the desktop icon (no terminal), output goes to ~/data_acquisition/gui.log
# and a startup failure is shown in a dialog.
export DISPLAY="${DISPLAY:-:1}"
HERE="$(dirname "$(readlink -f "$0")")"
GUI="$HERE/acquisition_gui.py"
PY="$HERE/.venv/bin/python"          # venv with customtkinter (see README)
[ -x "$PY" ] || PY=python3
if [ -t 1 ]; then
  exec "$PY" "$GUI" "$@"
fi
LOG="$HOME/data_acquisition/gui.log"
echo "=== $(date '+%F %T') GUI start" >> "$LOG"
"$PY" "$GUI" "$@" >> "$LOG" 2>&1
rc=$?
if [ $rc -ne 0 ] && command -v zenity >/dev/null; then
  zenity --error --title "INSPIRE AV Data Logger" --width 500 \
    --text "The GUI stopped with an error (exit $rc).\n\nLast lines of $LOG:\n\n$(tail -n 8 "$LOG" | sed 's/[<>&]/ /g')"
fi
exit $rc
