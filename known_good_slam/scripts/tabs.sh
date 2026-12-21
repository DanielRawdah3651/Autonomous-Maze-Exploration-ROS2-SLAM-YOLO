TERM_BACKEND="${TERM_BACKEND:-wt}"
WT_PROFILE="${WT_PROFILE:-Ubuntu}"
TABDIR=/tmp/gz_tabs; mkdir -p "$TABDIR"
open_term() {
  local title="$1" cmd="$2"
  local f="$TABDIR/$(echo "$title" | tr -c 'A-Za-z0-9' '_').sh"
  printf '%s\n' \
    "export DISPLAY=$(printf %q "${DISPLAY:-:0}")" \
    "export WAYLAND_DISPLAY=$(printf %q "${WAYLAND_DISPLAY:-wayland-0}")" \
    "export XDG_RUNTIME_DIR=$(printf %q "${XDG_RUNTIME_DIR:-/mnt/wslg/runtime-dir}")" \
    "export PULSE_SERVER=$(printf %q "${PULSE_SERVER:-unix:/mnt/wslg/PulseServer}")" \
    "export QT_QPA_PLATFORM=xcb" \
    "source $ROS_SETUP" "$cmd" \
    "echo '--- ended. This tab closes when you run finish_slam.sh ---'" \
    "while [ -e $TABDIR/RUNNING ]; do sleep 1; done" \
    "exit 0" > "$f"
  if [ "$TERM_BACKEND" = "wt" ]; then
    wt.exe -w 0 new-tab -p "$WT_PROFILE" --title "$title" wsl.exe -d "$WSL_DISTRO_NAME" -- bash "$f"
  else
    gnome-terminal --tab --title="$title" -- bash "$f"
  fi
}
