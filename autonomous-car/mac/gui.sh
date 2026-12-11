#!/usr/bin/env bash
set -eo pipefail
export DISPLAY=:99
export XDG_RUNTIME_DIR
XDG_RUNTIME_DIR=$(mktemp -d)
export XAUTHORITY="$XDG_RUNTIME_DIR/Xauthority"
touch "$XAUTHORITY"
cookie=$(python3 -c 'import secrets; print(secrets.token_hex(16))')
xauth -f "$XAUTHORITY" add "$DISPLAY" . "$cookie"

wait_for_service() {
    local name=$1 pid=$2
    shift 2
    for ((i=0; i<60; i++)); do
        if ! kill -0 "$pid" 2>/dev/null; then break; fi
        if "$@" >/dev/null 2>&1; then
            echo "Ready: $name"
            return 0
        fi
        sleep 0.25
    done
    echo "Failed to start $name." >&2
    return 1
}

echo "Starting the virtual X11 display."
Xvfb "$DISPLAY" -nolisten tcp -auth "$XAUTHORITY" -screen 0 1440x900x24 +extension GLX &
wait_for_service Xvfb "$!" timeout 2 xdpyinfo -display "$DISPLAY"

openbox --sm-disable &
x11vnc -display "$DISPLAY" -auth "$XAUTHORITY" -localhost -forever -shared -nopw -rfbport 5900 &
wait_for_service x11vnc "$!" python3 mac/check_display.py --rfb 5900

[[ -r /usr/share/novnc/vnc.html ]] || { echo 'noVNC client missing at /usr/share/novnc/vnc.html'; exit 1; }
websockify --web=/usr/share/novnc 0.0.0.0:6080 127.0.0.1:5900 &
wait_for_service noVNC "$!" python3 mac/check_display.py 6080

echo 'The display is ready. Starting Gazebo and RViz.'
export AUTOCAR_RVIZ=1
exec bash run-demo.sh mission --wait
