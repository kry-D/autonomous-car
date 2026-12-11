#!/usr/bin/env bash
set -eo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
if [[ ${1:-} != --inside-container && ! -r /opt/ros/humble/setup.bash ]]; then
    if ! command -v distrobox >/dev/null; then
        echo "ROS 2 Humble or Distrobox ros2-humble is required." >&2
        exit 2
    fi
    exec distrobox enter ros2-humble -- env \
        ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}" \
        AUTOCAR_RVIZ="${AUTOCAR_RVIZ:-0}" \
        bash "$project_dir/run-demo.sh" --inside-container "$@"
fi
if [[ ${1:-} == --inside-container ]]; then shift; fi
scenario=${1:-baseline}
usage() {
    printf 'Usage: bash run-demo.sh [baseline|gps|stop|obstacle|blocked|mission|marking] [--headless] [--wait] [--turn=left|--turn=right] [--obstacle-x=11|13|15] [--marking=solid|dashed|unknown] [--passing=free|blocked] [--sign=present|absent|decoy]\n' >&2
}
case "$scenario" in
    baseline|gps|stop|obstacle|blocked|mission|marking) ;;
    *) usage; exit 2 ;;
esac
if (( $# > 0 )); then
    shift
fi
headless=
wait_for_start=
turn_direction=
obstacle_x=13
marking=solid
passing=free
sign=present
for option in "$@"; do
    case "$option" in
        --marking=solid|--marking=dashed|--marking=unknown) marking=${option#*=} ;;
        --sign=present|--sign=absent|--sign=decoy) sign=${option#*=} ;;
        --passing=free|--passing=blocked) passing=${option#*=} ;;
        --obstacle-x=11|--obstacle-x=13|--obstacle-x=15) obstacle_x=${option#*=} ;;
        --headless) headless=$option ;;
        --wait) wait_for_start=1 ;;
        --turn=left|--turn=right) turn_direction=${option#*=} ;;
        *) usage; exit 2 ;;
    esac
done
if [[ $scenario != mission && ( $obstacle_x != 13 || $sign != present ) ]]; then usage; exit 2; fi
if [[ $scenario != marking && ( $marking != solid || $passing != free ) ]]; then usage; exit 2; fi
source /opt/ros/humble/setup.bash
trial_dir=$(mktemp -d "${TMPDIR:-/tmp}/autonomous-car.XXXXXX")
export PYTHONDONTWRITEBYTECODE=1
export IGN_PARTITION="autonomous-car-$$"
export IGN_IP=127.0.0.1
export GZ_IP=127.0.0.1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"

children=()
driver_pid=
cleanup() {
    trap '' INT TERM HUP
    if [[ -n $driver_pid ]]; then
        children+=("$driver_pid")
    fi
    rm -rf -- "$trial_dir"
    if (( ${#children[@]} == 0 )); then
        return
    fi
    kill -TERM "${children[@]}" 2>/dev/null || true
    for ((attempt = 0; attempt < 12; attempt++)); do
        if ! kill -0 "${children[@]}" 2>/dev/null; then
            break
        fi
        sleep 0.25
    done
    kill -KILL "${children[@]}" 2>/dev/null || true
    wait "${children[@]}" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

unset WAYLAND_DISPLAY
export QT_QPA_PLATFORM=xcb
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
# Bound software-rendering pools; keep physics, camera resolution and drive speed.
export LP_NUM_THREADS="${LP_NUM_THREADS:-2}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
python3 "$project_dir/scripts/build_world.py" "$scenario" "$trial_dir/trial.sdf" --obstacle-x "$obstacle_x" --marking "$marking" --passing "$passing" --sign "$sign"
server_options=()
if [[ $headless == --headless && -z ${DISPLAY:-} ]]; then
    server_options+=(--headless-rendering)
fi
stdbuf -oL -eL ign gazebo -v 3 -s -r "${server_options[@]}" "$trial_dir/trial.sdf" &
server_pid=$!
children+=("$server_pid")
if [[ $headless != --headless ]]; then
    gui_options=()
    default_gui=/usr/share/ignition/ignition-gazebo6/gui/gui.config
    if [[ $scenario == mission && -r $default_gui ]]; then
        sed 's|<camera_pose>[^<]*</camera_pose>|<camera_pose>13 -29 33 0 0.82 1.5708</camera_pose>|' \
            "$default_gui" > "$trial_dir/mission.gui.config"
        gui_options+=(--gui-config "$trial_dir/mission.gui.config")
    fi
    LP_NUM_THREADS=2 nice -n 10 stdbuf -oL -eL ign gazebo -v 3 -g "${gui_options[@]}" &
    gui_pid=$!
    children+=("$gui_pid")
fi

# Serialize images in their own bridge process. Clock/odometry and drive
# commands must not queue behind raw RGB images for the GUI.
/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge --ros-args \
    -r __node:=car_motion_bridge -p config_file:="$project_dir/config/bridge.yaml" &
bridge_pid=$!
children+=("$bridge_pid")
/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge --ros-args \
    -r __node:=car_camera_bridge -p config_file:="$project_dir/config/bridge-camera.yaml" &
children+=("$!")

python3 "$project_dir/scripts/rviz_vehicle.py" &
vehicle_display_pid=$!
children+=("$vehicle_display_pid")

if [[ ${AUTOCAR_RVIZ:-0} == 1 ]]; then
    rviz_config="$project_dir/config/autonomous-car.rviz"
    if [[ $scenario == mission ]]; then
        sed -e 's/^      Scale: 62$/      Scale: 16/' \
            -e 's/^      X: 5$/      X: 25/' -e 's/^      Y: 0$/      Y: 3/' \
            "$rviz_config" > "$trial_dir/mission.rviz"
        rviz_config="$trial_dir/mission.rviz"
    fi
    LP_NUM_THREADS=2 nice -n 10 rviz2 -d "$rviz_config" --ros-args -p use_sim_time:=true &
    children+=("$!")
fi

display_driver_log() {
    if [[ ! -t 1 || -n ${NO_COLOR:-} || ${TERM:-} == dumb ]]; then
        cat
        return
    fi
    local line
    while IFS= read -r line || [[ -n $line ]]; do
        case "$line" in
            *'[BYPASS]'*|*'[FAULT]'*) printf '\033[1;91m%s\033[0m\n' "$line" ;;
            *'[STATUS]'*) printf '\033[1;94m%s\033[0m\n' "$line" ;;
            *) printf '%s\n' "$line" ;;
        esac
    done
}

start_driver() {
    python3 "$project_dir/scripts/drive_waypoints.py" --scenario "$scenario" \
        --turn "${turn_direction:-left}" \
        > >(display_driver_log) 2>&1 &
    driver_pid=$!
}

wait_for_driver() {
    local finished status=0
    wait -n -p finished "${children[@]}" "$driver_pid" || status=$?
    if [[ ${finished:-} != "$driver_pid" ]]; then
        printf 'Gazebo, RViz2, or a bridge exited before the run finished.\n' >&2
        return 1
    fi
    driver_pid=
    return "$status"
}

reset_vehicle() {
    local reply reset_pose
    # Zero the drive command before teleporting the existing model.
    timeout 5 ros2 topic pub --once -w 1 /model/project_car/cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null || return 1
    reset_pose=$(python3 - "$trial_dir/trial.sdf" <<'PYPOSE'
import sys
from xml.etree import ElementTree

world = ElementTree.parse(sys.argv[1]).getroot()
x, y, z, _, _, _ = map(float, world.findtext("./world/model[@name='project_car']/pose").split())
print(f'name: "project_car", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{w: 1}}')
PYPOSE
    )
    reply=$(ign service -s /world/drive_test/set_pose --reqtype ignition.msgs.Pose \
        --reptype ignition.msgs.Boolean --timeout 2500 --req "$reset_pose")
    [[ $reply == *'data: true'* ]] || return 1
    # The first call arms the reset. A subsequent stationary odometry callback commits it.
    for attempt in {1..6}; do
        reply=$(timeout 5 ros2 service call /car/rebase_odometry std_srvs/srv/Trigger '{}') || return 1
        [[ $reply == *'success=True'* ]] && break
        sleep 0.15
    done
    [[ $reply == *'success=True'* ]] || return 1
    if [[ ${AUTOCAR_RVIZ:-0} == 1 ]]; then
        local kind clear_jobs=()
        for kind in route trajectory; do
            timeout 3 ros2 topic pub --once -w 0 --keep-alive 0.65 --qos-durability transient_local \
                "/model/project_car/$kind" nav_msgs/msg/Path \
                '{header: {frame_id: project_car/odom}, poses: []}' >/dev/null 2>&1 &
            clear_jobs+=("$!")
        done
        wait "${clear_jobs[@]}" || true
    fi
}

printf 'RViz2: ROS_DOMAIN_ID=%s\n' "$ROS_DOMAIN_ID"
if [[ -z $wait_for_start ]]; then
    start_driver
    wait_for_driver
    if [[ $headless != --headless ]]; then
        printf 'Close Gazebo or press Ctrl+C to end the demo.\n'
        wait -n "${children[@]}"
    fi
    exit 0
fi

if [[ $scenario == mission ]]; then
    printf 'gol: turn left. gor: turn right. restart: reset the car. quit: exit.\n'
else
    printf 'go: start the run. restart: reset the car. quit: exit.\n'
fi
ready=1
last_status=1
while true; do
    if [[ -n $driver_pid ]] && ! kill -0 "$driver_pid" 2>/dev/null; then
        last_status=0
        wait "$driver_pid" || last_status=$?
        driver_pid=
        printf 'Run ended (exit code %s). Enter restart to run again.\n' "$last_status"
    fi
    for pid in "${children[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            wait "$pid" || true
            exit 1
        fi
    done
    if IFS= read -r -t 0.25 command; then
        case "$scenario:$command" in
            *:quit) exit 0 ;;
            *:restart)
                if [[ -n $driver_pid ]]; then
                    kill -TERM "$driver_pid" 2>/dev/null || true
                    wait "$driver_pid" || true
                    driver_pid=
                fi
                ready=0
                if reset_vehicle; then
                    ready=1
                    printf 'Car reset to the starting position. Enter a command to start a new run.\n'
                else
                    printf 'Could not reset the car. Try restart again once the scene is ready.\n' >&2
                fi
                continue
                ;;
            mission:gol|mission:gor|*:go) ;;
            *) printf 'Commands: gol / gor / go, restart, quit.\n'; continue ;;
        esac
        if [[ $ready == 0 ]]; then
            printf 'Enter restart first.\n'
            continue
        fi
        case "$scenario:$command" in
            mission:gol) turn_direction=left ;;
            mission:gor) turn_direction=right ;;
            mission:go)
                if [[ -z $turn_direction ]]; then
                    printf 'Enter gol (left) or gor (right).\n'
                    continue
                fi
                ;;
        esac
        start_driver
        ready=0
    else
        read_status=$?
        if (( read_status <= 128 )); then
            if [[ -n $driver_pid ]]; then
                wait_for_driver
                exit 0
            fi
            exit "$last_status"
        fi
    fi
done
