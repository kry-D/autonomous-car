#!/bin/bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
if (( $# > 1 )) || [[ $# -eq 1 && $1 != --headless ]]; then
    printf 'Usage: bash Start-Mac.command [--headless]\n' >&2
    exit 2
fi
export PATH="$HOME/.docker/bin:/Applications/Docker.app/Contents/Resources/bin:/opt/homebrew/bin:/usr/local/bin:$PATH"
if ! docker info >/dev/null 2>&1; then
    open -a Docker
    printf 'Waiting for Docker Desktop...\n'
    for ((i=0;i<90;i++)); do
        if docker info >/dev/null 2>&1; then break; fi
        sleep 2
    done
    docker info >/dev/null || { echo 'Docker Engine is not responding. Check Docker Desktop.'; exit 1; }
fi
echo 'Preparing the Linux environment. Docker downloads packages on the first launch.'
image=autonomous-car:humble-mac
docker build -t "$image" -f mac/Dockerfile .
name="autocar-$$"
viewer=
cleanup() {
    if [[ -n "$viewer" ]]; then kill "$viewer" 2>/dev/null || true; fi
    docker stop -t 3 "$name" >/dev/null 2>&1 || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
args=(--rm --init -it --name "$name" --shm-size=512m --user "$(id -u):$(id -g)" -e HOME=/tmp)
echo 'Enter gol for the left branch, gor for the right branch, restart to reset, or quit to exit.'
if [[ ${1:-} == --headless ]]; then
    docker run "${args[@]}" "$image" bash run-demo.sh mission --wait --headless
else
    # Publish an explicit loopback port. Use the same port for the browser check.
    port=$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1]); s.close()')
    url="http://127.0.0.1:$port/vnc.html?autoconnect=1&resize=scale"
    echo "Gazebo and RViz display: $url"
    (
        for ((i=0;i<90;i++)); do
            if python3 mac/check_display.py "$port" >/dev/null 2>&1; then
                echo '3D display ready.'
                open "$url"
                exit
            fi
            sleep 1
        done
        echo "The display did not respond." >&2
        python3 mac/check_display.py "$port" >&2 || true
    ) &
    viewer=$!
    docker run "${args[@]}" -p "127.0.0.1:$port:6080" "$image" bash mac/gui.sh
fi
