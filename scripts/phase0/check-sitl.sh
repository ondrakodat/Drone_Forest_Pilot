#!/usr/bin/env bash
set -euo pipefail

source /etc/os-release
test "${ID}:${VERSION_ID}" = "ubuntu:24.04"
printf 'OS %s\n' "$PRETTY_NAME"
dpkg-query -W gz-harmonic px4-gazebo
[[ $(dpkg-query -W -f='${Version}' px4-gazebo) == 1.18.0-* ]]
gazebo_version=$(gz sim --versions)
[[ "$gazebo_version" == 8.* ]]
printf 'Gazebo Sim %s\n' "$gazebo_version"

export XDG_DATA_HOME
XDG_DATA_HOME=$(mktemp -d)
export HEADLESS=1 PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=default
export GZ_IP=127.0.0.1
px4_log="$XDG_DATA_HOME/px4.log"
models_log="$XDG_DATA_HOME/models.log"

timeout --kill-after=5s 70s px4-gazebo -d >"$px4_log" 2>&1 &
sitl_pid=$!
cleanup() {
    kill "$sitl_pid" 2>/dev/null || true
    wait "$sitl_pid" 2>/dev/null || true
    rm -rf -- "$XDG_DATA_HOME"
}
trap cleanup EXIT

deadline=$((SECONDS + 60))
while kill -0 "$sitl_pid" 2>/dev/null && ((SECONDS < deadline)); do
    if grep -Fq 'Startup script returned successfully' "$px4_log" &&
        timeout 5s gz model --list >"$models_log" 2>&1 &&
        grep -Fq 'x500_0' "$models_log"; then
        grep -F 'Startup script returned successfully' "$px4_log"
        cat "$models_log"
        printf 'PASS: Gazebo Harmonic and PX4 SITL started with the X500\n'
        exit 0
    fi
    sleep 1
done

printf 'FAIL: PX4 startup and Gazebo model presence were not both confirmed\n' >&2
cat "$px4_log" >&2
if [[ -f "$models_log" ]]; then
    cat "$models_log" >&2
fi
exit 1
