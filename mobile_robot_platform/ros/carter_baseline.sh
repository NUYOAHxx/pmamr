#!/usr/bin/env bash
set -e

fail() {
    printf '%s\n' "$*" >&2
    exit 1
}

case "${1:-}" in
    check|build|nav|auto) command_name=$1; shift ;;
    *) fail "Usage: $0 {check|build|nav|auto} [ROS launch arguments]" ;;
esac

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
expected_commit=50de00358f220d790d17050c6368cfe9a9cb9f51

verify_official_source() {
    bundled_repo="$script_dir/../IsaacSim-ros_workspaces"
    if [ -n "${ISAAC_ROS_WORKSPACES:-}" ]; then
        official_repo="$ISAAC_ROS_WORKSPACES"
    elif [ -d "$bundled_repo" ]; then
        official_repo="$bundled_repo"
    else
        official_repo="$script_dir/../../../IsaacSim-ros_workspaces"
    fi
    official_repo="$(cd -- "$official_repo" && pwd -P)" ||
        fail 'Set ISAAC_ROS_WORKSPACES to the IsaacSim-ros_workspaces checkout.'
    official_src="$official_repo/jazzy_ws/src"
    actual_commit="$(git -C "$official_repo" rev-parse HEAD)" || fail 'Official checkout is unavailable.'
    [ "$actual_commit" = "$expected_commit" ] ||
        fail "Check out NVIDIA's IsaacSim-5.1.0 tag ($expected_commit)."
    for relative_path in \
        isaacsim/launch/run_isaacsim.launch.py \
        navigation/carter_navigation/launch/carter_navigation.launch.py \
        navigation/carter_navigation/launch/carter_navigation_isaacsim.launch.py \
        navigation/carter_navigation/maps/carter_warehouse_navigation.yaml \
        navigation/carter_navigation/maps/carter_warehouse_navigation.png \
        navigation/carter_navigation/params/carter_navigation_params.yaml \
        navigation/carter_navigation/rviz2/carter_navigation.rviz \
        navigation/isaac_ros_navigation_goal/launch/isaac_ros_navigation_goal.launch.py
    do
        [ -s "$official_src/$relative_path" ] || fail "Missing official file: $relative_path"
        git -C "$official_repo" diff --quiet HEAD -- "jazzy_ws/src/$relative_path" ||
            fail "Official file differs from the pinned revision: $relative_path"
    done
    official_package="$official_src/navigation/carter_navigation"
    official_map="$official_package/maps/carter_warehouse_navigation.yaml"
}

verify_official_source
if [ "$command_name" = check ]; then
    printf 'NVIDIA IsaacSim 5.1.0 Jazzy source verified at %s\n' "$official_repo"
    exit 0
fi

[ "$(uname -s)" = Linux ] || fail 'This baseline requires Linux with Isaac Sim 5.1.0 and ROS 2 Jazzy.'
ros_setup="${ROS_JAZZY_SETUP:-/opt/ros/jazzy/setup.bash}"
[ -r "$ros_setup" ] || fail "ROS 2 Jazzy setup missing: $ros_setup"
source "$ros_setup"
[ "${ROS_DISTRO:-}" = jazzy ] || fail 'Expected ROS 2 Jazzy.'
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-31}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
build_workspace="${CARTER_BASELINE_WS:-$HOME/carter_baseline_ws}"

case "$command_name" in
    build)
        command -v colcon >/dev/null || fail 'Install colcon before building the official packages.'
        mkdir -p -- "$build_workspace"
        cd -- "$build_workspace"
        exec colcon build --base-paths \
            "$official_src/isaacsim" \
            "$official_src/navigation/carter_navigation" \
            "$official_src/navigation/isaac_ros_navigation_goal" \
            --packages-select isaacsim carter_navigation isaac_ros_navigation_goal
        ;;
    nav|auto)
        [ -r "$build_workspace/install/setup.bash" ] || fail 'Build the three official packages first.'
        build_workspace="$(cd -- "$build_workspace" && pwd -P)"
        source "$build_workspace/install/setup.bash"
        for arg in "$@"; do
            case "$arg" in map:=*) fail 'This baseline uses the official Small Warehouse map; remove map:=.' ;; esac
        done
        installed_package="$(ros2 pkg prefix --share carter_navigation)" || fail 'Official carter_navigation is not installed.'
        for relative_path in launch/carter_navigation.launch.py launch/carter_navigation_isaacsim.launch.py rviz2/carter_navigation.rviz; do
            cmp -s "$official_package/$relative_path" "$installed_package/$relative_path" ||
                fail "Installed official file differs from the pinned checkout; rebuild: $relative_path"
        done
        if [ "$command_name" = nav ]; then
            exec ros2 launch carter_navigation carter_navigation.launch.py "map:=$official_map" "$@"
        fi
        exec ros2 launch carter_navigation carter_navigation_isaacsim.launch.py \
            "exclude_install_path:=$build_workspace/install" "map:=$official_map" "$@"
        ;;
esac
