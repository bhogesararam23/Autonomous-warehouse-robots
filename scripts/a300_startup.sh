# Startup recovery sourced by the live A300 test runners.

# Clearpath's launch starts the wheel controllers once, with a 5 s activation
# limit. On a loaded host Gazebo can stall past that limit while loading; the
# spawner then exits and the robot ignores every drive command. Finish the
# startup here with a longer limit, before any goal is sent.

# Usage: ensure_controllers_active <robot namespace> <launch process ID>
ensure_controllers_active() {
  local robot="$1" launch_process="$2" name="" listing="" unfinished_checks=0
  local limit_seconds="${A300_STARTUP_LIMIT_S:-240}"
  local deadline=$((SECONDS + limit_seconds))
  local -a unfinished=()
  while (( SECONDS < deadline )); do
    listing="$(timeout -k 5s 15s ros2 control list_controllers \
      -c "/$robot/controller_manager" 2>/dev/null |
      sed -E 's/\x1b\[[0-9;]*m//g' || true)"
    unfinished=()
    for name in joint_state_broadcaster platform_velocity_controller; do
      if ! awk -v name="$name" \
        '$1 == name && $NF == "active" { found = 1 } END { exit !found }' <<<"$listing"; then
        unfinished+=("$name")
      fi
    done
    if (( ${#unfinished[@]} == 0 )); then
      echo "Ready: $robot wheel controllers are active"
      return 0
    fi
    if ! kill -0 "$launch_process" 2>/dev/null; then
      echo "Simulation stopped before $robot wheel controllers were active" >&2
      return 1
    fi
    ((unfinished_checks += 1))
    # Give Clearpath's own spawner time to finish first.
    if (( unfinished_checks >= 5 )); then
      echo "WARNING: $robot controllers not active after startup: ${unfinished[*]}; starting them" >&2
      timeout -k 5s 150s ros2 run controller_manager spawner \
        --controller-manager-timeout 60 --switch-timeout 60 --service-call-timeout 70 \
        "${unfinished[@]}" --ros-args -r "__ns:=/$robot" >&2 || true
      unfinished_checks=0
    fi
    sleep 1
  done
  echo "Timed out waiting for $robot wheel controllers: ${unfinished[*]}" >&2
  return 1
}

# Usage: activate_nodes <launch process ID> <default limit in seconds> <node|manager> <name>
activate_nodes() {
  local limit_seconds="${A300_STARTUP_LIMIT_S:-$2}"
  timeout -k 5s "$((limit_seconds + 60))s" \
    python3 "$(dirname "${BASH_SOURCE[0]}")/activate_nodes.py" \
    "$1" "$limit_seconds" "$3" "$4"
}

# Usage: ensure_slam_active <robot namespace> <launch process ID>
ensure_slam_active() {
  activate_nodes "$2" 180 node "/$1/slam_toolbox"
}

# Usage: ensure_nav2_active <robot namespace> <launch process ID>
ensure_nav2_active() {
  activate_nodes "$2" 300 manager "/$1/lifecycle_manager_navigation"
}
