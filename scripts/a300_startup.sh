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

# Clearpath's launch activates SLAM only after it receives the reply to its
# "configure" request. On a loaded host that reply can be lost, which leaves
# SLAM inactive and the map unpublished, so finish the activation here.
#
# Usage: ensure_slam_active <robot namespace> <launch process ID>
ensure_slam_active() {
  local node="/$1/slam_toolbox" launch_process="$2" inactive_checks=0 state=""
  local limit_seconds="${A300_STARTUP_LIMIT_S:-180}"
  local deadline=$((SECONDS + limit_seconds))
  while (( SECONDS < deadline )); do
    state="$(timeout -k 5s 6s ros2 lifecycle get "$node" 2>/dev/null || true)"
    case "$state" in
      active*)
        echo "Ready: $node is active"
        return 0
        ;;
      inactive*) ((inactive_checks += 1)) ;;
      *) inactive_checks=0 ;;
    esac
    if (( inactive_checks >= 10 )); then
      echo "WARNING: $node stayed inactive after startup; activating it" >&2
      timeout -k 5s 20s ros2 lifecycle set "$node" activate >&2 || true
      inactive_checks=0
    fi
    if ! kill -0 "$launch_process" 2>/dev/null; then
      echo "Launch stopped before $node became active" >&2
      return 1
    fi
    sleep 1
  done
  echo "Timed out waiting for $node to become active (last state: ${state:-unknown})" >&2
  return 1
}
