#!/usr/bin/env bash
# One isolated ROS and Gazebo master per experiment. Arguments: scenario, level, launch overrides.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
source /opt/ros/noetic/setup.bash
source devel/setup.bash
scenario=${1:-demo}
level=${2:-4}
case "$scenario" in
  suite|regression)
    # Use separate masters and reset all moving targets between trials.
    # Keep running after a failed trial but propagate failure to CI.
    status=0
    trials=("demo 4" "paired 4" "blocked 4" "demo 4 Diff_Model:=true")
    if [[ "$scenario" == suite ]]; then
      trials+=("demo 0" "demo 1" "demo 2" "demo 3")
    else
      trials=("demo 4 dpcbf_speed_scale:=1.2 enable_tcbs:=true" "${trials[@]}")
    fi
    for trial in "${trials[@]}"; do
      read -r -a args <<< "$trial"
      bash docs/dpcbf/run_ros.sh "${args[@]}" || status=1
    done
    exit "$status" ;;
  demo) scenario_file="$(rospack find dpcbf)/config/demo.yaml" ;;
  rolling)
    scenario_file="$PWD/docs/dpcbf/rolling.yaml"
    unset GOAL_SEQUENCE
    export GOAL_X=-36 GOAL_Y=0 GOAL_YAW=0 ARRIVAL_MONITOR_S=12 SIM_LIMIT=30 ;;
  waiting)
    scenario_file="$PWD/docs/dpcbf/waiting.yaml"
    export GOAL_X=-39 GOAL_Y=0 ARRIVAL_MONITOR_S=10 SIM_LIMIT=30 ;;
  parked)
    scenario_file="$PWD/docs/dpcbf/parked.yaml"
    export GOAL_X=-39 GOAL_Y=0 ARRIVAL_MONITOR_S=15 SIM_LIMIT=30 ;;
  replay)
    scenario_file="$(rospack find dpcbf)/config/demo.yaml"
    export GOAL_SEQUENCE="$PWD/docs/dpcbf/rviz_goals.json" SIM_LIMIT=80 ARRIVAL_MONITOR_S=12 ;;
  paired|blocked) scenario_file="$PWD/docs/dpcbf/$scenario.yaml" ;;
  *) echo 'Usage: run_ros.sh suite | regression | [demo|rolling|paired|blocked|waiting|parked|replay] [0..4] [roslaunch arguments]' >&2; exit 2 ;;
esac
[[ "$level" =~ ^[0-4]$ ]] || exit 2
if (( $# )); then shift; fi
if (( $# )); then shift; fi
read -r ros_port gazebo_port < <(/usr/bin/python3 - <<'PY'
import socket
ports=[socket.socket(),socket.socket()]
for s in ports:
    s.bind(("127.0.0.1",0))
print(*(s.getsockname()[1] for s in ports))
PY
)
name="traffic_${scenario}_${level}_${ros_port}"
export TRAFFIC_SCENARIO="$scenario"
export ROS_HOME="$PWD/.ros/$name" ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost
export ROS_MASTER_URI="http://127.0.0.1:$ros_port" GAZEBO_MASTER_URI="http://127.0.0.1:$gazebo_port"
export GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI="" IGN_FUEL_URL=""
export HOME="$ROS_HOME/simhome"
mkdir -p "$HOME" logs
log="logs/$name.log"
echo "Scenario $scenario, level $level, $log"
timeout --kill-after=20s 270s roslaunch -p "$ros_port" plan_manage kino_replan.launch \
    dpcbf_demo:=true start_rviz:=false dpcbf_scenario:="$scenario_file" traffic_level:="$level" \
    "$@" > "$log" 2>&1 &
launch_pid=$!
stop_experiment() {
    kill -TERM "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" || true
}
trap stop_experiment EXIT
trap 'exit 130' INT TERM
sleep 3
kill -0 "$launch_pid" || { tail -40 "$log"; exit 1; }
timeout --kill-after=5s 235s /usr/bin/python3 -u docs/dpcbf/ros_experiment.py | tee "logs/$name.json"
