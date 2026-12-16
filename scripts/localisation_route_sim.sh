#!/usr/bin/env bash
# Run one localisation_test route in simulation, with ground truth, and stop.
#
# Simulation only: it starts its own simulator, so run it in a fresh container,
# never next to a robot or a running `docker compose up`:
#
#   docker compose run --rm sim bash /scripts/localisation_route_sim.sh \
#       --profile ms200 --seed 1 --route circuit
#
# Options: --profile ideal|ms200  --seed N  --route circuit|turn_test
#          --stop-after NAME  --timeout S  --run-id ID  --label TEXT
#          --start X,Y,YAW_DEG  (simulator truth only; the estimator prior is unchanged)
#          --linger S  (keep everything running S seconds after the summary)
#          --opponents N  --opponent-seed N  --static-opponents  (0 to 3 other robots)
# Anything after -- is passed to localisation_test as ROS parameters, e.g.
#   -- -p max_speed:=0.12
#
# Output: /ws/log/localisation_test/<run id>/ -- the node's run.yaml, ticks.csv,
# waypoints.csv (with truth filled in), summary.yaml, plus each process's log.
# It stops only the processes it started.

PROFILE=ideal SEED=1 ROUTE=circuit STOP_AFTER='' TIMEOUT=400 START='' LABEL='' RUN_ID='' LINGER=0
OPPONENTS=0 OPPONENT_SEED=1 STATIC_OPPONENTS=0
TEST_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --profile) PROFILE=$2; shift 2 ;;
        --seed) SEED=$2; shift 2 ;;
        --route) ROUTE=$2; shift 2 ;;
        --stop-after) STOP_AFTER=$2; shift 2 ;;
        --timeout) TIMEOUT=$2; shift 2 ;;
        --start) START=$2; shift 2 ;;
        --label) LABEL=$2; shift 2 ;;
        --run-id) RUN_ID=$2; shift 2 ;;
        --linger) LINGER=$2; shift 2 ;;
        --opponents) OPPONENTS=$2; shift 2 ;;
        --opponent-seed) OPPONENT_SEED=$2; shift 2 ;;
        --static-opponents) STATIC_OPPONENTS=1; shift ;;
        --) shift; TEST_ARGS=("$@"); break ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done

# It starts its own simulator and commands /cmd_vel: keep it off every other
# machine, and never on the robot's domain.
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
if [ "$ROS_DOMAIN_ID" = 20 ]; then
    echo "refusing to run on ROS_DOMAIN_ID 20, the real robot's domain" >&2
    exit 2
fi
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
OPP_TAG=''
[ "$OPPONENTS" != 0 ] && OPP_TAG=-o$OPPONENTS$([ "$STATIC_OPPONENTS" = 1 ] && echo static)s$OPPONENT_SEED
RUN_ID=${RUN_ID:-$(date +%Y%m%d-%H%M%S)-$PROFILE-s$SEED$OPP_TAG-$ROUTE${STOP_AFTER:+-$STOP_AFTER}}
LOG_ROOT=/ws/log/localisation_test
OUT=$LOG_ROOT/$RUN_ID
mkdir -p "$OUT"

PIDS=()
start() {   # start NAME COMMAND...: its own process group, logged to OUT/NAME.log
    local name=$1; shift
    setsid "$@" > "$OUT/$name.log" 2>&1 &
    PIDS+=($!)
}
stop_group() {   # SIGINT a process group, then SIGKILL if it outlives 10 s
    kill -INT -- "-$1" 2>/dev/null || return 0
    for _ in $(seq 100); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 0.1; done
    kill -KILL -- "-$1" 2>/dev/null
}
cleanup() {
    for ((i = ${#PIDS[@]} - 1; i >= 0; i--)); do stop_group "${PIDS[i]}"; done
}
trap cleanup EXIT

START_ARGS=()
if [ -n "$START" ]; then
    IFS=, read -r SX SY SYAW <<< "$START"
    START_ARGS=(start_x_m:="$SX" start_y_m:="$SY" start_yaw_deg:="$SYAW")
fi
OPP_ARGS=(opponent_count:="$OPPONENTS" opponent_seed:="$OPPONENT_SEED")
[ "$STATIC_OPPONENTS" = 1 ] && OPP_ARGS+=(opponent_max_speed_m_s:=0.0 opponent_max_turn_deg_s:=0.0)
start sim ros2 launch robot_bringup sim.launch.py world:=competition_arena \
    lidar_profile:="$PROFILE" lidar_seed:="$SEED" "${START_ARGS[@]}" "${OPP_ARGS[@]}"

for _ in $(seq 60); do
    timeout 2 ros2 topic echo --once /odom > /dev/null 2>&1 && break
    sleep 0.5
done

# Truth is recorded from before localisation starts until the run has finished
start benchmark python3 /scripts/benchmark_localisation.py --duration 100000 \
    --csv "$OUT/localisation_errors.csv" --scans-csv "$OUT/localisation_scans.csv" \
    --waypoints "$OUT/waypoints.csv"
start localisation ros2 run localisation localisation_node
OPTIONAL=()
[ -n "$STOP_AFTER" ] && OPTIONAL+=(-p stop_after:="$STOP_AFTER")
[ -n "$LABEL" ] && OPTIONAL+=(-p run_label:="$LABEL")
start test ros2 run robot_control localisation_test --ros-args \
    -p enable_motion:=true -p route:="$ROUTE" -p log_dir:="$LOG_ROOT" -p run_id:="$RUN_ID" \
    -p view_port:=0 "${OPTIONAL[@]}" "${TEST_ARGS[@]}"

deadline=$((SECONDS + TIMEOUT))
until [ -f "$OUT/summary.yaml" ] || [ $SECONDS -ge $deadline ]; do sleep 0.5; done
[ -f "$OUT/summary.yaml" ] || echo "timed out after ${TIMEOUT}s without a summary" >&2
sleep "$LINGER"

# Test first (it writes its final files), then the benchmark (it fills in truth)
stop_group "${PIDS[3]}"
stop_group "${PIDS[1]}"
cat "$OUT/benchmark.log"
echo; sed -n '1,/^events:/p' "$OUT/summary.yaml" | head -n -1
echo "logs: $OUT"
