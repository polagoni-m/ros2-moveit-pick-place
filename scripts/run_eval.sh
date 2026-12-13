#!/bin/bash
# Run one evaluation condition over a seed range in its own headless stack.
#
#   scripts/run_eval.sh perception 0:50     # RGB-D perception + fixed-joint grasp assist
#   scripts/run_eval.sh oracle     0:50     # ground-truth poses (perception baseline)
#   scripts/run_eval.sh friction   0:50     # perception, friction-only grasps (ablation)
#
# Each condition gets its own ROS_DOMAIN_ID and GZ_PARTITION, so several can run in
# parallel. Results are appended to results/raw/<condition>.jsonl (resumable: finished
# seeds are skipped). After an infrastructure fault (scene timeout, detection service dead
# or hung, or the task giving up with objects still on the table) the scene is recorded
# with stack_fault=true, never dropped, and the stack is restarted for the next seed.
set -u
COND=${1:?condition: perception|oracle|friction}
SEEDS=${2:-0:50}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
OUT=${OUT:-$ROOT/results/raw/$COND.jsonl}
LOGDIR=${LOGDIR:-$ROOT/log/eval}
mkdir -p "$LOGDIR" "$(dirname "$OUT")"

case $COND in
  perception) MODE=perception; ATTACH=true;  DOMAIN=61 ;;
  oracle)     MODE=oracle;     ATTACH=true;  DOMAIN=62 ;;
  friction)   MODE=perception; ATTACH=false; DOMAIN=63 ;;
  *) echo "unknown condition $COND"; exit 1 ;;
esac
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_OVERRIDE:-$DOMAIN}
export GZ_PARTITION=${GZ_PARTITION_OVERRIDE:-pnp_eval_$COND}
export LIBGL_ALWAYS_SOFTWARE=1     # CPU (llvmpipe) rendering for the camera sensor
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
set -u

lo=${SEEDS%:*}; hi=${SEEDS#*:}
for round in 1 2 3 4 5 6 7 8; do
  setsid ros2 launch pnp_task pick_place.launch.py sim_attach:=$ATTACH \
    > "$LOGDIR/${COND}_stack_$round.log" 2>&1 &
  STACK=$!
  for _ in $(seq 1 120); do
    sleep 2
    grep -q "pnp_task ready" "$LOGDIR/${COND}_stack_$round.log" && break
  done
  ros2 run pnp_eval run_eval --mode $MODE --seeds "$SEEDS" --out "$OUT" \
    2>&1 | grep --line-buffered -v "ROS_LOCALHOST_ONLY" | tee -a "$LOGDIR/${COND}_eval.log"
  kill -INT -$STACK 2>/dev/null; sleep 8; kill -9 -$STACK 2>/dev/null; sleep 2
  n=$(python3 -c "import json,sys; print(len({json.loads(l)['seed'] for l in open('$OUT') if l.strip()} & set(range($lo,$hi))))")
  [ "$n" -ge $((hi - lo)) ] && break
  echo "restarting stack ($n/$((hi - lo)) seeds done)" | tee -a "$LOGDIR/${COND}_eval.log"
done
