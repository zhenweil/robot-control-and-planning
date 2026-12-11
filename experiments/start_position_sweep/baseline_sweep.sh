#!/bin/bash
# Baseline sweep, two stages per start:
#   1. the baseline (sgd_placement or cmaes_placement) places the object within TIME_BUDGET;
#   2. if it reached every viewpoint, object_gtsp_co_optimize runs from that position with the object frozen
#      (co_freeze_object): only the arm poses and the tour improve, then the final OMPL check.
# Success = every viewpoint reached and no failed edge after stage 2.
#
# Usage: baseline_sweep.sh NAME [NW=2] [SEED=44]
# Env:   METHOD=sgd_placement|cmaes_placement, ROBOT, BASEYAML, TOUR_INPUT_DIR, MESH_PATH (required)
#        TIME_BUDGET (stage 1, default 180), PATH_BUDGET (stage 2, default 60), TIMEOUT (per stage, default 900)
#        X, Y, Z (start grid, abs m; default the paper's 32 starts)
# Output: runs/NAME/{starts.txt,params.yaml,run_info.txt,results.csv}; resumable (finished starts are skipped).
set -u
NAME=$1; NW=${2:-2}; SEED=${3:-44}
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../.." && pwd)
METHOD=${METHOD:?set METHOD to sgd_placement or cmaes_placement}
ROBOT=${ROBOT:-ur5e}
TIME_BUDGET=${TIME_BUDGET:-180}
PATH_BUDGET=${PATH_BUDGET:-60}
TIMEOUT=${TIMEOUT:-900}
TOUR_INPUT_DIR=${TOUR_INPUT_DIR:?set TOUR_INPUT_DIR}
MESH_PATH=${MESH_PATH:?set MESH_PATH}
X=${X:-"0.242 0.342"}
Y=${Y:-"-0.15 -0.05 0.05 0.15"}
Z=${Z:-"0.107 0.207 0.307 0.407"}
DIR=$HERE/runs/$NAME
WORK=$DIR/work
mkdir -p "$WORK"

# Snapshot the params, so editing the YAML mid-sweep doesn't change this run.
cp "${BASEYAML:-$WS/src/object_placement_planning/config/object_gtsp_co_optimize.yaml}" "$DIR/params.yaml"
BASE=$DIR/params.yaml
for x in $X; do for y in $Y; do for z in $Z; do echo "$x $y $z"; done; done; done > "$DIR/starts.txt"
echo "method=$METHOD robot=$ROBOT viewpoints=$TOUR_INPUT_DIR mesh=$MESH_PATH budget=$TIME_BUDGET path_budget=$PATH_BUDGET seed=$SEED workers=$NW starts=$(wc -l < "$DIR/starts.txt") git=$(git -C "$WS" rev-parse --short HEAD)" > "$DIR/run_info.txt"
OUT=$DIR/results.csv
[ -f "$OUT" ] || echo "x,y,z,placement_reached,placement_x,placement_y,placement_z,placement_seconds,reached,failed_edges,path_deg,reconfigurations,path_seconds,placement_log,path_log" > "$OUT"

# Launches one node and waits for its "Done. Object" line; prints the node's log path.
run_node() {
	local node=$1 log_dir=$2; shift 2
	local before; before=$(ls -t "$log_dir"/${node}_*.log 2>/dev/null | head -1)
	setsid ros2 launch object_placement_planning "$node.launch.py" "$@" > /dev/null 2>&1 &
	local pid=$! log="" current
	for _ in $(seq 1 "$TIMEOUT"); do
		sleep 1
		current=$(ls -t "$log_dir"/${node}_*.log 2>/dev/null | head -1)
		[ "$current" != "$before" ] && log=$current
		[ -n "$log" ] && grep -q "Done\. Object" "$log" && break
		kill -0 "$pid" 2>/dev/null || break
	done
	# POST_DONE_WAIT: seconds to let the node finish its diagnostics after its Done line (default 0).
	for _ in $(seq 1 "${POST_DONE_WAIT:-0}"); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
	kill -INT -"$pid" 2>/dev/null; sleep 4; kill -KILL -"$pid" 2>/dev/null; sleep 2
	echo "$log"
}

json_value() { python3 -c "import json,sys; print(json.load(open(sys.argv[1]))[sys.argv[2]])" "$1" "$2" 2>/dev/null; }

worker() {
	local W=$1
	set +u
	source /opt/ros/humble/setup.bash
	source "$WS/install/setup.bash"
	set -u
	export ROS_DOMAIN_ID=$((${DOMAIN_BASE:-60} + W))
	export ROS_LOG_DIR=$WORK/logs/w$W
	mkdir -p "$ROS_LOG_DIR"
	local n=0
	while read -r x y z; do
		[ -z "$x" ] && continue
		n=$((n + 1)); [ $(( (n - 1) % NW )) -ne "$W" ] && continue
		grep -q "^$x,$y,$z," "$OUT" && continue
		local tag="${x}_${y}_${z}"
		local start_yaml=$WORK/start_$tag.yaml
		sed -e "s/initial_x: .*/initial_x: $x/" -e "s/initial_y: .*/initial_y: $y/" -e "s/initial_z: .*/initial_z: $z/" "$BASE" > "$start_yaml"
		# Stage 1: placement.
		local t0; t0=$(date +%s)
		local placement_log; placement_log=$(run_node "$METHOD" "$ROS_LOG_DIR" params_file:="$start_yaml" random_seed:="$SEED" robot:="$ROBOT" tour_input_dir:="$TOUR_INPUT_DIR" mesh_path:="$MESH_PATH" time_budget_sec:="$TIME_BUDGET" output_dir:="$WORK/placement_$tag")
		local placement_seconds=$(( $(date +%s) - t0 ))
		local result_json; result_json=$(ls "$WORK/placement_$tag"/*_result.json 2>/dev/null | head -1)
		local ok="" px="" py="" pz="" placement_reached="error"
		if [ -n "$result_json" ]; then
			ok=$(json_value "$result_json" ok); px=$(json_value "$result_json" x); py=$(json_value "$result_json" y); pz=$(json_value "$result_json" z)
			placement_reached="$(json_value "$result_json" num_reachable)/$(json_value "$result_json" num_total)"
		fi
		local reached="$placement_reached" failed_edges="" path_deg="" reconfigurations="" path_seconds="" path_log=""
		# SGD and CMA-ES refine and plan their own tour: the result is final, no stage 2; no plannable tour is a failure.
		if [ "$METHOD" = sgd_placement ] || [ "$METHOD" = cmaes_placement ]; then
			local has_refined_tour=""; [ -n "$result_json" ] && has_refined_tour=$(json_value "$result_json" has_refined_tour)
			path_seconds=0
			if [ "$has_refined_tour" = "True" ]; then
				failed_edges=0
				path_deg=$(json_value "$result_json" refined_planned_length_deg)
				reconfigurations=$(json_value "$result_json" refined_reconfigurations)
			elif [ "$ok" = "True" ]; then
				failed_edges=1
			fi
		# Stage 2: arm poses and tour at the frozen placement.
		elif [ "$ok" = "True" ]; then
			local path_yaml=$WORK/path_$tag.yaml
			sed -e "s/initial_x: .*/initial_x: $px/" -e "s/initial_y: .*/initial_y: $py/" -e "s/initial_z: .*/initial_z: $pz/" "$BASE" > "$path_yaml"
			echo "    co_freeze_object: true" >> "$path_yaml"
			t0=$(date +%s)
			path_log=$(run_node object_gtsp_co_optimize "$ROS_LOG_DIR" params_file:="$path_yaml" random_seed:="$SEED" robot:="$ROBOT" tour_input_dir:="$TOUR_INPUT_DIR" mesh_path:="$MESH_PATH" time_budget_sec:="$PATH_BUDGET" output_dir:="$WORK/path_$tag")
			path_seconds=$(( $(date +%s) - t0 ))
			local done_line; done_line=$( [ -n "$path_log" ] && grep -oE "Done\. Object .*" "$path_log" | tail -1)
			if echo "$done_line" | grep -q "reaches all"; then
				reached=$(echo "$done_line" | grep -oE "reaches all [0-9]+" | grep -oE "[0-9]+$"); reached="$reached/$reached"
				path_deg=$(echo "$done_line" | grep -oE "planned length [0-9.]+" | grep -oE "[0-9.]+$")
				failed_edges=$(echo "$done_line" | grep -oE "\([0-9]+ failed edges\)" | grep -oE "[0-9]+")
				reconfigurations=$(echo "$done_line" | grep -oE "[0-9]+ reconfigurations" | grep -oE "^[0-9]+")
			elif [ -n "$done_line" ]; then
				reached=$(echo "$done_line" | grep -oE "reaches only [0-9]+/[0-9]+" | grep -oE "[0-9]+/[0-9]+")
			else
				reached="error"
			fi
		fi
		echo "$x,$y,$z,$placement_reached,$px,$py,$pz,$placement_seconds,$reached,$failed_edges,$path_deg,$reconfigurations,$path_seconds,$placement_log,$path_log" >> "$OUT"
	done < "$DIR/starts.txt"
}

for w in $(seq 0 $((NW - 1))); do worker "$w" & done
wait
python3 - "$OUT" <<'EOF' | tee "$DIR/summary.txt"
import csv, statistics, sys
rows = list(csv.DictReader(open(sys.argv[1])))
def success(row):
	parts = row["reached"].split("/")
	return len(parts) == 2 and parts[0] == parts[1] and row["failed_edges"] == "0"
good = [row for row in rows if success(row)]
print(f"starts: {len(rows)}, success: {len(good)} ({100.0 * len(good) / max(1, len(rows)):.1f}%)")
if len(good) > 1:
	paths = [float(row["path_deg"]) * 3.141592653589793 / 180.0 for row in good]
	reconfigurations = [int(row["reconfigurations"]) for row in good]
	print(f"path {statistics.mean(paths):.1f} +- {statistics.stdev(paths):.1f} rad, reconfigurations {statistics.mean(reconfigurations):.1f} +- {statistics.stdev(reconfigurations):.1f}")
for row in rows:
	if not success(row):
		print(f"  fail: start ({row['x']}, {row['y']}, {row['z']}): placement {row['placement_reached']}, final {row['reached']}, failed edges {row['failed_edges'] or '-'}")
EOF
