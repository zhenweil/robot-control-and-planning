#!/bin/bash
# One trial of the co-optimize method (restart-from-best + random restarts), with RViz.
# Usage: src/object_placement_planning/scripts/trial_run.sh [robot] [x y z] [object]
#   robot: ur5e (default) or xarm7; x y z: start, abs (base frame), default 0.283 0.0 0.308
#   object: viewpoint set under experiments/viewpoints, default armadillo_original
set -eo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
ROBOT=${1:-ur5e}
X=${2:-0.283}; Y=${3:-0.0}; Z=${4:-0.308}
OBJECT=${5:-armadillo_original}
SEED=${SEED:-44}
BUDGET=${BUDGET:-180}

declare -A MESHES=(
	[armadillo_original]=armadillo-centered-zup-cm-original_binary.stl
	[armadillo_18cm]=armadillo-centered-zup-cm-18cm_binary.stl
	[armadillo_12cm]=armadillo-centered-zup-cm-12cm_binary.stl
	[dragon_original]=stanford-dragon-centered-zup-cm-original_binary.stl
	[dragon_20cm]=stanford-dragon-centered-zup-cm-20cm_binary.stl
)
MESH_FILE=${MESHES[$OBJECT]}
[ -z "$MESH_FILE" ] && { echo "unknown object: $OBJECT (${!MESHES[*]})" >&2; exit 1; }

# Base config with the start spot set and the restarts on.
PARAMS=$(mktemp /tmp/trial_run_XXXX.yaml)
sed -e "s/^\(    initial_x:\) *[-0-9.]*/\1 $X/" -e "s/^\(    initial_y:\) *[-0-9.]*/\1 $Y/" -e "s/^\(    initial_z:\) *[-0-9.]*/\1 $Z/" "$WORKSPACE/src/object_placement_planning/config/object_gtsp_co_optimize.yaml" > "$PARAMS"
printf '    co_restart_from_best: true\n    co_random_restart_radius: 0.1\n' >> "$PARAMS"

echo "robot=$ROBOT start abs ($X, $Y, $Z) object=$OBJECT seed=$SEED budget=${BUDGET}s params=$PARAMS"
ros2 launch object_placement_planning object_gtsp_co_optimize.launch.py \
	robot:="$ROBOT" random_seed:="$SEED" time_budget_sec:="$BUDGET" use_rviz:=true \
	mesh_path:="$WORKSPACE/src/object_placement_planning/meshes/$MESH_FILE" \
	tour_input_dir:="$WORKSPACE/experiments/viewpoints/$OBJECT" \
	params_file:="$PARAMS"
