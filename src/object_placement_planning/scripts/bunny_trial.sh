#!/bin/bash
# One bunny trial, ours (with RViz) or the SGD baseline.
# Usage: bunny_trial.sh [ours|sgd] [robot] [x y z] [object]
#   robot: ur3e (default), ur5e, a0509, m0609, kinova6 or xarm7; x y z: start, abs (base frame), default 0.283 0.0 0.15
#   object: bunny_full (default), bunny_0.8x or bunny_8cm
set -eo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
METHOD=${1:-ours}
ROBOT=${2:-ur3e}
X=${3:-0.283}; Y=${4:-0.0}; Z=${5:-0.15}
OBJECT=${6:-bunny_full}
SEED=${SEED:-44}
BUDGET=${BUDGET:-180}

declare -A MESHES=(
	[bunny_full]=stanford-bunny-centered-zup-cm-turned90_binary.stl
	[bunny_0.8x]=stanford-bunny-centered-zup-cm-turned90-0.8x_binary.stl
	[bunny_8cm]=stanford-bunny-centered-zup-cm-turned90-8cm_binary.stl
)
MESH_FILE=${MESHES[$OBJECT]}
[ -z "$MESH_FILE" ] && { echo "unknown object: $OBJECT (${!MESHES[*]})" >&2; exit 1; }

PARAMS=$(mktemp /tmp/bunny_trial_XXXX.yaml)
sed -e "s/^\(    initial_x:\) *[-0-9.]*/\1 $X/" -e "s/^\(    initial_y:\) *[-0-9.]*/\1 $Y/" -e "s/^\(    initial_z:\) *[-0-9.]*/\1 $Z/" "$WORKSPACE/src/object_placement_planning/config/object_gtsp_co_optimize.yaml" > "$PARAMS"

case "$METHOD" in
	ours) LAUNCH=object_gtsp_co_optimize.launch.py; EXTRA=use_rviz:=true; printf '    co_restart_from_best: true\n    co_random_restart_radius: 0.1\n' >> "$PARAMS" ;;
	sgd) LAUNCH=sgd_placement.launch.py; EXTRA=; printf '    baseline_refine_flip: true\n' >> "$PARAMS" ;;
	*) echo "unknown method: $METHOD (ours or sgd)" >&2; exit 1 ;;
esac

source "$WORKSPACE/install/setup.bash"
echo "method=$METHOD robot=$ROBOT start abs ($X, $Y, $Z) object=$OBJECT seed=$SEED budget=${BUDGET}s params=$PARAMS"
ros2 launch object_placement_planning "$LAUNCH" robot:="$ROBOT" random_seed:="$SEED" time_budget_sec:="$BUDGET" $EXTRA params_file:="$PARAMS" tour_input_dir:="$WORKSPACE/experiments/viewpoints/$OBJECT" mesh_path:="$WORKSPACE/src/object_placement_planning/meshes/$MESH_FILE"
