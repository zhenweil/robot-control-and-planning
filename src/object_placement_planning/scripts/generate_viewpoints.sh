#!/usr/bin/env bash
# Generates the viewpoints for each object (no reachability check) into a folder that survives a reboot.
# Usage: src/object_placement_planning/scripts/generate_viewpoints.sh [bunny|armadillo|all] [output_root]
set -eo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
OBJECT="${1:-all}"
OUTPUT_ROOT="${2:-$WORKSPACE/experiments/viewpoints}"
CONFIG_DIR="$WORKSPACE/src/object_placement_planning/config"

source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"

generate() {
	local name="$1" config="$2"
	local output_dir="$OUTPUT_ROOT/$name"
	mkdir -p "$output_dir"
	echo "== $name -> $output_dir"
	# output_dir after the params file, so it wins over the yaml's /tmp path.
	ros2 run object_placement_planning viewpoint_generator --ros-args --params-file "$CONFIG_DIR/$config" -p output_dir:="$output_dir" 2>&1 | tee "$output_dir/generation.log"
	# The yaml used, kept next to the viewpoints.
	cp "$CONFIG_DIR/$config" "$output_dir/"
}

case "$OBJECT" in
	bunny) generate bunny viewpoint_generator_stanford_bunny.yaml ;;
	armadillo) generate armadillo viewpoint_generator_armadillo.yaml ;;
	all)
		generate bunny viewpoint_generator_stanford_bunny.yaml
		generate armadillo viewpoint_generator_armadillo.yaml
		;;
	*) echo "unknown object: $OBJECT (bunny, armadillo or all)" >&2; exit 1 ;;
esac

grep -h "selected" "$OUTPUT_ROOT"/*/generation.log
