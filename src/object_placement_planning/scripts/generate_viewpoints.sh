#!/usr/bin/env bash
# Generates the viewpoints for each object (no reachability check) into a folder that survives a reboot.
# Usage: src/object_placement_planning/scripts/generate_viewpoints.sh [bunny|bunny_0.8x|bunny_full|bunny_8cm|bunny_20cm|bunny_16cm|bunny_14cm|armadillo|armadillo_1.5x|armadillo_12cm|armadillo_original|armadillo_18cm|armadillo_24cm|dragon_16cm|dragon_16cm_50|dragon_20cm|dragon_24cm|dragon_original|all] [output_root]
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
	bunny_0.8x) generate bunny_0.8x viewpoint_generator_stanford_bunny_0.8x.yaml ;;
	bunny_full) generate bunny_full viewpoint_generator_stanford_bunny_full.yaml ;;
	bunny_8cm) generate bunny_8cm viewpoint_generator_stanford_bunny_8cm.yaml ;;
	bunny_20cm) generate bunny_20cm viewpoint_generator_stanford_bunny_20cm.yaml ;;
	bunny_16cm) generate bunny_16cm viewpoint_generator_stanford_bunny_16cm.yaml ;;
	bunny_14cm) generate bunny_14cm viewpoint_generator_stanford_bunny_14cm.yaml ;;
	armadillo) generate armadillo viewpoint_generator_armadillo.yaml ;;
	armadillo_1.5x) generate armadillo_1.5x viewpoint_generator_armadillo_1.5x.yaml ;;
	armadillo_12cm) generate armadillo_12cm viewpoint_generator_armadillo_12cm.yaml ;;
	armadillo_original) generate armadillo_original viewpoint_generator_armadillo_original.yaml ;;
	armadillo_18cm) generate armadillo_18cm viewpoint_generator_armadillo_18cm.yaml ;;
	armadillo_24cm) generate armadillo_24cm viewpoint_generator_armadillo_24cm.yaml ;;
	dragon_16cm) generate dragon_16cm viewpoint_generator_dragon_16cm.yaml ;;
	dragon_16cm_50) generate dragon_16cm_50 viewpoint_generator_dragon_16cm_50.yaml ;;
	dragon_20cm) generate dragon_20cm viewpoint_generator_dragon_20cm.yaml ;;
	dragon_24cm) generate dragon_24cm viewpoint_generator_dragon_24cm.yaml ;;
	dragon_original) generate dragon_original viewpoint_generator_dragon_original.yaml ;;
	all)
		generate bunny viewpoint_generator_stanford_bunny.yaml
		generate armadillo viewpoint_generator_armadillo.yaml
		;;
	*) echo "unknown object: $OBJECT (bunny, bunny_0.8x, bunny_full, bunny_8cm, bunny_20cm, bunny_16cm, bunny_14cm, armadillo, armadillo_1.5x, armadillo_12cm, armadillo_original, armadillo_18cm, armadillo_24cm, dragon_16cm, dragon_16cm_50, dragon_20cm, dragon_24cm, dragon_original or all)" >&2; exit 1 ;;
esac

grep -h "selected" "$OUTPUT_ROOT"/*/generation.log
