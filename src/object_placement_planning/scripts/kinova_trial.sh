#!/bin/bash
# One bunny trial on the 6-DOF Kinova Gen3. Usage: kinova_trial.sh [ours|sgd] [bunny_full|bunny_0.8x|bunny_8cm]
exec "$(dirname "${BASH_SOURCE[0]}")/bunny_trial.sh" "${1:-ours}" kinova6 0.283 0.0 0.308 "${2:-bunny_full}"
