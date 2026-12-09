#!/bin/bash
# One bunny trial on the Doosan M0609. Usage: m0609_trial.sh [ours|sgd] [bunny_full|bunny_0.8x|bunny_8cm]
exec "$(dirname "${BASH_SOURCE[0]}")/bunny_trial.sh" "${1:-ours}" m0609 0.283 0.0 0.308 "${2:-bunny_0.8x}"
