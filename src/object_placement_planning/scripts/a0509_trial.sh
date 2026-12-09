#!/bin/bash
# One bunny trial on the Doosan A0509. Usage: a0509_trial.sh [ours|sgd] [bunny_full|bunny_0.8x|bunny_8cm]
exec "$(dirname "${BASH_SOURCE[0]}")/bunny_trial.sh" "${1:-ours}" a0509 0.283 0.0 0.308 "${2:-bunny_0.8x}"
