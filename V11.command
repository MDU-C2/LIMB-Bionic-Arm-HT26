#!/bin/bash
# Christian
set -eu
cd "$(dirname "$0")"
py=.aurora/env/bin/python
if [[ ! -x "$py" ]]; then py="$HOME/Desktop/LIMB-Bionic-Arm-HT26/.aurora/env/bin/python"; fi
export PYTHONPATH=src
if [[ "$#" == 0 ]]; then set -- --live; fi
exec "$py" -m aurora.simulation.dmp.v11 "$@"
