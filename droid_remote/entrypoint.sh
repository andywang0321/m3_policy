#!/bin/bash
# Fixed DROID laptop entrypoint.
#
# The stock image does `source ~/miniconda3/bin/activate` with Docker's CMD
# arguments still in "$@"; newer conda's activate script forwards those to
# `conda activate`, which errors with "activate does not accept more than one
# argument". Source conda.sh (which does not auto-activate) and activate the
# robot env explicitly.
source /root/miniconda3/etc/profile.d/conda.sh
conda activate robot
exec "$@"
