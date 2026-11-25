#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

if [ -r /sys/firmware/devicetree/base/model ] &&
   [ "$(tr -d '\0' < /sys/firmware/devicetree/base/model)" = "comma tici" ]; then
  # The C3 AGNOS build provides build and runtime dependencies here.
  if [ -x /usr/local/venv/bin/python3 ]; then
    export PATH="/usr/local/venv/bin:$PATH"
  fi
  export AGNOS_VERSION="${AGNOS_VERSION:-20.6-opgm-c3-be61504be3e6}"
else
  export AGNOS_VERSION="${AGNOS_VERSION:-20.6}"
fi

export STAGING_ROOT="/data/safe_staging"
