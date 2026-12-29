#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

if [ -z "$AGNOS_VERSION" ]; then
  export AGNOS_VERSION="20.8"
fi

export STAGING_ROOT="/data/safe_staging"

# VW T3 retrofit (see README.md): always start as a Toyota Corolla 2017.
# The T3 has no Toyota engine/ABS/camera ECUs that could answer the firmware query.
export FINGERPRINT="TOYOTA_COROLLA"
