#!/bin/sh
# Build gcov-instrumented PlasmaC modules for the coverage report.
# Opt-in: this rebuilds the affected modules twice (instrumented, then normal)
# and must not run as part of the default test suite.
set -eu

HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../../.." && pwd)
SRC="$ROOT/src"
BUILD="$HERE/build"
RT="$ROOT/rtlib"

BASELINE="plasmac"
CANDIDATE="plasma_controller plasma_arc plasma_program plasma_probe plasma_torch \
plasma_pierce plasma_thc plasma_cut plasma_recovery plasma_scribe"
MODULES="$BASELINE $CANDIDATE"

rm -rf "$BUILD"
mkdir -p "$BUILD/rtlib-cov" "$BUILD/gcno" "$BUILD/c"

echo "Removing affected modules and objects"
for m in $MODULES; do
    rm -f "$RT/$m.so" "$SRC/objects/rtobjects/hal/components/$m.o"
done

echo "Building instrumented modules"
# shellcheck disable=SC2086
make -C "$SRC" -j"$(nproc)" \
    CC='gcc --coverage' OPT='-O0' DEBUG='-g' LDFLAGS='--coverage' \
    $(for m in $MODULES; do printf '../rtlib/%s.so ' "$m"; done) >"$BUILD/build-cov.log" 2>&1

for m in $MODULES; do
    cp "$RT/$m.so" "$BUILD/rtlib-cov/$m.so"
    cp "$SRC/objects/rtobjects/hal/components/$m.gcno" "$BUILD/gcno/$m.gcno"
    cp "$SRC/objects/hal/components/$m.c" "$BUILD/c/$m.c"
done

echo "Restoring normal modules"
for m in $MODULES; do
    rm -f "$RT/$m.so" "$SRC/objects/rtobjects/hal/components/$m.o"
done
# shellcheck disable=SC2086
make -C "$SRC" -j"$(nproc)" \
    $(for m in $MODULES; do printf '../rtlib/%s.so ' "$m"; done) >"$BUILD/build-normal.log" 2>&1

echo "Coverage build ready in $BUILD"
