#!/bin/sh
# Run the shared baseline/candidate scenarios with gcov-instrumented modules.
# Run under scripts/rip-environment.  Opt-in; not part of the default suite.
set -eu

HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../../../.." && pwd)
BUILD="$HERE/build"
RT="$ROOT/rtlib"
GCDA="$HERE/gcda"
TAGS=${TAGS:-"T01 T02 T03 T04 T05 T06 T07 T08 T09 T10 T11 T12 T13 T14 T15 T17 T18 T19"}

if [ ! -d "$BUILD/rtlib-cov" ]; then
    echo "Run build-cov.sh first" >&2
    exit 2
fi

backup=$(mktemp -d)
cp -a "$RT"/. "$backup"/
restore() {
    cp -a "$backup"/. "$RT"/
    rm -rf "$backup"
}
trap restore EXIT INT TERM

cp "$BUILD"/rtlib-cov/*.so "$RT"/
rm -rf "$GCDA"
mkdir -p "$GCDA"
: > "$HERE/run-cov.log"

for tag in $TAGS; do
    echo "Coverage run $tag"
    PLASMAC_GCOV_ROOT="$GCDA" \
        python3 "$ROOT/tests/plasmac_decomp/system/qtplasmac/common/run_matrix.py" "$tag" \
        >>"$HERE/run-cov.log" 2>&1 || \
        echo "coverage run $tag exited nonzero (coverage data still recorded)" >>"$HERE/run-cov.log"
done

if [ "${WITH_DROPIN:-1}" = 1 ]; then
    echo "Coverage run dropin"
    PLASMAC_GCOV_ROOT="$GCDA" \
        python3 "$ROOT/tests/plasmac_decomp/system/dropin/run_dropin.py" \
        >>"$HERE/run-cov.log" 2>&1 || \
        echo "coverage run dropin exited nonzero (coverage data still recorded)" >>"$HERE/run-cov.log"
fi

if [ "${WITH_COMPONENT:-1}" = 1 ]; then
    echo "Coverage run component tests"
    for dir in "$ROOT"/tests/plasmac_decomp/component/*/*; do
        [ -d "$dir" ] || continue
        rel=${dir#"$ROOT/tests/plasmac_decomp/component/"}
        name=$(echo "$rel" | tr '/' '_')
        GCOV_PREFIX="$GCDA/component/$name" GCOV_PREFIX_STRIP=0 \
            runtests -p "$dir" >>"$HERE/run-cov.log" 2>&1 || \
            echo "coverage run component/$rel exited nonzero (coverage data still recorded)" >>"$HERE/run-cov.log"
    done
fi

echo "Generating report"
python3 "$HERE/gcov_report.py" --build "$BUILD" --gcda "$GCDA" \
    --json "$HERE/coverage.json" --md "$HERE/coverage-report.md"
