#!/bin/sh
# Load every C10 module with the generated link file in a HAL session.
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
RTLIBDIR=${RTLIBDIR:-$(sed -n 's/^RTLIBDIR[[:space:]]*:=[[:space:]]*//p' \
    "$(halcompile --print-modinc)" | tail -1)}
install -m 755 "$ROOT"/build/*.so "$RTLIBDIR"/
cd "$HERE"
exec halrun -f test.hal
