#!/bin/sh
set -eu

if halrun -f reject.hal > reject.log 2>&1; then
    echo "FAIL: fractional low-cut-volts was accepted; expected HAL to reject it"
    exit 1
fi

if ! grep -q "invalid argument" reject.log; then
    echo "FAIL: fractional low-cut-volts failed for an unexpected reason"
    cat reject.log
    exit 1
fi

halrun -f accept.hal > accept.log 2>&1
awk '
    $NF == "plasmac.low-cut-volts" { value = $4; found = 1 }
    END {
        if (!found) {
            print "FAIL: low-cut-volts pin not found"
            exit 2
        }
        if (value + 0 != 75) {
            print "FAIL: low-cut-volts is " value ", expected 75"
            exit 1
        }
        print "PASS: LA-05 fractional value rejected; integer value stored"
    }
' accept.log
