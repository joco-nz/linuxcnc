#!/bin/sh
set -eu
halcompile --install ../../../common/plasma_test_controller.comp
halrun -f run.hal
