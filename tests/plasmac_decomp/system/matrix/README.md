# T01-T16 differential matrix

Every `tXX-*` directory contains `test.sh` and `checkresult` and invokes
`common/run_matrix.py TXX`.  A test passes only when:

1. both baseline and candidate LinuxCNC runs complete successfully,
2. the sampled external state/actuator transition sequences match exactly,
3. there are no sampler overruns or gaps, and
4. the scenario-specific assertions in `common/checks.py` hold.

The scenarios and covered features are listed in
`tests/plasmac_decomp/README.md`.
