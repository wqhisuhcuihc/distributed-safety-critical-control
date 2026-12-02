# Extended Simulation

This directory contains the additional simulation study:

```text
Fleet sizes: 20, 32, 64, 96, 128
Scenarios:   cross, rings4, random, star, ellipses
Total:       25 combinations
```

## Contents

- `code/`: unified MATLAB entry point, scenario adapters, controller, safety
  filter, auditor, plotting code, tests, and documentation.
- `results_figures/`: the processed figures included with this release.
- `videos/`: 25 MP4 animations included with this release.

The figure and video directories contain the results included with this
release. New runs write local outputs without replacing those files.

## Formal parameter sets

| N | D0 | D | R | v_bar | v_check | alpha | M |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 20 | 3 | 3.5 | 3.6 | 1.0 | 0.9 | 0.069 | 400 |
| 32 | 9 | 10.5 | 10.8 | 1.5 | 1.35 | 0.021005 | 500 |
| 64 | 8 | 9.3336 | 9.6 | 1.5 | 1.35 | 0.025 | 1000 |
| 96 | 16 | 16.39 | 16.55 | 1.5 | 1.35 | 0.068 | 1500 |
| 128 | 17.5 | 19.65 | 19.85 | 1.8 | 1.65 | 0.012 | 2000 |

All scenarios at a given fleet size use the same safety-parameter set.

## Quick start

```matlab
cd 02_extended_simulation/code
add_tac_paths
summary = run_all_25("10ms",fullfile('..','results_rerun'));
```

Run one combination:

```matlab
[result,audit] = run_TAC_workflow( ...
    64,"cross","10ms",fullfile('..','results_rerun'));
```

Use `"1ms"` only when strict sampling of every internal simulation state is
required.

The extended N=20 parameter set is part of the extended study. It is distinct
from the manuscript's displayed N=20 main simulation in
`01_paper_simulation_N20`, which uses `M=200` and `kp=0.4`.
