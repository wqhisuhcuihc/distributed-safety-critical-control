# Paper Simulation: N=20 Crossing Scenario

This directory contains the numerical experiment shown in the main
manuscript.

## Formal parameters

```text
N              = 20
n              = 2
Nc             = 12
D0             = 3.0
D              = 3.5
R              = 3.6
v_bar          = 1.0
v_breve        = 0.9
alpha          = 0.069
e_bar          = 0.01
M              = 200
dt             = 0.001 s
kp             = 0.4
simulation time = 120 s
```

The repository includes the source, one animation, the processed figures, and
the trajectory snapshots.

[results_figures/](results_figures/) contains four JPG images matching
Figure 6(a)-(d) in the manuscript:

- `Minimum Distance Simulation.jpg`
- `Velocity bound Simulation.jpg`
- `Computing error Simulation.jpg`
- `Maximum number of agents in any connected subgraph Simulation.jpg`

[trajectory_snapshots/](trajectory_snapshots/) contains the four trajectory
snapshots, with PNG and JPG copies. Re-running the source writes new local output.

## Rerun the simulation

```matlab
cd 01_paper_simulation_N20/code
result = run_dt01_Nc12_R5(120,false);
video_file = render_saved_video();
```

The function writes a new result under `results/` relative to the copied code
location. Re-running overwrites generated outputs and should be done in a
separate working copy if the supplied result must be preserved.

`render_saved_video` renders from
`results/TAC_N20_dt001_Nc12_final_result.mat`; run the simulation first to
create the local result file. To render a different local result, pass its path
as the first argument.

