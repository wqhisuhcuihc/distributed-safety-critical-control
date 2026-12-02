# Distance-Dependent Cooperative Safety-Critical Control with Distributed Optimization

This repository contains the code, manuscript figures, and animations
for the numerical and physical experiments. It is organized as three
self-contained parts:

1. `01_paper_simulation_N20`: the N=20 numerical experiment shown in the main
   manuscript.
2. `02_extended_simulation`: the extended study with fleet sizes
   N=20, 32, 64, 96 and 128 in five scenarios.
3. `03_physical_experiment`: the six-robot physical experiment, its processing
   tools, and its result figures.

## Repository contents

| Part | Source code | Included results |
|---|---|---|
| Paper simulation | MATLAB | 28 figures + one MP4 |
| Extended simulation | MATLAB | 100 figures + 25 MP4 files |
| Physical experiment | ROS 2/C++ + MATLAB processing | 18 result images |

The simulations write their result files locally. The physical processing
scripts read locally collected logs.

## Requirements

- MATLAB R2021b or newer.
- Optimization Toolbox (`quadprog`) for the exact-QP tests and audits.
- A Linux host with ROS 2 Jazzy, `colcon`, and the required robot/SDK packages
  only when rerunning the physical experiment.
- Git LFS for downloading the MP4 files.

No Simulink model, GPU, or compiled MATLAB MEX file is required.

## Quick start

### N=20 paper simulation

```matlab
cd 01_paper_simulation_N20/code
result = run_dt01_Nc12_R5(120,false);
video_file = render_saved_video();
```

The run creates `results/TAC_N20_dt001_Nc12_final_result.mat` and supporting
figures. `render_saved_video` then creates the MP4 from that local result.

### Extended simulation

```matlab
cd 02_extended_simulation/code
add_tac_paths
[result,audit] = run_TAC_workflow( ...
    64,"cross","10ms",fullfile('..','results_rerun'));
video_file = render_saved_result(char(result.output_file));
```

To run the formal 25 combinations:

```matlab
summary = run_all_25("10ms",fullfile('..','results_rerun'));
```

`"10ms"` is the default sampled audit mode. `"1ms"` is available as a strict
mode, but it is much slower and produces much larger files.

### Physical experiment

Read `03_physical_experiment/code/RUN_INSTRUCTIONS.txt` before operating the
robots. The source tree requires ROS 2 Jazzy, OptiTrack/NatNet, the matching
robot hardware, and site-specific network/calibration settings.

To process locally collected logs with MATLAB:

```matlab
cd 03_physical_experiment/processing_code
setenv("TAC_BATCH","your_dataset_name")
run_all_paper_style_with_sim
```

## Formal parameters

The N=20 paper simulation and the extended simulations use different parameter
sets by design. Full parameter tables are in each subdirectory README and in
`02_extended_simulation/code/docs/SCENARIOS_AND_PARAMETERS.md`.

The physical experiment uses:

```text
N=6, Nc=3, D0=0.60 m, D=0.76 m, R=0.80 m
alpha=0.285, v_breve=0.07 m/s, v_bar=0.073 m/s
e_bar=0.003, M=8 updates, dt=0.1 s
```

## Large files and Git LFS

All `*.mp4` files are tracked through `.gitattributes`:

```bash
git lfs install
git add .gitattributes
git add .
git commit -m "Update TAC experiment repository"
git push
```

Every individual file is smaller than GitHub's 100 MB per-file limit. If a
video is displayed as an LFS pointer after cloning, run:

```bash
git lfs install
git lfs pull
```

## Physical-experiment safety

The ROS 2 launcher uses the token `nc4` as a compatibility name. This token
does not set the control parameter; `Nc` is configured as `3` in the
experiment parameters.

Before any hardware run:

- verify the robot IDs, rigid-body names, serial ports, and network addresses;
- set robot credentials through environment variables, never in tracked files;
- start with the chassis bridge watchdog and emergency-stop path enabled;
- keep people clear of the robots during motion.

## License

No new license has been assigned in this release snapshot. The authors should
add an explicit license before public redistribution if one is intended.
