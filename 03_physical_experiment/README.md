# Physical Experiment

This directory contains the six-robot experiment software and the processed
result figures.

[results_figures/](results_figures/) contains the processed figures for the
two experimental scenarios presented in the paper, with four JPG images
per scenario matching Figures 12 and 13, respectively:

| Folder | Initial configuration | Target configuration |
|---|---|---|
| [scenario1](results_figures/scenario1/) | Configuration associated with the Up arrow key | Configuration associated with the Down arrow key |
| [scenario2](results_figures/scenario2/) | Configuration associated with the Left arrow key | Configuration associated with the Right arrow key |

The arrow keys refer to the predefined configurations in the experiment
code, rather than the robots' directions of motion.

## Experiment videos

The [video/](video/) folder contains the recordings for the two scenarios:

- [Scenario1.mp4](video/Scenario1.mp4): scenario 1, from the Up-key configuration to the Down-key configuration.
- [Scenario2.mp4](video/Scenario2.mp4): scenario 2, from the Left-key configuration to the Right-key configuration.

The videos use Git LFS, like the other MP4 files in this repository.
After cloning, run `git lfs pull` to download the video files.

## Manuscript parameters

```text
N       = 6
n       = 2
Nc      = 3
D0      = 0.60 m
D       = 0.76 m
R       = 0.80 m
alpha   = 0.285
v_breve = 0.07 m/s
v_bar   = 0.073 m/s
e_bar   = 0.003
M       = 8 iterations
dt      = 0.1 s
```

`Maxiter=8` means eight distributed dual/primal updates after the cold start.

## Reproduce the physical experiment

The ROS 2 source, deployment scripts, calibration material, and operation
instructions are in `code/iteration8`. Read `code/RUN_INSTRUCTIONS.txt`
before operating the robots.

Build the ground-station workspace from source with the included compile
script. Build the car-side workspace with `colcon` before packaging it.

Remote-control helpers read credentials from environment variables:

```bash
export SSHPASS='your-password'          # sshpass-based tools
export TAC_CAR_PASSWORD='your-password' # car_power.sh
export TAC_CAR_MACS_FILE="$HOME/car_macs.txt"  # optional wake-on-LAN table
```

Do not commit credentials or machine-specific network files.

The ROS 2 source and Python launch files are included in full. Running or
building the hardware stack requires the matching ROS 2 installation,
OptiTrack/NatNet SDK, serial hardware, and six-robot network. It cannot be
validated on a machine without that hardware and software stack.

## Reprocess locally collected data

Place each experimental dataset under a local `data/<dataset-name>` directory
and set `TAC_BATCH`:

```matlab
cd 03_physical_experiment/processing_code
setenv("TAC_BATCH","your_dataset_name")
run_all_paper_style_with_sim
```

The adapted script reads `../data` and writes to
`../results/曲线图_实测vs仿真`.
