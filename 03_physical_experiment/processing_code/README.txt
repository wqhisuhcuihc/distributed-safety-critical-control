TAC physical-experiment data processing
=======================================

This directory contains the MATLAB tools for processing six-robot logs.

Formal experiment settings
--------------------------

  N       = 6
  Nc      = 3
  D0      = 0.60 m
  D       = 0.76 m
  R       = 0.80 m
  alpha   = 0.285
  v_breve = 0.07 m/s
  v_bar   = 0.073 m/s
  e_bar   = 0.003
  M       = 8 distributed updates

`read_exp_params.m` reads the received-parameter line from each
`agentN.log`. The iteration count is `P.M = P.MAX_iter`: the formal protocol
executes eight updates per round and writes eight rows per car, with
`k_self = 0,...,7`.

Input layout
------------

Place one experiment in a separate folder, for example:

  data/my_dataset/
    car1.txt ... car6.txt
    car1_step.txt ... car6_step.txt       optional
    car1_cycle.txt ... car6_cycle.txt     optional
    car_poses_wide.txt
    record_vsafe.txt
    agent1.log ... agent6.log

Set the folder name from MATLAB:

  setenv("TAC_BATCH","my_dataset")

Run all processing:

  cd 03_physical_experiment/processing_code
  addpath(pwd)
  run_all_paper_style_with_sim

Or run an individual analysis, for example:

  data_exact
  constrain
  time

Main scripts
------------

  read_exp_params.m           parse experiment parameters and consistency
  load_rounds.m               reconstruct complete iteration rounds
  data_exact.m                exact centralized-QP iteration-error audit
  data_sim_error_TAC.m        numerical reconstruction of the TAC updates
  constrain.m                 safety-speed and nearest-neighbour figures
  network_components.m        reconstruct local connected components
  car_trajectory_animation.m  render the six-robot trajectory animation
  plot_time_summary.m         summarize per-round timing
  run_all_paper_style_with_sim.m  complete paper-style processing pipeline

Output
------

The top-level runner writes to `../results/曲线图_实测vs仿真`. Individual
scripts may write beside their local dataset depending on the entry point.

The exact audit solves the centralized QP with MATLAB `quadprog`; therefore
Optimization Toolbox is required. Do not mix files from different experiment
batches in one dataset directory.

The figures under `../results_figures` are included with the manuscript.
The scripts above regenerate figures from locally supplied logs.
