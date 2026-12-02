TAC six-robot physical experiment
=================================

This directory contains the formal ROS 2 source and the MATLAB-side
instructions for the six-robot experiment.

Formal parameters
-----------------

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

The launch flag `--nc4` and ROS workspace name containing `nc4` are retained
only for compatibility with the recorded hardware configuration. They do not
change the manuscript value Nc=3.

Directory layout
----------------

  car_side/
    ROS 2 car-side source, deployment-cache scripts, calibration files, and
    launch scripts.

  ground_station/
    ROS 2 ground-station source, experiment launcher, data collection tools,
    and hardware operation scripts.

Build and run
-------------

1. Use Ubuntu with ROS 2 Jazzy and the OptiTrack/NatNet runtime required by the
   ground station.
2. Build the ground-station workspace:

     cd ground_station
     bash compile.sh

3. Read the complete operating sequence in:

     ../RUN_INSTRUCTIONS.txt

4. Set credentials through environment variables before using remote-control
   helpers:

     export SSHPASS='your-password'
     export TAC_CAR_PASSWORD='your-password'

5. The car-side package can be rebuilt and repacked from `car_side/`. A fresh
   `colcon build` is required before repacking.

The source tree contains the experiment implementation, but a complete
hardware-in-the-loop rerun requires the robot chassis, OptiTrack system,
serial devices, and the original network layout. Do not run the launch files
near people without first verifying emergency stop and serial-watchdog
operation.
