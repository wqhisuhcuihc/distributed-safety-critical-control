Car-side ROS 2 package
======================

Contents
--------

  src/                       car_agent, chassis_bridge, common headers, launch
  scripts/                   deployment, calibration, and per-car launch tools
  car_deploy_cache_roundbar/ cached per-car launch scripts

The source and cached per-car launch scripts are included.

Formal controller settings
--------------------------

  N=6, Nc=3, D0=0.60 m, D=0.76 m, R=0.80 m
  alpha=0.285, v_breve=0.07 m/s, v_bar=0.073 m/s
  M=8 updates

Relevant implementation:

  src/car_agent/src/car_agent.cpp
  src/chassis_bridge/src/chassis_bridge.cpp
  src/car_demo_bringup/launch/distributed_car.launch.py

Build, package, and deploy
--------------------------

The car-side workspace must be built under ROS 2 Jazzy on the target machine:

  colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

The packaging script expects an `install/` tree without symlinks:

  cd scripts
  FAM=roundbar bash pack_car_side.sh
  FAM=roundbar bash deploy_car_side.sh

`SSHPASS` must be supplied through the environment. Do not commit robot
credentials, local IP-specific data, generated archives, or log files.

After changing a launch file, rebuild `car_demo_bringup` before packaging so
that `install/` and `src/` agree. Each car uses different rigid-body topics and
calibration values; do not copy a per-car launch script across robots.

The robot chassis and serial connection are required for a full hardware test.
Before enabling motion, verify the serial watchdog, BACKSPACE emergency stop,
rigid-body association, and all calibration values.
