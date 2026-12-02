# Ground-Station ROS 2 Workspace

This workspace implements the six-robot physical experiment reported in the
manuscript.

## Formal parameters

```text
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
```

`Maxiter=8` means eight distributed dual/primal updates after the cold start.
The `--nc4` launch flag and `nc4` suffix in the workspace name are
compatibility names and do not change the control parameter `Nc=3`.

## Packages

| Package | Purpose |
|---|---|
| `natnet_client` | OptiTrack NatNet pose ingestion |
| `car_demo_common` | Shared geometry, frame, and keyboard definitions |
| `ground_station` | Goal generation, round barrier, keyboard, and recorders |
| `car_agent` | Distributed iteration and safety filter |
| `chassis_bridge` | Serial command bridge and watchdog |
| `car_demo_bringup` | Launch files and runtime configuration |
| `fake_mocap` | Offline rehearsal support |

## Build

Use Ubuntu with ROS 2 Jazzy and a normal (non-symlink) `colcon` build:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

The included `../compile.sh` wraps this build for the packaged workspace.

## Run

Read `../../../RUN_INSTRUCTIONS.txt` before operating the robots, then follow
the verified hardware sequence:

```bash
bash ../exp.sh 6 --iter8 --roundbar --nc4
bash ../start_demo.sh
```

Remember that the agent latches distance, communication, gain, and iteration
parameters from the first `/Target_pose` message after startup. Restart the
agents whenever those parameters change, and ensure no other `goal_host`
process is still publishing.

## Remote helpers

Remote scripts require `sshpass` and read credentials from environment
variables:

```bash
export SSHPASS='your-password'
export TAC_CAR_PASSWORD='your-password'
```

Do not commit credentials, generated robot MAC tables, logs, rosbag files, or
recorded experiment data.

## Rehearsal

For a single-machine software test without the real chassis:

```bash
ros2 launch car_demo_bringup distributed_rehearsal.launch.py
```

Rehearsal validates ROS communication and the control path, not the physical
chassis, OptiTrack calibration, or emergency-stop wiring.
