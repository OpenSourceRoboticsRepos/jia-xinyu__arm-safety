# CLAUDE.md

## What this is

`arm-safety` is the code of Jia, Wang, Yang, Pan and Yu, "Multi-Layered Safety of Redundant Robot
Manipulators Via Task-Oriented Planning and Control" (ICRA 2025, arXiv 2410.17742). A ROS 1 Noetic catkin
package (C++17) for a 7-DoF Franka Panda: a task-oriented nonlinear MPC planner with collision-avoidance
constraints (S2) and a repulsive cost (S1), built with CasADi symbolic expressions on a Pinocchio model and
solved by IPOPT, plus 1 kHz torque controllers and a momentum observer that reacts to unknown contacts (S3).
It runs against the Gazebo Panda simulator (`justagist/panda_simulator`) or the real robot (libfranka).

## Build

Dependencies: ROS Noetic, Eigen3, Pinocchio 3.4.0 with HPP-FCL/Coal 3.0 and CasADi support, CasADi (IPOPT,
qpOASES), optionally Crocoddyl 3.0.0 (`-DBUILD_WITH_CROCODDYL`, RA-L ADMM/FDDP solvers) and ViSP 3.6
(`-DBUILD_WITH_VISP`, camera). `franka_core_msgs` comes from `justagist/franka_ros_interface`.

    catkin build arm-safety -DBUILD_WITH_CROCODDYL=OFF -DBUILD_WITH_VISP=OFF

`THIS_PROJECT` (the package source dir) is compiled in: the URDF is read from `robot/` and logs are written
to `log/data/sim_data.csv` / `hw_data.csv` there.

## Run

    roslaunch arm-safety demo_gazebo.launch            # Gazebo (gui false) + RViz
    roslaunch arm-safety demo_mpc.launch traj:=0_evaluation   # NUSmain; exits when the trajectory ends
    rosrun arm-safety test_common                      # Catch unit tests of the controllers (no ROS)

Experiments: `config/experiments/{0_evaluation,1_cabinet,2_moving_ball,3_contact,4_balls}.yaml`
(q_0, waypoints q_k/t_k, obstacles). Controller parameters: `config/hw_sim_mpc.yaml`
(`solver_type: 4` = `safeTaskMPC`, the paper's planner; `skin_*` its weights).

## Architecture

- `src/main.cpp` NUSmain: moves the sim robot to q_0 (position mode), then `simulationROS::run()` starts four
  threads (log 1 kHz, obstacle motion 50 Hz, MPC at `dtMPC`, low-level torque 1 kHz).
- `src/interface/commonBridge.*`: parameter parsing, trajectory generation, solver selection, low-level
  safety state machine (free tracking / safe contact / replan / execute), CSV logging.
- `src/controller/ipopt/safeTaskMPC.*`: the paper's MPC (multiple shooting by default, `MULTI_SHOOT`),
  thresholds dMin1 = 0.02 m, dMin2 = 0.1 m; `solverFunc.h` builds IPOPT/qpOASES solvers and the repulsion.
- `src/common/robotModel.*`, `collisionModel.*`: Pinocchio model of the Panda (fingers locked, "tip" frame),
  link capsules vs obstacles via HPP-FCL; `externalTorque.*`: generalized-momentum observer.
- `log/plot_*.py`: Matplotlib plots of the CSV logs.

## Docker (replication)

    docker build -t osrr/jia-xinyu__arm-safety:demo .
    docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/jia-xinyu__arm-safety:demo

`Dockerfile` (osrf/ros:noetic-desktop-full + robotpkg Pinocchio 3.4.0 / Coal 3.0.1 / CasADi 3.6.7; IPOPT
with MUMPS instead of HSL) builds arm-safety with panda_simulator and franka_ros_interface. `docker/run_demo.sh`
starts the simulator headless (`docker/sim_headless.launch`, no RViz), runs NUSmain on `TRAJ`
(default `0_evaluation`), then `docker/analyze_run.py` checks the logged link-obstacle distances
(> 0.02 m) and the final end-effector error and prints `[demo] RESULT: PASS|FAIL`.
`NO_OBSTACLE=1` runs the baseline where the MPC ignores the obstacle.
