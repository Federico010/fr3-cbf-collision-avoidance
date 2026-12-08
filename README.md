<div align="center">

# Real-Time Collision Avoidance for Human-Robot Collaboration on a Franka FR3

<img src="docs/media/hero_avoidance.gif" width="640" alt="Franka FR3 following a pentagon and a circle while bending around a bottle placed in its workspace"/>

<sub>Franka Research 3 at Sapienza's Robotics Lab (2× speed). The robot keeps tracking its pentagon and circle trajectories while a depth camera and a Control Barrier Function bend its motion around the obstacle in the workspace.</sub>

<br><br>

**A depth camera measures how close every link of the robot is to anything in its workspace.<br>A Control Barrier Function then reshapes the motion in real time, so the task keeps running instead of stopping.**

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![C++](https://img.shields.io/badge/C++-ros2__control-00599C?logo=cplusplus&logoColor=white)
![Franka FR3](https://img.shields.io/badge/Franka-Research_3-555555)
![RealSense](https://img.shields.io/badge/Intel_RealSense-D435-0071C5?logo=intel&logoColor=white)
![Pinocchio](https://img.shields.io/badge/Pinocchio-kinematics-8A2BE2)

<sub>Project sponsored by <b>Thales Alenia Space</b>, Sapienza University of Rome.</sub>

</div>

---

## Why it matters

Collaborative robots share their workspace with people, and most safety layers handle a person coming close in one way: they **stop the robot**. That is safe, but every stop interrupts the task.

This project takes a different approach. The FR3 has 7 joints, one more than it needs to place its end effector, and that **redundancy** lets the arm move its elbow and wrist out of the way while the end effector stays on its path. The system:

- 👁️ **Sees the whole arm, not just the gripper.** An RGB-D camera in front of the robot measures, many times per second, the distance between the obstacle and **control points on every link**, together with the direction to move away.
- 🛡️ **Turns that distance into a safety constraint.** A **Control Barrier Function (CBF)** solved as a quadratic program finds the joint motion closest to the nominal one that still keeps every link outside the safety margin.
- 🔁 **Keeps the task running.** When nothing is near, the command is exactly the nominal one. When something comes close, the controller only changes what it must, then hands control back to the trajectory.

## How it works

```mermaid
flowchart LR
    CAM["RealSense D435<br/>depth image"] --> MASK["Robot self-mask<br/>(FR3 meshes) + ROI"]
    MASK --> PC["Back-projection<br/>to 3D points"]
    PC --> CP["Control points<br/>links 3-7 + end effector"]
    CP --> MD["Per-link distance,<br/>escape direction, zone"]
    JS["Joint states"] --> CP
    MD --> QP["CBF-QP<br/>acceleration level"]
    NOM["Nominal trajectory<br/>pentagon / circle"] --> QP
    QP --> RT["Real-time<br/>velocity controller"] --> FR3["Franka FR3"]
```

| | |
|---|---|
| 📷 **Perception** | The depth image of a RealSense D435, placed about 2 m in front of the robot, is cleaned before use. A mask rendered from the FR3 collision meshes removes the robot's own pixels, a region of interest drops the background, and the remaining pixels are back-projected to 3D through the hand-eye calibration. |
| 📍 **Distances** | Control points sit on links 3 to 7 and at the tip of the end effector. For each link the node publishes the closest distance, the closest point on the robot, the escape direction and a zone: warning below 0.30 m, danger below 0.20 m, critical below 0.10 m. |
| 🛡️ **CBF controller** | Each link gives a barrier *h = d − d_safe* with *d_safe* = 0.20 m. The QP finds the joint acceleration closest to the nominal one subject to *ḣ + a·q̈·Δt ≥ −γ·h* for every link, plus joint position, velocity and acceleration limits. The gain γ grows with the zone, a slack weighted 1000 keeps the problem feasible, and the solver is cvxopt at 200 Hz. |
| 🧭 **Nominal tasks** | End-effector pentagon (quintic spline on each edge, sharp direction changes) and circle (quintic ramp on the phase, smooth periodic motion), tracked through the Jacobian. |

### What the robot sees

<div align="center">
<img src="docs/media/depth_view.gif" width="420" alt="Depth image with the robot silhouette masked in green, the region of interest in magenta, control points in yellow and distance lines to the obstacle"/><br>
<sub>Depth view during the circle experiment with the CBF active (2×). Green: the robot's own silhouette, masked out. Magenta: region of interest. Yellow: control points. White lines: distances from the control points to the closest obstacle points. <a href="docs/media/depth_view.mp4">MP4</a></sub>
</div>

## Results

The framework was run on the real FR3 with the pentagon and the circle, each with and without the CBF layer. The plots below come from the pentagon run with an obstacle moved into the workspace (dynamic test, 27 April 2026).

<table>
<tr>
<td width="50%"><img src="docs/media/pent_min_distance.png" alt="Minimum human-robot distance over time with the 0.20 m safety threshold"/></td>
<td width="50%"><img src="docs/media/pent_qdot_norms.png" alt="Norm of nominal and commanded joint velocity and of their difference"/></td>
</tr>
<tr>
<td><sub>Minimum measured distance with the 0.20 m threshold (dashed)</sub></td>
<td><sub>Nominal vs commanded joint velocity: the green curve shows how much the CBF changes the command</sub></td>
</tr>
</table>

- **The safety layer only acts when needed.** Far from the obstacle, the commanded velocity (orange) follows the nominal one (blue) and their difference (green) stays near zero. Peaks appear only while the obstacle is inside the margin.
- **The task never stops.** The pentagon keeps running for the whole test. The motion is reshaped, mostly on joints 3, 4 and 6, rather than interrupted.
- **What the test also showed.** While the obstacle was pushed toward the robot, the minimum distance dipped to about 0.15 m, below the 0.20 m margin. Analysing this after the campaign, we found that the barrier rows of the QP were scaled by the 5 ms timestep, which made the slack variable cheaper than actually changing the acceleration. The constraint therefore behaved as a soft one.

### Constraint scaling fix, verified in closed loop

The last commit of this repository divides those rows by the timestep, so the barrier and the slack are expressed in acceleration units. Both versions were run against the same synthetic closed-loop scenario: the FR3 model, a nominal motion pushing link 5 toward an obstacle at 0.2 m/s, and the robot following its own commands.

| Distance to obstacle | Before the fix | After the fix |
|---|---|---|
| 0.40 m (outside the margin) | approaches at 0.200 m/s, as nominal | approaches at 0.200 m/s, as nominal |
| 0.25 m (just outside) | approaches at 0.199 m/s | **slowed to 0.150 m/s** (= γ·h) |
| 0.12 m (inside the margin) | still approaches at 0.190 m/s | **moves away at 0.640 m/s** |

The plots above were recorded before the fix. The fix has been verified on the model and in the closed-loop simulation below, not yet on the real robot.

### Closed-loop simulation of the full pipeline

To check the whole chain and not just the controller, [`sim_test/`](sim_test) runs the real nodes unchanged (pentagon commander, `real_time_distance`, CBF controller) against a simulated scene. A kinematic FR3 integrates the commanded velocities, and a synthetic depth image from the calibrated camera shows a floor, a wall and an obstacle about the size of an arm (r = 8 cm, 1.8 m tall). The obstacle steps in front of the pentagon at 15–25 s, stays until 45 s and leaves. The scene also records the **true** distance between the obstacle and the FR3 collision meshes.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/sim_closed_loop_dark.png">
  <img src="docs/media/sim_closed_loop_light.png" width="760" alt="Perceived and true robot-obstacle distance over time, with and without the CBF">
</picture>

| Obstacle in front (25–45 s) | perceived distance, min / mean | true distance, min / mean |
|---|---|---|
| without CBF | 0.117 / 0.203 m | 0.018 / 0.102 m |
| CBF, original scaling | 0.150 / 0.223 m | 0.039 / 0.130 m |
| CBF, fixed scaling | **0.174 / 0.229 m** | 0.031 / 0.120 m |

- **The controller does its job on what it sees.** With the fixed scaling, the perceived distance stays at the 0.20 m margin while the pentagon keeps running. Without the CBF it drops to 0.12 m.
- **The bottleneck is perception.** A single depth camera sees only the side of the obstacle facing it, while the side facing the robot is hidden. On average the perceived distance is **10 cm larger than the true one**, so a 0.20 m margin becomes roughly 0.10 m of real clearance. A real deployment needs a margin inflated by the expected obstacle size, or a second viewpoint (as in the multi-camera depth-space approach of Flacco and De Luca).

## My contribution

This was a two-person project with Daniele Petrini. I worked on:

- the **real-time distance node**: the first draft, the region-of-interest visualisation and an alternative way of computing the distance from the depth points;
- the **CBF controller**: I created the controller node, moved the QP from velocity to **acceleration level** for smoother avoidance, and adapted it to per-link distance messages;
- **hand-eye calibration** of the camera on the robot, and running the experiments, logging and plots;
- for this public version: the closed-loop tests, the constraint-scaling fix, a standalone message package and portable configuration.

<div align="center">
<img src="docs/media/fr3_setup.jpg" width="360" alt="The Franka Research 3 used in the experiments"/><br>
<sub>The Franka Research 3 used for the experiments.</sub>
</div>

## Repository layout

```
franka_experiments/      experiment nodes (Python)
  nodes/real_time_distance.py      depth image -> per-link distances (hrc_msgs/MultiDistance)
  nodes/cbf_avoidance_controller.py CBF-QP at acceleration level -> joint velocity command
  nodes/ee_pentagon_* / ee_circle_*  nominal end-effector trajectories
  nodes/handeye_calibration_node.py AprilTag hand-eye calibration
  launch/thales.launch.py          full experiment: robot, camera, distance, CBF, logging
  tests/                           unit tests for the CBF kinematics, constraints and QP
franka_rt_controllers/   real-time ros2_control controllers (C++): velocity blender, torque
franka_simulation/       MoveIt-based simulation and shared avoidance utilities
hrc_msgs/                distance messages (HumanRobotDistance, MultiDistance, ...)
sim_test/                closed-loop test scene: kinematic FR3 + synthetic depth + true distance
deps.repos               upstream franka_ros2, franka_description, libfranka (pinned)
Dockerfile, docker-compose.yml   full environment (ROS 2 Humble, RealSense, MoveIt, Pinocchio)
```

## Run it

With Docker (recommended):

```bash
git clone https://github.com/Federico010/fr3-cbf-collision-avoidance.git && cd fr3-cbf-collision-avoidance
docker compose up -d --build && docker exec -it franka_ros2 bash
# inside the container: the repository is /ros2_ws/src, upstream packages land in src/external
cd /ros2_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release && source install/setup.bash
ros2 launch franka_experiments thales.launch.py robot_ip:=<FR3 IP>
```

Without Docker, on Ubuntu 22.04 with ROS 2 Humble: clone the repository as `ros2_ws/src`, run `./install_dependencies.sh` (it installs [`apt-packages.txt`](apt-packages.txt), Pinocchio, [`requirements.txt`](requirements.txt) and the pinned upstream repositories), then build with colcon.

Unit tests: `cd franka_experiments && python3 -m pytest tests` (5 tests). The kinematics tests use the vendored `fr3.urdf` from `deps.repos`, or generate it with xacro from a sourced `franka_description`. In the Docker image, run them with `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`: its apt pytest 6 does not load the newer pip plugins. Closed-loop simulation without the robot: see [`sim_test/`](sim_test).

## Credits

**Federico Urbini** and Daniele Petrini, Sapienza University of Rome, in a project sponsored by Thales Alenia Space.

The project builds on the lab's FR3 experiment framework by Mattia Castelmare (trajectory commanders, real-time controllers, calibration pipeline, simulation and Docker setup), who also extended the distance and CBF nodes. It runs on top of [franka_ros2](https://github.com/frankarobotics/franka_ros2) by Franka Robotics (Apache-2.0).

> This is a curated public version of a private development branch, rebuilt as a readable history and matching the code used in the experiments of April 2026. The custom messages were moved from a modified `franka_msgs` into `hrc_msgs`, so upstream franka_ros2 is used unmodified.
