# etdv_ekf_slam — Season 2025/26

## Package Overview

The `etdv_ekf_slam` package is a core component of the E-Team Squadra Corse autonomous navigation pipeline. Its primary objective is to provide a high-frequency, low-latency **Extended Kalman Filter (EKF) Odometry** frontend tailored for the nonlinear dynamics of a Formula Student racecar.

Developed within the `pacsim_ws` workspace, the node fuses CoG-mounted IMU data, four-wheel encoder speeds, and steering angle measurements to estimate the 6-state planar vehicle state $[x, y, \theta, v_x, v_y, b_\omega]^T$ in real time. It is designed to feed both downstream control algorithms and a global **Graph SLAM** backend with accurate velocity estimates and full 6×6 pose/twist covariances.

## Key Features

* **Asynchronous Decoupled Architecture:** Separates high-rate IMU inertial prediction (`predict`) from encoder-triggered measurement updates (`correctVelocity`) to eliminate Zero-Order Hold lag during braking and acceleration transients.
* **Nonlinear Single-Track Pacejka Model:** Synthesizes lateral velocity ($v_y$) via analytical nonlinear Pacejka inversion with aerodynamic downforce, smoothly blended with an Ackermann kinematic model at low speeds ($1.0\text{–}2.5\text{ m/s}$).
* **Adaptive Measurement Covariances ($R_{\text{adap}}$):** Dynamically inflates longitudinal variance under wheel slip or heavy braking (axle-difference & $|a_x|$ detection) and lateral variance near rear-tire saturation.
* **Numerically Robust EKF Core:** Implements midpoint yaw integration, continuous-time process noise discretization ($Q_c \cdot \Delta t$), coherent gyroscope bias ($b_\omega$) observability, and Joseph Form covariance updates.
* **Track-Ready ROS 2 Interface:** Fully parameterized via YAML (vehicle dynamics, drivetrain/steering ratios, frame IDs, TF/path/debug toggles) with no hardcoded `use_sim_time` overrides.

## Quick Build

```bash
cd ~/pacsim_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --packages-select etdv_ekf_slam --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Documentation

For installation prerequisites, the full mathematical formulation, software architecture, and PacSim benchmark results, check the documentation [here](docs/index.md).