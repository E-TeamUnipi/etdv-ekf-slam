# 2. Software Implementation

This chapter describes the C++ software architecture, the asynchronous ROS 2 callback design, the topic/TF interface, and the YAML parameter configuration for simulation and real-world track deployment.

---

## 2.1 Modular Code Structure

The package strictly decouples the mathematical estimation core from the ROS 2 middleware to maximize portability, testability, and maintainability:

| File | Dependencies | Responsibility |
| :--- | :--- | :--- |
| `VehicleDynamics.h/.cpp` | C++ STL (`<cmath>`, `<algorithm>`) | Vertical load & downforce, blending weight $\lambda(v_x)$, nonlinear Pacejka inversion, tire utilization $\eta$ |
| `EKF_Pose.h/.cpp` | Eigen3, `VehicleDynamics` | State $\mathbf{x}$ and covariance $P$ storage, `predict()` with $Q_c \Delta t$, `correctVelocity()` with $R_{\text{adap}}$ and Joseph Form |
| `ekf_node.cpp` | `rclcpp`, `nav_msgs`, `sensor_msgs`, `tf2_ros`, `pacsim` | ROS 2 wrapper (`EKFPoseNode`), asynchronous callbacks, parameter loading, `Odometry`/TF/diagnostics publishing |

---

## 2.2 Asynchronous Decoupled Architecture

A common pitfall in multi-rate state estimators is executing both prediction and correction inside the high-rate IMU callback using a cached wheel speed value (*Zero-Order Hold*). This repeatedly fuses stale encoder data, introducing systematic lag during acceleration/braking transients and artificially collapsing the state covariance $P$.

In `EKFPoseNode`, prediction and correction are **fully decoupled**:

* **`imuCallback` (~100 Hz):** Performs exclusively `ekf_->predict(ax, ay, gyro_z, dt)`, caches `(last_ax_, last_ay_, last_gyro_z_)`, measures execution time onto `/ekf/imu_latency_ms`, and immediately publishes `/ekf/odometry` (and TF if enabled).
* **`wheelsCallback`:** Converts the four wheel RPM readings into $v_{\text{front}}$, $v_{\text{rear}}$, $v_{x,\text{meas}}$, and $\Delta v_{\text{axle}}$, then invokes `ekf_->correctVelocity(...)` **exactly once per incoming wheel message**.
* **`steeringCallback`:** Converts the steering wheel angle into the average front wheel angle $\delta_f = s_{\text{steer}} \cdot \delta_{\text{wheel}} \cdot \frac{r_{\text{in}} + r_{\text{out}}}{2}$.

### Thread Safety, Startup Gating, and Timing Guards

* **Mutex protection:** All reads/writes to `ekf_`, cached sensor values, and initialization flags are protected by `std::mutex ekf_mutex_`, including the path timer (`publishPath`) and the ground-truth debug callback (`velCallback`).
* **Startup gating:** `correctVelocity()` is only executed once `!first_odom_ && has_imu_ && has_steering_`, preventing uninitialized zeros from corrupting the filter at node startup.
* **$\Delta t$ guards (computed from `msg->header.stamp`):**
  * $\Delta t < -0.1\text{ s}$: Detects simulation restarts or rosbag loops, logs a warning, and resets `last_update_time_`.
  * $\Delta t \le 0.0\text{ s}$: Silently discards duplicate or out-of-order packets.
  * $\Delta t > 0.2\text{ s}$: Skips the prediction step and resets `last_update_time_` to prevent explosive integration across communication dropouts.

---

## 2.3 ROS 2 Node Interface

### Topics and Transforms

| Direction | Topic | Message Type | Operational Notes |
| :--- | :--- | :--- | :--- |
| **Sub** | `/pacsim/imu/cog_imu` | `sensor_msgs/msg/Imu` | Triggers `predict()` and odometry publication |
| **Sub** | `/pacsim/wheelspeeds` | `pacsim/msg/Wheels` | Triggers `correctVelocity()` |
| **Sub** | `/pacsim/steeringFront` | `pacsim/msg/StampedScalar` | Steering wheel angle for $\delta_f$ and $\cos\delta_f$ projection |
| **Sub** *(opt)* | `/pacsim/velocity` | `geometry_msgs/msg/TwistWithCovarianceStamped` | Subscribed only when `enable_gt_debug: true` |
| **Pub** | `/ekf/odometry` | `nav_msgs/msg/Odometry` | Full 6-DOF pose/twist + 6×6 covariances |
| **Pub** | `/ekf/bias_omega` | `std_msgs/msg/Float64` | Online monitoring of estimated gyroscope bias $\hat{b}_\omega$ |
| **Pub** | `/ekf/imu_latency_ms` | `std_msgs/msg/Float64` | Computation time of `predict()` in milliseconds |
| **Pub** *(opt)* | `/ekf/trajectory` | `nav_msgs/msg/Path` | Throttled to 2 Hz / max 500 poses (`publish_path: true`) |
| **Pub** *(opt)* | `/ekf/error_{vx,vy,omega}` | `std_msgs/msg/Float64` | Absolute errors vs. GT (`enable_gt_debug: true`) |
| **TF** *(opt)* | `odom_frame_id` $\to$ `tf_child_frame_id` | `tf2_ros/TransformBroadcaster` | Set `publish_tf: false` when Graph SLAM owns the main TF |

### Covariance Mapping in `nav_msgs/Odometry`

Both 6×6 row-major covariance arrays are explicitly zero-initialized before population:

* **`pose.covariance`:** Maps $(x, y, \theta)$ from $P_{0..2, 0..2}$ to indices `0, 1, 5, 6, 7, 11, 30, 31, 35`.
* **`twist.covariance`:** Maps $(v_x, v_y, \omega)$ with cross-covariance and yaw-rate uncertainty:
  * `twist.covariance[0]` $= P(3,3)$ ($\sigma_{v_x}^2$), `twist.covariance[7]` $= P(4,4)$ ($\sigma_{v_y}^2$)
  * `twist.covariance[1]` $=$ `twist.covariance[6]` $= P(3,4)$
  * `twist.covariance[35]` $= P(5,5) + \sigma_{\text{gyro}}^2$ (total variance of $\omega = \omega_z - \hat{b}_\omega$, critical for downstream Graph SLAM factor weighting)

---

## 2.4 Configuration and Deployment

All noise parameters, vehicle/tire constants, drivetrain/steering ratios, frame IDs, and debug toggles are externalized under the `/ekf_node` YAML namespace. The `main()` function does **not** hardcode `use_sim_time`; clock selection is controlled solely via the launch file (`{'use_sim_time': True}` in PacSim, `False` on the racecar).

### Validated YAML Configuration

```yaml
/ekf_node:
  ros__parameters:
    use_dynamic_model: true

    # Continuous-time process noise Q_c (sigma / sqrt(s))
    process_noise_x: 0.0
    process_noise_y: 0.0
    process_noise_yaw: 0.05
    process_noise_v: 0.05
    process_noise_vy: 0.05
    process_noise_omega: 0.002

    # Discrete measurement noise R
    encoder_noise_vx: 0.02
    kinematic_noise_vy: 0.25
    gyro_noise_std: 0.005

    # Vehicle & Pacejka tire parameters (PacSim)
    mass: 230.0
    Izz: 150.0
    lf: 0.69
    lr: 0.84
    cla: 4.2
    aero_area: 1.0
    Blat: 10.0
    Clat: -1.39
    Dlat: 1.6
    Elat: 1.0

    # Drivetrain & steering kinematics
    wheel_radius: 0.254
    gear_ratio: 3.0
    steering_inner_ratio: 0.255625
    steering_outer_ratio: 0.20375
    invert_steering: true

    # Frames, TF & diagnostics (set all booleans to false on the real car)
    odom_frame_id: "map"
    base_frame_id: "cog"
    tf_child_frame_id: "ekf_cog"
    publish_tf: true
    publish_path: true
    path_publish_period_s: 0.5
    max_path_length: 500
    enable_gt_debug: true
```

### Build Command

Always build the package in **Release** mode to enable compiler optimizations and Eigen vectorization, keeping IMU callback latency well below $0.1\text{ ms}$:

```bash
colcon build --packages-select etdv_ekf_slam --cmake-args -DCMAKE_BUILD_TYPE=Release
```

[Next: Tests and Results ->](3-tests-and-results.md)

[Back to index ->](index.md)