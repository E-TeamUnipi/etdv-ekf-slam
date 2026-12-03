# 0. Installation Prerequisites

This section outlines the system requirements, ROS 2 dependencies, and build instructions needed to compile and run the **EKF Odometry** node (`etdv_ekf_slam`) within the `pacsim_ws` workspace.

---

## 0.1 System & Software Dependencies

Ensure the following tools and libraries are installed before building:

* **ROS 2:** Humble or Iron (including `rclcpp`, `nav_msgs`, `sensor_msgs`, `geometry_msgs`, `std_msgs`, and `tf2_ros`).
* **Eigen3:** Required for fixed-size dense matrix algebra and Joseph Form covariance updates.
* **C++17 (or higher):** Required for standard library features (`std::clamp`, `std::chrono`, mutex synchronization).
* **Colcon:** Standard ROS 2 build tool.
* **PacSim Messages (`pacsim`):** Required for custom wheel speed (`pacsim/msg/Wheels`) and steering (`pacsim/msg/StampedScalar`) interfaces.

---

## 0.2 Building the Package

Source your ROS 2 installation and workspace, then build the package in **Release** mode. Compiling with `-DCMAKE_BUILD_TYPE=Release` is strongly recommended to enable Eigen SIMD vectorization and keep IMU prediction latency below $0.1\text{ ms}$:

```bash
cd ~/pacsim_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --packages-select etdv_ekf_slam --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

---

## 0.3 Running the Node

Since `use_sim_time` is not hardcoded in the C++ source, pass it explicitly via the launch file or command line depending on the target environment:

* **Simulation (PacSim):** Pass `use_sim_time:=true` along with the PacSim YAML configuration.
* **Real Vehicle:** Pass `use_sim_time:=false` and set `publish_tf`, `publish_path`, and `enable_gt_debug` to `false` in the track YAML file.

---

[Next: Dynamic Model & Mathematical Formulation ->](1-dynamic-model-and-mathematical-formulation.md)