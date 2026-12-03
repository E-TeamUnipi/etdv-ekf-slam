## E-Team Squadra Corse: EKF Odometry Node Documentation (2026/27)

Authors:
- [Giulio Ferrulli](https://github.com/GiulioFerr01), <g.ferrulli@student.unipi.it>

This documentation provides an in-depth overview of the Extended Kalman Filter (EKF) based Odometry node. The node estimates the vehicle's planar pose, longitudinal and lateral velocities, and gyroscope bias in real time by fusing IMU, wheel encoder, and steering measurements with a nonlinear single-track Pacejka tire model and adaptive measurement covariances. Designed to handle the nonlinear dynamics of a Formula Student racecar, it operates as a high-frequency, low-latency state estimation frontend suitable for real-world deployment and downstream Graph SLAM integration.

# Index
0. [Installation Prerequisites](0-installation-prerequisites.md)
1. [Dynamic Model & Mathematical Formulation](1-dynamic-model-and-mathematical-formulation.md)
2. [Software Implementation](2-software-implementation.md)
3. [Tests & Results](3-tests-and-results.md)

