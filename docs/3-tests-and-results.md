# 3. Tests & Results

This chapter summarizes the incremental validation of the EKF Odometry node in the **PacSim** simulation environment and benchmarks its velocity estimation accuracy against the team's **Graph SLAM** baseline.

---

## 3.1 Validation Methodology

* **Reference Ground Truth:** `/pacsim/velocity` (`TwistWithCovarianceStamped`), interpolated onto `/ekf/odometry` timestamps over the common active track window (~75–95 s per run, $v_x \le 12.2\text{ m/s}$, $|v_y| \le 1.25\text{ m/s}$).
* **Baseline Comparison:** The EKF runs (driven by a PID controller with sharp lateral transients: median $|dv_y/dt| = 0.82\text{ m/s}^2$, 95th percentile $= 5.93\text{ m/s}^2$, 95th percentile $|\beta| = 9.56^\circ$) are compared against the Graph SLAM baseline (driven by MPC, with 95th percentile $|dv_y/dt| = 2.78\text{ m/s}^2$ and 95th percentile $|\beta| = 9.54^\circ$). For a fair comparison, a single ground-truth glitch at $t = 10.952\text{ s}$ in the Graph SLAM dataset is excluded from the reference metrics.
* **Key Metrics:** Root Mean Square Error (RMSE) on $v_x$, $v_y$, and 2D velocity norm $\|e\|_2 = \sqrt{e_x^2 + e_y^2}$, 95th percentile absolute error, maximum peak error, and cross-correlation lag.

---

## 3.2 Incremental Tuning Progression

Each architectural and mathematical improvement was validated sequentially on the same PacSim track:

| Version | Key Changes Introduced | RMSE $v_x$ | RMSE $v_y$ | RMSE 2D | Max $\|e_x\|$ / $\|e_y\|$ | 2D vs. Graph SLAM |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Graph SLAM** *(ref.)* | Baseline reference (no GT glitch) | $0.0591\text{ m/s}$ | $0.0578\text{ m/s}$ | $0.0827\text{ m/s}$ | $0.299$ / $0.235\text{ m/s}$ | — |
| **EKF v1** | Original baseline (synchronous, fixed $Q$) | $0.0696\text{ m/s}$ | $0.0508\text{ m/s}$ | $0.0861\text{ m/s}$ | $0.410$ / $0.208\text{ m/s}$ | $+4.1\%$ |
| **EKF v2** *(Step 1)* | Asynchronous `predict`/`correct` decoupling | $0.0420\text{ m/s}$ | $0.0443\text{ m/s}$ | $0.0611\text{ m/s}$ | $0.339$ / $0.184\text{ m/s}$ | $-26.2\%$ |
| **EKF v3** *(Step 2)* | $Q_c \cdot \Delta t$ scaling + $b_\omega$ in $h(\mathbf{x}), H$ | $0.0343\text{ m/s}$ | $0.0430\text{ m/s}$ | $0.0551\text{ m/s}$ | $0.221$ / $0.205\text{ m/s}$ | $-33.4\%$ |
| **EKF v6** *(Step 3, `0.20`)* | $P_0(5,5)=10^{-4}$, Pacejka inv., $R_{\text{adap}}$, Release | **$0.0272\text{ m/s}$** | **$0.0391\text{ m/s}$** | **$0.0476\text{ m/s}$** | **$0.211$** / $0.136\text{ m/s}$ | **$-42.4\%$** |
| **EKF v8** *(Step 3, `0.25`)* | Final track-ready tuning (`kinematic_noise_vy: 0.25`) | $0.0293\text{ m/s}$ | $0.0410\text{ m/s}$ | $0.0504\text{ m/s}$ | $0.255$ / **$0.129\text{ m/s}$** | **$-39.1\%$** |

---

## 3.3 Detailed Analysis of Key Improvements

### Longitudinal Velocity ($v_x$)
* **Zero-Order Hold elimination (Step 1) & $Q_c \cdot \Delta t$ scaling (Step 2):** Decoupling `wheelsCallback` from `imuCallback` and scaling process noise with $\Delta t$ cut $v_x$ RMSE by more than half ($0.0696 \to 0.0343\text{ m/s}$) and reduced longitudinal lag from $\sim 20\text{ ms}$ to $9\text{ ms}$.
* **Adaptive $R_{v_x}$ & Release build (Step 3):** Adding axle-difference slip detection and $|a_x| > 4.0\text{ m/s}^2$ inflation brought $v_x$ RMSE down to **$0.0272\text{–}0.0293\text{ m/s}$** (NRMSE $\approx 0.37\%$, **$-50.4\%$ to $-54.1\%$** vs. Graph SLAM), with a 95th percentile error of **$0.054\text{ m/s}$** and residual lag reduced to **$2\text{ ms}$**.

### Lateral Velocity ($v_y$) & Parameter Trade-Off
* **Elimination of startup bias transient:** Lowering $P_0(5,5)$ from $0.05$ to $10^{-4}$ removed the initial 30-second convergence transient observed in `v3` ($0.0601\text{ m/s}$ RMSE in $t < 40\text{ s}$), bringing startup accuracy immediately in line with steady-state performance.
* **Bias tracking & `kinematic_noise_vy` ablation (`0.20` vs. `0.25` vs. `0.50`):** Increasing `process_noise_omega` from $10^{-4}$ to $0.002$ unlocked online gyroscope bias tracking (reducing the slow mode time constant from $\sim 28\text{ s}$ to $\sim 3.3\text{ s}$). Comparing `kinematic_noise_vy`:
  * `0.20` (`v6`): Best raw simulation RMSE ($v_y = 0.0391\text{ m/s}$, 2D $= 0.0476\text{ m/s}$).
  * `0.25` (`v8`): Virtually identical accuracy ($v_y = 0.0410\text{ m/s}$, 2D $= 0.0504\text{ m/s}$) with the lowest peak lateral error (**$0.129\text{ m/s}$**, **$-44.8\%$** vs. Graph SLAM) and balanced straight-line vs. cornering error ($0.0404$ vs. $0.0408\text{ m/s}$).
  * `0.50` (`v7`): Increases $v_y$ RMSE to $0.0438\text{ m/s}$ due to slower drift correction in long corners, while reducing pose/yaw coupling.

Since global pose $(x, y, \theta)$ is corrected downstream by Graph SLAM, **`kinematic_noise_vy: 0.25`** is frozen as the default track configuration: it delivers a **$-39.1\%$** 2D RMSE reduction over Graph SLAM while retaining conservative safety margin against real-world Pacejka parameter mismatch.

---

## 3.4 Next Validation Step

The current dataset validates the estimator up to $12.2\text{ m/s}$ under aggressive lateral transients. Before full-speed track deployment, the node should be executed in *shadow mode* alongside the MPC controller in PacSim (covering the $12\text{–}20\text{ m/s}$ regime) to verify the nonlinear Pacejka inversion and adaptive $R_{v_x}/R_{v_y}$ gains under sustained high-speed downforce and threshold braking.

[Back to index ->](index.md)