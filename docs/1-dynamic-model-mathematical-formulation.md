# 1. Dynamic Model & Mathematical Formulation

This chapter details the mathematical formulation of the Extended Kalman Filter (EKF) odometry estimator, covering the 6-state kinematic/inertial prediction model, the nonlinear single-track Pacejka lateral velocity model, and the adaptive measurement update.

---

## 1.1 State Vector and Reference Frames

The filter estimates the planar state of the vehicle at the Center of Gravity (CoG) using a 6-dimensional state vector:

```math
\mathbf{x}_k = \begin{bmatrix} x & y & \theta & v_x & v_y & b_\omega \end{bmatrix}^T \in \mathbb{R}^6
```

| Variable | Unit | Frame | Description |
| :--- | :---: | :---: | :--- |
| $x, y$ | $\text{m}$ | Global (`odom_frame_id`) | Planar position of the vehicle CoG |
| $\theta$ | $\text{rad}$ | Global (`odom_frame_id`) | Yaw angle, wrapped to $[-\pi, \pi]$ |
| $v_x, v_y$ | $\text{m/s}$ | Body (`base_frame_id`, CoG) | Longitudinal and lateral velocities in the vehicle frame |
| $b_\omega$ | $\text{rad/s}$ | Body (IMU) | Z-axis gyroscope bias |

The prediction step is driven by the CoG-mounted IMU input vector $\mathbf{u}_k = [a_x,\, a_y,\, \omega_z]^T$, where $a_x$ and $a_y$ are the measured body-frame linear accelerations and $\omega_z$ is the raw yaw rate.

---

## 1.2 Inertial Prediction Model (Time Update)

The bias-compensated yaw rate is defined as $\omega = \omega_z - b_\omega$. To minimize discretization error during cornering, planar position propagation uses **midpoint integration** of the yaw angle:

$$
\theta_{\text{mid}} = \theta_k + \frac{1}{2}\,\omega\,\Delta t
$$

The discrete-time state transition $\mathbf{x}_{k+1}^- = f(\mathbf{x}_k, \mathbf{u}_k, \Delta t)$ accounts for rigid-body centripetal/Coriolis coupling on the body velocities and models the gyroscope bias as a random walk:

```math
\begin{aligned}
x_{k+1} &= x_k + \big(v_x \cos\theta_{\text{mid}} - v_y \sin\theta_{\text{mid}}\big)\Delta t \\
y_{k+1} &= y_k + \big(v_x \sin\theta_{\text{mid}} + v_y \cos\theta_{\text{mid}}\big)\Delta t \\
\theta_{k+1} &= \mathrm{wrap}_{[-\pi,\pi]}\!\left(\theta_k + \omega\,\Delta t\right) \\
v_{x,k+1} &= v_{x,k} + \big(a_x + \omega v_y\big)\Delta t \\
v_{y,k+1} &= v_{y,k} + \big(a_y - \omega v_x\big)\Delta t \\
b_{\omega,k+1} &= b_{\omega,k}
\end{aligned}
```

### Linearization and State Jacobian $F_k$

Defining $f_{02} = (-v_x \sin\theta_{\text{mid}} - v_y \cos\theta_{\text{mid}})\Delta t$ and $f_{12} = (v_x \cos\theta_{\text{mid}} - v_y \sin\theta_{\text{mid}})\Delta t$, the state transition Jacobian $F_k = \left.\frac{\partial f}{\partial \mathbf{x}}\right|_{\hat{\mathbf{x}}_k, \mathbf{u}_k}$ is:

```math
F_k = \begin{bmatrix}
1 & 0 & f_{02} & \cos\theta_{\text{mid}}\,\Delta t & -\sin\theta_{\text{mid}}\,\Delta t & -\frac{\Delta t}{2} f_{02} \\
0 & 1 & f_{12} & \sin\theta_{\text{mid}}\,\Delta t & \cos\theta_{\text{mid}}\,\Delta t & -\frac{\Delta t}{2} f_{12} \\
0 & 0 & 1 & 0 & 0 & -\Delta t \\
0 & 0 & 0 & 1 & \omega\,\Delta t & -v_y\,\Delta t \\
0 & 0 & 0 & -\omega\,\Delta t & 1 & v_x\,\Delta t \\
0 & 0 & 0 & 0 & 0 & 1
\end{bmatrix}
```

The off-diagonal terms $F(2,5) = -\Delta t$, $F(3,5) = -v_y \Delta t$, and $F(4,5) = v_x \Delta t$ couple the gyroscope bias $b_\omega$ to the velocity dynamics, making $b_\omega$ observable whenever the vehicle is in motion ($v_x > 0$).

### Process Noise Discretization $Q_d$ and Initialization $P_0$

To ensure invariance with respect to IMU sampling frequency and $\Delta t$ jitter, the process noise matrix $Q_c = \mathrm{diag}(\sigma_x^2, \sigma_y^2, \sigma_\theta^2, \sigma_{v_x}^2, \sigma_{v_y}^2, \sigma_{b_\omega}^2)$ is parameterized as a continuous-time noise spectral density ($\text{unit}^2/\text{s}$) and discretized linearly with $\Delta t$:

$$
P_{k+1}^- = F_k P_k F_k^T + Q_c \cdot \Delta t
$$

The initial state covariance is set to:

$$
P_0 = \mathrm{diag}\!\left(10^{-6},\, 10^{-6},\, 10^{-6},\, 10^{-5},\, 10^{-5},\, 10^{-4}\right)
$$

Setting $P_0(5,5) = 10^{-4}\text{ rad}^2/\text{s}^2$ ($\sigma_{b_\omega,0} \approx 0.01\text{ rad/s}$) prevents early lateral model mismatches during the first corners from being absorbed into the bias state $\hat{b}_\omega$, eliminating startup transients on $v_y$.

---

## 1.3 Lateral Vehicle Dynamics Model (`VehicleDynamics`)

In the absence of a direct optical lateral velocity sensor (e.g., Correvit), a pseudo-measurement $v_{y,\text{meas}}$ is synthesized by combining a **nonlinear single-track Pacejka model** at medium-to-high speeds with a **pure kinematic Ackermann model** at low speeds.

### Rear Vertical Load and Lateral Force

Given the wheelbase $L = l_f + l_r$, the rear axle vertical load combines static weight distribution and aerodynamic downforce (assumed split 50/50 front-to-rear):

$$
F_{\text{downforce}} = \frac{1}{2}\,\rho\,A\,C_L\,v_x^2, \qquad F_{z,r} = m g \frac{l_f}{L} + \frac{1}{2}\,F_{\text{downforce}}
$$

with $\rho = 1.225\text{ kg/m}^3$ and $g = 9.81\text{ m/s}^2$. Under a quasi-steady-state yaw equilibrium assumption (neglecting $I_{zz}\dot{\omega}$), the required rear lateral tire force is:

$$
F_{y,r} = m a_y \frac{l_f}{L}
$$

### Nonlinear Pacejka Magic Formula Inversion

The peak lateral force available at the rear axle is estimated as $F_{y,r,\max} = \max(|D_{\text{lat}}|\,F_{z,r},\, 10.0\text{ N})$. Defining the normalized lateral force ratio and tire utilization factor $\eta$:

$$
r = \frac{F_{y,r}}{F_{y,r,\max}}, \qquad \eta = \min(|r|,\, 0.99)
$$

and clamping $r_c = \mathrm{clamp}(r, -0.95, 0.95)$ to prevent singularities near peak grip, the rear slip angle $\alpha_r$ is obtained via analytical inversion of the trigonometric Pacejka formula ($E = 0$):

$$
\alpha_r = -\frac{1}{|B_{\text{lat}}|} \tan\!\left(\frac{\arcsin(r_c)}{|C_{\text{lat}}|}\right)
$$

Unlike a linear cornering-stiffness approximation at $\alpha = 0$ ($C_{\alpha r} = |B_{\text{lat}} C_{\text{lat}} D_{\text{lat}} F_{z,r}|$), this nonlinear inversion captures progressive tire saturation above $0.7\,g$ of lateral acceleration. From the rear axle slip angle relation $\alpha_r \approx \frac{v_y - l_r \omega}{v_x}$, the dynamic lateral velocity is:

$$
v_{y,\text{dyn}} = \alpha_r\,v_x + l_r\,\omega_{\text{meas}}
$$

### Low-Speed Kinematic-to-Dynamic Blending

As $|v_x| \to 0$, the dynamic slip-angle relation becomes ill-conditioned and the vehicle follows pure Ackermann kinematics:

$$
v_{y,\text{kin}} = v_x\,\frac{l_r}{L}\,\tan(\delta_f)
$$

To avoid innovation step discontinuities during launch and braking to a stop, the two models are smoothly blended via a linear weight $\lambda(v_x) \in [0, 1]$ between $1.0\text{ m/s}$ and $2.5\text{ m/s}$:

$$
\lambda(v_x) = \mathrm{clamp}\!\left(\frac{|v_x| - 1.0}{2.5 - 1.0},\, 0,\, 1\right)
$$

$$
v_{y,\text{meas}} = (1 - \lambda)\,v_{y,\text{kin}} + \lambda\,v_{y,\text{dyn}}
$$

### Model Assumptions and Limitations

- **Quasi-steady yaw balance:** The yaw inertia term $I_{zz}\dot{\omega}$ is omitted from $F_{y,r}$. Transient discrepancies during rapid steering inputs are filtered out by weighting the IMU prediction higher than the lateral pseudo-measurement ($R_{v_y}$).
- **Longitudinal load transfer:** Dynamic rear unloading under heavy braking is not explicitly modeled in $F_{z,r}$; its impact is mitigated by the adaptive saturation inflation on $R_{v_y}$.
- **Curvature factor $E_{\text{lat}}$:** The closed-form inversion uses $B_{\text{lat}}, C_{\text{lat}}, D_{\text{lat}}$; deviations near the friction peak are handled by inflating $R_{v_y}$ as $\eta \to 1$.

---

## 1.4 Measurement Model, Jacobian $H_k$, and Adaptive Covariances

Longitudinal velocity is measured from the four wheel encoders ($\text{FL, FR, RL, RR}$):

$$
v_{\text{front}} = \frac{\mathrm{rpm}_{\text{FL}} + \mathrm{rpm}_{\text{FR}}}{2}\,k_{\text{rpm}}, \qquad v_{\text{rear}} = \frac{\mathrm{rpm}_{\text{RL}} + \mathrm{rpm}_{\text{RR}}}{2}\,k_{\text{rpm}}, \qquad v_{x,\text{meas}} = \frac{v_{\text{front}} + v_{\text{rear}}}{2}
$$

where $k_{\text{rpm}} = \frac{2\pi\,r_{\text{wheel}}}{60\,i_{\text{gear}}}$.

### Coherent Gyroscope Bias Handling in $h(\mathbf{x})$ and $H_k$

Because $v_{y,\text{dyn}}$ uses the raw gyroscope measurement $\omega_{\text{meas}} = \omega + b_\omega$, substituting into the blended lateral measurement yields an explicit dependence on the bias state $b_\omega$:

$$
v_{y,\text{meas}} = v_y + \lambda l_r b_\omega + \nu_y
$$

Accordingly, the measurement vector $\mathbf{z}_k$, expected measurement $h(\mathbf{x}_k^-)$, and measurement Jacobian $H_k = \frac{\partial h}{\partial \mathbf{x}}$ are:

```math
\mathbf{z}_k = \begin{bmatrix} v_{x,\text{meas}} \\ v_{y,\text{meas}} \end{bmatrix}, \qquad
h(\mathbf{x}_k^-) = \begin{bmatrix} v_x^- \\ v_y^- + \lambda l_r b_\omega^- \end{bmatrix}, \qquad
H_k = \begin{bmatrix} 0 & 0 & 0 & 1 & 0 & 0 \\ 0 & 0 & 0 & 0 & 1 & \lambda l_r \end{bmatrix}
```

When operating in pure kinematic mode (`use_dynamic_model = false`) or below $1.0\text{ m/s}$ ($\lambda = 0$), the $H(1,5)$ term vanishes smoothly.

### Adaptive Measurement Covariance $R_{\text{adap}}$

Starting from the nominal diagonal covariance $R = \mathrm{diag}(\sigma_{v_x,\text{enc}}^2,\, \sigma_{v_y,\text{kin}}^2)$, the measurement variances are adapted online to the vehicle's dynamic regime:

#### 1. Longitudinal Wheel Slip and Heavy Braking ($R_{0,0}$)

The speed discrepancy between the projected front axle and the rear axle is computed as:

```math
\Delta v_{\text{axle}} = \left|v_{\text{front}}\cos(\delta_f) - v_{\text{rear}}\right|
```

Using axle averages cancels out the natural left-to-right wheel speed difference caused by track width during cornering. Combined with an excess longitudinal acceleration term above $4.0\text{ m/s}^2$:

```math
R_{\text{adap}}(0,0) = R(0,0) + 0.5\,\Delta v_{\text{axle}}^2 + 5\cdot 10^{-4}\max\!\left(0,\, |a_x| - 4.0\right)^2
```

During wheelspin or threshold braking, $R_{\text{adap}}(0,0)$ inflates automatically, lowering the Kalman gain $K_{v_x}$ so that the slip-free, zero-lag IMU prediction dominates the transient.

---

## 1.5 Architectural Rationale: Inertial Prediction vs. Dynamic Prediction

A deliberate design choice of this estimator is to keep the **prediction step purely inertial (model-free)** while confining the single-track Pacejka tire model exclusively to the **measurement update** as a lateral velocity pseudo-measurement.

### Why Pacejka Is Not Used in Both Prediction and Correction

Using the same tire model in both the process model and the measurement model violates the EKF assumption that process noise ($\mathbf{w}_k$) and measurement noise ($\mathbf{v}_k$) are statistically independent. Under real-world tire temperature or grip variations, both prediction and pseudo-measurement would drift in the same direction, yielding artificially small innovations, covariance collapse, and silent state divergence. Moreover, lateral acceleration $a_y$ is physically an output of tire forces rather than an independent control input alongside steering angle $\delta_f$.

### Trade-Off Against Dynamic Prediction + IMU Correction

The theoretically valid alternative is to place the full single-track Pacejka dynamics in the prediction step (driven by $\delta_f$ and $a_x$, augmenting the state with $\omega$) and treat the IMU readings ($\omega_z, a_y$) as measurements in the update step. The trade-offs between the two architectures for a Formula Student vehicle are summarized below:

| Aspect | Inertial Prediction + Pacejka Correction *(Current)* | Dynamic Prediction + IMU Correction |
| :--- | :--- | :--- |
| **100 Hz prediction physics** | Model-free rigid-body kinematics (independent of grip $\mu$ and tire parameters) | Relies directly on $m$, $I_{zz}$, Pacejka coefficients, and road friction $\mu$ |
| **Yaw inertia transients ($I_{zz}\dot{\omega}$)** | Neglected in pseudo-measurement, attenuated via $R_{v_y}$ | Explicitly modeled (advantageous in rapid slaloms if model is exact) |
| **Pacejka evaluation** | Analytical inversion required (clamped near peak, $E = 0$) | Forward evaluation only (handles curvature $E$ and post-peak smoothly) |
| **Low-speed stability ($v_x \to 0$)** | Straightforward (linear blending $\lambda$ in update only) | Numerically stiff ($\alpha \propto 1/v_x$); requires RK4 or kinematic switching in prediction |
| **Track robustness (cold tires, variable $\mu$)** | **High:** parameter mismatch only affects a low-gain, saturation-gated correction | **Lower:** tire or steering mismatches corrupt the 100 Hz prediction loop directly |
| **Complexity & runtime** | Compact analytical Jacobians ($< 0.1\text{ ms}$) | Complex partial derivatives ($\partial F_y / \partial \mathbf{x}$); typically favors an UKF |

Because tire temperature, track surface grip, and load transfer vary significantly across Formula Student runs, anchoring the high-rate prediction purely to Newton-Euler kinematics and gating the Pacejka correction through the adaptive covariance $R_{\text{adap}}$ maximizes robustness and prevents filter divergence on the real vehicle.

> **Future Extension:** If higher lateral acceleration regimes ($> 1.5\,g$) require explicit modeling of $I_{zz}\dot{\omega}$ and post-peak tire behavior, the recommended upgrade path is an **Unscented Kalman Filter (UKF)** using forward dynamic prediction augmented with an online tire-road friction scaling state ($\mu$).

#### 2. Rear Tire Saturation ($R_{1,1}$)

As the tire approaches its friction limit ($\eta \to 1$), the slope $dF_y/d\alpha \to 0$ and the inverted slip angle becomes highly sensitive to $a_y$ noise. The lateral variance is scaled by:

```math
R_{\text{adap}}(1,1) = R(1,1)\left(1 + \frac{3\,\eta^4}{\max(1 - \eta^2,\, 0.05)}\right)
```

This factor remains close to $1.0\times$ to $1.25\times$ under moderate cornering and rises up to $\sim 26\times$ at the friction limit ($\eta = 0.95$). When `use_dynamic_model = false`, a geometric slip penalty $R_{\text{adap}}(1,1) = R(1,1) + 0.5\,(v_{x,\text{meas}}\tan\delta_f)^2$ is applied instead.

### State and Covariance Update (Joseph Form)

```math
\begin{aligned}
\mathbf{y}_k &= \mathbf{z}_k - h(\mathbf{x}_k^-), & S_k &= H_k P_k^- H_k^T + R_{\text{adap}}, & K_k &= P_k^- H_k^T S_k^{-1} \\
\mathbf{x}_k &= \mathbf{x}_k^- + K_k \mathbf{y}_k, & P_k &= (I - K_k H_k)P_k^-(I - K_k H_k)^T + K_k R_{\text{adap}} K_k^T
\end{aligned}
```

The **Joseph Form** covariance update guarantees numerical symmetry and positive semi-definiteness of $P_k$ even under large adaptive variations in $R_{\text{adap}}$.

---

[<- Previous: Installation Prerequisites](0-installation-prerequisites.md) | [Next: Software Implementation ->](2-software-implementation.md) | [Back to Index](index.md)
