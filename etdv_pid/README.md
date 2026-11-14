# etdv_pid

ROS 2 PID controller package for PACSim. The node builds a centerline from track landmarks, converts the vehicle pose to Frenet coordinates, and applies a two-layer lateral PID plus a longitudinal PID with a physics-based speed setpoint.

**Architecture**

1. **Track acquisition**: subscribes to `/pacsim/track/landmarks`, builds the centerline via `Utils::generateCenterline`, initializes `Frenet::FrenetPath`, and constructs `lateral_controller`, `PID_longitudinal`, and `dynamic_speed_calculator`.
1. **State acquisition**: subscribes to `/pacsim/velocity`, reads TF `map -> car`, and converts to Frenet `(s, d, theta_e, curvature)` via `FrenetPath::cartesianToFrenet`.
1. **Control loop** (runs at `control_rate`):
   - **Lateral**: compute steering wheel angle from `d`, `theta_e`, and `curvature`, then divide by `outer_steering_ratio` to match the simulator’s steering input.
   - **Longitudinal**: compute curvature-based target speed, run PID on speed error, and convert the normalized output to wheel torques.
   - Publishes `/pacsim/steering_setpoint` and `/pacsim/torques_max`.
   - Safety: triggers `emergency_stop` and publishes zero controls if `|d|` exceeds `max_lateral_error`.

**Lateral Controller Details**

The lateral controller is a two-layer PID with feedforward. The two PID blocks are independent and operate on different Frenet errors:

1. **Inputs**:
   - `d` = lateral deviation from the centerline.
   - `theta_e` = heading error w.r.t. the path tangent.
   - `curvature` = path curvature at the current `s`.

1. **PID on lateral deviation** (`PID_lateral` in `src/PID_lateral.cpp`):
   - `e_d = -d`
   - `u_d = kp_d * e_d + ki_d * ∑(e_d * dt) + kd_d * (e_d - e_d_prev) / (dt + delta_dt)`
   - `delta_dt = 0.015` is a fixed stabilizer used in the derivative term.

1. **PID on heading error** (`PID_steering` in `src/PID_steering.cpp`):
   - `e_theta = -theta_e`
   - `u_theta = kp_theta * e_theta + ki_theta * ∑(e_theta * dt) + kd_theta * (e_theta - e_theta_prev) / (dt + delta_dt)`
   - Uses the same `delta_dt = 0.015`.

1. **Weighted sum**:
   - `u_pid = k_lateral * u_d + k_steering * u_theta`
   - `k_steering = 1 - k_lateral`

1. **Feedforward** (simplified Ackermann):
   - `delta_ff = atan(L * curvature)` with `L = 1.53`

1. **Clamp and output**:
   - `delta = clamp(u_pid + delta_ff, lat_min_actuation, lat_max_actuation)`
   - Steering command published is `delta / outer_steering_ratio`.

Notes:
- `dynamic_gain_tuner()` exists in `lateral_controller` for adapting `k_lateral` based on speed/curvature, but it is not called in the current node.
- Lateral PIDs do not implement anti-windup in this package.

**Lateral Control Formulation**

The lateral controller is a weighted sum of two PID controllers plus an Ackermann-style feedforward:

1. **PID on lateral deviation** (`d`):
   - `u_d = PID_d(-d)`

1. **PID on heading error** (`theta_e`):
   - `u_theta = PID_theta(-theta_e)`

1. **Weighted sum**:
   - `u_pid = k_lateral * u_d + k_steering * u_theta`
   - `k_steering = 1 - k_lateral`

1. **Feedforward (simplified Ackermann)**:
   - `delta_ff = atan(L * curvature)` with `L = 1.53`

1. **Total steering command**:
   - `delta = clamp(u_pid + delta_ff, min_actuation, max_actuation)`

Each PID uses a standard discrete formulation:

```
e = input_error
P = kp * e
I = ki * ∑(e * dt)
D = kd * (e - e_prev) / (dt + delta_dt)
u = P + I + D
```

`delta_dt` is a small hardcoded stabilizer (0.015 in lateral/steering) to avoid derivative blow-up on abrupt changes.

**Longitudinal Control Formulation**

1. **Speed estimate**: `v = sqrt(vx^2 + vy^2)`.
1. **Speed setpoint (curvature-based)**:
   - If `|curvature| > 1e-4`: `v_target = safety_factor * sqrt((mu * g) / |curvature|)`.
   - Else: `v_target = max_v`.
   - Clamp: `v_target = clamp(v_target, min_v, max_v)`.
   - Filter: `alpha = 1 - exp(-dt / tau)` and `v_set = (1 - alpha) * v_set_prev + alpha * v_target`.
1. **PID on speed error**:
   - `e_v = v_set - v`.
   - `u = kp * e_v + ki * ∑(e_v * dt) + kd * (e_v - e_v_prev) / (dt + delta_dt)`.
   - `delta_dt = 0.01`.
   - Clamp: `u = clamp(u, lon_min_actuation, lon_max_actuation)`.
1. **Anti-windup (longitudinal only)**:
   - If the output is saturated, the integrator is not updated.
   - If `e_v` changes sign and `|e_v| > windup_threshold`, the integral accumulator is halved.

**Longitudinal Controller Details**

1. **Inputs**:
   - `v_x`, `v_y` from `/pacsim/velocity`.
   - `curvature` from `FrenetPath::cartesianToFrenet`.

1. **Setpoint generation** (`dynamic_speed_calculator` in `src/dynamic_speed_calculator.cpp`):
   - Uses `mu`, `g`, and a safety factor to compute a curvature-limited speed.
   - Applies clamping to `[dyn_speed_min_v, dyn_speed_max_v]`.
   - Applies a first-order low-pass filter with time constant `dyn_speed_tau`.

1. **PID control** (`PID_longitudinal` in `src/PID_longitudinal.cpp`):
   - Computes speed error on the magnitude `sqrt(vx^2 + vy^2)`.
   - Uses a fixed `delta_dt = 0.01` in the derivative denominator.
   - Outputs a normalized acceleration command in `[lon_min_actuation, lon_max_actuation]`.
   - Applies anti-windup via saturation gating and sign-change reset.

1. **Torque mapping** (`PIDPacsimNode::publishControls`):
   - If `u > 0`: rear-wheel drive acceleration with `torque = u * max_torque_per_wheel` on `rl` and `rr`.
   - If `u <= 0`: 4-wheel braking with a 60/40 front/rear bias using an extra braking gain of `7.5`.

**Key Parameters**

- Control rate: `control_rate` (Hz), used to set `control_dt`.
- Lateral gains: `lat_d_kp`, `lat_d_ki`, `lat_d_kd`, `lat_theta_kp`, `lat_theta_ki`, `lat_theta_kd`, `lat_k_lat`, `lat_min_actuation`, `lat_max_actuation`.
- Longitudinal gains: `lon_kp`, `lon_ki`, `lon_kd`, `lon_min_actuation`, `lon_max_actuation`.
- Dynamic speed: `dyn_speed_tau`, `dyn_speed_mu`, `dyn_speed_safety_factor`, `dyn_speed_max_v`, `dyn_speed_min_v`.
- Safety: `max_lateral_error`, `emergency_stop`.

**Code Pointers**

- Node orchestration: `src/PID_pacsimNode.cpp`
- Lateral controller: `include/lateral_controller.hpp`, `src/lateral_controller.cpp`
- PID blocks: `src/PID_lateral.cpp`, `src/PID_steering.cpp`, `src/PID_longitudinal.cpp`
- Dynamic speed setpoint: `src/dynamic_speed_calculator.cpp`
