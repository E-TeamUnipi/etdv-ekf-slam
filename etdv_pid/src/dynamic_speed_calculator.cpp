#include "dynamic_speed_calculator.hpp"
#include <cmath>
#include <algorithm>

dynamic_speed_calculator::dynamic_speed_calculator(double tau, double mu, double k_lat, double vmax, double vmin, double dt)
    : v_setpoint_filtered_(0.0),
      tau_(tau),
      mu_(mu),
      g_(9.81),
      safety_factor_(k_lat),
      max_v_(vmax),
      min_v_(vmin),
      dt_(dt)
{
}
dynamic_speed_calculator::~dynamic_speed_calculator()
{
}

dynamic_speed_calculator::dynamic_speed_calculator()
    : v_setpoint_filtered_(0.0),
      tau_(0.5),
      mu_(1.6),
      g_(9.81),
      safety_factor_(0.5),
      max_v_(8.5),
      min_v_(2.5),
      dt_(0.01)
{
}

// double dynamic_speed_calculator::get_setpoint_speed_from_curvature(double curvature)
// {
//     // Setpoint speed dynamically computed based on physics
//     double v_target = this->max_v_;
//     curvature = std::abs(curvature);

//     if (curvature > 1e-4)
//     {
//         v_target = safety_factor_ * std::sqrt((mu_ * g_) / curvature);
//     }

//     v_target = std::clamp(v_target, min_v_, max_v_);

//     double alpha = dt_ / tau_;
//     // double alpha = 1 - exp(-dt_/tau_);
//     //  v_setpoint_filtered_(t) = (1.0 - alpha) * v_setpoint_filtered_(t-1) + alpha * v_target
//     v_setpoint_filtered_ = ((1.0 - alpha) * v_setpoint_filtered_) + (alpha * v_target);

//     return v_setpoint_filtered_;
// }

double dynamic_speed_calculator::get_dynamic_setpoint_speed(double curvature)
{

    // Setpoint speed dynamically computed using an empirical k_factor
    double k_factor = 8.5;

    double dynamic_target_speed = max_v_ / (1.0 + k_factor * std::abs(curvature));

    double clamped_dynamic_target_speed = std::clamp(dynamic_target_speed, min_v_, max_v_);

    return clamped_dynamic_target_speed;
}

double dynamic_speed_calculator::get_setpoint_speed_from_curvature(double curvature)
{

    // formulation for max speed given curvature is a*x^(b)
    const double a = 2.417;
    const double b = -0.65;

    double dynamic_target_speed = 0.0;
    double abs_curvature = std::abs(curvature);

    //protection for 0 like curvature
    if (abs_curvature < 0.01)
    {
        dynamic_target_speed = max_v_;
    }

    else
    {
        //speed target based on vehicle dynamics data
        double theoretical_limit = a * std::pow(abs_curvature, b);

        dynamic_target_speed = std::min(theoretical_limit, max_v_) * safety_factor_;
    }

    // Assicurati di non scendere mai sotto la velocità minima
    dynamic_target_speed = std::max(dynamic_target_speed, min_v_);

    return dynamic_target_speed;
}
