#include "lateral_controller.hpp"
#include <casadi/casadi.hpp>
#include <cmath>
lateral_controller::lateral_controller(PID_lateral lat, PID_steering steer, double k_lat, double k_steer, double min_actuation, double max_actuation)
    : lat_PID(lat), steer_PID(steer), k_lateral_(k_lat), k_steering_(k_steer), min_actuator_input_(min_actuation), max_actuator_input_(max_actuation) {}

lateral_controller::lateral_controller(double lat_kp, double lat_ki, double lat_kd, double steer_kp, double steer_ki, double steer_kd, double dt, double k_lat, double k_steer, double min_actuation, double max_actuation, double steer_ratio)
    : lat_PID(lat_kp, lat_ki, lat_kd, dt), steer_PID(steer_kp, steer_ki, steer_kd, dt), k_lateral_(k_lat), k_steering_(k_steer), min_actuator_input_(min_actuation), max_actuator_input_(max_actuation), steering_ratio(steer_ratio) {}

lateral_controller::lateral_controller(double lat_kp, double lat_ki, double lat_kd, double steer_kp, double steer_ki, double steer_kd, double dt, double k_lat, double k_steer, double min_actuation, double max_actuation, double min_curvature, double max_curvature, double min_speed, double max_speed, double min_k_lateral, double max_k_lateral, double steer_ratio)
    : lat_PID(lat_kp, lat_ki, lat_kd, dt), steer_PID(steer_kp, steer_ki, steer_kd, dt), k_lateral_(k_lat), k_steering_(k_steer), min_actuator_input_(min_actuation), max_actuator_input_(max_actuation), min_curvature_(min_curvature), max_curvature_(max_curvature), min_speed_(min_speed), max_speed_(max_speed), min_k_lateral_(min_k_lateral), max_k_lateral_(max_k_lateral), steering_ratio(steer_ratio) {}

lateral_controller::~lateral_controller() {}

double lateral_controller::compute_control(double d, double theta_e, double curvature, double vx)
{
    double lateral_term = lat_PID.compute_actuator_input(-d);
    double steering_term = steer_PID.compute_actuator_input(-theta_e);
    // actuation is the result of a weighted sum of 2 terms, one from lateral deviation, the other one from heading error
    double feedback = (k_lateral_ * lateral_term) + (k_steering_ * steering_term);
        
    //Feedforward (simplified Ackerman)
    double L = 0.84 + 0.69; // Total wheelbase
    
    double Wf = 230 * 9.81 * (0.69 / L); // Front static weight
    double Wr = 230 * 9.81 * (0.84 / L); // Rear static weight
    
    // Cornering stiffness (approximate)
    double Caf = 10 * 1.39 * 1.2 * Wf;
    double Car = 10 * 1.39 * 1.2 * Wr;
    
    // Understeer Gradient
    double Kus = (Wf / Caf) - (Wr / Car);
    double delta_kinematic = atan(L * curvature);
    
    // Dynamic term: compensates for tire slip at high vx
    // ay = vx^2 * curvature
    double delta_dynamic = Kus * (vx * vx * curvature);
    
    double total_steering = feedback + delta_kinematic + delta_dynamic;
    
    
    // actuation clamped between min_actuation and max_actuation
    return std::clamp(total_steering, min_actuator_input_, max_actuator_input_);
}

void lateral_controller::gain_scheduler(double current_vx, double current_vy, double curvature)
{
    /*
    method used to tweak k_lat and k_steer real time based on curvature
    */

    //TODO: remove hardcoded a1, a2

    // to do this we probably need to add the setpoint velocity computed by dynamic_speed_calculator to do v^2 / v_max
    // and we need to estimate the maximum curvature to normalize |k|/k_max
    // we need to define k_lat_max and k_lat_min

    double a1_ = 0.5;
    double a2_ = 0.5;
    double speed_magnitude = std::sqrt(pow(current_vx, 2) + pow(current_vy, 2));

    double normalized_speed_magnitude_ = speed_magnitude / max_speed_;
    double normalized_curvature_ = std::abs(curvature) / max_curvature_;

    double sigmoid_arg_ = (a1_ * pow(normalized_curvature_, 2)) + (a2_ * std::abs(normalized_curvature_));

    double s = 1 - sigmoid(sigmoid_arg_);

    k_lateral_ = min_k_lateral_+ (max_k_lateral_ - min_k_lateral_) * s;
    k_steering_ = 1.0 - k_lateral_;
    return;
}

double lateral_controller::sigmoid(double x)
{
    return 1 / (1 + exp(-x));
}