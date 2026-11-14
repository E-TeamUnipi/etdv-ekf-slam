#include "PID_longitudinal.hpp"
//=========================== private methods ===========================
// setters
void PID_longitudinal::set_kp(double new_kp) { kp = new_kp; }
void PID_longitudinal::set_ki(double new_ki) { ki = new_ki; }
void PID_longitudinal::set_kd(double new_kd) { kd = new_kd; }
void PID_longitudinal::set_dt(double new_dt) { dt = new_dt; }
// getters
double PID_longitudinal::get_kp() { return kp; }
double PID_longitudinal::get_ki() { return ki; }
double PID_longitudinal::get_kd() { return kd; }
double PID_longitudinal::get_dt() { return dt; }
// update methods
void PID_longitudinal::anti_windup_clamping(double error, double process_output)
{
    bool saturated = std::abs(process_output) >= max_actuation;
    if (!saturated)
    {
        update_integral(error);
    }
        
    // sign(error) != sign(previous_error) && error 
    if (error * previous_error < 0 && std::abs(error) > windup_threshold_) {
        integral_accumulator *= 0.5; //divides the integral accumulator by 2 if the threshold is exceeded
    };
}\
void PID_longitudinal::update_integral(double speed_error)
{
    integral_accumulator += speed_error * dt;
}
void PID_longitudinal::update_previous_error(double speed_error)
{
    previous_error = speed_error;
}
//=========================== public methods ===========================
PID_longitudinal::PID_longitudinal(double kp, double ki, double kd, double dt, double min_actuation, double max_actuation)
: kp(kp), ki(ki), kd(kd), dt(dt),
    integral_accumulator(0.0),
    previous_error(0.0),
    min_actuation(min_actuation),
    max_actuation(max_actuation),
    windup_threshold_(1.6){}

PID_longitudinal::PID_longitudinal(double kp, double ki, double kd, double dt, double min_actuation, double max_actuation, double windup_threshold)
 :  kp(kp), ki(ki), kd(kd), dt(dt), 
    integral_accumulator(0.0), 
    previous_error(0.0), 
    min_actuation(min_actuation), 
    max_actuation(max_actuation), 
    windup_threshold_(windup_threshold){}

PID_longitudinal::~PID_longitudinal() {}

double PID_longitudinal::compute_actuator_input(double current_vx, double current_vy, double setpoint_speed)
{
    // norma di vx e vy
    double current_speed = sqrt(pow(current_vx, 2) + pow(current_vy, 2));
    double speed_error = setpoint_speed - current_speed;

    constexpr double delta_dt = 0.01;
    /* optional:
        we use a delta_dt term to avoid derivative explosion due to repentine
        error change
        as now it is hardcoded
    */

    // P term
    double proportional_term = kp * speed_error;
    // I term
    double integral_term = ki * integral_accumulator;
    // D term
    double delta_derivative = speed_error - previous_error;
    double derivative_term = kd * (delta_derivative / (dt + delta_dt));
    double result = proportional_term + integral_term + derivative_term;
    double clamped_result = std::clamp(result, min_actuation, max_actuation);
    //update_integral(speed_error); //called inside og anti_windup
    anti_windup_clamping(result, result);
    update_previous_error(speed_error);
    // P+I+D
    return clamped_result;
}
