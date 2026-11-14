#include "PID_steering.hpp"

PID_steering::PID_steering(double kp, double ki, double kd, double dt)
    : kp(kp), ki(ki), kd(kd), integral_accumulator(0.0), previous_error(0.0), dt(dt) {}

void PID_steering::update_integral(double theta_e)
{
    PID_steering::integral_accumulator += theta_e * PID_steering::dt;
}

void PID_steering::update_previous_error(double theta_e)
{
    PID_steering::previous_error = theta_e;
}

PID_steering::~PID_steering() {}
// setters
void PID_steering::set_kp(double new_kp) { kp = new_kp; }
void PID_steering::set_ki(double new_ki) { ki = new_ki; }
void PID_steering::set_kd(double new_kd) { kd = new_kd; }
void PID_steering::set_dt(double dt) { dt = dt; }
// getters
double PID_steering::get_kp() { return kp; }
double PID_steering::get_ki() { return ki; }
double PID_steering::get_kd() { return kd; }
double PID_steering::get_dt() { return dt; }
// update integral and derivative

double PID_steering::compute_actuator_input(double theta_e)
{
    double delta_dt = 0.015;
    /* optional:
        we use a delta_dt term to avoid derivative explosion due to repentine
        error change
        as now it is hardcoded
    */

    // P
    double proportional_term = PID_steering::kp * theta_e;
    // I
    PID_steering::update_integral(theta_e);
    double integral_term = PID_steering::ki * PID_steering::integral_accumulator;
    // theta_e
    double delta_derivative = theta_e - PID_steering::previous_error;
    double derivative_term = PID_steering::kd * (delta_derivative / (PID_steering::dt + delta_dt));
    PID_steering::update_previous_error(theta_e);
    // P+I+D
    return proportional_term + integral_term + derivative_term;
}
