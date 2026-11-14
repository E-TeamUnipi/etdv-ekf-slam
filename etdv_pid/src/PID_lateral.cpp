#include "PID_lateral.hpp"

//==============================private methods==============================
//setters
void PID_lateral::set_kp(double new_kp) { kp = new_kp; }
void PID_lateral::set_ki(double new_ki) { ki = new_ki; }
void PID_lateral::set_kd(double new_kd) { kd = new_kd; }
void PID_lateral::set_dt(double dt) { dt = dt; }

// getters
double PID_lateral::get_kp() { return kp; }
double PID_lateral::get_ki() { return ki; }
double PID_lateral::get_kd() { return kd; }
double PID_lateral::get_dt() { return dt; }

//Update methods
void PID_lateral::update_integral(double d)
{
    integral_accumulator += d * dt;
}

void PID_lateral::update_previous_error(double d)
{
    previous_error = d;
}

//==============================public methods==============================

PID_lateral::PID_lateral(double kp, double ki, double kd, double dt)
    : kp(kp), ki(ki), kd(kd), integral_accumulator(0.0), previous_error(0.0), dt(dt)
{
}

PID_lateral::~PID_lateral()
{
}


double PID_lateral::compute_actuator_input(double d)
{
    constexpr double delta_dt = 0.015;
    /* optional:
        we use a delta_dt term to avoid derivative explosion due to repentine
        error change
        as now it is hardcoded
    */  
    double error = d;
    // P term
    double proportional_term = kp * error;
    // I term
    update_integral(error);
    double integral_term = ki * integral_accumulator;
    // D term
    double delta_derivative = error - previous_error;
    double derivative_term = kd * (delta_derivative / (dt + delta_dt));
    update_previous_error(error);
    // P+I+D
    return proportional_term + integral_term + derivative_term;
}
