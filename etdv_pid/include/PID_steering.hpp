#ifndef PID_STEERING_H
#define PID_STEERING_H

#include <cmath>
#include <algorithm>

class PID_steering
{
    //PID Controller based on heading error "theta_e" from frenet representation
    
    //TODO: add an anti-windup method for integrator
    //TODO: add a noise filter for derivator

    private:
        double kp;
        double ki;
        double kd;
        double dt;
        double integral_accumulator;
        double previous_error;

    public:
        PID_steering(double kp, double ki, double kd, double dt);
        ~PID_steering();
        
        // setters
        void set_kp(double new_kp);
        void set_ki(double new_ki);
        void set_kd(double new_kd);
        void set_dt(double dt);
        // getters
        double get_kp();
        double get_ki();
        double get_kd();
        double get_dt();
        // update integral and derivative
        void update_integral(double theta_e);
        void update_previous_error(double theta_e);
        //PID method
        double compute_actuator_input(double theta_e);
};

#endif