#ifndef PID_LATERAL_H
#define PID_LATERAL_H

#include <cmath>
#include <algorithm>


class PID_lateral
{
    //PID Controller based on lateral deviation "d" from frenet representation
        
    //TODO: add an anti-windup method for integrator
    //TODO: add a noise filter for derivator

    private:
        double kp;
        double ki;
        double kd;
        double dt;
        double integral_accumulator;
        double previous_error;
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
        // update methods
        void update_integral(double d);
        void update_previous_error(double d);
    public:
        PID_lateral(double kp, double ki, double kd, double dt);
        
        ~PID_lateral();
        
        double compute_actuator_input(double d);
};

#endif