#ifndef PID_LONGITUDINAL_H
#define PID_LONGITUDINAL_H

#include <cmath>
#include <algorithm>


class PID_longitudinal
{
    //PID Controller based on lateral deviation "d" from frenet representation

    //TODO: add a noise filter for derivator

    private:
        double kp;
        double ki;
        double kd;
        double dt;
        double integral_accumulator;
        double previous_error;
        double min_actuation;
        double max_actuation;
        double windup_threshold_;   //TODO: tune, starting at 1 m/s of error from setpoint
        // setters
        void set_kp(double new_kp);
        void set_ki(double new_ki);
        void set_kd(double new_kd);
        void set_dt(double new_dt);
        // getters
        double get_kp();
        double get_ki();
        double get_kd();
        double get_dt();
        
        // update methods
        void anti_windup_clamping(double error, double process_output);
        void update_integral(double speed_error);
        void update_previous_error(double speed_error);
    public:
        PID_longitudinal(double kp, double ki, double kd, double dt, double min_actuation, double max_actuation);
        PID_longitudinal(double kp, double ki, double kd, double dt, double min_actuation, double max_actuation, double windup_threshold);
        
        ~PID_longitudinal();

        double compute_actuator_input(double current_vx, double current_vy, double setpoint_speed);

        //double compute_actuator_input(double current_speed, double setpoint_speed, double curvature);
};

#endif