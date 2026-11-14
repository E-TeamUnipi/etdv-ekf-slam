#include <cmath>
#ifndef LATERAL_CONTROLLER_HPP
#define LATERAL_CONTROLLER_HPP
#include "PID_lateral.hpp"
#include "PID_steering.hpp"

class lateral_controller
{
    /*
    2-layer steering controller based on:
        - lat_PID: PID controller on lateral deviation (d)
        - steer_PID: PID controller based on heading error (theta_e)
    */
private:
    PID_lateral lat_PID;
    PID_steering steer_PID;
    double k_lateral_;
    double k_steering_;
    //standard range for actuator limits let's assume [-pi/6, pi/6] to be decided
    double min_actuator_input_;
    double max_actuator_input_;
    //minimum and maximum curvature used to normalize curvature between 0 and 1 and tweak k_lateral and k_steering real time  
    double min_curvature_;
    double max_curvature_;
    //minimum and maximum speed to normalize speed in gain scheduler
    double min_speed_; 
    double max_speed_; 
    //ranges for k_lateral gain (let's assume a starting range of [0.2, 0.8] )
    double min_k_lateral_;
    double max_k_lateral_;
    //steering ratio to correctly ouput the target radians for wheels
    double steering_ratio;

public:
    
    lateral_controller(PID_lateral lat, PID_steering steer, double k_lat, double k_steer, double min_actuation, double max_actuation);
    
    lateral_controller(double lat_kp, double lat_ki, double lat_kd, double steer_kp, double steer_ki, double steer_kd, double dt, double k_lat, double k_steer, double min_actuation, double max_actuation, double steer_ratio);
    
    lateral_controller(double lat_kp, double lat_ki, double lat_kd, double steer_kp, double steer_ki, double steer_kd, double dt, double k_lat, double k_steer, double min_actuation, double max_actuation, double min_curvature, double max_curvature, double min_speed, double max_speed, double max_k_lateral, double min_k_lateral, double steer_ratio);
    
    ~lateral_controller();
    double compute_control(double d, double theta_e, double curvature, double vx);

    void gain_scheduler(double current_vx, double current_vy, double curvature);
    
    double sigmoid(double x);

};

#endif