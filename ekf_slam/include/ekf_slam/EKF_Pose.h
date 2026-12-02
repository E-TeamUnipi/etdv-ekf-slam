#ifndef EKF_POSE_H
#define EKF_POSE_H

#include <Eigen/Dense>
#include "VehicleDynamics.h"

class EKFPose {
public:
    EKFPose();
    
    // Inizializzazione rumori e parametri vettura
    void setProcessNoise(double noise_x, double noise_y, double noise_yaw, double noise_vx, double noise_vy, double noise_omega, double noise_vx_meas, double noise_vy_meas);
    void setVehicleParams(double lf, double lr);
    void setDynamicsVehicleParams(double m, double Izz, double lf, double lr, double cla, double aeroArea);
    void setDynamicsTireParams(double B, double C, double D, double E);

    // Setter e Getter statici
    void setState(const Eigen::Matrix<double, 6, 1>& state) { x_ = state; }
    void setCovariance(const Eigen::Matrix<double, 6, 6>& cov) { P_ = cov; }
    
    Eigen::Matrix<double, 6, 6> getCovariance() const { return P_; }
    Eigen::Matrix<double, 6, 1> getState() const { return x_; }
    Eigen::Matrix2d getR() const { return R_; }

    // Core EKF
    void predict(double ax, double ay, double gyro_z, double dt);

    // Aggiornato per seguire le correzioni fatte sul calcolo della dinamica della vy
    void correctVelocity(double vx_meas, double delta_front, double omega_meas,
                         double ax_meas, double ay_meas, double axle_diff,
                         bool use_dynamic_model);

private:
    // Stati: [x, y, theta, vx, vy, b_w]
    Eigen::Matrix<double, 6, 1> x_; 
    Eigen::Matrix<double, 6, 6> P_; 
    Eigen::Matrix<double, 6, 6> Q_; 
    Eigen::Matrix2d R_; // [vx_meas, vy_meas]

    // Parametri veicolo (Single-Track)
    double lf_;
    double lr_;

    VehicleDynamics dynamics_;

    double normalizeAngle(double a);
};
#endif