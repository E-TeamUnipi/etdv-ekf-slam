#include "ekf_slam/EKF_Pose.h"
#include <cmath>

EKFPose::EKFPose() {
    x_ = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> p0_diag;
    
    // Nel costruttore EKFPose::EKFPose():
    p0_diag << 1e-6, 1e-6, 1e-6, 1e-5, 1e-5, 1e-4;
    
    P_ = p0_diag.asDiagonal();
    Q_ = Eigen::Matrix<double, 6, 6>::Identity() * 0.01;
    R_ = Eigen::Matrix2d::Identity() * 0.01;
    
    // Parametri default (sovrascritti poi dal .yaml)
    lf_ = 0.78;
    lr_ = 0.72;
}   

void EKFPose::setProcessNoise(double x, double y, double yaw, double nv, double nvy, double nw, double n_vx_m, double n_vy_m) {
    Q_.diagonal() << x*x, y*y, yaw*yaw, nv*nv, nvy*nvy, nw*nw;
    R_.diagonal() << n_vx_m*n_vx_m, n_vy_m*n_vy_m; 
}

void EKFPose::setVehicleParams(double lf, double lr) {
    lf_ = lf;
    lr_ = lr;
}

void EKFPose::setDynamicsVehicleParams(double m, double Izz, double lf, double lr, double cla, double aeroArea) {
    dynamics_.setVehicleParams(m, Izz, lf, lr, cla, aeroArea);
    // Assegna anche lf e lr all'EKF per l'uso nel modello cinematico di fallback
    lf_ = lf;
    lr_ = lr;
}

void EKFPose::setDynamicsTireParams(double B, double C, double D, double E) {
    dynamics_.setTireParams(B, C, D, E);
}

double EKFPose::normalizeAngle(double a) {
    while (a >  M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

void EKFPose::predict(double ax, double ay, double gyro_z, double dt) {
    double th = x_(2);
    double vx = x_(3);
    double vy = x_(4);
    double b_w = x_(5);

    double omega = gyro_z - b_w;
    double th_mid = th + omega * (dt / 2.0);

    Eigen::Matrix<double, 6, 1> next_x = x_;
    next_x(0) = x_(0) + (vx * std::cos(th_mid) - vy * std::sin(th_mid)) * dt;
    next_x(1) = x_(1) + (vx * std::sin(th_mid) + vy * std::cos(th_mid)) * dt;
    next_x(2) = normalizeAngle(th + omega * dt); 
    next_x(3) = vx + (ax + omega * vy) * dt; 
    next_x(4) = vy + (ay - omega * vx) * dt; 
    next_x(5) = b_w; 

    Eigen::Matrix<double, 6, 6> F = Eigen::Matrix<double, 6, 6>::Identity();
    
    F(0, 2) = (-vx * std::sin(th_mid) - vy * std::cos(th_mid)) * dt;
    F(1, 2) = ( vx * std::cos(th_mid) - vy * std::sin(th_mid)) * dt;
    
    F(0, 3) = std::cos(th_mid) * dt; 
    F(0, 4) = -std::sin(th_mid) * dt;
    F(1, 3) = std::sin(th_mid) * dt; 
    F(1, 4) = std::cos(th_mid) * dt;

    F(2, 5) = -dt; 
    F(0, 5) = F(0, 2) * (-dt / 2.0);
    F(1, 5) = F(1, 2) * (-dt / 2.0);
    
    F(3, 4) = omega * dt;  
    F(3, 5) = -vy * dt; 
    F(4, 3) = -omega * dt; 
    F(4, 5) = vx * dt;

    // In EKFPose::predict(double ax, double ay, double gyro_z, double dt):
    // Q_ è interpretata come densità a tempo continuo Q_c -> discretizzazione Q_d = Q_c * dt
    P_ = F * P_ * F.transpose() + Q_ * dt;
    x_ = next_x;
}

void EKFPose::correctVelocity(double vx_meas, double delta_front, double omega_meas,
                              double ax_meas, double ay_meas, double axle_diff,
                              bool use_dynamic_model) {
    
    double vy_meas = 0.0;
    double lambda = 0.0;
    double tire_utilization = 0.0;
    Eigen::Matrix2d R_adaptive = R_;

    // 1. Covarianza adattiva longitudinale (slip tra assi + staccata/accelerazione forte)
    double ax_excess = std::max(0.0, std::abs(ax_meas) - 4.0);
    R_adaptive(0, 0) += 0.5 * (axle_diff * axle_diff) + 0.0005 * (ax_excess * ax_excess);

    // 2. Misura e covarianza adattiva laterale
    if (use_dynamic_model) {
        lambda = dynamics_.computeBlendWeight(vx_meas);
        vy_meas = dynamics_.computeDynamicVy(vx_meas, delta_front, omega_meas, ay_meas, tire_utilization);

        // Aumenta R_vy avvicinandosi alla saturazione della gomma posteriore
        double eta2 = tire_utilization * tire_utilization;
        double sat_factor = 1.0 + 3.0 * (eta2 * eta2) / std::max(1.0 - eta2, 0.05);
        R_adaptive(1, 1) *= sat_factor;
    } else {
        vy_meas = vx_meas * (lr_ / (lf_ + lr_)) * std::tan(delta_front);
        
        double slip_penalty = std::abs(vx_meas * std::tan(delta_front));
        R_adaptive(1, 1) += (slip_penalty * slip_penalty * 0.5); 
    }

    // 3. Z (Misura) e Z_hat (h(x)) coerenti con il peso di blending lambda
    Eigen::Vector2d Z_meas(vx_meas, vy_meas);
    double vy_hat = x_(4) + (lambda * lr_) * x_(5);
    Eigen::Vector2d Z_hat(x_(3), vy_hat);
    Eigen::Vector2d Y = Z_meas - Z_hat;

    // 4. Matrice Jacobiana H = dh/dx (2 Misure x 6 Stati)
    Eigen::Matrix<double, 2, 6> H = Eigen::Matrix<double, 2, 6>::Zero();
    H(0, 3) = 1.0; 
    H(1, 4) = 1.0; 
    H(1, 5) = lambda * lr_;

    // 5. Covarianza dell'Innovazione (S) e Guadagno di Kalman (K)
    Eigen::Matrix2d S = H * P_ * H.transpose() + R_adaptive;
    Eigen::Matrix<double, 6, 2> K = P_ * H.transpose() * S.inverse();

    // 6. Aggiornamento Stato e Covarianza (Joseph Form)
    x_ = x_ + K * Y;
    x_(2) = normalizeAngle(x_(2));

    Eigen::Matrix<double, 6, 6> I_KH = Eigen::Matrix<double, 6, 6>::Identity() - K * H;
    P_ = I_KH * P_ * I_KH.transpose() + K * R_adaptive * K.transpose();
}