#include "ekf_slam/VehicleDynamics.h"

VehicleDynamics::VehicleDynamics() {
    // Valori di default (verranno sovrascritti dal .yaml)
    m_ = 230.0; Izz_ = 150.0; lf_ = 0.69; lr_ = 0.84;
    cla_ = 4.2; aeroArea_ = 1.0;
    Blat_ = 10.0; Clat_ = -1.39; Dlat_ = 1.6; Elat_ = 1.0;
}

void VehicleDynamics::setVehicleParams(double m, double Izz, double lf, double lr, double cla, double aeroArea) {
    m_ = m; Izz_ = Izz; lf_ = lf; lr_ = lr;
    cla_ = cla; aeroArea_ = aeroArea;
}

void VehicleDynamics::setTireParams(double B, double C, double D, double E) {
    Blat_ = B; Clat_ = C; Dlat_ = D; Elat_ = E;
}

double VehicleDynamics::computeBlendWeight(double vx) const {
    constexpr double v_low = 1.0;
    constexpr double v_high = 2.5;
    double abs_vx = std::abs(vx);
    if (abs_vx <= v_low) return 0.0;
    if (abs_vx >= v_high) return 1.0;
    return (abs_vx - v_low) / (v_high - v_low);
}

double VehicleDynamics::computeDynamicVy(double vx, double delta_front, double omega, double ay, double& tire_utilization) const {
    double L = lf_ + lr_;
    double vy_kin = vx * (lr_ / L) * std::tan(delta_front);
    double lambda = computeBlendWeight(vx);

    if (lambda <= 0.0) {
        tire_utilization = 0.0;
        return vy_kin;
    }

    // 1. Carico verticale posteriore (statico + downforce)
    double F_downforce = 0.5 * RHO * aeroArea_ * cla_ * (vx * vx);
    double Fz_rear = (m_ * G * (lf_ / L)) + (F_downforce * 0.5);

    // 2. Forza laterale posteriore richiesta e frazione di aderenza impegnata
    double F_yr = m_ * ay * (lf_ / L);
    double F_yr_max = std::max(std::abs(Dlat_) * Fz_rear, 10.0);
    double raw_ratio = F_yr / F_yr_max;
    tire_utilization = std::min(std::abs(raw_ratio), 0.99);

    // 3. Inversione non lineare di Pacejka (clamped prima del picco di saturazione)
    double clamped_ratio = std::clamp(raw_ratio, -0.95, 0.95);
    double abs_C = std::max(std::abs(Clat_), 1e-3);
    double abs_B = std::max(std::abs(Blat_), 1e-3);

    double alpha_r = -(1.0 / abs_B) * std::tan(std::asin(clamped_ratio) / abs_C);

    // 4. Velocità laterale dinamica e blending continuo con il modello cinematico
    double vy_dyn = (alpha_r * vx) + (lr_ * omega);
    return (1.0 - lambda) * vy_kin + lambda * vy_dyn;
}