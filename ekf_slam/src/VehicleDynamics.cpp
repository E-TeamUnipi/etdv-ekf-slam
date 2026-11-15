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

double VehicleDynamics::computeDynamicVy(double vx, double delta_front, double omega, double ay) {
    double L = lf_ + lr_;
    
    // Protezione per divisioni per zero a basse velocità (fallback cinematico)
    if (std::abs(vx) < 1.0) {
        return vx * (lr_ / L) * std::tan(delta_front);
    }

    // 1. Calcolo del carico verticale sull'asse posteriore (Fz_rear)
    // Combina il trasferimento statico del peso con la Downforce aerodinamica
    double F_downforce = 0.5 * RHO * aeroArea_ * cla_ * (vx * vx);
    double Fz_rear = (m_ * G * (lf_ / L)) + (F_downforce * 0.5);

    // 2. Rigidezza di deriva (Cornering Stiffness) posteriore C_alpha_r
    // Derivata della Magic Formula di Pacejka calcolata in alpha = 0: C_alpha = |B * C * D * Fz|
    double C_alpha_rear = std::abs(Blat_ * Clat_ * Dlat_ * Fz_rear);

    // 3. Forza laterale posteriore richiesta (Equilibrio di momento)
    // Affinché l'auto subisca un'accelerazione 'ay', la forza sull'asse posteriore
    // deve bilanciare il momento attorno al baricentro: Fyr * L = m * ay * lf
    double F_yr = m_ * ay * (lf_ / L);

    // 4. Calcolo dell'angolo di deriva posteriore (Slip Angle alpha_r)
    // F_yr = - C_alpha_rear * alpha_r  =>  alpha_r = - F_yr / C_alpha_rear
    double alpha_r = 0.0;
    if (C_alpha_rear > 10.0) { // Gate di sicurezza numerica
        alpha_r = -F_yr / C_alpha_rear;
    }

    // 5. Calcolo della velocità laterale vy
    // Dalla cinematica del telaio: alpha_r = (vy - lr * omega) / vx
    // Da cui estraiamo vy:
    double vy_dynamic = (alpha_r * vx) + (lr_ * omega);

    return vy_dynamic;
}