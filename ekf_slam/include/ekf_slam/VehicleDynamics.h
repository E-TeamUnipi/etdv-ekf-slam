#ifndef VEHICLE_DYNAMICS_H
#define VEHICLE_DYNAMICS_H

#include <cmath>
#include <algorithm>

class VehicleDynamics {
public:
    VehicleDynamics();

    // Caricamento dei parametri veicolo e aerodinamici
    void setVehicleParams(double m, double Izz, double lf, double lr, double cla, double aeroArea);
    
    // Caricamento dei parametri gomma (Pacejka Magic Formula)
    void setTireParams(double B, double C, double D, double E);
    
    // Peso continuo [0, 1] per la transizione cinematico -> dinamico
    double computeBlendWeight(double vx) const;

    // Calcola vy (con blending continuo) e restituisce il fattore di impegno gomma [0, 0.99]
    double computeDynamicVy(double vx, double delta_front, double omega, double ay, double& tire_utilization) const;

private:
    // Parametri Inerziali e Geometrici
    double m_, Izz_, lf_, lr_;
    
    // Parametri Aerodinamici
    double cla_, aeroArea_;
    constexpr static double RHO = 1.225; // Densità dell'aria (kg/m^3)
    constexpr static double G = 9.81;    // Gravità

    // Parametri Pneumatico (Pacejka)
    double Blat_, Clat_, Dlat_, Elat_;
};

#endif // VEHICLE_DYNAMICS_H