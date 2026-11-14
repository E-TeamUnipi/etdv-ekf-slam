    #ifndef DYNAMIC_SPEED_CALCULATOR_HPP
#define DYNAMIC_SPEED_CALCULATOR_HPP

class dynamic_speed_calculator
{
private:
    double v_setpoint_filtered_; // Filtered setpoint velocity, initialized at 0
    double tau_;                 // Time constant [s]
    double mu_;                  // Grip coefficient
    double g_;                   // Gravitational acceleration [m/s^2]
    double safety_factor_;               // Safety factor on lateral acceleration
    double max_v_;               // Maximum velocity [m/s]
    double min_v_;               // Minimum velocity [m/s]
    double dt_;                  // Time step [s]

public:
    /**
     * @brief Construct a new dynamic speed calculator object
     * 
     * @param tau Time constant for filtering [s]
     * @param mu Grip coefficient
     * @param k_lat Safety factor on lateral acceleration
     * @param vmax Maximum velocity [m/s]
     * @param vmin Minimum velocity [m/s]
     * @param dt Time step [s]
     */
    dynamic_speed_calculator(double tau, double mu, double k_lat, double vmax, double vmin, double dt);
    
    
    //default constructor with hardcoded parameters
    //TODO: remove after testing
    dynamic_speed_calculator();

    
    /**
     * @brief Destroy the dynamic speed calculator object
     */
    ~dynamic_speed_calculator();
    
    /**
     * @brief Calculate setpoint speed from path curvature using physics-based model
     * 
     * @param current_vx Current longitudinal velocity [m/s]
     * @param current_vy Current lateral velocity [m/s]
     * @param curvature Path curvature [1/m]
     * @return double Filtered setpoint speed [m/s]
     */
    double get_setpoint_speed_from_curvature(double curvature);
    
    /**
     * @brief Calculate dynamic setpoint speed using an obscure k-factor method
     * 
     * @param current_vx Current longitudinal velocity [m/s]
     * @param current_vy Current lateral velocity [m/s]
     * @param curvature Path curvature [1/m]
     * @return double Dynamic setpoint speed [m/s]
     */
    double get_dynamic_setpoint_speed(double curvature);
};

#endif // DYNAMIC_SPEED_CALCULATOR_HPP
