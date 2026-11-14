#ifndef MPC_UTILS_HPP
#define MPC_UTILS_HPP

#include <vector>
#include <string>
#include <fstream>
#include <utility> // for std::pair
#include <cmath>
#include <Eigen/Dense>

// ROS includes for Markers and Time
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <casadi/casadi.hpp> // Per i tipi DM dell'MPC

namespace Utils {

    // --- MATH & GEOMETRY ---
    
    /**
     * Calcola la linea centrale tra coni blu e gialli.
     */
    std::pair<std::vector<double>, std::vector<double>> 
    generateCenterline(const std::vector<Eigen::Vector2d>& blue_cones,
                       const std::vector<Eigen::Vector2d>& yellow_cones,
                       double offset);

    // --- VISUALIZATION HELPERS ---
    // Queste funzioni creano solo il messaggio, non lo pubblicano.

    visualization_msgs::msg::Marker createTargetMarker(
        const std::vector<double>& xs, 
        const std::vector<double>& ys, 
        rclcpp::Time now
    );

    visualization_msgs::msg::Marker createPredictedPathMarker(
        const std::vector<double>& x_pred,
        const std::vector<double>& y_pred,
        rclcpp::Time now
    );

    std::pair<std::vector<double>, std::vector<double>>
    extractPointsFromMarkerArray(const visualization_msgs::msg::MarkerArray::SharedPtr msg);

    // ----- LOGGING HELPERS -----
    // Una classe semplice per nascondere la gestione di 4 file
    
    // MPC
    class MPCLogger {
    public:
        MPCLogger();
        ~MPCLogger();

        bool init(const std::string& log_dir);
        void close();

        void logMain(const std::string& msg, double time);
        void logDebug(const std::string& msg, double time);
        void logControl(double t, double steer, double steer_wheel, double acc, 
                       double t_fl, double t_fr, double t_rl, double t_rr);
        void logState(double t, double x, double y, double psi, double v, double yaw_rate,
                      double s, double d, double theta_e, double progress);

    private:
        std::ofstream main_log_;
        std::ofstream control_log_;
        std::ofstream state_log_;
        std::ofstream debug_log_;
    };


    /**
     * @brief Logger utility for PID controllers.
     *
     * Writes:
     * - `main.log` for high-level events.
     * - `debug.log` for debug messages.
     * - `control.csv` for control inputs.
     * - `state.csv` for vehicle state snapshots.
     */
    class PIDLogger {
    public:
        PIDLogger();
        ~PIDLogger();

        /**
         * @brief Initialize log files and write CSV headers.
         * @param log_dir Directory path where log files will be created.
         * @return True on success, false if any log file cannot be opened.
         */
        bool init(const std::string& log_dir);
        /**
         * @brief Flush and close all open log files.
         */
        void close();

        /**
         * @brief Log a main (high-level) message.
         * @param msg Message to be logged.
         * @param time Timestamp in seconds.
         */
        void logMain(const std::string& msg, double time);
        /**
         * @brief Log a debug message.
         * @param msg Message to be logged.
         * @param time Timestamp in seconds.
         */
        void logDebug(const std::string& msg, double time);
        /**
         * @brief Log control inputs to `control.csv`.
         * @param t Timestamp in seconds.
         * @param steer Steering angle at the rack (rad).
         * @param steer_wheel Steering wheel angle (rad).
         * @param acc Longitudinal acceleration command.
         * @param t_fl Front-left wheel torque command.
         * @param t_fr Front-right wheel torque command.
         * @param t_rl Rear-left wheel torque command.
         * @param t_rr Rear-right wheel torque command.
         */
        void logControl(double t, double steer, double steer_wheel, double acc, 
                       double t_fl, double t_fr, double t_rl, double t_rr);
        /**
         * @brief Log vehicle state to `state.csv`.
         * @param t Timestamp in seconds.
         * @param x Global X position.
         * @param y Global Y position.
         * @param psi Yaw angle (rad).
         * @param v Vehicle speed.
         * @param yaw_rate Yaw rate (rad/s).
         * @param s Path progress along centerline/track.
         * @param d Lateral offset from the path (signed).
         * @param theta_e Heading error relative to the path (rad).
         * @param progress Normalized progress (0..1).
         */
        void logState(double t, double x, double y, double psi, double v, double yaw_rate,
                      double s, double d, double theta_e, double progress);

    private:
        std::ofstream main_log_;
        std::ofstream control_log_;
        std::ofstream state_log_;
        std::ofstream debug_log_;
    };
}

#endif 
