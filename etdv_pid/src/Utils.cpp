#include "Utils.hpp"
#include <iomanip>
#include <cstdlib> // per system()
#include <limits>

namespace Utils {

    // ---------------------------------------------------------
    // MATH & GEOMETRY
    // ---------------------------------------------------------
    std::pair<std::vector<double>, std::vector<double>> 
    generateCenterline(const std::vector<Eigen::Vector2d>& blue_cones,
                       const std::vector<Eigen::Vector2d>& yellow_cones,
                       double offset) {
        
        std::vector<double> x_center, y_center;
        size_t n = std::min(blue_cones.size(), yellow_cones.size());
        
        for (size_t i = 0; i < n; ++i) {
            size_t closest_yellow = 0;
            double min_dist = std::numeric_limits<double>::max();
            
            // Simple Nearest Neighbor per accoppiare i coni
            for (size_t j = 0; j < yellow_cones.size(); ++j) {
                double dist = (blue_cones[i] - yellow_cones[j]).norm();
                if (dist < min_dist) {
                    min_dist = dist;
                    closest_yellow = j;
                }
            }
            
            double x_mid = (blue_cones[i].x() + yellow_cones[closest_yellow].x()) / 2.0;
            double y_mid = (blue_cones[i].y() + yellow_cones[closest_yellow].y()) / 2.0;
            
            // Applicazione offset laterale
            if (std::abs(offset) > 1e-6) {
                Eigen::Vector2d direction = yellow_cones[closest_yellow] - blue_cones[i];
                direction.normalize();
                x_mid += offset * direction.x();
                y_mid += offset * direction.y();
            }
            
            x_center.push_back(x_mid);
            y_center.push_back(y_mid);
        }
        return {x_center, y_center};
    }

    // ---------------------------------------------------------
    // VISUALIZATION
    // ---------------------------------------------------------
    visualization_msgs::msg::Marker createTargetMarker(
        const std::vector<double>& xs, 
        const std::vector<double>& ys, 
        rclcpp::Time now) 
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = now;
        marker.ns = "mpc_targets";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;

        marker.scale.x = 0.2; marker.scale.y = 0.2; marker.scale.z = 0.2;
        // Colore VERDE per il target reference
        marker.color.a = 1.0; marker.color.r = 0.0; marker.color.g = 1.0; marker.color.b = 0.0;

        for (size_t i = 0; i < xs.size(); ++i) {
            // Check dimensione ys per sicurezza
            if (i >= ys.size()) break;
            geometry_msgs::msg::Point p;
            p.x = xs[i]; p.y = ys[i]; p.z = 0.1;
            marker.points.push_back(p);
        }
        return marker;
    }

    visualization_msgs::msg::Marker createPredictedPathMarker(
        const std::vector<double>& x_pred,
        const std::vector<double>& y_pred,
        rclcpp::Time now)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = now;
        marker.ns = "mpc_prediction";
        marker.id = 1; // ID differente dal target
        marker.type = visualization_msgs::msg::Marker::SPHERE_LIST; 
        marker.action = visualization_msgs::msg::Marker::ADD;

        marker.scale.x = 0.15; marker.scale.y = 0.15; marker.scale.z = 0.15;
        // Colore ROSSO per la predizione dinamica
        marker.color.a = 1.0; marker.color.r = 1.0; marker.color.g = 0.0; marker.color.b = 0.0; 

        for (size_t i = 0; i < x_pred.size(); ++i) {
            if (i >= y_pred.size()) break;
            geometry_msgs::msg::Point p;
            p.x = x_pred[i]; p.y = y_pred[i]; p.z = 0.15; // Leggermente sopra il target
            marker.points.push_back(p);
        }
        return marker;
    }

    std::pair<std::vector<double>, std::vector<double>>
    extractPointsFromMarkerArray(const visualization_msgs::msg::MarkerArray::SharedPtr msg)
    {
        std::vector<double> xs;
        std::vector<double> ys;

        if (!msg || msg->markers.empty())
        {
            return {xs, ys};
        }

        size_t estimated_points = 0;
        for (const auto &marker : msg->markers)
        {
            estimated_points += marker.points.empty() ? 1U : marker.points.size();
        }
        xs.reserve(estimated_points);
        ys.reserve(estimated_points);

        for (const auto &marker : msg->markers)
        {
            if (!marker.points.empty())
            {
                for (const auto &point : marker.points)
                {
                    xs.push_back(point.x);
                    ys.push_back(point.y);
                }
                continue;
            }

            xs.push_back(marker.pose.position.x);
            ys.push_back(marker.pose.position.y);
        }

        return {xs, ys};
    }

    // ---------------------------------------------------------
    // MPC LOGGING CLASS
    // ---------------------------------------------------------
    MPCLogger::MPCLogger() {}
    MPCLogger::~MPCLogger() { close(); }

    bool MPCLogger::init(const std::string& log_dir) {
        // Creazione directory
        std::string cmd = "mkdir -p " + log_dir;
        int ret = system(cmd.c_str());
        (void)ret; // Silenzia warning unused

        main_log_.open(log_dir + "/main.log", std::ios::out | std::ios::trunc);
        control_log_.open(log_dir + "/control.csv", std::ios::out | std::ios::trunc);
        state_log_.open(log_dir + "/state.csv", std::ios::out | std::ios::trunc);
        debug_log_.open(log_dir + "/debug.log", std::ios::out | std::ios::trunc);

        if(!main_log_.is_open() || !control_log_.is_open() || !state_log_.is_open() || !debug_log_.is_open()) {
            std::cerr << "ERRORE: Impossibile aprire i file di log in " << log_dir << std::endl;
            return false;
        }

        // Scrittura Headers CSV
        control_log_ << "time,steering_rad,steering_wheel_rad,acceleration,torque_fl,torque_fr,torque_rl,torque_rr\n";
        control_log_.flush();

        state_log_ << "time,x,y,psi,v,yaw_rate,s,d,theta_e,lateral_error,progress\n";
        state_log_.flush();

        return true;
    }

    void MPCLogger::close() {
        if(main_log_.is_open()) { main_log_.flush(); main_log_.close(); }
        if(control_log_.is_open()) { control_log_.flush(); control_log_.close(); }
        if(state_log_.is_open()) { state_log_.flush(); state_log_.close(); }
        if(debug_log_.is_open()) { debug_log_.flush(); debug_log_.close(); }
    }

    void MPCLogger::logMain(const std::string& msg, double time) {
        std::string log_line = "[" + std::to_string(time) + "s] " + msg;
        std::cerr << "MAIN_LOG: " << log_line << std::endl;
        
        if (main_log_.is_open()) {
            main_log_ << std::fixed << std::setprecision(3) << log_line << std::endl;
        }
    }

    void MPCLogger::logDebug(const std::string& msg, double time) {
        std::string log_line = "[" + std::to_string(time) + "s] " + msg;
        
        std::cerr << "DEBUG_LOG: " << log_line << std::endl;
        
        if (debug_log_.is_open()) {
            debug_log_ << std::fixed << std::setprecision(3) << log_line << std::endl;

            debug_log_.flush();
        }
    }

    void MPCLogger::logControl(double t, double steer_ratio, double steer_wheel, double acc, 
                              double t_fl, double t_fr, double t_rl, double t_rr) {
        if (control_log_.is_open()) {
            control_log_ << std::fixed << std::setprecision(6)
                         << t << "," << steer_ratio << "," << steer_wheel << "," << acc << ","
                         << t_fl << "," << t_fr << "," << t_rl << "," << t_rr << "\n";
            control_log_.flush();
        }
    }

    void MPCLogger::logState(double t, double x, double y, double psi, double v, double yaw_rate,
                             double s, double d, double theta_e, double progress) {
        if (state_log_.is_open()) {
            state_log_ << std::fixed << std::setprecision(6)
                       << t << "," << x << "," << y << "," << psi << ","
                       << v << "," << yaw_rate << ","
                       << s << "," << d << "," << theta_e << ","
                       << std::abs(d) << "," << (progress * 100) << "\n";
            state_log_.flush();
        }
    }

    // ---------------------------------------------------------
    // PID LOGGING CLASS
    // ---------------------------------------------------------
    /**
     * @brief Logger utility for PID controllers.
     *
     * Writes:
     * - `main.log` for high-level events.
     * - `debug.log` for debug messages.
     * - `control.csv` for control inputs.
     * - `state.csv` for vehicle state snapshots.
     */
    PIDLogger::PIDLogger() {}
    PIDLogger::~PIDLogger() { close(); }

    /**
     * @brief Initialize log files and write CSV headers.
     * @param log_dir Directory path where log files will be created.
     * @return True on success, false if any log file cannot be opened.
     */
    bool PIDLogger::init(const std::string& log_dir) {
        // Creazione directory
        std::string cmd = "mkdir -p " + log_dir;
        int ret = system(cmd.c_str());
        (void)ret; // Silenzia warning unused

        main_log_.open(log_dir + "/main.log", std::ios::out | std::ios::trunc);
        control_log_.open(log_dir + "/control.csv", std::ios::out | std::ios::trunc);
        state_log_.open(log_dir + "/state.csv", std::ios::out | std::ios::trunc);
        debug_log_.open(log_dir + "/debug.log", std::ios::out | std::ios::trunc);

        if(!main_log_.is_open() || !control_log_.is_open() || !state_log_.is_open() || !debug_log_.is_open()) {
            std::cerr << "ERRORE: Impossibile aprire i file di log in " << log_dir << std::endl;
            return false;
        }

        // Scrittura Headers CSV
        control_log_ << "time,steering_rad,steering_wheel_rad,acceleration,torque_fl,torque_fr,torque_rl,torque_rr\n";
        control_log_.flush();

        state_log_ << "time,x,y,psi,v,yaw_rate,s,d,theta_e,lateral_error,progress\n";
        state_log_.flush();

        return true;
    }

    /**
     * @brief Flush and close all open log files.
     */
    void PIDLogger::close() {
        if(main_log_.is_open()) { main_log_.flush(); main_log_.close(); }
        if(control_log_.is_open()) { control_log_.flush(); control_log_.close(); }
        if(state_log_.is_open()) { state_log_.flush(); state_log_.close(); }
        if(debug_log_.is_open()) { debug_log_.flush(); debug_log_.close(); }
    }

    /**
     * @brief Log a main (high-level) message.
     * @param msg Message to be logged.
     * @param time Timestamp in seconds.
     */
    void PIDLogger::logMain(const std::string& msg, double time) {
        std::string log_line = "[" + std::to_string(time) + "s] " + msg;
        std::cerr << "MAIN_LOG: " << log_line << std::endl;
        
        if (main_log_.is_open()) {
            main_log_ << std::fixed << std::setprecision(3) << log_line << std::endl;
        }
    }

    /**
     * @brief Log a debug message.
     * @param msg Message to be logged.
     * @param time Timestamp in seconds.
     */
    void PIDLogger::logDebug(const std::string& msg, double time) {
        std::string log_line = "[" + std::to_string(time) + "s] " + msg;
        
        // std::cerr << "DEBUG_LOG: " << log_line << std::endl;
        
        if (debug_log_.is_open()) {
            debug_log_ << std::fixed << std::setprecision(3) << log_line << std::endl;

            debug_log_.flush();
        }
    }

    /**
     * @brief Log control inputs to `control.csv`.
     * @param t Timestamp in seconds.
     * @param steer_ratio Steering angle at the rack (rad).
     * @param steer_wheel Steering wheel angle (rad).
     * @param acc Longitudinal acceleration command.
     * @param t_fl Front-left wheel torque command.
     * @param t_fr Front-right wheel torque command.
     * @param t_rl Rear-left wheel torque command.
     * @param t_rr Rear-right wheel torque command.
     */
    void PIDLogger::logControl(double t, double steer_ratio, double steer_wheel, double acc, 
                              double t_fl, double t_fr, double t_rl, double t_rr) {
        if (control_log_.is_open()) {
            control_log_ << std::fixed << std::setprecision(6)
                         << t << "," << steer_ratio << "," << steer_wheel << "," << acc << ","
                         << t_fl << "," << t_fr << "," << t_rl << "," << t_rr << "\n";
            control_log_.flush();
        }
    }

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
    void PIDLogger::logState(double t, double x, double y, double psi, double v, double yaw_rate,
                             double s, double d, double theta_e, double progress) {
        if (state_log_.is_open()) {
            state_log_ << std::fixed << std::setprecision(6)
                       << t << "," << x << "," << y << "," << psi << ","
                       << v << "," << yaw_rate << ","
                       << s << "," << d << "," << theta_e << ","
                       << std::abs(d) << "," << (progress * 100) << "\n";
            state_log_.flush();
        }
    }
}
