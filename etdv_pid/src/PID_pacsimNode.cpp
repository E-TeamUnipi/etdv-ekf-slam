#include <numbers>
#include <algorithm>
#include <csignal>
#include <thread>
#include "dynamic_speed_calculator.hpp"
#include "PID_pacsimNode.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

// Constructor
PIDPacsimNode::PIDPacsimNode() : Node("pid_pacsim_node"),
                                 tf_buffer_(this->get_clock()),
                                 tf_listener_(tf_buffer_)
{
    start_time_ = this->now();
    std::cerr << "=== PID Node Constructor Started ===" << std::endl;

    // Declare parameters
    this->declare_parameter("control_rate", 100.0);

    this->declare_parameter("max_torque_per_wheel", 15.0);
    this->declare_parameter("outer_steering_ratio", 0.20375);
    this->declare_parameter("max_lateral_error", 2.0);
    this->declare_parameter("emergency_stop", false);
    this->declare_parameter("centerline_offset", 0.0);
    this->declare_parameter("log_dir", "/tmp/pid_logs");
    this->declare_parameter("pid_dt", 0.0);
    this->declare_parameter("stop_on_trajectory_complete", true);

    // Lateral PID (d) gains
    this->declare_parameter("lat_d_kp", 0.7);
    this->declare_parameter("lat_d_ki", 0.15);
    this->declare_parameter("lat_d_kd", 0.35);
    // Lateral PID (theta_e) gains
    this->declare_parameter("lat_theta_kp", 0.89);
    this->declare_parameter("lat_theta_ki", 0.3);
    this->declare_parameter("lat_theta_kd", 0.6);
    // Lateral controller weights/limits
    this->declare_parameter("lat_k_lat", 0.4);
    this->declare_parameter("lat_min_actuation", -casadi::pi / 6);
    this->declare_parameter("lat_max_actuation", casadi::pi / 6);

    // Longitudinal PID gains/limits
    this->declare_parameter("lon_kp", 0.65);
    this->declare_parameter("lon_ki", 0.1);
    this->declare_parameter("lon_kd", 0.25);
    this->declare_parameter("lon_min_actuation", -1.0);
    this->declare_parameter("lon_max_actuation", 1.0);

    // Dynamic speed calculator params
    this->declare_parameter("dyn_speed_tau", 0.2);
    this->declare_parameter("dyn_speed_mu", 1.0);
    this->declare_parameter("dyn_speed_safety_factor", 0.8);
    this->declare_parameter("dyn_speed_max_v", 20.0);
    this->declare_parameter("dyn_speed_min_v", 1.0);
    // Get parameters
    double control_rate = this->get_parameter("control_rate").as_double();
    max_torque_ = this->get_parameter("max_torque_per_wheel").as_double();
    steering_ratio_ = this->get_parameter("outer_steering_ratio").as_double();
    max_lateral_error_ = this->get_parameter("max_lateral_error").as_double();
    centerline_offset_ = this->get_parameter("centerline_offset").as_double();
    // --- new filters parameter ---
    
    // --- new parameters for actuation filtering ---
    this->declare_parameter("last_steering_actuation_", 0.0);
    this->declare_parameter("last_throttle_actuation_", 0.0);
    
    last_steering_actuation_ = this->get_parameter("last_steering_actuation_").as_double();
    last_throttle_actuation_ = this->get_parameter("last_throttle_actuation_").as_double();

    // logging directory
    std::string log_dir = this->get_parameter("log_dir").as_string();

    control_dt_ = 1.0 / control_rate;

    // Initialize Logger via Utils
    if (!logger_.init(log_dir))
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to open logs at %s", log_dir.c_str());
    }

    logger_.logMain("=== PID PACSim Node Started ===", 0.0);
    logger_.logMain("Control rate: " + std::to_string(control_rate) + " Hz", 0.0);

    // Publishers
    steering_pub_ = this->create_publisher<pacsim::msg::StampedScalar>(
        "/pacsim/steering_setpoint", 10);
    torques_pub_ = this->create_publisher<pacsim::msg::Wheels>(
        "/pacsim/torques_max", 10);
    target_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        "/mpc/target_marker", 1);

    // Subscribers
    velocity_sub_ = this->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
        "/pacsim/velocity", 10, std::bind(&PIDPacsimNode::velocityCallback, this, std::placeholders::_1));

    track_sub_ = this->create_subscription<pacsim::msg::Track>(
        "/pacsim/track/landmarks", 10, std::bind(&PIDPacsimNode::trackCallback, this, std::placeholders::_1));

    // Control timer
    control_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(control_dt_ * 1000)),
        std::bind(&PIDPacsimNode::controlLoop, this));
    control_timer_->cancel();

    RCLCPP_INFO(this->get_logger(), "=== PID PACSim Node Initialized ===");
}

// Destructor
PIDPacsimNode::~PIDPacsimNode()
{
    double t = (this->now() - start_time_).seconds();
    logger_.logMain("=== PID Node Shutting Down ===", t);

    logger_.close();
}

void PIDPacsimNode::trackCallback(const pacsim::msg::Track::SharedPtr msg)
{
    if (track_received_)
        return;

    double t = (this->now() - start_time_).seconds();
    logger_.logMain("Track callback triggered", t);

    std::vector<Eigen::Vector2d> blue_cones, yellow_cones;

    for (const auto &landmark : msg->left_lane)
    {
        blue_cones.push_back(Eigen::Vector2d(landmark.pose.pose.position.x, landmark.pose.pose.position.y));
    }
    for (const auto &landmark : msg->right_lane)
    {
        yellow_cones.push_back(Eigen::Vector2d(landmark.pose.pose.position.x, landmark.pose.pose.position.y));
    }

    if (blue_cones.size() < 3 || yellow_cones.size() < 3)
    {
        logger_.logMain("ERROR: Not enough cones!", t);
        return;
    }

    // Use Utility function
    auto centerline = Utils::generateCenterline(blue_cones, yellow_cones, centerline_offset_);

    if (centerline.first.size() < 10)
    {
        logger_.logMain("ERROR: Centerline too short!", t);
        return;
    }

    // Initialize PID
    if (!initializePID(centerline.first, centerline.second))
    {
        logger_.logMain("ERROR: PID initialization failed!", t);
        return;
    }

    track_received_ = true;
    control_timer_->reset();
    logger_.logMain("✓ PID control loop STARTED", t);
}

bool PIDPacsimNode::initializePID(const std::vector<double> &x_vals, const std::vector<double> &y_vals)
{
    try
    {
        Eigen::VectorXd x(x_vals.size()), y(y_vals.size());
        for (size_t i = 0; i < x_vals.size(); ++i)
        {
            x(i) = x_vals[i];
            y(i) = y_vals[i];
        }
        path_ = std::make_shared<Frenet::FrenetPath>(x, y);

        //======================= Lateral controller initialization =======================//

        double dt = this->get_parameter("pid_dt").as_double();
        if (dt <= 0.0)
        {
            dt = control_dt_;
        }

        // PID on d
        double lat_kp = this->get_parameter("lat_d_kp").as_double();
        double lat_ki = this->get_parameter("lat_d_ki").as_double();
        double lat_kd = this->get_parameter("lat_d_kd").as_double();
        // PID on theta_e
        double steer_kp = this->get_parameter("lat_theta_kp").as_double();
        double steer_ki = this->get_parameter("lat_theta_ki").as_double();
        double steer_kd = this->get_parameter("lat_theta_kd").as_double();

        // actuation limiters
        double min_actuation = this->get_parameter("lat_min_actuation").as_double();
        double max_actuation = this->get_parameter("lat_max_actuation").as_double();

        // weight for lateral controller
        double k_lat = this->get_parameter("lat_k_lat").as_double();
        double k_steer = 1 - k_lat;

        latPID_ = std::make_shared<lateral_controller>(
            lat_kp, lat_ki, lat_kd,
            steer_kp, steer_ki, steer_kd,
            dt, k_lat, k_steer,
            min_actuation, max_actuation, steering_ratio_);

        //======================= Longitudinal controller initialization =======================//
        // pid gains
        double lon_kp = this->get_parameter("lon_kp").as_double();
        double lon_ki = this->get_parameter("lon_ki").as_double();
        double lon_kd = this->get_parameter("lon_kd").as_double();
        // actuation limiters
        double lon_min_actuation = this->get_parameter("lon_min_actuation").as_double();
        double lon_max_actuation = this->get_parameter("lon_max_actuation").as_double();
        // steering ratio

        lonPID_ = std::make_shared<PID_longitudinal>(lon_kp, lon_ki, lon_kd, dt, lon_min_actuation, lon_max_actuation);

        frenet_state_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

        /*/     double v_setpoint_filtered_; // Filtered setpoint velocity, initialized at 0
        double tau;                 // Time constant [s]
        double mu;                  // Grip coefficient
        double k_lat;               // Safety factor on lateral acceleration
        double max_v;               // Maximum velocity [m/s]
        double min_v;               // Minimum velocity [m/s]
        dynSpeedCalculator_ = std::make_shared<dynamic_speed_calculator>(tau, mu, k_lat, max_v, min_v, dt);
        */

        //======================== dynamic speed calculator initialization =======================
        double dyn_tau = this->get_parameter("dyn_speed_tau").as_double();
        double dyn_mu = this->get_parameter("dyn_speed_mu").as_double();
        double dyn_safety_factor = this->get_parameter("dyn_speed_safety_factor").as_double();
        double dyn_max_v = this->get_parameter("dyn_speed_max_v").as_double();
        double dyn_min_v = this->get_parameter("dyn_speed_min_v").as_double();

        dynSpeedCalculator_ = std::make_shared<dynamic_speed_calculator>(
            dyn_tau, dyn_mu, dyn_safety_factor, dyn_max_v, dyn_min_v, dt);
        return true;
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Init PID Exception: %s", e.what());
        return false;
    }
}

void PIDPacsimNode::velocityCallback(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg)
{
    current_velocity_x = msg->twist.twist.linear.x;
    current_velocity_y = msg->twist.twist.linear.y;
    current_yaw_rate_ = msg->twist.twist.angular.z;

    if (!velocity_received_)
    {
        velocity_received_ = true;
    }
    velocity_count_++;
}

void PIDPacsimNode::controlLoop()
{
    // 1. Start Timing del Loop
    auto loop_start_time = std::chrono::high_resolution_clock::now();
    double current_time = (this->now() - start_time_).seconds();

    if (!track_received_ || !path_ || !velocity_received_)
    {
        if (control_loop_count_ % 100 == 0)
        {
            logger_.logDebug("Waiting for track or velocity...", current_time);
        }
        return;
    }

    if (this->get_parameter("emergency_stop").as_bool())
    {
        publishZeroControls();
        if (!is_shutting_down_)
        {
            logger_.logMain("Emergency stop flag detected. Shutting down.", current_time);
            is_shutting_down_ = true;
            std::thread([this]()
                        {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    rclcpp::shutdown(); })
                .detach();
        }
        return;
    }

    // Frenet State Lookup
    geometry_msgs::msg::TransformStamped transform;
    try
    {
        transform = tf_buffer_.lookupTransform("map", "car", tf2::TimePointZero);
    }
    catch (const tf2::TransformException &ex)
    {
        return;
    }

    double x_cart = transform.transform.translation.x;
    double y_cart = transform.transform.translation.y;

    tf2::Quaternion q(
        transform.transform.rotation.x, transform.transform.rotation.y,
        transform.transform.rotation.z, transform.transform.rotation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, psi_cart;
    m.getRPY(roll, pitch, psi_cart);

    auto [s, d, theta_e, idx, curvature] = path_->cartesianToFrenet(x_cart, y_cart, psi_cart);

    // ------------------------------------------------------------------------
    // NUOVO: Normalizzazione e Sicurezza Wrap-Around
    // ------------------------------------------------------------------------
    // 1. Evita salti di 2*PI quando l'auto passa il traguardo
    theta_e = std::remainder(theta_e, 2.0 * M_PI);

    // 2. Protezione dai calcoli di curvatura infiniti alla giunzione della pista
    curvature = std::clamp(curvature, -3.0, 3.0);
    // ------------------------------------------------------------------------

    // === lookahead distance for longitudinal control ===
    
    // TODO: understand if it's possible to make the lookahead time higher depending on speed
    double longitudinal_look_ahead_time = 0.3; // seconds
    double longitudinal_look_ahead_distance = current_velocity_x * longitudinal_look_ahead_time;

    double s_long_look_ahead = s + longitudinal_look_ahead_distance;
    if (s_long_look_ahead > path_->getPathLength())
    {
        s_long_look_ahead -= path_->getPathLength(); // Lap wrap-around
    }

    // 2. Get curvature at the look-ahead point s
    double look_ahead_time = 0.2; // seconds
    double look_ahead_distance = (std::sqrt(pow(current_velocity_x,2) + pow(current_velocity_y, 2))) * look_ahead_time;

    double s_look_ahead = s + look_ahead_distance;
    if (s_look_ahead > path_->getPathLength())
    {
        s_look_ahead -= path_->getPathLength(); // Lap wrap-around
    }

    // 3. Extract curvature at s_look_ahead
    auto [pathX, pathY, pathHeading, curvature_ahead_long, t] = path_->getInterpolatedReferencePoint(s_long_look_ahead);

    frenet_state_ = {s, d, theta_e, current_velocity_x, current_yaw_rate_, current_velocity_y};

    if (std::abs(d) > max_lateral_error_)
    {
        logger_.logMain("SAFETY: Lateral error limit exceeded: " + std::to_string(d), current_time);
        this->set_parameter(rclcpp::Parameter("emergency_stop", true));
        publishZeroControls();
        return;
    }

    double path_length = path_->getPathLength();
    double progress = s / path_length;
    if (progress >= 0.9999 && this->get_parameter("stop_on_trajectory_complete").as_bool())
    {
        logger_.logMain("🏁 Trajectory completed!", current_time);
        publishZeroControls();
        rclcpp::shutdown();
        return;
    }

    // 2. Timing preparazione
    auto prep_end_time = std::chrono::high_resolution_clock::now();

    // ---------------- ACTUATION ----------------
    double current_vy = frenet_state_[5];
    double current_vx = frenet_state_[3];

    // ===== LATERAL CONTROL =====
    double max_steering_change = 0.1; //rad / dt

    // Steering setpoint at the wheels
    double steering_rad = latPID_->compute_control(d, theta_e, curvature, current_velocity_x);
    // Steering setpoint at the steering wheel

    double raw_steering_input = steering_rad / steering_ratio_;

    // FILTER
    double filtered_steering_input = std::clamp(raw_steering_input, last_steering_actuation_ - max_steering_change, last_steering_actuation_ + max_steering_change);
    
    
    // ===== LONGITUDINAL CONTROL =====

    // longitudinal control setpoint
    double dynamic_target_speed = dynSpeedCalculator_->get_dynamic_setpoint_speed(curvature_ahead_long);
    double max_throttle_change = 0.03; // Maximum % change per loop (100Hz)

    double raw_throttle_input = lonPID_->compute_actuator_input(current_vx, current_vy, dynamic_target_speed);
    // FILTER
    double filtered_throttle_input = std::clamp(raw_throttle_input, last_throttle_actuation_ - max_throttle_change, last_throttle_actuation_ + max_throttle_change);

    if(control_loop_count_ == 0){
        filtered_throttle_input = raw_throttle_input;
        filtered_steering_input = raw_steering_input;    
    }
    last_throttle_actuation_ = filtered_throttle_input;
    last_steering_actuation_ = filtered_steering_input;
    
    // ==== PUBLISHING FILTERED CONTROLS ====
    publishControls(filtered_steering_input, filtered_throttle_input);
    // loop increment
    control_loop_count_++;

    // --- LOGGING ---
    logger_.logState(current_time, x_cart, y_cart, psi_cart, current_velocity_x, current_yaw_rate_, s, d, theta_e, progress);

    // 4. Timing Finale e Stampa a Video (REINSERITO)
    auto loop_end_time = std::chrono::high_resolution_clock::now();

    auto total_us = std::chrono::duration_cast<std::chrono::microseconds>(loop_end_time - loop_start_time).count();
    auto prep_us = std::chrono::duration_cast<std::chrono::microseconds>(prep_end_time - loop_start_time).count();

    // Stringa Stato
    std::string state_msg = "STATE: V=" + std::to_string(current_velocity_x) + "m/s, " +
                            "S=" + std::to_string(s);
    logger_.logDebug(state_msg, current_time);

    double current_speed = std::sqrt(std::pow(current_vx, 2) + std::pow(current_vy, 2));
    double speed_error = dynamic_target_speed - current_speed;

    std::string errors_msg = "ERRORS: D=" + std::to_string(d) + ", θ_e=" + std::to_string(theta_e) + " Speed Error: " + std::to_string(speed_error);
    logger_.logDebug(errors_msg, current_time);
}

void PIDPacsimNode::publishControls(double steering_wheel_rad, double acceleration)
{
    auto stamp = this->now();
    double t = (stamp - start_time_).seconds();

    pacsim::msg::StampedScalar steer_msg;
    steer_msg.stamp = stamp;
    steer_msg.value = steering_wheel_rad;
    steering_pub_->publish(steer_msg);

    pacsim::msg::Wheels torque_msg;
    torque_msg.stamp = stamp;

    double torque_rl = 0, torque_rr = 0, torque_fl = 0, torque_fr = 0;

    if (acceleration > 0)
    {
        // RWD Acceleration
        double torque = acceleration * max_torque_;
        torque_rl = torque;
        torque_rr = torque;
    }
    else
    {
        // 4-Wheel Braking (60/40 bias)
        double brake_torque = acceleration * max_torque_ * 7.5; // Gain più alto in frenata
        torque_fl = brake_torque * 0.3;
        torque_fr = brake_torque * 0.3;
        torque_rl = brake_torque * 0.2;
        torque_rr = brake_torque * 0.2;
    }

    torque_msg.fl = torque_fl;
    torque_msg.fr = torque_fr;
    torque_msg.rl = torque_rl;
    torque_msg.rr = torque_rr;
    torques_pub_->publish(torque_msg);

    // Log Control using Utils

    std::string control_msg = "=== APPLICAZIONE CONTROL === \n throttle:" + std::to_string(acceleration) + "% " + "steering" + std::to_string(steering_wheel_rad) + "rad";
    logger_.logControl(t, steering_wheel_rad * steering_ratio_, steering_wheel_rad, acceleration, torque_fl, torque_fr, torque_rl, torque_rr);
    double current_time = (this->now() - start_time_).seconds();
    logger_.logDebug(control_msg, current_time);

    publish_count_++;
}

void PIDPacsimNode::publishZeroControls()
{
    pacsim::msg::StampedScalar steer_msg;
    steer_msg.stamp = this->now();
    steer_msg.value = 0.0;
    steering_pub_->publish(steer_msg);

    pacsim::msg::Wheels torque_msg;
    torque_msg.stamp = this->now();
    torques_pub_->publish(torque_msg);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PIDPacsimNode>();

    std::signal(SIGINT, [](int)
                { rclcpp::shutdown(); });

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
