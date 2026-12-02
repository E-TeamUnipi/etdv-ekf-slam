#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include "pacsim/msg/wheels.hpp"
#include "pacsim/msg/stamped_scalar.hpp"
#include <std_msgs/msg/float64.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include "ekf_slam/EKF_Pose.h"

using std::placeholders::_1;

class EKFPoseNode : public rclcpp::Node {
public:
  explicit EKFPoseNode(const rclcpp::NodeOptions & options)
  : Node("ekf_node", options) {
    ekf_ = std::make_shared<EKFPose>();

    // --- PARAMETRI RUMORE EKF (Q a tempo continuo, R discreta) ---
    this->declare_parameter("process_noise_x", 0.0);
    this->declare_parameter("process_noise_y", 0.0);
    this->declare_parameter("process_noise_yaw", 0.05);
    this->declare_parameter("process_noise_v", 0.05);
    this->declare_parameter("process_noise_vy", 0.05);
    this->declare_parameter("process_noise_omega", 0.002);

    this->declare_parameter("encoder_noise_vx", 0.02);
    this->declare_parameter("kinematic_noise_vy", 0.25);
    this->declare_parameter("gyro_noise_std", 0.005);

    // --- PARAMETRI DINAMICA VEICOLO ---
    this->declare_parameter("mass", 230.0);
    this->declare_parameter("Izz", 150.0);
    this->declare_parameter("lf", 0.69);
    this->declare_parameter("lr", 0.84);
    this->declare_parameter("cla", 4.2);
    this->declare_parameter("aero_area", 1.0);

    // --- PARAMETRI GOMME PACEJKA ---
    this->declare_parameter("Blat", 10.0);
    this->declare_parameter("Clat", -1.39);
    this->declare_parameter("Dlat", 1.6);
    this->declare_parameter("Elat", 1.0);

    // --- PARAMETRI TRASMISSIONE E STERZO ---
    this->declare_parameter("wheel_radius", 0.254);
    this->declare_parameter("gear_ratio", 3.0);
    this->declare_parameter("steering_inner_ratio", 0.255625);
    this->declare_parameter("steering_outer_ratio", 0.20375);
    this->declare_parameter("invert_steering", true);

    // --- FRAME, TF E DEBUG ---
    this->declare_parameter("use_dynamic_model", true);
    this->declare_parameter("odom_frame_id", std::string("map"));
    this->declare_parameter("base_frame_id", std::string("cog"));
    this->declare_parameter("tf_child_frame_id", std::string("ekf_cog"));
    this->declare_parameter("publish_tf", true);
    this->declare_parameter("publish_path", true);
    this->declare_parameter("path_publish_period_s", 0.5);
    this->declare_parameter("max_path_length", 500);
    this->declare_parameter("enable_gt_debug", true);

    // Lettura parametri rumore
    double nx   = this->get_parameter("process_noise_x").as_double();
    double ny   = this->get_parameter("process_noise_y").as_double();
    double nyaw = this->get_parameter("process_noise_yaw").as_double();
    double nv   = this->get_parameter("process_noise_v").as_double();
    double nvy  = this->get_parameter("process_noise_vy").as_double();
    double nw   = this->get_parameter("process_noise_omega").as_double();
    double n_vx = this->get_parameter("encoder_noise_vx").as_double();
    double n_vy = this->get_parameter("kinematic_noise_vy").as_double();
    gyro_noise_var_ = std::pow(this->get_parameter("gyro_noise_std").as_double(), 2);

    // Lettura parametri trasmissione e sterzo
    double wheel_radius = this->get_parameter("wheel_radius").as_double();
    double gear_ratio   = this->get_parameter("gear_ratio").as_double();
    rpm_to_mps_ = (2.0 * M_PI * wheel_radius) / (60.0 * gear_ratio);

    double inner_ratio = this->get_parameter("steering_inner_ratio").as_double();
    double outer_ratio = this->get_parameter("steering_outer_ratio").as_double();
    steering_avg_ratio_ = 0.5 * (inner_ratio + outer_ratio);
    steering_sign_ = this->get_parameter("invert_steering").as_bool() ? -1.0 : 1.0;

    // Lettura flag operativi e frame
    use_dynamic_model_ = this->get_parameter("use_dynamic_model").as_bool();
    odom_frame_id_     = this->get_parameter("odom_frame_id").as_string();
    base_frame_id_     = this->get_parameter("base_frame_id").as_string();
    tf_child_frame_id_ = this->get_parameter("tf_child_frame_id").as_string();
    publish_tf_        = this->get_parameter("publish_tf").as_bool();
    publish_path_      = this->get_parameter("publish_path").as_bool();
    max_path_length_   = static_cast<size_t>(std::max<int64_t>(1, this->get_parameter("max_path_length").as_int()));
    enable_gt_debug_   = this->get_parameter("enable_gt_debug").as_bool();

    // Configurazione core EKF
    ekf_->setProcessNoise(nx, ny, nyaw, nv, nvy, nw, n_vx, n_vy);
    ekf_->setDynamicsVehicleParams(
        this->get_parameter("mass").as_double(),
        this->get_parameter("Izz").as_double(),
        this->get_parameter("lf").as_double(),
        this->get_parameter("lr").as_double(),
        this->get_parameter("cla").as_double(),
        this->get_parameter("aero_area").as_double()
    );
    ekf_->setDynamicsTireParams(
        this->get_parameter("Blat").as_double(),
        this->get_parameter("Clat").as_double(),
        this->get_parameter("Dlat").as_double(),
        this->get_parameter("Elat").as_double()
    );

    // --- SUBSCRIBER ---
    sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/pacsim/imu/cog_imu", 10, std::bind(&EKFPoseNode::imuCallback, this, _1));
    sub_wheels_ = this->create_subscription<pacsim::msg::Wheels>(
        "/pacsim/wheelspeeds", 10, std::bind(&EKFPoseNode::wheelsCallback, this, _1));
    sub_steering_ = this->create_subscription<pacsim::msg::StampedScalar>(
        "/pacsim/steeringFront", 10, std::bind(&EKFPoseNode::steeringCallback, this, _1));

    // --- PUBLISHER PRINCIPALI ---
    pub_odom_        = this->create_publisher<nav_msgs::msg::Odometry>("/ekf/odometry", 10);
    pub_bias_omega_  = this->create_publisher<std_msgs::msg::Float64>("/ekf/bias_omega", 10);
    pub_imu_latency_ = this->create_publisher<std_msgs::msg::Float64>("/ekf/imu_latency_ms", 10);

    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    if (publish_path_) {
      double path_period = this->get_parameter("path_publish_period_s").as_double();
      pub_path_ = this->create_publisher<nav_msgs::msg::Path>("/ekf/trajectory", 10);
      timer_path_ = rclcpp::create_timer(
          this, this->get_clock(), rclcpp::Duration::from_seconds(path_period),
          [this]() { this->publishPath(); });
    }

    if (enable_gt_debug_) {
      sub_vel_ = this->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
          "/pacsim/velocity", 10, std::bind(&EKFPoseNode::velCallback, this, _1));
      pub_vel_x_error_ = this->create_publisher<std_msgs::msg::Float64>("/ekf/error_vx", 10);
      pub_vel_y_error_ = this->create_publisher<std_msgs::msg::Float64>("/ekf/error_vy", 10);
      pub_omega_error_ = this->create_publisher<std_msgs::msg::Float64>("/ekf/error_omega", 10);
    }

    first_odom_ = true;
    RCLCPP_INFO(
        this->get_logger(),
        "EKF Odometry Node avviato (dynamic=%s, tf=%s [%s->%s], path=%s, gt_debug=%s).",
        use_dynamic_model_ ? "true" : "false",
        publish_tf_ ? "on" : "off",
        odom_frame_id_.c_str(), tf_child_frame_id_.c_str(),
        publish_path_ ? "on" : "off",
        enable_gt_debug_ ? "on" : "off");
  }

private:
  void steeringCallback(const pacsim::msg::StampedScalar::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(ekf_mutex_);
    last_delta_front_ = (steering_sign_ * msg->value) * steering_avg_ratio_;
    has_steering_ = true;
  }

  void wheelsCallback(const pacsim::msg::Wheels::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(ekf_mutex_);

    double v_front = 0.5 * (msg->fl + msg->fr) * rpm_to_mps_;
    double v_rear  = 0.5 * (msg->rl + msg->rr) * rpm_to_mps_;

    last_vx_meas_ = 0.5 * (v_front + v_rear);
    double axle_diff = std::abs(v_front * std::cos(last_delta_front_) - v_rear);

    if (!first_odom_ && has_imu_ && has_steering_) {
      ekf_->correctVelocity(
          last_vx_meas_, last_delta_front_, last_gyro_z_,
          last_ax_, last_ay_, axle_diff, use_dynamic_model_);
    }
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(ekf_mutex_);

    rclcpp::Time now(msg->header.stamp, this->get_clock()->get_clock_type());
    if (first_odom_) {
      last_update_time_ = now;
      first_odom_ = false;
      return;
    }

    double dt = (now - last_update_time_).seconds();

    if (dt < -0.1) {
      RCLCPP_WARN(this->get_logger(), "Salto temporale negativo (dt=%.3f s): reset timestamp.", dt);
      last_update_time_ = now;
      return;
    }
    if (dt <= 0.0) {
      return;
    }
    if (dt > 0.2) {
      RCLCPP_WARN(this->get_logger(), "Gap IMU elevato (dt=%.3f s): salto predizione.", dt);
      last_update_time_ = now;
      return;
    }

    last_update_time_ = now;

    double ax     = msg->linear_acceleration.x;
    double ay     = msg->linear_acceleration.y;
    double gyro_z = msg->angular_velocity.z;

    last_ax_     = ax;
    last_ay_     = ay;
    last_gyro_z_ = gyro_z;
    has_imu_     = true;

    auto start_time = std::chrono::high_resolution_clock::now();
    ekf_->predict(ax, ay, gyro_z, dt);
    auto end_time = std::chrono::high_resolution_clock::now();

    std_msgs::msg::Float64 lat_msg;
    lat_msg.data = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    pub_imu_latency_->publish(lat_msg);

    publishOdometry(now);
  }

  void publishOdometry(const rclcpp::Time & stamp) {
    if (first_odom_) return;

    Eigen::Matrix<double, 6, 1> state = ekf_->getState();
    Eigen::Matrix<double, 6, 6> P     = ekf_->getCovariance();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp    = stamp;
    odom.header.frame_id = odom_frame_id_;
    odom.child_frame_id  = base_frame_id_;

    odom.pose.pose.position.x    = state(0);
    odom.pose.pose.position.y    = state(1);
    odom.pose.pose.position.z    = 0.0;
    odom.pose.pose.orientation.x = 0.0;
    odom.pose.pose.orientation.y = 0.0;
    odom.pose.pose.orientation.z = std::sin(state(2) * 0.5);
    odom.pose.pose.orientation.w = std::cos(state(2) * 0.5);

    odom.twist.twist.linear.x  = state(3);
    odom.twist.twist.linear.y  = state(4);
    odom.twist.twist.angular.z = last_gyro_z_ - state(5);

    odom.pose.covariance.fill(0.0);
    odom.pose.covariance[0]  = P(0, 0);
    odom.pose.covariance[1]  = P(0, 1);
    odom.pose.covariance[5]  = P(0, 2);
    odom.pose.covariance[6]  = P(1, 0);
    odom.pose.covariance[7]  = P(1, 1);
    odom.pose.covariance[11] = P(1, 2);
    odom.pose.covariance[30] = P(2, 0);
    odom.pose.covariance[31] = P(2, 1);
    odom.pose.covariance[35] = P(2, 2);

    odom.twist.covariance.fill(0.0);
    odom.twist.covariance[0]  = P(3, 3);
    odom.twist.covariance[1]  = P(3, 4);
    odom.twist.covariance[6]  = P(4, 3);
    odom.twist.covariance[7]  = P(4, 4);
    odom.twist.covariance[35] = P(5, 5) + gyro_noise_var_;

    pub_odom_->publish(odom);

    std_msgs::msg::Float64 bias_msg;
    bias_msg.data = state(5);
    pub_bias_omega_->publish(bias_msg);

    if (publish_tf_ && tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp            = stamp;
      t.header.frame_id         = odom_frame_id_;
      t.child_frame_id          = tf_child_frame_id_;
      t.transform.translation.x = state(0);
      t.transform.translation.y = state(1);
      t.transform.translation.z = 0.0;
      t.transform.rotation      = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(t);
    }
  }

  void publishPath() {
    Eigen::Matrix<double, 6, 1> state;
    rclcpp::Time stamp;
    {
      std::lock_guard<std::mutex> lock(ekf_mutex_);
      if (first_odom_) return;
      state = ekf_->getState();
      stamp = last_update_time_;
    }

    geometry_msgs::msg::PoseStamped current_pose;
    current_pose.header.stamp       = stamp;
    current_pose.header.frame_id    = odom_frame_id_;
    current_pose.pose.position.x    = state(0);
    current_pose.pose.position.y    = state(1);
    current_pose.pose.orientation.x = 0.0;
    current_pose.pose.orientation.y = 0.0;
    current_pose.pose.orientation.z = std::sin(state(2) * 0.5);
    current_pose.pose.orientation.w = std::cos(state(2) * 0.5);

    path_msg_.header.stamp    = stamp;
    path_msg_.header.frame_id = odom_frame_id_;
    path_msg_.poses.push_back(current_pose);

    if (path_msg_.poses.size() > max_path_length_) {
      path_msg_.poses.erase(path_msg_.poses.begin());
    }

    pub_path_->publish(path_msg_);
  }

  void velCallback(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg) {
    Eigen::Matrix<double, 6, 1> state;
    double gyro_z = 0.0;
    {
      std::lock_guard<std::mutex> lock(ekf_mutex_);
      if (first_odom_) return;
      state  = ekf_->getState();
      gyro_z = last_gyro_z_;
    }

    std_msgs::msg::Float64 err_vx_msg, err_vy_msg, err_omega_msg;
    err_vx_msg.data    = std::abs(msg->twist.twist.linear.x - state(3));
    err_vy_msg.data    = std::abs(msg->twist.twist.linear.y - state(4));
    err_omega_msg.data = std::abs(msg->twist.twist.angular.z - (gyro_z - state(5)));

    pub_vel_x_error_->publish(err_vx_msg);
    pub_vel_y_error_->publish(err_vy_msg);
    pub_omega_error_->publish(err_omega_msg);
  }

  // Subscriber & Publisher
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<pacsim::msg::Wheels>::SharedPtr sub_wheels_;
  rclcpp::Subscription<pacsim::msg::StampedScalar>::SharedPtr sub_steering_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr sub_vel_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_bias_omega_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_imu_latency_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_vel_x_error_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_vel_y_error_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_omega_error_;

  rclcpp::TimerBase::SharedPtr timer_path_;
  nav_msgs::msg::Path path_msg_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Core & sincronizzazione
  std::shared_ptr<EKFPose> ekf_;
  std::mutex ekf_mutex_;
  rclcpp::Time last_update_time_;

  bool first_odom_   = true;
  bool has_imu_      = false;
  bool has_steering_ = false;

  double last_vx_meas_     = 0.0;
  double last_delta_front_ = 0.0;
  double last_gyro_z_      = 0.0;
  double last_ax_          = 0.0;
  double last_ay_          = 0.0;

  // Parametri cachati
  bool use_dynamic_model_  = true;
  bool publish_tf_         = true;
  bool publish_path_       = true;
  bool enable_gt_debug_    = true;
  size_t max_path_length_  = 500;
  double rpm_to_mps_       = 0.0;
  double steering_avg_ratio_ = 0.2296875;
  double steering_sign_    = -1.0;
  double gyro_noise_var_   = 2.5e-5;

  std::string odom_frame_id_;
  std::string base_frame_id_;
  std::string tf_child_frame_id_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  // use_sim_time non più hardcoded: viene passato dal launch file (true in PacSim, false sull'auto)
  auto options = rclcpp::NodeOptions();
  rclcpp::spin(std::make_shared<EKFPoseNode>(options));
  rclcpp::shutdown();
  return 0;
}