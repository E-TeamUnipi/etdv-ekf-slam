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
#include <mutex>
#include <memory>

#include "ekf_slam/EKF_Pose.h"

using std::placeholders::_1;

class EKFPoseNode : public rclcpp::Node {
public:
  EKFPoseNode(const rclcpp::NodeOptions & options) : Node("ekf_pose_node", options) {
    ekf_ = std::make_shared<EKFPose>();

    // --- PARAMETRI RUMORE EKF ---
    this->declare_parameter("process_noise_x", 0.0001);
    this->declare_parameter("process_noise_y", 0.0001);
    this->declare_parameter("process_noise_yaw", 0.0001);
    this->declare_parameter("process_noise_v", 0.05);
    this->declare_parameter("process_noise_vy", 0.05);
    this->declare_parameter("process_noise_omega", 0.005);
    
    // NUOVI RUMORI DI MISURA
    this->declare_parameter("encoder_noise_vx", 0.01);
    this->declare_parameter("kinematic_noise_vy", 0.05);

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

    // --- FLAG MODELLO ---
    this->declare_parameter("use_dynamic_model", true);
    
    // Assegnazione Variabili Locali (Rumore)
    double x = this->get_parameter("process_noise_x").as_double();
    double y = this->get_parameter("process_noise_y").as_double();
    double yaw = this->get_parameter("process_noise_yaw").as_double();
    double nv = this->get_parameter("process_noise_v").as_double();
    double nvy = this->get_parameter("process_noise_vy").as_double();
    double nw = this->get_parameter("process_noise_omega").as_double();
    double n_vx = this->get_parameter("encoder_noise_vx").as_double();
    double n_vy = this->get_parameter("kinematic_noise_vy").as_double();
    
    use_dynamic_model_ = this->get_parameter("use_dynamic_model").as_bool();

    // 1. Caricamento Rumore
    ekf_->setProcessNoise(x, y, yaw, nv, nvy, nw, n_vx, n_vy);
    
    // 2. Caricamento Parametri in EKF
    // Visto che in EKF_Pose.h non esistono le funzioni wrapper per la dinamica, 
    // dobbiamo implementare due piccole funzioni aggiuntive in EKF_Pose.cpp (vedi passaggio successivo)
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
    sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>("/pacsim/imu/cog_imu", 10, std::bind(&EKFPoseNode::imuCallback, this, _1));
    sub_wheels_ = this->create_subscription<pacsim::msg::Wheels>("/pacsim/wheelspeeds", 10, std::bind(&EKFPoseNode::wheelsCallback, this, _1));
    sub_steering_ = this->create_subscription<pacsim::msg::StampedScalar>("/pacsim/steeringFront", 10, std::bind(&EKFPoseNode::steeringCallback, this, _1));
    sub_vel_ = this->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>("/pacsim/velocity", 10, std::bind(&EKFPoseNode::velCallback, this, _1));
    
    // --- PUBLISHER ---
    pub_pose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/ekf_pose_only", 10);
    pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/ekf/odometry", 10);
    pub_vel_x_error_ = this->create_publisher<std_msgs::msg::Float64>("/ekf/error_vx", 10);
    pub_vel_y_error_ = this->create_publisher<std_msgs::msg::Float64>("/ekf/error_vy", 10);
    pub_omega_error_ = this->create_publisher<std_msgs::msg::Float64>("/ekf/error_omega", 10);
    pub_path_ = this->create_publisher<nav_msgs::msg::Path>("/ekf/trajectory", 10);
    pub_bias_omega_ = this->create_publisher<std_msgs::msg::Float64>("/ekf/bias_omega", 10);
    pub_imu_latency_ = this->create_publisher<std_msgs::msg::Float64>("/ekf/imu_latency_ms", 10);
    timer_path_ = rclcpp::create_timer(this, this->get_clock(), rclcpp::Duration::from_seconds(0.1), [this]() {this->publishPath();});

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    first_odom_ = true;
    RCLCPP_INFO(this->get_logger(), "EKF Odometry Node pulito e avviato.");
  }

private:

  void steeringCallback(const pacsim::msg::StampedScalar::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(ekf_mutex_);
      
      double steering_wheel_angle = -msg->value; 
      double inner_ratio = 0.255625;
      double outer_ratio = 0.20375;
      double avg_ratio = (inner_ratio + outer_ratio) / 2.0;
      
      last_delta_front_ = steering_wheel_angle * avg_ratio;
      has_steering_ = true;
  }

  void wheelsCallback(const pacsim::msg::Wheels::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(ekf_mutex_);
      
      constexpr double wheel_radius = 0.254;
      constexpr double gear_ratio = 3.0;
      constexpr double rpm_to_mps = (2.0 * M_PI * wheel_radius) / (60.0 * gear_ratio);

      double v_front = 0.5 * (msg->fl + msg->fr) * rpm_to_mps;
      double v_rear  = 0.5 * (msg->rl + msg->rr) * rpm_to_mps;

      last_vx_meas_ = 0.5 * (v_front + v_rear);

      // Differenza tra asse anteriore (proiettato lungo x) e posteriore: insensibile alla carreggiata in curva
      double axle_diff = std::abs(v_front * std::cos(last_delta_front_) - v_rear);

      if (!first_odom_ && has_imu_ && has_steering_) {
          ekf_->correctVelocity(
              last_vx_meas_, last_delta_front_, last_gyro_z_,
              last_ax_, last_ay_, axle_diff, use_dynamic_model_
          );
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

      // Gestione timestamp indietro (es. riavvio simulazione o loop rosbag)
      if (dt < -0.1) {
          RCLCPP_WARN(this->get_logger(), "Salto temporale negativo rilevato (dt=%.3f s): reset timestamp.", dt);
          last_update_time_ = now;
          return;
      }
      // Scarta pacchetti duplicati o leggermente fuori ordine
      if (dt <= 0.0) {
          return;
      }
      // Protezione contro buchi di comunicazione (evita integrazioni esplosive)
      if (dt > 0.2) {
          RCLCPP_WARN(this->get_logger(), "Gap IMU elevato (dt=%.3f s): salto step di predizione.", dt);
          last_update_time_ = now;
          return;
      }

      last_update_time_ = now;

      double ax = msg->linear_acceleration.x;
      double ay = msg->linear_acceleration.y;
      double gyro_z = msg->angular_velocity.z;

      last_gyro_z_ = gyro_z;
      last_ay_ = ay;
      last_ax_ = ax;
      has_imu_ = true;

      auto start_time = std::chrono::high_resolution_clock::now();

      // Solo predizione inerziale sul tick IMU
      ekf_->predict(ax, ay, gyro_z, dt);

      auto end_time = std::chrono::high_resolution_clock::now();
      auto duration_us = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time).count();
      
      std_msgs::msg::Float64 lat_msg;
      lat_msg.data = duration_us / 1000.0;
      pub_imu_latency_->publish(lat_msg);

      publishOdometry(now);
  }

  void publishOdometry(rclcpp::Time stamp) {
      if (first_odom_) return;
      
      Eigen::Matrix<double, 6, 1> state = ekf_->getState();
      Eigen::Matrix<double, 6, 6> P = ekf_->getCovariance();

      nav_msgs::msg::Odometry odom;
      odom.header.stamp = stamp;
      odom.header.frame_id = "map";
      odom.child_frame_id = "cog";

      odom.pose.pose.position.x = state(0);
      odom.pose.pose.position.y = state(1);
      odom.pose.pose.orientation.x = 0.0;
      odom.pose.pose.orientation.y = 0.0;
      odom.pose.pose.orientation.z = std::sin(state(2) * 0.5);
      odom.pose.pose.orientation.w = std::cos(state(2) * 0.5);
      odom.twist.twist.linear.x = state(3);
      odom.twist.twist.linear.y = state(4);
      odom.twist.twist.angular.z = last_gyro_z_ - state(5);

      odom.pose.covariance.fill(0.0);
      
      odom.pose.covariance[0]  = P(0,0);
      odom.pose.covariance[1]  = P(0,1);
      odom.pose.covariance[5]  = P(0,2);
      odom.pose.covariance[6]  = P(1,0);
      odom.pose.covariance[7]  = P(1,1);
      odom.pose.covariance[11] = P(1,2);
      odom.pose.covariance[30] = P(2,0);
      odom.pose.covariance[31] = P(2,1);
      odom.pose.covariance[35] = P(2,2);
      odom.twist.covariance[0] = P(3,3); 
      odom.twist.covariance[7] = P(4,4);

      pub_odom_->publish(odom);

      std_msgs::msg::Float64 bias_msg;
      bias_msg.data = state(5);
      pub_bias_omega_->publish(bias_msg);

      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = stamp;
      t.header.frame_id = "map";
      t.child_frame_id = "ekf_cog";

      t.transform.translation.x = state(0);
      t.transform.translation.y = state(1);
      t.transform.translation.z = 0.0;
      t.transform.rotation = odom.pose.pose.orientation; 

      tf_broadcaster_->sendTransform(t);

    //   path_msg_.header.stamp = stamp;
    //   path_msg_.header.frame_id = "map";

    //   geometry_msgs::msg::PoseStamped current_pose;
    //   current_pose.header.stamp = stamp;
    //   current_pose.header.frame_id = "map";
    //   current_pose.pose = odom.pose.pose;

    //   path_msg_.poses.push_back(current_pose);

    //   if (path_msg_.poses.size() > 10000) {
    //       path_msg_.poses.erase(path_msg_.poses.begin());
    //   }

    //   pub_path_->publish(path_msg_);
  }

  void publishPath() {
      Eigen::Matrix<double, 6, 1> state;
      rclcpp::Time stamp = this->now();
      
      {
          std::lock_guard<std::mutex> lock(ekf_mutex_);
          if (first_odom_) return;
          state = ekf_->getState();
      }

      geometry_msgs::msg::PoseStamped current_pose;
      current_pose.header.stamp = stamp;
      current_pose.header.frame_id = "map";
      current_pose.pose.position.x = state(0);
      current_pose.pose.position.y = state(1);
      current_pose.pose.orientation.x = 0;
      current_pose.pose.orientation.y = 0;
      current_pose.pose.orientation.z = std::sin(state(2) * 0.5);
      current_pose.pose.orientation.w = std::cos(state(2) * 0.5);

      path_msg_.header.stamp = stamp;
      path_msg_.header.frame_id = "map";
      path_msg_.poses.push_back(current_pose);

      // Ora puoi tenere anche 2000 o 3000 punti senza distruggere la rete!
      if (path_msg_.poses.size() > 2000) {
          path_msg_.poses.erase(path_msg_.poses.begin());
      }

      pub_path_->publish(path_msg_);
  }

  void velCallback(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg) {
      if (first_odom_) return; 

      double real_vx = msg->twist.twist.linear.x;
      double real_vy = msg->twist.twist.linear.y;
      
      Eigen::Matrix<double, 6, 1> state;
      {
          std::lock_guard<std::mutex> lock(ekf_mutex_);
          state = ekf_->getState();
      }
      double estimated_vx = state(3);
      double estimated_vy = state(4);
      
      std_msgs::msg::Float64 err_vx_msg;
      std_msgs::msg::Float64 err_vy_msg;
      
      err_vx_msg.data = std::abs(real_vx - estimated_vx);
      err_vy_msg.data = std::abs(real_vy - estimated_vy);
      
      pub_vel_x_error_->publish(err_vx_msg);
      pub_vel_y_error_->publish(err_vy_msg);

      double real_omega = msg->twist.twist.angular.z;
      
      // La nostra stima attuale
      double estimated_omega = last_gyro_z_ - state(5);
      
      std_msgs::msg::Float64 err_omega_msg;
      err_omega_msg.data = std::abs(real_omega - estimated_omega);
      pub_omega_error_->publish(err_omega_msg);
  }

  // =====================================================================
  // 7. VARIABILI DI CLASSE
  // =====================================================================
    
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr sub_vel_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<pacsim::msg::Wheels>::SharedPtr sub_wheels_;
  rclcpp::Subscription<pacsim::msg::StampedScalar>::SharedPtr sub_steering_;
  
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_vel_x_error_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_vel_y_error_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_bias_omega_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_imu_latency_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_omega_error_;
  
  rclcpp::TimerBase::SharedPtr timer_path_;
  
  nav_msgs::msg::Path path_msg_;
  
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<EKFPose> ekf_;
  std::mutex ekf_mutex_;
  rclcpp::Time last_update_time_;
  bool first_odom_;
  double last_vx_meas_ = 0.0;
  double last_delta_front_ = 0.0;
  double last_gyro_z_ = 0.0;
  double last_ay_ = 0.0;
  double last_ax_ = 0.0;
  bool use_dynamic_model_ = true;


  bool has_imu_ = false;
  bool has_steering_ = false;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto options = rclcpp::NodeOptions();
  options.parameter_overrides({{"use_sim_time", true}});
  rclcpp::spin(std::make_shared<EKFPoseNode>(options));
  rclcpp::shutdown();
  return 0;
}