#ifndef PID_PACSIM_NODE_FIRST_LAP_H
#define PID_PACSIM_NODE_FIRST_LAP_H

#include <casadi/casadi.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// Pacsim Messages
#include "pacsim/msg/stamped_scalar.hpp"
#include "pacsim/msg/track.hpp"
#include "pacsim/msg/wheels.hpp"

// Internal Modules
#include "FrenetPath.hpp"
#include "PID_longitudinal.hpp"
#include "Utils.hpp"
#include "lateral_controller.hpp"

class dynamic_speed_calculator;

class PIDPacsimNode : public rclcpp::Node
{
public:
  PIDPacsimNode();
  ~PIDPacsimNode();

private:
  // --- Callbacks ---
  void trackCallback(const pacsim::msg::Track::SharedPtr msg);
  void centerline_rt_callback(const visualization_msgs::msg::MarkerArray::SharedPtr msg);
  void velocityCallback(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg);
  void controlLoop();

  // --- Helpers ---
  void publishControls(double steering_wheel_rad, double acceleration);
  void filterAndPublishControls(double raw_steering_wheel_rad, double raw_acceleration);
  void publishZeroControls();
  bool initializePID(const std::vector<double> &x_vals, const std::vector<double> &y_vals);
  bool updatePath(const std::vector<double> &x_vals, const std::vector<double> &y_vals);
  void recordControlErrors(double time, double d, double theta_e);
  void plotErrorsAtEnd();

  // --- Member Variables ---
  Utils::PIDLogger logger_;

  // ROS Publishers
  rclcpp::Publisher<pacsim::msg::StampedScalar>::SharedPtr steering_pub_;
  rclcpp::Publisher<pacsim::msg::Wheels>::SharedPtr torques_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr target_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr predicted_path_pub_;

  // ROS Subscribers
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr velocity_sub_;
  rclcpp::Subscription<pacsim::msg::Track>::SharedPtr track_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr centerline_front_sub_;

  // ROS Timer & Time
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::Time start_time_;

  // TF2
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // Control Logic Ptrs
  std::shared_ptr<Frenet::FrenetPath> path_;
  std::shared_ptr<lateral_controller> latPID_;
  std::shared_ptr<PID_longitudinal> lonPID_;
  std::shared_ptr<dynamic_speed_calculator> dynSpeedCalculator_;

  // State Variables
  std::vector<double> frenet_state_;
  double current_velocity_x = 0.0;
  double current_velocity_y = 0.0;
  double current_yaw_rate_ = 0.0;

  // Parameters
  double control_dt_;
  double max_torque_;
  double steering_ratio_;
  double max_lateral_error_;
  double centerline_offset_;
  double last_steering_actuation_;
  double last_throttle_actuation_;
  double max_steering_change_;
  double max_throttle_change_;
  std::string log_dir_;

  // Error history for post-run matplotlib plots.
  std::vector<double> error_times_;
  std::vector<double> lateral_errors_;
  std::vector<double> heading_errors_;

  // Counters & Flags
  size_t control_loop_count_ = 0;
  size_t velocity_count_ = 0;
  size_t publish_count_ = 0;
  bool velocity_received_ = false;
  bool track_received_ = false;
  bool is_shutting_down_ = false;
  bool rolling_centerline_mode_ = false;
  bool centerline_rt_initialized_ = false;
  bool errors_plotted_ = false;
};

#endif
