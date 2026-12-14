#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <memory>
#include <stdexcept>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "car_vision/msg/target.hpp"
#include "geometry_msgs/msg/twist.hpp"

// ROS 2 Humble, C++17.
// Input: /vision/target; msg.depth must already be calibrated in metres.
// Output: /cmd_vel; rear-axle-centre forward speed and body yaw rate.
// Camera assumption: fixed, forward-facing, approximately level, unmirrored.
// wheelbase=0.25 m and camera_hfov_deg=60 are EXAMPLES. Set measured values.

// BEGIN CONTROL CORE
namespace vision_follow
{
constexpr double kPi = 3.14159265358979323846;

struct Parameters
{
  double target_depth{0.5};
  double depth_deadband{0.05};
  double resume_margin{0.10};
  double angular_deadband{0.03};
  double kp_linear{0.5};
  double max_speed{0.5};
  double max_acceleration{0.3};
  double max_deceleration{0.50};
  double wheelbase{0.25};
  double camera_hfov_deg{60.0};
  double camera_forward_offset{0.0};
  double min_lookahead{0.40};
  double max_curvature{0.80};
  double max_steer_deg{12.0};
  double max_steer_rate_deg_s{20.0};
  double max_angular_speed{0.32};
  double target_timeout{0.50};
  double depth_filter_tau{0.12};
  double offset_filter_tau{0.04};
  int median_window{3};

  void validate() const
  {
    const double positive[] = {
      target_depth, resume_margin, kp_linear, max_speed,
      max_acceleration, max_deceleration, wheelbase, min_lookahead,
      max_curvature, max_steer_deg, max_steer_rate_deg_s,
      max_angular_speed, target_timeout};
    for (double value : positive) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("Positive controller parameters must be finite and > 0");
      }
    }
    if (!std::isfinite(depth_deadband) || depth_deadband < 0.0 ||
      !std::isfinite(angular_deadband) || angular_deadband < 0.0 ||
      angular_deadband >= 1.0 ||
      !std::isfinite(depth_filter_tau) || depth_filter_tau < 0.0 ||
      !std::isfinite(offset_filter_tau) || offset_filter_tau < 0.0 ||
      !std::isfinite(camera_forward_offset) || camera_forward_offset < 0.0 ||
      !std::isfinite(camera_hfov_deg) || camera_hfov_deg <= 1.0 ||
      camera_hfov_deg >= 179.0 || max_steer_deg >= 60.0 ||
      median_window < 1 || median_window > 9 || median_window % 2 == 0)
    {
      throw std::invalid_argument("Invalid geometry, filter, deadband or median_window parameter");
    }
  }
};

struct Command
{
  double speed{0.0};
  double yaw_rate{0.0};
  double steer_rad{0.0};
  const char * state{"WAITING"};
};

double move_towards(double value, double goal, double max_step)
{
  return value + std::clamp(goal - value, -max_step, max_step);
}

double median(const std::deque<double> & history)
{
  std::vector<double> sorted(history.begin(), history.end());
  std::sort(sorted.begin(), sorted.end());
  const auto middle = sorted.size() / 2;
  if (sorted.size() % 2 == 0) {
    return (sorted[middle - 1] + sorted[middle]) * 0.5;
  }
  return sorted[middle];
}

class Controller
{
public:
  explicit Controller(const Parameters & parameters) : p_(parameters)
  {
    p_.validate();
    steer_limit_ = std::min(
      p_.max_steer_deg * kPi / 180.0,
      std::atan(p_.wheelbase * p_.max_curvature));
    steer_rate_ = p_.max_steer_rate_deg_s * kPi / 180.0;
    half_fov_tan_ = std::tan(p_.camera_hfov_deg * kPi / 360.0);
  }

  void observe(bool found, double depth, double offset, double now)
  {
    // Reject invalid data before it can enter any filter.
    current_valid_ = found && std::isfinite(depth) && depth > 0.0 &&
      std::isfinite(offset) && std::abs(offset) <= 1.05;
    if (!current_valid_) {
      return;
    }

    offset = std::clamp(offset, -1.0, 1.0);
    const double sample_dt = filter_ready_ ? now - last_valid_time_ : 0.0;
    if (!filter_ready_ || sample_dt > p_.target_timeout) {
      depth_history_.clear();
      filtered_depth_ = depth;
      filtered_offset_ = offset;
      speed_ = 0.0;
      steer_ = 0.0;
      holding_ = true;
      filter_ready_ = true;
    }

    depth_history_.push_back(depth);
    if (depth_history_.size() > static_cast<std::size_t>(p_.median_window)) {
      depth_history_.pop_front();
    }

    // Update once per new measurement, using its actual reception interval.
    // Keep lateral filtering short: steering needs fresh information.
    filtered_depth_ = low_pass(
      filtered_depth_, median(depth_history_), sample_dt, p_.depth_filter_tau);
    filtered_offset_ = low_pass(
      filtered_offset_, offset, sample_dt, p_.offset_filter_tau);

    last_valid_time_ = now;
    have_valid_sample_ = true;
  }

  Command step(double now)
  {
    const double dt = have_tick_ ? std::clamp(now - last_tick_time_, 0.0, 0.10) : 0.05;
    have_tick_ = true;
    last_tick_time_ = now;

    if (!have_valid_sample_ || now - last_valid_time_ > p_.target_timeout) {
      speed_ = 0.0;
      steer_ = 0.0;
      holding_ = true;
      filter_ready_ = false;
      return command(have_valid_sample_ ? "STALE" : "WAITING");
    }

    if (!current_valid_) {
      // Brake on an explicit lost/invalid observation. Never accelerate on stale features.
      // Hold the current bounded turn while decelerating, then clear it at zero speed.
      speed_ = move_towards(speed_, 0.0, p_.max_deceleration * dt);
      if (speed_ == 0.0) {
        steer_ = 0.0;
      }
      return command("LOST_BRAKING");
    }

    const double stop_depth = p_.target_depth + p_.depth_deadband;
    if (holding_) {
      if (filtered_depth_ > stop_depth + p_.resume_margin) {
        holding_ = false;
      }
    } else if (filtered_depth_ <= stop_depth) {
      holding_ = true;
    }

    if (holding_) {
      // Entering the stop band always produces zero forward speed.
      speed_ = 0.0;
      steer_ = 0.0;
      return command("HOLD");
    }

    double offset = filtered_offset_;
    if (std::abs(offset) < p_.angular_deadband) {
      offset = 0.0;
    }

    // Approximate target ground-plane coordinates in the rear-axle frame.
    // Camera optical x points right; vehicle y points left.
    const double x = filtered_depth_ + p_.camera_forward_offset;
    const double y = -filtered_depth_ * offset * half_fov_tan_;
    const double lookahead_squared = std::max(
      x * x + y * y, p_.min_lookahead * p_.min_lookahead);

    // Pure-pursuit curvature to the observed target point.
    const double requested_curvature = 2.0 * y / lookahead_squared;
    const double requested_steer = std::clamp(
      std::atan(p_.wheelbase * requested_curvature), -steer_limit_, steer_limit_);
    steer_ = move_towards(steer_, requested_steer, steer_rate_ * dt);

    const double remaining = std::max(0.0, filtered_depth_ - stop_depth);
    const double alignment_scale = 1.0 / (1.0 + 1.5 * std::abs(offset));
    // P uses error to target_depth; the stop band terminates approach in finite time.
    const double distance_error = std::max(0.0, filtered_depth_ - p_.target_depth);
    const double desired_speed = std::min(p_.max_speed, p_.kp_linear * distance_error) *
      alignment_scale;
    const double acceleration = desired_speed >= speed_ ?
      p_.max_acceleration : p_.max_deceleration;
    speed_ = move_towards(speed_, desired_speed, acceleration * dt);

    // Limit speed by remaining distance and by the yaw-rate ceiling.
    // Keep omega/v consistent with the rate-limited steering angle.
    speed_ = std::min(speed_, std::sqrt(2.0 * p_.max_deceleration * remaining));
    const double curvature = std::tan(steer_) / p_.wheelbase;
    if (std::abs(curvature) > 1e-9) {
      speed_ = std::min(speed_, p_.max_angular_speed / std::abs(curvature));
    }

    return command("FOLLOW");
  }

  double depth() const { return filtered_depth_; }
  double offset() const { return filtered_offset_; }
  double steer_limit() const { return steer_limit_; }

private:
  static double low_pass(double previous, double value, double dt, double tau)
  {
    const double alpha = tau == 0.0 ? 1.0 : -std::expm1(-std::max(0.0, dt) / tau);
    return previous + alpha * (value - previous);
  }

  Command command(const char * state) const
  {
    return {speed_, speed_ * std::tan(steer_) / p_.wheelbase, steer_, state};
  }

  Parameters p_;
  double steer_limit_{0.0};
  double steer_rate_{0.0};
  double half_fov_tan_{0.0};
  std::deque<double> depth_history_;
  double filtered_depth_{0.0};
  double filtered_offset_{0.0};
  double last_valid_time_{0.0};
  double last_tick_time_{0.0};
  double speed_{0.0};
  double steer_{0.0};
  bool have_valid_sample_{false};
  bool current_valid_{false};
  bool filter_ready_{false};
  bool have_tick_{false};
  bool holding_{true};
};
}  // namespace vision_follow
// END CONTROL CORE

class VisionFollowNode : public rclcpp::Node
{
public:
  VisionFollowNode() : Node("vision_follow_node")
  {
    vision_follow::Parameters p;
    p.target_depth = declare_parameter<double>("target_depth", p.target_depth);
    p.depth_deadband = declare_parameter<double>("depth_deadband", p.depth_deadband);
    p.resume_margin = declare_parameter<double>("resume_margin", p.resume_margin);
    p.angular_deadband = declare_parameter<double>("angular_deadband", p.angular_deadband);
    p.kp_linear = declare_parameter<double>("kp_linear", p.kp_linear);
    p.max_speed = declare_parameter<double>("max_speed", p.max_speed);
    p.max_acceleration = declare_parameter<double>("max_acceleration", p.max_acceleration);
    p.max_deceleration = declare_parameter<double>("max_deceleration", p.max_deceleration);
    p.wheelbase = declare_parameter<double>("wheelbase", p.wheelbase);
    p.camera_hfov_deg = declare_parameter<double>("camera_hfov_deg", p.camera_hfov_deg);
    p.camera_forward_offset = declare_parameter<double>(
      "camera_forward_offset", p.camera_forward_offset);
    p.min_lookahead = declare_parameter<double>("min_lookahead", p.min_lookahead);
    p.max_curvature = declare_parameter<double>("max_curvature", p.max_curvature);
    p.max_steer_deg = declare_parameter<double>("max_steer_deg", p.max_steer_deg);
    p.max_steer_rate_deg_s = declare_parameter<double>(
      "max_steer_rate_deg_s", p.max_steer_rate_deg_s);
    p.max_angular_speed = declare_parameter<double>("max_angular_speed", p.max_angular_speed);
    p.target_timeout = declare_parameter<double>("target_timeout", p.target_timeout);
    p.depth_filter_tau = declare_parameter<double>("depth_filter_tau", p.depth_filter_tau);
    p.offset_filter_tau = declare_parameter<double>("offset_filter_tau", p.offset_filter_tau);
    p.median_window = declare_parameter<int>("median_window", p.median_window);

    controller_ = std::make_unique<vision_follow::Controller>(p);
    publisher_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", rclcpp::QoS(1));
    auto qos = rclcpp::SensorDataQoS();
    qos.keep_last(1);
    subscription_ = create_subscription<car_vision::msg::Target>(
      "/vision/target", qos,
      [this](car_vision::msg::Target::ConstSharedPtr msg) {
        controller_->observe(msg->found, msg->depth, msg->offset_x, now_seconds());
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { control_tick(); });

    RCLCPP_INFO(
      get_logger(),
      "Ready: stop<=%.2f m, resume>%.2f m, vmax=%.2f m/s; "
      "wheelbase=%.3f m, HFOV=%.1f deg, camera_forward_offset=%.3f m; "
      "effective steering limit=%.2f deg, steering rate<=%.1f deg/s; "
      "depth must already be calibrated in metres",
      p.target_depth + p.depth_deadband,
      p.target_depth + p.depth_deadband + p.resume_margin,
      p.max_speed, p.wheelbase, p.camera_hfov_deg, p.camera_forward_offset,
      controller_->steer_limit() * 180.0 / vision_follow::kPi,
      p.max_steer_rate_deg_s);
  }

private:
  static double now_seconds()
  {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void control_tick()
  {
    const auto output = controller_->step(now_seconds());
    geometry_msgs::msg::Twist msg;
    msg.linear.x = output.speed;
    msg.angular.z = output.yaw_rate;
    publisher_->publish(msg);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 500,
      "state=%s depth=%.3f offset=%.3f vx=%.3f wz=%.3f steer_cmd=%.2f deg",
      output.state, controller_->depth(), controller_->offset(),
      output.speed, output.yaw_rate, output.steer_rad * 180.0 / vision_follow::kPi);
  }

  std::unique_ptr<vision_follow::Controller> controller_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<car_vision::msg::Target>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<VisionFollowNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("vision_follow_node"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
