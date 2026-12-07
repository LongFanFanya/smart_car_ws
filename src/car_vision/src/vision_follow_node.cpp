#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "car_vision/msg/target.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

// ============================================================
// 视觉跟随节点（深度版）
//
// 输入：/vision/target（car_vision::msg::Target，含 depth 实测米）
// 输出：/cmd_vel（geometry_msgs::msg::Twist）
//
// 控制策略：
//   - found == false：平滑减速停车（非急停）
//   - 线速度：根据目标中心实测深度 depth 做 PID 控制，
//     depth 越大（目标越远）速度越快，越近越慢直至停车
//   - 角速度：根据归一化偏移 offset_x 做 PID 控制
//   - depth / offset_x 先经过一阶低通滤波，抑制抖动
//   - depth 与 offset_x 均设死区；输出经非对称 slew-rate 限幅，
//     加速慢、减速快，消除起步蹿与停车急停
// ============================================================

class VisionFollowNode : public rclcpp::Node
{
public:
  VisionFollowNode()
  : Node("vision_follow_node")
  {
    target_depth_ = declare_parameter<double>("target_depth", 0.2);
    depth_deadband_ = declare_parameter<double>("depth_deadband", 0.05);
    angular_deadband_ = declare_parameter<double>("angular_deadband", 0.05);
    max_speed_ = declare_parameter<double>("max_speed", 0.28);
    max_linear_accel_ = declare_parameter<double>("max_linear_accel", 0.15);
    max_linear_decel_ = declare_parameter<double>("max_linear_decel", 0.5);
    kp_linear_ = declare_parameter<double>("kp_linear", 0.2);
    ki_linear_ = declare_parameter<double>("ki_linear", 0.05);
    kd_linear_ = declare_parameter<double>("kd_linear", 0.1);
    kp_angular_ = declare_parameter<double>("kp_angular", 0.5);
    ki_angular_ = declare_parameter<double>("ki_angular", 0.02);
    kd_angular_ = declare_parameter<double>("kd_angular", 0.05);
    max_angular_ = declare_parameter<double>("max_angular", 0.6);
    max_angular_accel_ = declare_parameter<double>("max_angular_accel", 1.2);
    max_angular_decel_ = declare_parameter<double>("max_angular_decel", 2.5);
    target_timeout_ = declare_parameter<double>("target_timeout", 0.5);
    filter_alpha_ = declare_parameter<double>("filter_alpha", 0.3);

    publisher_ = create_publisher<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(1));

    auto target_qos = rclcpp::SensorDataQoS();
    target_qos.keep_last(1);

    subscription_ = create_subscription<car_vision::msg::Target>(
      "/vision/target",
      target_qos,
      [this](car_vision::msg::Target::ConstSharedPtr msg) {
        targetCallback(*msg);
      });

    timer_ = create_wall_timer(50ms, [this]() { timerCallback(); });

    RCLCPP_INFO(
      get_logger(),
      "Vision follow ready: target_depth=%.2f m, "
      "depth_deadband=%.2f m, angular_deadband=%.3f, "
      "max_speed=%.3f m/s, accel=%.3f decel=%.3f m/s^2, "
      "linear PID kp=%.3f ki=%.3f kd=%.3f, "
      "angular PID kp=%.3f ki=%.3f kd=%.3f, "
      "max_angular=%.3f rad/s, accel=%.3f decel=%.3f rad/s^2, "
      "target_timeout=%.2f s, filter_alpha=%.2f",
      target_depth_, depth_deadband_, angular_deadband_, max_speed_,
      max_linear_accel_, max_linear_decel_,
      kp_linear_, ki_linear_, kd_linear_,
      kp_angular_, ki_angular_, kd_angular_,
      max_angular_, max_angular_accel_, max_angular_decel_,
      target_timeout_, filter_alpha_);
  }

private:
  void targetCallback(const car_vision::msg::Target & msg)
  {
    last_target_time_ = std::chrono::steady_clock::now();
    have_target_ = true;
    found_ = msg.found;
    depth_valid_ = (msg.depth > 0.0);

    if (!found_) {
      // 目标丢失：复位积分/微分状态，速度由定时器平滑降到零。
      // 滤波值保持不变，恢复目标时能平滑过渡而不是跳变。
      integral_linear_ = 0.0;
      integral_angular_ = 0.0;
      prev_depth_valid_ = false;
      prev_offset_valid_ = false;
      return;
    }

    // ---------- 一阶低通滤波 ----------
    // y = alpha * x + (1 - alpha) * y_prev，alpha 越小越平滑但滞后越大。
    if (!filter_initialized_) {
      filtered_depth_ = msg.depth;
      filtered_offset_x_ = msg.offset_x;
      filter_initialized_ = true;
    } else {
      // 深度无效时保持上一次滤波值，避免把无效值滤波进来。
      if (depth_valid_) {
        filtered_depth_ =
          filter_alpha_ * msg.depth +
          (1.0 - filter_alpha_) * filtered_depth_;
      }

      filtered_offset_x_ =
        filter_alpha_ * msg.offset_x +
        (1.0 - filter_alpha_) * filtered_offset_x_;
    }
  }

  void timerCallback()
  {
    geometry_msgs::msg::Twist command;

    const auto now = std::chrono::steady_clock::now();

    const double elapsed = std::chrono::duration<double>(
      now - last_target_time_).count();

    const bool timed_out = !have_target_ || elapsed > target_timeout_;

    // 时间步长（用于 PID 积分/微分与输出限幅）。
    double dt = 0.05;
    if (last_control_time_ != std::chrono::steady_clock::time_point{}) {
      dt = std::chrono::duration<double>(now - last_control_time_).count();
      if (dt <= 0.0 || dt > 0.2) {
        dt = 0.05;
      }
    }
    last_control_time_ = now;

    const bool following = !timed_out && found_;

    // 目标速度：非跟随状态为 0（平滑停车）。
    double target_vx = 0.0;
    double target_wz = 0.0;

    if (following) {
      // ---------- 线速度：深度 PID ----------
      if (depth_valid_) {
        double depth_error = filtered_depth_ - target_depth_;

        // 在标定值附近留死区，避免深度小幅抖动导致速度来回跳。
        if (std::abs(depth_error) < depth_deadband_) {
          depth_error = 0.0;
        }

        integral_linear_ += depth_error * dt;
        if (ki_linear_ > 0.0) {
          // 抗饱和：限制积分项，防止目标长时间无法到达时积分发散。
          integral_linear_ = std::clamp(
            integral_linear_, -max_speed_ / ki_linear_, max_speed_ / ki_linear_);
        } else {
          integral_linear_ = 0.0;
        }

        // 微分：目标深度为常量时，误差微分等价于深度微分。
        double d_linear = 0.0;
        if (prev_depth_valid_) {
          d_linear = (depth_error - prev_depth_error_) / dt;
        }
        prev_depth_error_ = depth_error;
        prev_depth_valid_ = true;

        target_vx =
          kp_linear_ * depth_error +
          ki_linear_ * integral_linear_ +
          kd_linear_ * d_linear;

        // 只前进不后退：目标过近时直接停车。
        target_vx = std::clamp(target_vx, 0.0, max_speed_);
      } else {
        integral_linear_ = 0.0;
        prev_depth_valid_ = false;
      }

      // ---------- 角速度：偏移 PID ----------
      // offset_x > 0 目标偏右。实测转向方向与初始约定相反，
      // 故直接 wz = kp * offset_x；若个别车仍相反，把 kp_angular 传成负值即可。
      double offset = filtered_offset_x_;

      // 与线速度一样，偏移量也留死区，抑制检测框中心抖动造成的摇头。
      if (std::abs(offset) < angular_deadband_) {
        offset = 0.0;
      }

      integral_angular_ += offset * dt;
      if (ki_angular_ > 0.0) {
        integral_angular_ = std::clamp(
          integral_angular_, -max_angular_ / ki_angular_, max_angular_ / ki_angular_);
      } else {
        integral_angular_ = 0.0;
      }

      double d_angular = 0.0;
      if (prev_offset_valid_) {
        d_angular = (offset - prev_offset_) / dt;
      }
      prev_offset_ = offset;
      prev_offset_valid_ = true;

      target_wz =
        kp_angular_ * offset +
        ki_angular_ * integral_angular_ +
        kd_angular_ * d_angular;

      target_wz = std::clamp(target_wz, -max_angular_, max_angular_);
    } else {
      // 目标丢失/超时：复位积分与微分状态，目标速度归零平滑停车。
      integral_linear_ = 0.0;
      integral_angular_ = 0.0;
      prev_depth_valid_ = false;
      prev_offset_valid_ = false;
    }

    // ---------- 输出限幅（非对称 slew rate）----------
    // 加速用 accel（防起步蹿），减速用 decel（防停车急停）。
    const double vx = (target_vx >= last_cmd_vx_)
      ? std::min(target_vx, last_cmd_vx_ + max_linear_accel_ * dt)
      : std::max(target_vx, last_cmd_vx_ - max_linear_decel_ * dt);

    const double wz = (target_wz >= last_cmd_wz_)
      ? std::min(target_wz, last_cmd_wz_ + max_angular_accel_ * dt)
      : std::max(target_wz, last_cmd_wz_ - max_angular_decel_ * dt);

    last_cmd_vx_ = vx;
    last_cmd_wz_ = wz;

    command.linear.x = vx;
    command.angular.z = wz;

    publisher_->publish(command);

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      1000,
      "FOLLOW: found=%s, depth=%.2f m, offset_x=%.3f, "
      "vx=%.3f m/s, wz=%.3f rad/s",
      following ? "yes" : "no",
      filtered_depth_,
      filtered_offset_x_,
      vx,
      wz);
  }

  double target_depth_;
  double depth_deadband_;
  double angular_deadband_;
  double max_speed_;
  double max_linear_accel_;
  double max_linear_decel_;
  double kp_linear_;
  double ki_linear_;
  double kd_linear_;
  double kp_angular_;
  double ki_angular_;
  double kd_angular_;
  double max_angular_;
  double max_angular_accel_;
  double max_angular_decel_;
  double target_timeout_;
  double filter_alpha_;

  double filtered_depth_{0.0};
  double filtered_offset_x_{0.0};
  bool filter_initialized_{false};
  bool depth_valid_{false};

  bool found_{false};
  bool have_target_{false};
  std::chrono::steady_clock::time_point last_target_time_{};

  double integral_linear_{0.0};
  double integral_angular_{0.0};
  double prev_depth_error_{0.0};
  double prev_offset_{0.0};
  bool prev_depth_valid_{false};
  bool prev_offset_valid_{false};

  double last_cmd_vx_{0.0};
  double last_cmd_wz_{0.0};
  std::chrono::steady_clock::time_point last_control_time_{};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<car_vision::msg::Target>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<VisionFollowNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();

  return 0;
}
