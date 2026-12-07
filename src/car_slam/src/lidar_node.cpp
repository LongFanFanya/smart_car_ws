#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

// 来自刚刚下载的官方 ldlidar_sl_sdk
#include "ldlidar_driver.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <unistd.h>

// 释放 SDK 前先关闭串口和接收线程。
// 即使节点启动过程中发生异常，也能释放资源。
struct LidarSdkDeleter
{
    void operator()(ldlidar::LDLidarDriver* driver) const noexcept
    {
        if (driver != nullptr) {
            driver->Stop();
            delete driver;
        }
    }
};

class LidarNode : public rclcpp::Node
{
public:
    LidarNode() : Node("lidar_node")
    {
        // ---------- 1. ROS2 参数 ----------
        serial_port_ = this->declare_parameter<std::string>(
            "serial_port", "/dev/ttyTHS1");

        frame_id_ = this->declare_parameter<std::string>(
            "frame_id", "laser_frame");

        bins_ = this->declare_parameter<int>("bins", 360);

        range_min_ = this->declare_parameter<double>("range_min", 0.05);
        range_max_ = this->declare_parameter<double>("range_max", 8.0);

        angle_offset_deg_ = this->declare_parameter<double>(
            "angle_offset_deg", 0.0);

        const bool enable_filter =
            this->declare_parameter<bool>("enable_filter", true);

        // ---------- 2. 检查参数 ----------
        if (bins_ < 36 || bins_ > 10000 ||
            !std::isfinite(range_min_) ||
            !std::isfinite(range_max_) ||
            !std::isfinite(angle_offset_deg_) ||
            range_min_ < 0.0 ||
            range_max_ <= range_min_ ||
            frame_id_.empty())
        {
            throw std::runtime_error("雷达节点参数不合法");
        }

        bool use_sim_time = false;
        this->get_parameter_or("use_sim_time", use_sim_time, false);

        if (use_sim_time) {
            throw std::runtime_error(
                "实物串口雷达请使用 use_sim_time=false");
        }

        // 检查设备是否存在、当前用户是否有读写权限。
        if (::access(serial_port_.c_str(), R_OK | W_OK) != 0) {
            throw std::runtime_error(
                "无法访问串口 " + serial_port_ + ": " +
                std::strerror(errno));
        }

        // ---------- 3. 创建 /scan 发布者 ----------
        // 传感器 QoS：Best Effort。
        scan_pub_ = this->create_publisher<
            sensor_msgs::msg::LaserScan>(
                "/scan", rclcpp::SensorDataQoS());

        // ---------- 3.5 发布 base_link -> laser_frame 静态变换 ----------
        // 暂时让 laser_frame 与 base_link 重合（平移和旋转均为 0）。
        // 等确定雷达的实际安装位置后再改这里的偏移量。
        static_tf_broadcaster_ =
            std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

        geometry_msgs::msg::TransformStamped static_tf;

        static_tf.header.stamp = this->now();
        static_tf.header.frame_id = "base_link";
        static_tf.child_frame_id = frame_id_;

        static_tf.transform.translation.x = 0.0;
        static_tf.transform.translation.y = 0.0;
        static_tf.transform.translation.z = 0.0;

        // 单位四元数，表示无旋转。
        static_tf.transform.rotation.x = 0.0;
        static_tf.transform.rotation.y = 0.0;
        static_tf.transform.rotation.z = 0.0;
        static_tf.transform.rotation.w = 1.0;

        static_tf_broadcaster_->sendTransform(static_tf);

        // ---------- 4. 创建并配置官方 SDK ----------
        lidar_.reset(new ldlidar::LDLidarDriver());

        // SDK 用这个函数给扫描点生成时间戳，单位 ns。
        // 与 ROS2 使用同一时钟，方便以后接 TF。
        const auto clock = this->get_clock();

        lidar_->RegisterGetTimestampFunctional(
            [clock]() -> uint64_t {
                return static_cast<uint64_t>(
                    clock->now().nanoseconds());
            });

        lidar_->EnableFilterAlgorithnmProcess(enable_filter);

        RCLCPP_INFO(
            this->get_logger(),
            "正在打开 LD14：串口=%s，波特率=115200",
            serial_port_.c_str());

        // 本代码针对 LD14；不要直接拿去启动 LD14P。
        if (!lidar_->Start(
                ldlidar::LDType::LD_14,
                serial_port_,
                115200))
        {
            throw std::runtime_error(
                "SDK 启动失败，请检查串口权限和占用");
        }

        // 等待有效雷达通信，最多等待 5 秒。
        if (!lidar_->WaitLidarCommConnect(5000)) {
            throw std::runtime_error(
                "5 秒内未收到有效 LD14 数据。"
                "请检查接线、雷达供电、串口设备和 UART 配置");
        }

        // ---------- 5. 每 5ms 检查是否有新的一圈数据 ----------
        // 这是检查频率，不是 /scan 发布频率。
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(5),
            [this]() {
                this->readAndPublish();
            });

        RCLCPP_INFO(
            this->get_logger(),
            "雷达通信正常，开始发布 /scan，frame_id=%s",
            frame_id_.c_str());
    }

private:
    void readAndPublish()
    {
        // SDK 输出的一圈数据。
        ldlidar::Points2D points;

        const auto status =
            lidar_->GetLaserScanData(points, 2000);

        // 还没收到完整的新扫描，继续等。
        if (status == ldlidar::LidarStatus::DATA_WAIT) {
            return;
        }

        // 异常时不重复发布上一次的旧扫描。
        if (status != ldlidar::LidarStatus::NORMAL) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                3000,
                "暂时无法获取完整扫描，SDK 状态=%d",
                static_cast<int>(status));
            return;
        }

        if (points.empty()) {
            return;
        }

        double scan_frequency = 0.0;
        lidar_->GetLidarScanFreq(scan_frequency);

        if (!std::isfinite(scan_frequency) ||
            scan_frequency <= 0.0)
        {
            return;
        }

        // ---------- 6. 填写 LaserScan 消息 ----------
        constexpr double PI = 3.14159265358979323846;
        const double angle_increment = 2.0 * PI / bins_;

        sensor_msgs::msg::LaserScan scan;

        scan.header.frame_id = frame_id_;

        scan.angle_min = static_cast<float>(-PI);
        scan.angle_increment =
            static_cast<float>(angle_increment);
        scan.angle_max =
            scan.angle_min +
            (bins_ - 1) * scan.angle_increment;

        // 转一圈所需的时间。
        scan.scan_time =
            static_cast<float>(1.0 / scan_frequency);

        // 本版把整圈当作一次刚性扫描。
        // 校正、重新分格后，不虚构逐点采样时间。
        // 因此本版没有逐点运动补偿。
        scan.time_increment = 0.0F;

        scan.range_min = static_cast<float>(range_min_);
        scan.range_max = static_cast<float>(range_max_);

        // 未收到有效回波的方向，用正无穷表示。
        scan.ranges.assign(
            bins_, std::numeric_limits<float>::infinity());

        scan.intensities.assign(bins_, 0.0F);

        uint64_t first_stamp =
            std::numeric_limits<uint64_t>::max();

        // ---------- 7. 把 SDK 点转换成 ROS2 扫描 ----------
        for (const auto& point : points)
        {
            first_stamp = std::min(
                first_stamp,
                static_cast<uint64_t>(point.stamp));

            // SDK 距离单位为 mm，ROS2 使用 m。
            const double distance =
                static_cast<double>(point.distance) * 0.001;

            if (point.distance == 0 ||
                !std::isfinite(distance) ||
                !std::isfinite(point.angle) ||
                distance < range_min_ ||
                distance > range_max_)
            {
                continue;
            }

            // LD14 原生角度沿顺时针增加。
            // ROS2 使用逆时针为正，因此加负号。
            const double angle =
                (-static_cast<double>(point.angle) +
                 angle_offset_deg_) * PI / 180.0;

            // 将 [-PI, PI) 映射到 [0, 2PI)。
            double shifted =
                std::fmod(angle + PI, 2.0 * PI);

            if (shifted < 0.0) {
                shifted += 2.0 * PI;
            }

            // 寻找最近的角度格。
            const int index =
                static_cast<int>(
                    std::floor(
                        shifted / angle_increment + 0.5))
                % bins_;

            // 多个测量落在同一格时，保留最近的有效点。
            if (distance < scan.ranges[index]) {
                scan.ranges[index] =
                    static_cast<float>(distance);

                scan.intensities[index] =
                    static_cast<float>(point.intensity);
            }
        }

        // 使用这一圈最早的 SDK 点时间戳。
        if (first_stamp == 0 ||
            first_stamp >
                static_cast<uint64_t>(
                    this->now().nanoseconds()) +
                100000000ULL)
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                3000,
                "扫描时间戳异常，本圈数据已丢弃");
            return;
        }

        scan.header.stamp =
            rclcpp::Time(
                static_cast<int64_t>(first_stamp));

        // ---------- 8. 发布 ----------
        scan_pub_->publish(scan);

        RCLCPP_INFO_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            5000,
            "正在发布 /scan：转速=%.2f Hz，输入点数=%zu",
            scan_frequency,
            points.size());
    }

    std::unique_ptr<
        ldlidar::LDLidarDriver,
        LidarSdkDeleter> lidar_;

    rclcpp::Publisher<
        sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;

    std::unique_ptr<tf2_ros::StaticTransformBroadcaster>
        static_tf_broadcaster_;

    rclcpp::TimerBase::SharedPtr timer_;

    std::string serial_port_;
    std::string frame_id_;

    int bins_;
    double range_min_;
    double range_max_;
    double angle_offset_deg_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    int result = 0;

    try {
        auto node = std::make_shared<LidarNode>();
        rclcpp::spin(node);
    }
    catch (const std::exception& error) {
        RCLCPP_FATAL(
            rclcpp::get_logger("lidar_node"),
            "%s",
            error.what());

        result = 1;
    }

    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }

    return result;
}