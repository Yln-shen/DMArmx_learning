#ifndef DM_ARMX_VISION_CUBE_DETECTOR_NODE_HPP
#define DM_ARMX_VISION_CUBE_DETECTOR_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.hpp>

#include <opencv2/opencv.hpp>
#include <mutex>
#include <thread>
#include <atomic>
#include <condition_variable>
#include <chrono>
#include <memory>
#include <string>
#include <stdexcept>

#include "detector/detector.hpp"
#include "dm_armx_interfaces/msg/cubes_msg.hpp"

namespace DM_ARMX_VISION {

// 检测节点（lifecycle 节点）。
//   unconfigured --configure--> inactive --activate--> active
// configure 建检测器和发布端；activate 才订阅 /image_raw 并起工作线程。
// 这样"节点在跑"和"节点在出数据"是两件事，管理器可以按依赖顺序放行。
class CubeDetectorNode : public rclcpp_lifecycle::LifecycleNode {
public:
    using CallbackReturn =
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

    explicit CubeDetectorNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~CubeDetectorNode() override;

    // -------- lifecycle --------
    CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;

private:
    // -------- 工具函数 --------
    template <typename T>
    T get_required_param(const std::string& name)
    {
        T value;
        if (!this->get_parameter(name, value)) {
            RCLCPP_ERROR(this->get_logger(), "Missing required parameter: %s", name.c_str());
            throw std::runtime_error("Missing required parameter: " + name);
        }
        return value;
    }

    // -------- 回调 --------
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg);
    void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);

    // -------- 工作线程 --------
    void start_worker();
    void stop_worker();
    void processing_loop();

    // -------- ROS 通道（configure 建发布端，activate 建订阅） --------
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr      sub_image_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_camera_info_;
    rclcpp::Publisher<dm_armx_interfaces::msg::CubesMsg>::SharedPtr publisher_cubes_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr          publisher_mask_;

    // -------- 检测器 --------
    std::unique_ptr<CubeDetector> detector_;

    // -------- 参数缓存 --------
    int hue_min_ = 100;
    int hue_max_ = 180;
    int sat_min_ = 100;
    int val_min_ = 100;
    int print_period_ms_ = 1000;

    // -------- 线程与缓存 --------
    std::thread worker_;
    std::atomic<bool> running_{false};

    std::mutex frame_mtx_;
    std::condition_variable new_frame_cv_;
    cv_bridge::CvImageConstPtr latest_frame_;

    std::mutex caminfo_mtx_;
    sensor_msgs::msg::CameraInfo::SharedPtr latest_caminfo_;
};

}  // namespace DM_ARMX_VISION

#endif  // DM_ARMX_VISION_CUBE_DETECTOR_NODE_HPP
