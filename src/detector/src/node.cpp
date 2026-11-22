#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <std_msgs/msg/header.hpp>

#include "detector/detector.hpp"

using namespace cv;
using namespace std;

namespace DM_ARMX_VISION {

    class CubeDetectorNode : public rclcpp::Node {
    public:
        CubeDetectorNode() : Node("detector") { 
            // ---------------- 参数声明 ----------------
            // 先声明所有参数（从 detector_params.yaml 复制默认值）

            // 图像处理参数
            this->declare_parameter<int>("binary_val", 100);  
            
            binary_val_= get_required_param<int>("binary_val");

            // ---------------- Detector 初始化 ----------------
            detector_ = std::make_unique<CubeDetector>(binary_val_);

            // ---------------- 订阅/发布 ----------------
            auto sensor_qos = rclcpp::SensorDataQoS();
            sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
                "/image_raw", sensor_qos, std::bind(&CubeDetectorNode::image_callback, this, std::placeholders::_1));
            sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
                "/camera_info", sensor_qos, std::bind(&CubeDetectorNode::camera_info_callback, this, std::placeholders::_1));

            // 将物体坐标的发布策略改为 SensorDataQoS，消除底层的缓冲队列延迟
            // publisher_cube_= this->create_publisher<dm_armx_interfaces::msg::ArmorsMsg>("/detector/cube_info", sensor_qos);
            
            //发布debug图像
            publisher_mask_ = this->create_publisher<sensor_msgs::msg::Image>("/detector/mask_img", sensor_qos);

            RCLCPP_INFO(this->get_logger(), "Cube Detector Node has been started.");
        }
    private:
        // ---------------- 工具函数 ----------------
        template<typename T>                    // ① 模板：T 是参数类型
        T get_required_param(const std::string& name) {   // ② 返回 T，接收参数名
            T value;                            // ③ 声明 T 类型的变量（未初始化）
            if (!this->get_parameter(name, value)) {      // ④ 尝试读取参数到 value
                RCLCPP_ERROR(...);              // ⑤ 读取失败：打日志
                throw std::runtime_error(...);  // ⑥ 读取失败：抛异常
            }
            return value;                       // ⑦ 读取成功：返回 value
        }

        
        };
    }
}// namespace DM_ARMX_VISION

