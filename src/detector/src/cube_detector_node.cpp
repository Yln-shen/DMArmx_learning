#include "detector/cube_detector_node.hpp"

using namespace std::chrono_literals;

namespace DM_ARMX_VISION {

namespace {
const char* CYAN  = "\033[36m";
const char* GREEN = "\033[32m";
const char* PINK  = "\033[35m";
const char* RESET = "\033[0m";
}

CubeDetectorNode::CubeDetectorNode(const rclcpp::NodeOptions& options)
    : Node("detector", options)
{
    // ---------------- 参数声明 ----------------
    // 色窗（HSV）：旧的单参数 binary_val 只能给色相下限、且饱和/明度固定在 100，
    // 绿色方块（实测 H≈90, S≈82）会被直接排除，所以拆成四项。
    this->declare_parameter<int>("hue_min", 100);
    this->declare_parameter<int>("hue_max", 180);
    this->declare_parameter<int>("sat_min", 100);
    this->declare_parameter<int>("val_min", 100);
    this->declare_parameter<int>("print_period_ms", 1000);

    hue_min_         = get_required_param<int>("hue_min");
    hue_max_         = get_required_param<int>("hue_max");
    sat_min_         = get_required_param<int>("sat_min");
    val_min_         = get_required_param<int>("val_min");
    print_period_ms_ = get_required_param<int>("print_period_ms");

    // ---------------- Detector 初始化 ----------------
    DetectorParams dp;   // 可在此从参数服务器读取更多
    dp.lower = cv::Scalar(hue_min_, sat_min_, val_min_);
    dp.upper = cv::Scalar(hue_max_, 255, 255);
    detector_ = std::make_unique<CubeDetector>(dp);

    // ---------------- QoS ----------------
    auto sensor_qos = rclcpp::SensorDataQoS();

    // ---------------- 订阅 ----------------
    sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/image_raw", sensor_qos,
        std::bind(&CubeDetectorNode::image_callback, this, std::placeholders::_1));

    sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera_info", sensor_qos,
        std::bind(&CubeDetectorNode::camera_info_callback, this, std::placeholders::_1));

    // ---------------- 发布 ----------------
    publisher_cubes_ = this->create_publisher<dm_armx_interfaces::msg::CubesMsg>(
        "/detector/cube_info", sensor_qos);

    publisher_mask_ = this->create_publisher<sensor_msgs::msg::Image>(
        "/detector/mask_img", sensor_qos);

    // ---------------- 工作线程 ----------------
    running_.store(true);
    worker_ = std::thread(&CubeDetectorNode::processing_loop, this);

    RCLCPP_INFO(this->get_logger(), "Cube Detector Node has been started.");
}

CubeDetectorNode::~CubeDetectorNode()
{
    running_.store(false);
    new_frame_cv_.notify_all();
    if (worker_.joinable()) worker_.join();
}

// ---------------- 图像回调（生产者） ----------------
void CubeDetectorNode::image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
{
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    }
    catch (const std::exception& e) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                              "cv_bridge toCvShare failed: %s", e.what());
        return;
    }

    {
        std::lock_guard<std::mutex> lock(frame_mtx_);
        latest_frame_ = cv_ptr;   // 用最新帧覆盖旧帧
    }
    new_frame_cv_.notify_one();
}

// ---------------- 相机内参回调 ----------------
void CubeDetectorNode::camera_info_callback(
    const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(caminfo_mtx_);
    latest_caminfo_ = msg;
}

// ---------------- 处理循环（消费者） ----------------
void CubeDetectorNode::processing_loop()
{
    using clock = std::chrono::steady_clock;

    int    frame_count   = 0;
    auto   last_fps_time = clock::now();
    double current_fps   = 0.0;
    auto   last_print    = clock::now();

    while (rclcpp::ok() && running_.load()) {
        cv_bridge::CvImageConstPtr frame_ptr;

        // ========== 等待新帧 ==========
        {
            std::unique_lock<std::mutex> lock(frame_mtx_);
            new_frame_cv_.wait(lock, [this] {
                return latest_frame_ != nullptr || !running_.load();
            });

            if (!running_.load()) break;

            frame_ptr     = latest_frame_;
            latest_frame_ = nullptr;   // 关键：取走后置空，避免重复处理
        }

        auto sync_stamp = frame_ptr->header.stamp;
        frame_count++;

        // 取最新 CameraInfo（非阻塞）
        sensor_msgs::msg::CameraInfo::SharedPtr caminfo_ptr;
        {
            std::lock_guard<std::mutex> lock(caminfo_mtx_);
            caminfo_ptr = latest_caminfo_;
        }
        (void)caminfo_ptr;  // 本节点暂未使用，留作扩展

        if (frame_ptr->image.empty()) continue;
        cv::Mat frame = frame_ptr->image;

        // ========== 检测 ==========
        cv::Mat mask;
        std::vector<Cube> cubes;
        bool detection_error = false;
        try {
            mask  = detector_->process(frame);
            cubes = detector_->find_cubes(mask);
        }
        catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Cube detection failed: %s", e.what());
            detection_error = true;
        }
        (void)detection_error;

        // ========== 发布 mask ==========
        if (!mask.empty()) {
            auto mask_msg = cv_bridge::CvImage(
                frame_ptr->header, sensor_msgs::image_encodings::MONO8, mask)
                .toImageMsg();
            publisher_mask_->publish(*mask_msg);
        }

        // ========== 发布结果 ==========
        dm_armx_interfaces::msg::CubesMsg cubes_msg;
        cubes_msg.header.stamp    = sync_stamp;
        cubes_msg.header.frame_id = frame_ptr->header.frame_id.empty()
                                    ? "camera_frame"
                                    : frame_ptr->header.frame_id;
        cubes_msg.cubes.resize(cubes.size());
        for (size_t i = 0; i < cubes.size(); ++i) {
            cubes_msg.cubes[i].cx     = cubes[i].cx;
            cubes_msg.cubes[i].cy     = cubes[i].cy;
            cubes_msg.cubes[i].width  = cubes[i].width;
            cubes_msg.cubes[i].length = cubes[i].length;
            cubes_msg.cubes[i].angle  = cubes[i].angle;
        }
        publisher_cubes_->publish(cubes_msg);

        // ========== 打印 / FPS ==========
        auto now = clock::now();
        if (print_period_ms_ <= 0 ||
            std::chrono::duration_cast<std::chrono::milliseconds>(
                now - last_print).count() >= print_period_ms_)
        {
            auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - last_fps_time).count();
            if (elapsed_ms > 0) {
                current_fps = frame_count * 1000.0 / static_cast<double>(elapsed_ms);
            }
            frame_count   = 0;
            last_fps_time = now;

            if (!cubes.empty()) {
                for (const auto& c : cubes) {
                    RCLCPP_INFO(this->get_logger(),
                        "%sCube%s | %scenter:(%.1f,%.1f)%s | %sw:%.1f l:%.1f%s | %sangle:%.1f%s",
                        CYAN, RESET,
                        GREEN, c.cx, c.cy, RESET,
                        CYAN,  c.width, c.length, RESET,
                        CYAN,  c.angle, RESET);
                }
            }
            else {
                RCLCPP_INFO(this->get_logger(), "%sNo cubes detected%s", PINK, RESET);
            }

            RCLCPP_WARN(this->get_logger(), "[FPS_detector] %.1f", current_fps);
            last_print = now;
        }
    }
}

}  // namespace DM_ARMX_VISION

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DM_ARMX_VISION::CubeDetectorNode>(rclcpp::NodeOptions{});
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}