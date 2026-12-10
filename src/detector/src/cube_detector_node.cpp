#include "detector/cube_detector_node.hpp"

#include <rclcpp/executors/single_threaded_executor.hpp>

using namespace std::chrono_literals;

namespace DM_ARMX_VISION {

namespace {
const char* CYAN  = "\033[36m";
const char* GREEN = "\033[32m";
const char* PINK  = "\033[35m";
const char* RESET = "\033[0m";
}

CubeDetectorNode::CubeDetectorNode(const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode("detector", options)
{
    // ---------------- 参数声明 ----------------
    // 色窗（HSV）：旧的单参数 binary_val 只能给色相下限、且饱和/明度固定在 100，
    // 绿色方块（实测 H≈90, S≈82）会被直接排除，所以拆成四项。
    // 声明放在构造函数：configure 之前 `ros2 param get` 也能看到。
    this->declare_parameter<int>("hue_min", 100);
    this->declare_parameter<int>("hue_max", 180);
    this->declare_parameter<int>("sat_min", 100);
    this->declare_parameter<int>("val_min", 100);
    this->declare_parameter<int>("print_period_ms", 1000);

    RCLCPP_INFO(this->get_logger(),
                "Cube Detector Node 已创建（unconfigured）：等 lifecycle_manager 或 "
                "`ros2 lifecycle set /detector configure`");
}

// ---------------- lifecycle ----------------
CubeDetectorNode::CallbackReturn
CubeDetectorNode::on_configure(const rclcpp_lifecycle::State&)
{
    try {
        hue_min_         = get_required_param<int>("hue_min");
        hue_max_         = get_required_param<int>("hue_max");
        sat_min_         = get_required_param<int>("sat_min");
        val_min_         = get_required_param<int>("val_min");
        print_period_ms_ = get_required_param<int>("print_period_ms");
    }
    catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "参数读取失败: %s", e.what());
        return CallbackReturn::FAILURE;
    }

    DetectorParams dp;   // 可在此从参数服务器读取更多
    dp.lower = cv::Scalar(hue_min_, sat_min_, val_min_);
    dp.upper = cv::Scalar(hue_max_, 255, 255);
    detector_ = std::make_unique<CubeDetector>(dp);

    auto sensor_qos = rclcpp::SensorDataQoS();
    publisher_cubes_ = this->create_publisher<dm_armx_interfaces::msg::CubesMsg>(
        "/detector/cube_info", sensor_qos);
    publisher_mask_ = this->create_publisher<sensor_msgs::msg::Image>(
        "/detector/mask_img", sensor_qos);

    RCLCPP_INFO(this->get_logger(),
                "configure 完成: HSV=[%d,%d,%d,%d] print_period=%dms",
                hue_min_, hue_max_, sat_min_, val_min_, print_period_ms_);
    return CallbackReturn::SUCCESS;
}

CubeDetectorNode::CallbackReturn
CubeDetectorNode::on_activate(const rclcpp_lifecycle::State&)
{
    if (!detector_ || !publisher_cubes_) {
        RCLCPP_ERROR(this->get_logger(), "activate 失败：还没 configure");
        return CallbackReturn::FAILURE;
    }

    auto sensor_qos = rclcpp::SensorDataQoS();
    sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
        "/image_raw", sensor_qos,
        std::bind(&CubeDetectorNode::image_callback, this, std::placeholders::_1));

    sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera_info", sensor_qos,
        std::bind(&CubeDetectorNode::camera_info_callback, this, std::placeholders::_1));

    start_worker();
    RCLCPP_INFO(this->get_logger(), "activate 完成: 开始处理 /image_raw");
    return CallbackReturn::SUCCESS;
}

CubeDetectorNode::CallbackReturn
CubeDetectorNode::on_deactivate(const rclcpp_lifecycle::State&)
{
    stop_worker();          // 先停消费者，再退订阅
    sub_image_.reset();
    sub_camera_info_.reset();
    {
        std::lock_guard<std::mutex> lock(frame_mtx_);
        latest_frame_.reset();
    }
    RCLCPP_INFO(this->get_logger(), "deactivate 完成: 已停止处理，话题不再更新");
    return CallbackReturn::SUCCESS;
}

CubeDetectorNode::CallbackReturn
CubeDetectorNode::on_cleanup(const rclcpp_lifecycle::State&)
{
    publisher_cubes_.reset();
    publisher_mask_.reset();
    detector_.reset();
    RCLCPP_INFO(this->get_logger(), "cleanup 完成");
    return CallbackReturn::SUCCESS;
}

CubeDetectorNode::CallbackReturn
CubeDetectorNode::on_shutdown(const rclcpp_lifecycle::State&)
{
    stop_worker();
    return CallbackReturn::SUCCESS;
}

void CubeDetectorNode::start_worker()
{
    if (worker_.joinable()) {
        return;             // 已经在跑
    }
    running_.store(true);
    worker_ = std::thread(&CubeDetectorNode::processing_loop, this);
}

void CubeDetectorNode::stop_worker()
{
    running_.store(false);
    new_frame_cv_.notify_all();
    if (worker_.joinable()) {
        worker_.join();
    }
}

CubeDetectorNode::~CubeDetectorNode()
{
    stop_worker();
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
        if (publisher_mask_ && !mask.empty()) {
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
        if (publisher_cubes_) {
            publisher_cubes_->publish(cubes_msg);
        }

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
    // lifecycle 节点：起来停在 unconfigured，由 lifecycle_manager 拉起来。
    // 注意这个 ROS 版本的 rclcpp_lifecycle::LifecycleNode 不再是 rclcpp::Node 的子类，
    // 所以不能写 rclcpp::spin(node)，要显式把 node base interface 交给 executor。
    auto node = std::make_shared<DM_ARMX_VISION::CubeDetectorNode>(rclcpp::NodeOptions{});
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();
    rclcpp::shutdown();
    return 0;
}