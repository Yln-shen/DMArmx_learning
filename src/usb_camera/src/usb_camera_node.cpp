#include <rclcpp/rclcpp.hpp>                       // ROS2 节点基础设施
#include <sensor_msgs/msg/image.hpp>               // 图像消息
#include <sensor_msgs/msg/camera_info.hpp>         // 相机内参/标定消息
#include <camera_info_manager/camera_info_manager.hpp> // 标定文件加载管理
#include <cv_bridge/cv_bridge.hpp>                 // OpenCV <-> ROS 图像转换
#include <opencv2/opencv.hpp>                      // OpenCV 主头

#include <linux/videodev2.h>   // V4L2 结构体与常量 (v4l2_format 等)
#include <fcntl.h>             // open()
#include <sys/ioctl.h>         // ioctl()
#include <unistd.h>            // close()
#include <atomic>              // std::atomic
#include <cerrno>              // errno
#include <chrono>              // std::chrono::milliseconds
#include <cmath>               // std::abs
#include <cstring>             // memset, memcpy
#include <memory>              // std::make_shared
#include <stdexcept>           // std::runtime_error
#include <thread>              // std::thread
#include <vector>              // std::vector

class USBCameraNode : public rclcpp::Node
{
public:
    USBCameraNode() : Node("usb_camera_node")
    {
        // ===== 参数声明 =====
        // this->declare_parameter<bool>("web_cam", false);
        // this->declare_parameter<std::string>("web_cam_url", "http://127.0.0.1:4090/video");

        this->declare_parameter<int>("camera_index", 4);
        // 稳定设备路径（by-id）：非空且存在时优先于 camera_index
        this->declare_parameter<std::string>("device_path", "");
        this->declare_parameter<bool>("exposure_auto", true);
        this->declare_parameter<int>("exposure_time", 800);
        this->declare_parameter<double>("fps", 120.0);
        this->declare_parameter<int>("gain", 128);
        this->declare_parameter<int>("frame_width", 640);
        this->declare_parameter<int>("frame_height", 480);
        this->declare_parameter<std::string>("camera_name", "usb_camera");
        this->declare_parameter<std::string>("camera_info_url", "");
        // [新增] 编码格式参数，默认 mjpg
        this->declare_parameter<std::string>("pixel_format", "MJPG");
        this->declare_parameter<std::string>("encoding_str", "bgr8");

        // 分辨率只读一次（不可动态修改）
        this->get_parameter_or("frame_width", frame_width_, 640);
        this->get_parameter_or("frame_height", frame_height_, 480);

        // this->get_parameter_or("web_cam", web_cam_, false);
        // this->get_parameter_or("web_cam_url", web_cam_url_, std::string("http://127.0.0.1:4090/video"));

        // 其他参数（允许动态修改）
        this->get_parameter_or("camera_index", camera_index_, 4);
        // 稳定设备路径（如 /dev/v4l/by-id/usb-...-video-index0）：
        // 非空时优先用它，避免 USB 重新枚举后 /dev/videoN 变化导致打不开
        this->get_parameter_or("device_path", device_path_, std::string(""));
        this->get_parameter_or("fps", fps_, 120.0);
        this->get_parameter_or("exposure_auto", exposure_auto_, true);
        this->get_parameter_or("exposure_time", exposure_time_, 800);
        this->get_parameter_or("gain", gain_, 128);
        this->get_parameter_or("camera_name", camera_name_, std::string("usb_camera"));
        this->get_parameter_or("camera_info_url", camera_info_url_, std::string(""));
        // [新增] 读取编码格式
        this->get_parameter_or("pixel_format", pixel_format_, std::string("MJPG"));
        this->get_parameter_or("encoding_str", encoding_str_, std::string("bgr8"));

        // ===== CameraInfoManager =====
        cinfo_mgr_ = std::make_shared<camera_info_manager::CameraInfoManager>(
            this->get_node_base_interface(),
            this->get_node_services_interface(),
            this->get_node_logging_interface(),
            camera_name_, camera_info_url_, rclcpp::SystemDefaultsQoS());
        if (!camera_info_url_.empty()) {
            if (cinfo_mgr_->loadCameraInfo(camera_info_url_)) {
                RCLCPP_INFO(this->get_logger(), "加载相机标定文件: %s", camera_info_url_.c_str());
            } else {
                RCLCPP_WARN(this->get_logger(), "加载相机标定文件失败: %s", camera_info_url_.c_str());
            }
        }

        // ===== 设备存在性检查 =====
        // 找不到设备就立刻以非零码退出：绝不能让节点在"死设备"上继续跑，
        // 否则 cap_.read() 会一直失败，配合 launch 的日志重定向能在几分钟内写出几 GB。
        resolved_device_ = device_name();
        if (access(resolved_device_.c_str(), F_OK) != 0) {
            RCLCPP_FATAL(this->get_logger(),
                "找不到视频设备 %s（device_path=%s, camera_index=%d），节点退出",
                resolved_device_.c_str(), device_path_.c_str(), camera_index_);
            throw std::runtime_error("video device not found: " + resolved_device_);
        }
        RCLCPP_INFO(this->get_logger(), "使用视频设备: %s", resolved_device_.c_str());

        // ===== V4L2 硬设置 =====
        // 在 Open 之前配置底层格式，确保带宽协商正确
        configure_v4l2();

        // 相机已由 configure_v4l2() 完成底层配置并打开
        if (!cap_.isOpened()) {
            RCLCPP_FATAL(this->get_logger(), "无法打开摄像头 %d", camera_index_);
            throw std::runtime_error("Camera open failed");
        }

        // ===== 设置 OpenCV 参数 =====
        cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc(pixel_format_[0], pixel_format_[1], pixel_format_[2], pixel_format_[3]));
        RCLCPP_INFO(this->get_logger(), "OpenCV 请求格式: %s", pixel_format_.c_str());

        cap_.set(cv::CAP_PROP_FRAME_WIDTH, frame_width_);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, frame_height_);
        cap_.set(cv::CAP_PROP_FPS, fps_);

        // 打印实际参数
        log_camera_info("OpenCV 初始化后");

        // 同步 fps 到相机实际值
        fps_ = cap_.get(cv::CAP_PROP_FPS);

        // 应用曝光和增益
        apply_exposure();
        apply_gain();

        // 发布图像 & camera_info
        // 与 usb_cam 保持一致使用 reliable，否则现有可靠 QoS 订阅端（手眼/ArUco 脚本）收不到图像
        // 图像流用 SensorDataQoS（best effort）：921 KB/帧、~28 Hz 下用 RELIABLE
        // 会让 BEST_EFFORT 订阅端只拿到 ~0.2 Hz（2026-11-26 实测），detector 直接哑火
        auto qos = rclcpp::SensorDataQoS();
        image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("image_raw", qos);
        cinfo_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("camera_info", qos);

        // 注册动态参数回调
        callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&USBCameraNode::parameters_callback, this, std::placeholders::_1));

        // 启动独立采帧线程 (替换掉旧的 create_timer)
        capture_thread_ = std::thread(&USBCameraNode::capture_loop, this);
        // 看门狗：设备节点一消失（USB 掉线/被拔）就退出，不指望阻塞中的 cap_.read() 及时返回
        watchdog_thread_ = std::thread(&USBCameraNode::device_watchdog, this);

        RCLCPP_INFO(this->get_logger(),
            "相机确认工作参数: %dx%d @ %.2f FPS, 格式: %s, 曝光: %s, 增益: %d",
            frame_width_, frame_height_, fps_,
            pixel_format_.c_str(),
            exposure_auto_ ? "自动" : "手动",
            gain_);
    }

    // 新增：析构函数，用于安全释放线程和相机资源
    ~USBCameraNode() override
    {
        running_ = false;
        if (watchdog_thread_.joinable()) {
            watchdog_thread_.join();
        }
        if (capture_thread_.joinable()) {
            capture_thread_.join();
        }
        if (cap_.isOpened()) {
            cap_.release();
        }
        RCLCPP_INFO(this->get_logger(), "USB 相机节点已安全退出");
    }

private:
    // ========== V4L2 配置 ==========
    // 设备路径：device_path 参数优先，否则退回 /dev/video<index>
    std::string device_name() const
    {
        // by-id 链接可能在相机未插/换型号时不存在 → 退回索引
        if (!device_path_.empty() && access(device_path_.c_str(), F_OK) == 0) {
            return device_path_;
        }
        if (!device_path_.empty()) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "稳定路径 %s 不存在，退回 /dev/video%d",
                device_path_.c_str(), camera_index_);
        }
        return "/dev/video" + std::to_string(camera_index_);
    }

    void configure_v4l2()
    {
        // 1. 设备路径（构造函数里已解析并校验过存在性）
        const std::string device = resolved_device_.empty() ? device_name() : resolved_device_;

        // 2. 底层打开设备
        int fd = open(device.c_str(), O_RDWR);
        if (fd < 0) {
            RCLCPP_ERROR(this->get_logger(), "无法打开设备文件 %s (错误代码: %d)", device.c_str(), errno);
            RCLCPP_ERROR(this->get_logger(), "请检查摄像头连接或权限 (sudo chmod 777 /dev/video*)");
            return;
        }

        // =========================================================
        // V4L2 底层配置 (必须在 close(fd) 之前进行！)
        // =========================================================

        // --- 配置格式 (分辨率 & 像素格式) ---
        struct v4l2_format fmt;
        std::memset(&fmt, 0, sizeof(fmt));
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = frame_width_;
        fmt.fmt.pix.height = frame_height_;
        fmt.fmt.pix.field = V4L2_FIELD_ANY;

        if (pixel_format_ == "YUYV") {
            fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
            RCLCPP_INFO(this->get_logger(), "尝试底层配置: YUYV");
        } else if (pixel_format_ == "NV12"){
            fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_NV12;
            RCLCPP_INFO(this->get_logger(), "尝试底层配置: NV12");
        } else if (pixel_format_ == "RGB3") {
            // 新增 RGB3 支持
            // V4L2_PIX_FMT_RGB24 对应标准的 8-8-8 RGB 格式
            fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB24;
            RCLCPP_INFO(this->get_logger(), "尝试底层配置: RGB3 (RGB24)");
        } else {
            fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
            RCLCPP_INFO(this->get_logger(), "尝试底层配置: MJPEG");
        }

        if (ioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
            RCLCPP_WARN(this->get_logger(), "V4L2 设置分辨率/格式失败 (设备可能不支持请求的格式)");
        } else {
            char fmt_str[5] = {0};
            memcpy(fmt_str, &fmt.fmt.pix.pixelformat, 4);
            RCLCPP_INFO(this->get_logger(), "V4L2 设置成功: %dx%d, FOURCC=%s",
                        fmt.fmt.pix.width, fmt.fmt.pix.height, fmt_str);
        }

        // --- 配置帧率 (FPS) ---
        struct v4l2_streamparm parm;
        std::memset(&parm, 0, sizeof(parm));
        parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        // 注意：V4L2 文档建议先 Get 再 Set，这里简化处理直接 Set
        parm.parm.capture.timeperframe.numerator = 1;
        parm.parm.capture.timeperframe.denominator = static_cast<unsigned int>(fps_);

        if (ioctl(fd, VIDIOC_S_PARM, &parm) < 0) {
            RCLCPP_WARN(this->get_logger(), "V4L2 设置帧率失败");
        } else {
            double actual_fps = (double)parm.parm.capture.timeperframe.denominator /
                                (double)parm.parm.capture.timeperframe.numerator;
            RCLCPP_INFO(this->get_logger(), "V4L2 设置帧率成功: %.2f fps", actual_fps);
        }

        // =========================================================
        // 3. 关闭文件描述符，释放占用
        // =========================================================
        close(fd);

        // 4. 正式移交 OpenCV 打开
        // 注意：部分摄像头在 close(fd) 后会重置设置。
        // 如果发现 OpenCV 打开后配置失效，需要在 OpenCV 打开后再用 cap_.set() 重新设定一遍。
        RCLCPP_INFO(this->get_logger(), "底层配置完毕，移交 OpenCV 打开...");
        // 用解析后的路径：device_path_ 可能因为 by-id 链接不存在而需要退回 /dev/videoN，
        // 直接拿 device_path_ 去 open 会在 by-id 不存在的机器上必失败
        cap_.open(device, cv::CAP_V4L2);

        if (!cap_.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "cv::VideoCapture 初始化失败！");
        } else {
            RCLCPP_INFO(this->get_logger(), "相机初始化完成");
        }
    }

    // ========== V4L2 控制 ==========
    void set_v4l2_control(int control_id, int value)
    {
        std::string device = device_name();
        int fd = open(device.c_str(), O_RDWR);
        if (fd < 0) {
            RCLCPP_ERROR(this->get_logger(), "无法打开设备 %s", device.c_str());
            return;
        }

        struct v4l2_control ctrl;
        ctrl.id = control_id;
        ctrl.value = value;
        if (ioctl(fd, VIDIOC_S_CTRL, &ctrl) < 0) {
            // 某些控件可能不支持，报个警告即可，不中断
            // RCLCPP_WARN(this->get_logger(), "设置 V4L2 控件失败: %d", control_id);
        }

        close(fd);
    }

    // ========== 曝光设置 ==========
    void apply_exposure()
    {
        if (exposure_auto_) {
            // 尝试 OpenCV 接口
            if (!cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, 3)) { // 3通常是自动(不同后端定义可能不同)
                // 失败则回退到 V4L2
                set_v4l2_control(V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_AUTO);
            }
        } else {
            // 尝试关闭自动曝光
            if (!cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, 1)) { // 1通常是手动
                set_v4l2_control(V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_MANUAL);
            }
            // 设置绝对值
            if (!cap_.set(cv::CAP_PROP_EXPOSURE, exposure_time_)) {
                set_v4l2_control(V4L2_CID_EXPOSURE_ABSOLUTE, exposure_time_);
            }
        }
    }

    // ========== 增益设置 ==========
    void apply_gain()
    {
        if (!cap_.set(cv::CAP_PROP_GAIN, gain_)) {
            set_v4l2_control(V4L2_CID_GAIN, gain_);
        }
    }

    // ========== 参数动态更新 ==========
    rcl_interfaces::msg::SetParametersResult
    parameters_callback(const std::vector<rclcpp::Parameter> &params)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        for (const auto &param : params) {
            if (param.get_name() == "fps") {
                double req_fps = param.as_double();
                cap_.set(cv::CAP_PROP_FPS, req_fps);
                double actual = cap_.get(cv::CAP_PROP_FPS);
                if (std::abs(actual - req_fps) > 1e-2) {
                    RCLCPP_WARN(this->get_logger(),
                        "请求 fps=%.2f 不支持，回退到 %.2f", req_fps, actual);
                }
                fps_ = actual;
                RCLCPP_INFO(this->get_logger(), "更新 fps = %.2f", fps_);
            }
            else if (param.get_name() == "exposure_auto") {
                exposure_auto_ = param.as_bool();
                apply_exposure();
                RCLCPP_INFO(this->get_logger(), "更新曝光模式 = %s",
                            exposure_auto_ ? "自动" : "手动");
            }
            else if (param.get_name() == "exposure_time") {
                exposure_time_ = param.as_int();
                if (!exposure_auto_) {
                    apply_exposure();
                    RCLCPP_INFO(this->get_logger(), "更新曝光时间 = %d", exposure_time_);
                }
            }
            else if (param.get_name() == "gain") {
                gain_ = param.as_int();
                apply_gain();
                RCLCPP_INFO(this->get_logger(), "更新增益 = %d", gain_);
            }
            // 注意：pixel_format 和 frame_width/height 不支持运行时动态修改，
            // 需要重启节点生效，所以这里不处理
        }
        return result;
    }

    // ========== 打印相机状态 ==========
    void log_camera_info(const std::string &prefix)
    {
        double rw = cap_.get(cv::CAP_PROP_FRAME_WIDTH);
        double rh = cap_.get(cv::CAP_PROP_FRAME_HEIGHT);
        double rfps = cap_.get(cv::CAP_PROP_FPS);
        int fourcc = static_cast<int>(cap_.get(cv::CAP_PROP_FOURCC));
        char fourcc_str[] = {
            static_cast<char>(fourcc & 0XFF),
            static_cast<char>((fourcc >> 8) & 0XFF),
            static_cast<char>((fourcc >> 16) & 0XFF),
            static_cast<char>((fourcc >> 24) & 0XFF),
            0
        };
        RCLCPP_INFO(this->get_logger(),
            "%s: %dx%d @ %.2f fps, 格式=%s",
            prefix.c_str(), (int)rw, (int)rh, rfps, fourcc_str);
    }

    // ========== 独立线程死循环采帧 ==========
    void capture_loop()
    {
        int fail_streak = 0;   // 连续采帧失败次数
        while (rclcpp::ok() && running_.load()) {
            cv::Mat frame;
            
            // cap_.read() 是底层的阻塞调用
            // 只要硬件缓冲区有一帧新图像，就会立刻返回，保证零延迟
            if (!cap_.read(frame)) {
                ++fail_streak;

                // 情况一：设备节点本身没了（USB 被拔/掉线）——立刻退出，不再重试
                if (access(resolved_device_.c_str(), F_OK) != 0) {
                    RCLCPP_ERROR(this->get_logger(),
                        "视频设备 %s 已消失（USB 掉线？），节点退出", resolved_device_.c_str());
                    request_exit();
                    break;
                }

                // 情况二：设备还在，但连续约 10 s 一帧都读不到（被别的进程占用/带宽不足）
                if (fail_streak > 1000) {
                    RCLCPP_ERROR(this->get_logger(),
                        "连续 %d 次采帧失败（约 10 s），判定相机不可用，节点退出", fail_streak);
                    request_exit();
                    break;
                }

                // 采帧失败时如果既不限流也不让出 CPU，本循环会以每秒数万次的速度空转，
                // 每条 WARN 都会被 ros2 launch 写进 ~/.ros/log/<node>_<pid>_<ts>.log，
                // 几分钟就能写出几个 GB（2026-12-09 实测：4.2 GB / 14 min，约 5.4 万行/秒）。
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                     "捕获帧失败 (Frame Dropped or Timeout)");
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            fail_streak = 0;

            auto stamp = this->now();
            std_msgs::msg::Header header;
            header.stamp = stamp;
            header.frame_id = "camera_optical_frame";

            // 图像格式转换与标记修正
            std::string target_encoding = "bgr8";
            if (encoding_str_ == "rgb8") {
                cv::cvtColor(frame, frame, cv::COLOR_BGR2RGB);
                target_encoding = "rgb8";
            }
            
            auto img_msg = cv_bridge::CvImage(header, target_encoding, frame).toImageMsg();
            image_pub_->publish(*img_msg);

            // 发布 Camera Info
            auto ci = cinfo_mgr_->getCameraInfo();
            ci.header = header;
            cinfo_pub_->publish(ci);
        }
    }

    // 统一的"请求退出"：停掉采集循环并让 main 里的 spin 返回
    void request_exit()
    {
        running_ = false;
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }

    // ========== 看门狗：设备节点消失就退出 ==========
    // 只靠 cap_.read() 的返回值发现掉线并不可靠（有的驱动会让 read 一直阻塞），
    // 所以单独用一条线程按 0.5 s 粒度检查设备节点是否还在。
    void device_watchdog()
    {
        while (rclcpp::ok() && running_.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            if (!running_.load()) {
                break;
            }
            if (access(resolved_device_.c_str(), F_OK) != 0) {
                RCLCPP_ERROR(this->get_logger(),
                    "视频设备 %s 已消失（USB 掉线？），节点退出", resolved_device_.c_str());
                request_exit();
                return;
            }
        }
    }

    // 成员
    cv::VideoCapture cap_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr cinfo_pub_;
    std::shared_ptr<camera_info_manager::CameraInfoManager> cinfo_mgr_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr callback_handle_;

    int camera_index_;
    std::string device_path_;   // 非空时优先于 camera_index_（稳定 by-id 路径）
    std::string resolved_device_;   // 构造时解析出的实际设备节点，如 /dev/video4
    int frame_width_;
    int frame_height_;
    double fps_;
    bool exposure_auto_;
    int exposure_time_;
    int gain_;
    std::string camera_name_;
    std::string camera_info_url_;
    // [新增]
    std::string pixel_format_;
    std::string encoding_str_;
    // 新增：独立线程与控制标志
    std::thread capture_thread_;
    std::thread watchdog_thread_;
    std::atomic<bool> running_{true};
    // bool web_cam_;
    // std::string web_cam_url_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    // 构造失败（比如找不到 /dev/video*）时不要让它抛到 std::terminate：
    // 那会 abort 并触发 apport 生成 core dump，遇到反复重启还会再写一堆盘。
    int exit_code = 0;
    try {
        rclcpp::spin(std::make_shared<USBCameraNode>());
    } catch (const std::exception & e) {
        RCLCPP_FATAL(rclcpp::get_logger("usb_camera_node"), "节点启动失败: %s", e.what());
        exit_code = 1;
    }

    rclcpp::shutdown();
    return exit_code;
}
