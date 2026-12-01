#ifndef DM_ARMX_VISION_DETECTOR_HPP
#define DM_ARMX_VISION_DETECTOR_HPP

#include <opencv2/opencv.hpp>
// OpenCV 5 把 contourArea / arcLength / approxPolyDP / isContourConvex / minAreaRect
// 挪到了独立的 geometry 模块，opencv.hpp 不再带它们
#include <opencv2/geometry.hpp>
#include <vector>
#include <string>

namespace DM_ARMX_VISION {

// 方块数据结构
struct Cube {
    float cx = 0.f;       // 中心 x
    float cy = 0.f;       // 中心 y
    float width = 0.f;    // 外接矩形短边
    float length = 0.f;   // 外接矩形长边
    float angle = 0.f;    // 旋转角度（度）
};

// 检测参数
struct DetectorParams {
    cv::Scalar lower{0, 0, 0};        // HSV 下限
    cv::Scalar upper{180, 255, 255};  // HSV 上限
    double min_area = 200.0;          // 最小面积
    double max_area = 500000.0;       // 最大面积
    float max_aspect_ratio = 2.0f;    // 长宽比上限（接近正方形）
    float min_fill_ratio = 0.75f;     // 填充率下限
};

class CubeDetector {
public:
    CubeDetector() = default;
    explicit CubeDetector(const DetectorParams& p) : params(p) {}

    // 设置/获取参数
    void setParams(const DetectorParams& p) { params = p; }
    DetectorParams& getParams() { return params; }

    // 1) 预处理：BGR -> HSV -> 阈值掩码
    cv::Mat process(const cv::Mat& img_input);

    // 2) 从掩码中检测方块，返回检测结果
    //    img_input 用于作为可选背景，不传则使用上一次 process 的原图
    std::vector<Cube> find_cubes(const cv::Mat& mask,
                                 const cv::Mat& img_input = cv::Mat());

    // 3) 在图像上绘制检测结果（保留旋转角度）
    cv::Mat draw_cubes(const cv::Mat& img_input,
                       const std::vector<Cube>& cubes);

private:
    DetectorParams params;
    cv::Mat img;  // 上一次 process 的原图
};

}  // namespace DM_ARMX_VISION

#endif  // DM_ARMX_VISION_DETECTOR_HPP