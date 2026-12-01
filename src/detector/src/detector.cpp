#include "detector/detector.hpp"

#include <iostream>
#include <algorithm>

namespace DM_ARMX_VISION {

cv::Mat CubeDetector::process(const cv::Mat& img_input)
{
    if (img_input.empty()) {
        std::cerr << "Error: Input image is empty." << std::endl;
        return cv::Mat();
    }

    img = img_input.clone();  // 深拷贝，独立内存

    cv::Mat hsv_img;
    cv::cvtColor(img, hsv_img, cv::COLOR_BGR2HSV);

    cv::Mat mask;
    cv::inRange(hsv_img, params.lower, params.upper, mask);
    return mask;
}
 
std::vector<Cube> CubeDetector::find_cubes(const cv::Mat& mask,
                                           const cv::Mat& img_input)
{
    std::vector<Cube> found;
    if (mask.empty()) {
        std::cerr << "Error: Mask is empty." << std::endl;
        return found;
    }

    // 若传入原图则更新内部图像，否则沿用 process() 保存的图像
    if (!img_input.empty()) {
        img = img_input.clone();
    }

    // 1) 形态学去噪
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
    cv::Mat cleaned;
    cv::morphologyEx(mask, cleaned, cv::MORPH_OPEN,  kernel);
    cv::morphologyEx(cleaned, cleaned, cv::MORPH_CLOSE, kernel);

    // 2) 找轮廓
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(cleaned, contours, cv::RETR_EXTERNAL,
                     cv::CHAIN_APPROX_SIMPLE);

    for (const auto& cnt : contours) {
        double area = cv::contourArea(cnt);
        if (area < params.min_area || area > params.max_area) continue;

        // 3) 多边形逼近，判断是否为四边形
        // eps=0.05*peri：3 cm 方块在 640×480、0.69 m 处只有约 21 px，5×5 闭运算会把
        // 角磨圆；eps=0.02 时约 28/72 个（尺寸×角度）组合会逼近成 5~8 个点而被误杀
        // （实测 2026-11-26）。0.05 下 18~30 px、0~85° 全部稳定得到 4 点。
        double peri = cv::arcLength(cnt, true);
        std::vector<cv::Point> approx;
        cv::approxPolyDP(cnt, approx, 0.05 * peri, true);
        if (approx.size() != 4) continue;

        // 4) 凸性检查
        if (!cv::isContourConvex(approx)) continue;

        // 5) 长宽比 + 最小外接矩形
        cv::RotatedRect rr = cv::minAreaRect(approx);
        float w = rr.size.width;
        float h = rr.size.height;
        if (w < 1.f || h < 1.f) continue;

        float aspect = std::max(w, h) / std::min(w, h);
        if (aspect > params.max_aspect_ratio) continue;

        // 6) 填充率检查
        float fill = static_cast<float>(area) / (w * h);
        if (fill < params.min_fill_ratio) continue;

        // 7) 保存结果
        Cube c;
        c.cx     = rr.center.x;
        c.cy     = rr.center.y;
        c.width  = std::min(w, h);
        c.length = std::max(w, h);
        c.angle  = rr.angle;
        found.push_back(c);
    }

    return found;
}

cv::Mat CubeDetector::draw_cubes(const cv::Mat& img_input,
                                 const std::vector<Cube>& cubes)
{
    cv::Mat result = img_input.empty() ? img.clone() : img_input.clone();
    if (result.empty()) {
        std::cerr << "Error: No image available to draw on." << std::endl;
        return result;
    }

    for (const auto& cube : cubes) {
        // 使用 RotatedRect 保留旋转角度
        cv::RotatedRect rr(
            cv::Point2f(cube.cx, cube.cy),
            cv::Size2f(cube.length, cube.width),
            cube.angle);

        cv::Point2f pts[4];
        rr.points(pts);
        for (int i = 0; i < 4; ++i) {
            cv::line(result, pts[i], pts[(i + 1) % 4],
                     cv::Scalar(0, 255, 0), 2);
        }

        // 中心点 + 坐标文本
        cv::circle(result, cv::Point2f(cube.cx, cube.cy), 4,
                   cv::Scalar(0, 0, 255), -1);
        cv::putText(result,
                    cv::format("(%.0f,%.0f) a=%.1f", cube.cx, cube.cy, cube.angle),
                    cv::Point(static_cast<int>(cube.cx) + 8,
                              static_cast<int>(cube.cy) - 8),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5,
                    cv::Scalar(255, 0, 0), 1);
    }
    return result;
}

}  // namespace DM_ARMX_VISION