#include "G_landmark_constrain.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

GoalLandmarkFilter GoalLandmarkFilter::fromYaml(const YAML::Node& config)
{
    GoalLandmarkFilter filter;
    filter.min_area_ = config["min_bbox_area"].as<double>();
    filter.min_others_ = config["min_other_landmarks"].as<int>();
    using Point = std::array<int, 2>;
    const auto corners = config["roi_corners"].as<std::array<Point, 4>>();
    const auto [left, top] = corners[0];
    const auto [right, bottom] = corners[2];
    if (left < 0 || top < 0 || right > 640 || bottom > 640 ||
        left >= right || top >= bottom || corners[1] != Point{right, top} ||
        corners[3] != Point{left, bottom} || filter.min_others_ < 1 ||
        !std::isfinite(filter.min_area_) || filter.min_area_ <= 0 ||
        filter.min_area_ > (right - left) * (bottom - top))
        throw std::runtime_error("Invalid g_landmark_filter thresholds or ROI corners");
    filter.left_ = left;
    filter.top_ = top;
    filter.right_ = right;
    filter.bottom_ = bottom;
    return filter;
}

void GoalLandmarkFilter::apply(std::vector<LandmarkObservation>& detections) const
{
    const auto others = std::count_if(detections.begin(), detections.end(), [](const auto& d) {
        return d.type <= 2 && std::isfinite(d.x) && std::isfinite(d.y);
    });
    detections.erase(std::remove_if(detections.begin(), detections.end(), [&](const auto& d) {
        if (d.type != 3)
            return false;
        const auto [x, y, w, h] = d.bbox_xywh;
        // 중심 허용 범위는 ROI 각 변에서 박스의 반폭·반높이만큼 안쪽이다.
        return others < min_others_ || !std::isfinite(d.x) || !std::isfinite(d.y) ||
               !std::isfinite(d.bbox_area) || d.bbox_area != static_cast<double>(w) * h ||
               d.bbox_area < min_area_ || x < left_ || y < top_ ||
               x + w > right_ || y + h > bottom_;
    }), detections.end());
}
