#include "landmark_jump_filter.hpp"

#include <algorithm>
#include <cmath>

void LandmarkJumpFilter::clear()
{
    previous_.clear();
}

void LandmarkJumpFilter::apply(std::vector<LandmarkObservation>& detections, const RobotPose& pose, double threshold)
{
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    // float 좌표의 반올림으로 2.0 → 2.1 m가 10 cm 미만이 되는 경우 보정
    const double limit = threshold - std::min(1e-6, threshold * 1e-5);
    // 이번 프레임에 등장한 ID만 남겨 재사용된 ID는 새로 등록한다.
    decltype(previous_) next;
    detections.erase(std::remove_if(detections.begin(), detections.end(), [&](const auto& d) {
        const auto it = previous_.find(d.detection_id);
        const bool tracked = it != previous_.end() && it->second.type == d.type;
        // 공통 오도메트리 좌표계에서 비교해 이동과 회전을 보상한다.
        const Point point{d.type, pose.x + c * d.x - s * d.y, pose.y + s * d.x + c * d.y};
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            (tracked && std::hypot(point.x - it->second.x, point.y - it->second.y) >= limit))
        {
            if (tracked)
                next[d.detection_id] = it->second;
            return true;
        }
        next[d.detection_id] = point;
        return false;
    }), detections.end());
    previous_.swap(next);
}
