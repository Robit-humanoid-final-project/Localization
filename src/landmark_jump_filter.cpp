#include "landmark_jump_filter.hpp"
#include "hungarian_algorithm.hpp"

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
    std::vector<Point> current;
    current.reserve(detections.size());
    for (const auto& d : detections)
    {
        // ID와 무관하게 공통 오도메트리 좌표계에서 비교한다.
        const Point point{d.type, pose.x + c * d.x - s * d.y, pose.y + s * d.x + c * d.y};
        if (!std::isfinite(point.x) || !std::isfinite(point.y))
            continue;
        detections[current.size()] = d;
        current.push_back(point);
    }
    detections.resize(current.size());

    // 유효 매칭 수를 최대화한 뒤 로봇 전후 방향 오차 합을 최소화한다.
    const auto n = current.size();
    const auto m = previous_.size();
    const double matchBonus = static_cast<double>(n + 1);
    HungarianAlgorithm assignment(n, m);
    for (std::size_t i = 0; i < n; ++i)
    {
        for (std::size_t j = 0; j < m; ++j)
        {
            const auto& a = current[i];
            const auto& b = previous_[j];
            if (a.type != b.type)
                continue;
            // 오도메트리 좌표계의 차이를 현재 로봇의 전방 축에 투영한다.
            // 회전한 상태에서도 로봇 기준 좌우 변화는 급변 판정에서 제외한다.
            const double forwardError = std::abs(c * (a.x - b.x) + s * (a.y - b.y));
            if (forwardError < limit)
                assignment.setScore(i, j, matchBonus - forwardError / limit);
        }
    }

    // 새 관측은 다음 프레임에 다시 매칭될 때부터 사용한다.
    assignment.solve();
    for (std::size_t j = 0; j < m; ++j)
    {
        if (const auto row = assignment.rowForColumn(j))
            current[*row].confirmed = true;
        else if (previous_[j].confirmed && !previous_[j].missed)
        {
            // 한 프레임만 튀었다가 정상 위치로 돌아오는 경우를 위한 기준점
            current.push_back(previous_[j]);
            current.back().missed = true;
        }
    }

    std::size_t accepted = 0;
    for (std::size_t i = 0; i < n; ++i)
        if (current[i].confirmed)
            detections[accepted++] = detections[i];
    detections.resize(accepted);
    previous_.swap(current);
}
