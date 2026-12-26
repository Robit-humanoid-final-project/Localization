#pragma once

#include <cstdint>
#include <vector>
#include <unordered_map>

#include "robot_state.hpp"
#include "vision_observation.hpp"

class LandmarkJumpFilter
{
public:
    void clear();
    void apply(std::vector<LandmarkObservation>& detections, const RobotPose& pose, double threshold);

private:
    struct Point { std::uint8_t type; double x, y; };
    std::unordered_map<std::uint8_t, Point> previous_;
};
