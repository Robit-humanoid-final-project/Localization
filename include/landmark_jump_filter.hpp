#pragma once

#include <cstdint>
#include <vector>

#include "robot_state.hpp"
#include "vision_observation.hpp"

class LandmarkJumpFilter
{
public:
    void clear();
    void apply(std::vector<LandmarkObservation>& detections, const RobotPose& pose, double threshold);

private:
    struct Point
    {
        std::uint8_t type;
        double x, y;
        bool confirmed = false;
        bool missed = false;
    };

    std::vector<Point> previous_;
};
