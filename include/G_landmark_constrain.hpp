#pragma once

#include "vision_observation.hpp"

namespace YAML { class Node; }

struct GoalLandmarkFilter
{
    static GoalLandmarkFilter fromYaml(const YAML::Node& config);
    void apply(std::vector<LandmarkObservation>& detections) const;

private:
    double min_area_{};
    int min_others_{};
    int left_{}, top_{}, right_{}, bottom_{};
};
