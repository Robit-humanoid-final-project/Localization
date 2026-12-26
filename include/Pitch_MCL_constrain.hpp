#pragma once

#include <chrono>
#include <deque>
#include <optional>

class PitchMclConstraint
{
public:
    using Clock = std::chrono::steady_clock;

    PitchMclConstraint(double window_sec, double rate_limit_rad_s);
    bool Pitch_MCL_constrain(double pitch_rad, Clock::time_point now);
    bool usesOdometry() const { return use_odometry_; }

private:
    struct Sample
    {
        Clock::time_point time;
        double pitch_rad;
    };

    std::optional<double> Pitch_threshold(double pitch_rad, Clock::time_point now);

    std::chrono::duration<double> window_;
    double rate_limit_rad_s_;
    std::deque<Sample> history_;
    std::optional<Clock::time_point> stable_since_;
    bool use_odometry_{false};
};
