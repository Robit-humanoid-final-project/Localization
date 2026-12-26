#include "Pitch_MCL_constrain.hpp"

#include <cmath>
#include <stdexcept>

PitchMclConstraint::PitchMclConstraint(double window_sec, double rate_limit_rad_s)
    : window_(window_sec), rate_limit_rad_s_(rate_limit_rad_s)
{
    if (!std::isfinite(window_sec) || window_sec <= 0.0 ||
        !std::isfinite(rate_limit_rad_s) || rate_limit_rad_s <= 0.0)
    {
        throw std::invalid_argument("pitch_mcl_constrain requires a positive window_sec and rate_limit_rad_s");
    }
}

std::optional<double> PitchMclConstraint::Pitch_threshold(double pitch_rad, Clock::time_point now)
{
    if (!std::isfinite(pitch_rad))
    {
        history_.clear();
        return std::nullopt;
    }

    constexpr auto max_sample_gap = std::chrono::milliseconds(100);
    if (!history_.empty() &&
        (now <= history_.back().time || now - history_.back().time > max_sample_gap))
    {
        history_.clear();
    }

    history_.push_back({now, pitch_rad});
    while (history_.size() >= 2 && now - history_[1].time >= window_)
    {
        history_.pop_front();
    }

    const auto& start = history_.front();
    const auto elapsed = std::chrono::duration<double>(now - start.time);
    if (elapsed < window_)
    {
        return std::nullopt;
    }

    constexpr double full_turn = 6.283185307179586;
    return std::abs(std::remainder(pitch_rad - start.pitch_rad, full_turn)) / elapsed.count();
}

bool PitchMclConstraint::Pitch_MCL_constrain(double pitch_rad, Clock::time_point now)
{
    const auto pitch_rate = Pitch_threshold(pitch_rad, now);
    if (!pitch_rate)
    {
        stable_since_.reset();
    }
    // Pitch 각속도가 임계값 넘으면 Odometry만 사용
    else if (*pitch_rate >= rate_limit_rad_s_)
    {
        stable_since_.reset();
        use_odometry_ = true;
    }
    // 2초 이상 임계값 이내로 유지되면 다시 MCL 시작
    else if (use_odometry_)
    {
        if (!stable_since_)
            stable_since_ = now;
        if (now - *stable_since_ >= std::chrono::seconds(2))
        {
            use_odometry_ = false;
            stable_since_.reset();
        }
    }
    return use_odometry_;
}
