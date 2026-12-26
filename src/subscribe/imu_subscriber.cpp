#include "subscribe/imu_subscriber.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <mutex>

ImuSubscriber::ImuSubscriber(std::optional<PitchMclConstraint> pitch_constraint)
    : Node("imu_subscriber"), pitch_constraint_(std::move(pitch_constraint))
{
    imu_subscription_ = create_subscription<ImuMsg>(
        "/Imu",
        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
        [this](const ImuMsg::SharedPtr msg)
        {
            ImuCallback(*msg);
        });
}

bool ImuSubscriber::takeImuUpdate(double& yaw_deg, double& dyaw_rad, bool& use_pitch_odometry)
{
    std::lock_guard<std::mutex> lock(imu_mutex_);
    if (!has_new_imu_)
    {
        return false;
    }

    yaw_deg = latest_yaw_deg_;
    dyaw_rad = pending_dyaw_rad_;
    use_pitch_odometry = pitch_constraint_ && pitch_constraint_->usesOdometry();
    pending_dyaw_rad_ = 0.0;
    has_new_imu_ = false;
    return true;
}

std::optional<double> ImuSubscriber::yawAtImageStamp(std::int64_t stamp_ns)
{
    std::lock_guard<std::mutex> lock(imu_mutex_);
    if (stamp_ns <= 0 || yaw_history_.empty() || stamp_ns < yaw_history_.front().first)
        return std::nullopt;

    const auto after = std::lower_bound(yaw_history_.begin(), yaw_history_.end(), stamp_ns,
        [](const auto& sample, std::int64_t stamp) { return sample.first < stamp; });
    if (after == yaw_history_.end())
        return std::nullopt;
    if (after->first == stamp_ns)
        return std::remainder(after->second, 360.0);

    const auto before = std::prev(after);
    const auto gap_ns = after->first - before->first;
    if (gap_ns > 100'000'000) // Do not interpolate across an IMU dropout.
        return std::nullopt;
    const double fraction = static_cast<double>(stamp_ns - before->first) / gap_ns;
    const double turn_deg = std::remainder(after->second - before->second, 360.0);
    return std::remainder(before->second + fraction * turn_deg, 360.0);
}

void ImuSubscriber::ImuCallback(const ImuMsg& msg)
{
    const auto receipt_time = PitchMclConstraint::Clock::now();
    std::lock_guard<std::mutex> lock(imu_mutex_);

    constexpr double pi = 3.14159265358979323846;
    if (pitch_constraint_)
        pitch_constraint_->Pitch_MCL_constrain(msg.pitch * pi / 180.0, receipt_time);

    const double current_yaw_deg = msg.yaw;
    const auto stamp_ns = now().nanoseconds();
    if (!yaw_history_.empty() && stamp_ns < yaw_history_.back().first)
        yaw_history_.clear();
    while (!yaw_history_.empty() && stamp_ns - yaw_history_.front().first > 5'000'000'000LL)
        yaw_history_.pop_front();
    if (!yaw_history_.empty() && stamp_ns == yaw_history_.back().first)
        yaw_history_.back().second = current_yaw_deg;
    else
        yaw_history_.emplace_back(stamp_ns, current_yaw_deg);
    if (!has_previous_yaw_) // 이전 yaw 값 존재X -> 이전 값을 그냥 현재 값으로 치환
    {
        previous_yaw_deg_ = current_yaw_deg;
        has_previous_yaw_ = true;
    }

    // IMU 회전량 계산
    double delta_deg = current_yaw_deg - previous_yaw_deg_;
    while (delta_deg > 180.0)
    {
        delta_deg -= 360.0;
    }
    while (delta_deg < -180.0)
    {
        delta_deg += 360.0;
    }

    pending_dyaw_rad_ += -delta_deg * pi / 180.0;

    previous_yaw_deg_ = current_yaw_deg;
    latest_yaw_deg_ = current_yaw_deg;
    has_previous_yaw_ = true;
    has_new_imu_ = true;

}
