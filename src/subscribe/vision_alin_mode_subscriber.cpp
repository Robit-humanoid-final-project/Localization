#include "subscribe/vision_alin_mode_subscriber.hpp"

#include <cmath>

VisionAlinModeSubscriber::VisionAlinModeSubscriber()
    : Node("vision_alin_mode_subscriber")
{
    vision_subscription_ = create_subscription<VSCommand>(
        "vision_command", rclcpp::QoS(10),
        [this](const VSCommand::SharedPtr msg)
        {
            visionModeCallback(*msg);
        });

    nav_subscription_ = create_subscription<NavCommand>(
        "nav_command", rclcpp::QoS(10),
        [this](const NavCommand::SharedPtr msg)
        {
            navCommandCallback(*msg);
        });
}

void VisionAlinModeSubscriber::visionModeCallback(const VSCommand& msg)
{
    std::lock_guard<std::mutex> lock(mutex_);

    // mode 2에 진입한 순간부터 시간 측정 (반복 수신 시 초기화하지 않음)
    if (msg.vision_mode == 2 && state_.vision_mode != 2)
    {
        alin_start_ = std::chrono::steady_clock::now();
        ++state_.sequence;
    }

    state_.vision_mode = msg.vision_mode;
}

void VisionAlinModeSubscriber::navCommandCallback(const NavCommand& msg)
{
    std::lock_guard<std::mutex> lock(mutex_);

    if (msg.nav_enable && std::isfinite(msg.x) && std::isfinite(msg.y))
    {
        // 활성화된 (0, 0) 명령은 위치 고정 목표로 사용하지 않음
        if (msg.x == 0.0f && msg.y == 0.0f)
        {
            state_.has_target = false;
            return;
        }

        state_.target_x = msg.x;
        state_.target_y = msg.y;
        state_.has_target = true;
    }
}

VisionAlinState VisionAlinModeSubscriber::getState()
{
    std::lock_guard<std::mutex> lock(mutex_);
    VisionAlinState state = state_;

    if (state.vision_mode == 2)
    {
        state.duration = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - alin_start_).count();
    }

    return state;
}

void VisionAlinModeSubscriber::resetTarget()
{
    std::lock_guard<std::mutex> lock(mutex_);
    state_.has_target = false;
}
