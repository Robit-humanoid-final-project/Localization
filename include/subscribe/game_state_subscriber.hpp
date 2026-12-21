#pragma once

#include <atomic>
#include <cstdint>

#include <gamecontroller/msg/gamecontroldata.hpp>
#include <rclcpp/rclcpp.hpp>

class GameStateSubscriber : public rclcpp::Node
{
public:
    explicit GameStateSubscriber(int robot_id);
    bool takeResetRequest();
    bool isPlaying() const;
    bool allowsVisionCorrection(std::int64_t image_stamp_ns) const;

private:
    using GameStateMsg = gamecontroller::msg::Gamecontroldata;
    static constexpr std::int64_t NOT_PLAYING = -1;

    void onGameState(const GameStateMsg& msg);

    const int robot_id_;
    std::int64_t last_penalty_{0};
    std::atomic<bool> reset_requested_{false};
    std::atomic<std::int64_t> playing_since_ns_{NOT_PLAYING};
    rclcpp::Subscription<GameStateMsg>::SharedPtr game_state_subscription_;
};
