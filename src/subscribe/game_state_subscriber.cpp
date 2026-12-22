#include "subscribe/game_state_subscriber.hpp"

GameStateSubscriber::GameStateSubscriber()
    : Node("mcl_game_state_subscriber")
{
    game_state_subscription_ = create_subscription<GameStateMsg>(
        "gamecontroldata", rclcpp::QoS(10),
        [this](GameStateMsg::ConstSharedPtr msg) { onGameState(*msg); });
}

void GameStateSubscriber::onGameState(const GameStateMsg& msg)
{
    constexpr std::int64_t PLAYING = 3;
    const auto penalty = msg.penalty;

    if (penalty != last_penalty_)
    {
        last_penalty_ = penalty;

        if (penalty == 1 || penalty == 2)
        {
            reset_requested_.store(true);
        }
        // 패널티 3(넘어짐)은 현재 위치를 유지한다.
    }

    if (msg.state != PLAYING)
    {
        playing_since_ns_.store(NOT_PLAYING);
        return;
    }

    // Playing 메시지가 반복되어도 최초 수신 시각을 유지
    if (playing_since_ns_.load() == NOT_PLAYING)
    {
        playing_since_ns_.store(now().nanoseconds());
        RCLCPP_INFO(get_logger(), "Entered PLAYING");
    }
}

bool GameStateSubscriber::takeResetRequest()
{
    return reset_requested_.exchange(false);
}

bool GameStateSubscriber::isPlaying() const
{
    return playing_since_ns_.load() != NOT_PLAYING;
}

bool GameStateSubscriber::allowsVisionCorrection(std::int64_t image_stamp_ns) const
{
    const auto playing_since_ns = playing_since_ns_.load();
    return playing_since_ns != NOT_PLAYING && image_stamp_ns > 0 && image_stamp_ns >= playing_since_ns;
}
