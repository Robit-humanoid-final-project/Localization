#pragma once

#include <memory>
#include <optional>
#include <QStringList>
#include <std_msgs/msg/string.hpp>

#include "mcl.hpp"
#include "publish/world_model_publisher.hpp"
#include "subscribe/game_state_subscriber.hpp"
#include "subscribe/ik_coord_subscriber.hpp"
#include "subscribe/imu_subscriber.hpp"
#include "subscribe/vision_subscriber.hpp"
#include "subscribe/vision_alin_mode_subscriber.hpp"

class QApplication;
class MainWindow;

class LocalizationApp
{
public:
    explicit LocalizationApp(MainWindow& window);
    int run(QApplication& app);

private:
    void Only_alin_mode();
    void updateImu(bool yawOnly = false);
    void recent_mcl_based();
    void updateOdomRadiusMode();
    void discardIkUpdates();
    void updateOdometry();
    void updateMiddleLineState();
    void updateVision(bool enableCorrection = true);
    void correctPose(const VisionObservation& observation, std::int64_t image_ns);
    void publishWorldModel(const VisionObservation& observation);

    std::vector<LandmarkObservation> displayedLandmarks;
    MainWindow& mainWindow;
    GoalLandmarkFilter goalFilter;
    std::optional<LandmarkMclGateConfig> landmarkGate;
    std::optional<double> jumpThreshold;
    RobotPose trackingPose;
    bool useTaskplannerMode{true};
    bool restrictParticleX{false};
    bool middleLineOver{false};
    bool mclCorrectionLimit{false};
    double maxMclCorrection{0.10};
    bool odomRadiusLimit{false};
    bool odomRadiusActive{false};
    double odomRadius{0.10};
    bool onlyAlinMode{false};
    bool alinPoseFix{true};
    double alinFixTime{3.0};
    bool alinPoseFixed{false};
    std::uint64_t lastAlinSequence{0};
    bool mclEnabled{false};
    bool landmarkOdometryActive{false};
    bool pitchOdometryActive{false};
    double startTime{-1.0};
    double kx{1.336};
    double ky{4.241};
    const int robotId;
    std::optional<PitchMclConstraint> pitchConstraint;
    MCL mcl;
    RobotPose odomPose;
    RobotPose estimatedPose;
    std::shared_ptr<GameStateSubscriber> gameStateNode;
    std::shared_ptr<VisionSubscriber> visionNode;
    std::shared_ptr<VisionAlinModeSubscriber> visionAlinNode;
    std::shared_ptr<ImuSubscriber> imuNode;
    std::shared_ptr<IkCoordSubscriber> ikCoordNode;
    std::shared_ptr<WorldModelPublisher> worldModelNode;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mclDebugPublisher;
    std::optional<double> applied_yaw_deg;
    QStringList odometryLogLines;
};
