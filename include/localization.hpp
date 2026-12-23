#pragma once

#include <memory>
#include <optional>
#include <QStringList>

#include "mcl.hpp"
#include "publish/world_model_publisher.hpp"
#include "subscribe/game_state_subscriber.hpp"
#include "subscribe/ik_coord_subscriber.hpp"
#include "subscribe/imu_subscriber.hpp"
#include "subscribe/vision_subscriber.hpp"

class QApplication;
class MainWindow;

class LocalizationApp
{
public:
    explicit LocalizationApp(MainWindow& window);
    int run(QApplication& app);

private:
    void updateImu();
    void updateOdometry();
    void updateMiddleLineState();
    void updateVision();
    bool G_landmark_filter(double bbox_area, int other_landmark_count) const;
    void correctPose(const VisionObservation& observation, std::int64_t image_ns);
    void publishWorldModel(const VisionObservation& observation);

    MainWindow& mainWindow;
    double min_bbox_area{};
    int other_landmark_threshold{};
    bool useTaskplannerMode{true};
    bool middleLineOver{false};
    bool mclCorrectionLimit{false};
    double maxMclCorrection{0.10};
    bool mclEnabled{false};
    double startTime{-1.0};
    const int robotId;
    MCL mcl;
    RobotPose estimatedPose;
    std::shared_ptr<GameStateSubscriber> gameStateNode;
    std::shared_ptr<VisionSubscriber> visionNode;
    std::shared_ptr<ImuSubscriber> imuNode;
    std::shared_ptr<IkCoordSubscriber> ikCoordNode;
    std::shared_ptr<WorldModelPublisher> worldModelNode;
    std::optional<double> applied_yaw_deg;
    QStringList odometryLogLines;
};
