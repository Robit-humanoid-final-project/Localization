#pragma once

#include <memory>
#include <optional>
#include <QStringList>

#include "mcl.hpp"
#include "publish/world_model_publisher.hpp"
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
    void updateVision();
    void correctPose(const VisionObservation& observation);
    void publishWorldModel(const VisionObservation& observation);

    MainWindow& mainWindow;
    MCL mcl;
    RobotPose estimatedPose;
    std::shared_ptr<VisionSubscriber> visionNode;
    std::shared_ptr<ImuSubscriber> imuNode;
    std::shared_ptr<IkCoordSubscriber> ikCoordNode;
    std::shared_ptr<WorldModelPublisher> worldModelNode;
    std::optional<double> applied_yaw_deg;
    QStringList odometryLogLines;
};
