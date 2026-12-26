#include "localization.hpp"
#include "mainwindow.hpp"

#include <QApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTimer>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <thread>

namespace
{
enum LogRow { Ik, OdometryPose, VisionYaw, VisionPose };

// 현재 위치에서 MCL 추정 방향으로 최대 maxCorrection만큼 보정한다.
RobotPose constrainposition(RobotPose currentPose, RobotPose mclPose, double maxCorrection)
{
    const double dx = mclPose.x - currentPose.x;
    const double dy = mclPose.y - currentPose.y;
    const double distance = std::sqrt(dx * dx + dy * dy);

    if (distance > maxCorrection)
    {
        const double ratio = maxCorrection / distance;
        mclPose.x = currentPose.x + dx * ratio;
        mclPose.y = currentPose.y + dy * ratio;
    }

    return mclPose;
}

RobotPose constrainToOdometry(RobotPose pose, const RobotPose& odomPose, double radius)
{
    const double dx = pose.x - odomPose.x;
    const double dy = pose.y - odomPose.y;
    const double distance = std::hypot(dx, dy);
    if (distance > radius)
    {
        const double ratio = radius / distance;
        pose.x = odomPose.x + dx * ratio;
        pose.y = odomPose.y + dy * ratio;
    }
    return pose;
}

int loadRobotId()
{
    const auto path = ament_index_cpp::get_package_share_directory("task_planner") + "/config/robot_id.yaml";
    try {
        const auto config = YAML::LoadFile(path);
        return config["/**"]["ros__parameters"]["robot_id"].as<int>();
    } catch (const YAML::Exception& e) {
        throw std::runtime_error(path + " [/**.ros__parameters.robot_id]: " + e.what());
    }
}

ObservationConfig loadObservationConfig(const YAML::Node& config)
{
    ObservationConfig result;
    const auto correction = config["coordinate_correction"];
    const auto sigma = config["variable_sigma"];
    const bool useCorrection = correction && correction["enabled"].as<bool>();
    const bool useVariableSigma = sigma && sigma["enabled"].as<bool>();
    if (!useCorrection && !useVariableSigma)
        return result;

    if (useVariableSigma)
    {
        result.min_sigma = sigma["min_sigma"].as<double>();
        if (!std::isfinite(result.min_sigma) || result.min_sigma <= 0.0)
            throw std::runtime_error("variable_sigma.min_sigma는 양수여야 합니다.");
    }

    const std::array<std::string, 3> names = {"L", "T", "X"};
    for (std::size_t type = 0; type < names.size(); ++type)
    {
        const auto& name = names[type];
        auto& settings = result.landmarks[type];
        settings.correct_coordinates = useCorrection && correction[name]["enabled"].as<bool>();
        settings.variable_sigma = useVariableSigma && sigma[name]["enabled"].as<bool>();
        if (!settings.correct_coordinates && !settings.variable_sigma)
            continue;

        const auto range = config["vision_x_range"][name];
        settings.min_x = range["min"].as<double>();
        settings.max_x = range["max"].as<double>();
        if (!std::isfinite(settings.min_x) || !std::isfinite(settings.max_x) || settings.min_x < 0 || settings.min_x >= settings.max_x)
            throw std::runtime_error("vision_x_range." + name + " 범위를 확인하세요.");

        if (settings.correct_coordinates)
        {
            const auto node = correction[name];
            settings.a = node["a"].as<double>();
            settings.b = name == "X" ? 0.0 : node["b"].as<double>();
            settings.c = node["c"].as<double>();
            settings.d = node["d"].as<double>();
            if (!std::isfinite(settings.a) || !std::isfinite(settings.b) || !std::isfinite(settings.c) || !std::isfinite(settings.d))
                throw std::runtime_error("coordinate_correction." + name + " 계수를 확인하세요.");

            // L, T 보정식의 분모가 측정 범위 전체에서 양수인지 확인
            const double minDenominator = settings.a - std::max(settings.b * settings.min_x, settings.b * settings.max_x);
            if (name != "X" && minDenominator <= 1e-6)
                throw std::runtime_error("coordinate_correction." + name + " 보정식의 분모가 너무 작습니다.");
        }

        if (settings.variable_sigma)
        {
            settings.k = sigma[name]["k"].as<double>();
            if (!std::isfinite(settings.k) || settings.k <= 0.0)
                throw std::runtime_error("variable_sigma." + name + ".k는 양수여야 합니다.");
        }
    }
    return result;
}

// YAML 설정을 읽어 파티클 필터를 생성
MCL loadMcl(int robotId, bool& useTaskplannerMode, bool& middleLineOver, bool& restrictParticleX,
            GoalLandmarkFilter& goalFilter, std::optional<LandmarkMclGateConfig>& landmarkGate,
            std::optional<double>& jumpThreshold, bool& mclCorrectionLimit, double& maxMclCorrection,
            bool& odomRadiusLimit, double& odomRadius,
            bool& onlyAlinMode, bool& alinPoseFix, double& alinFixTime,
            double& kx, double& ky, std::optional<PitchMclConstraint>& pitchConstraint)
{
    const auto package = ament_index_cpp::get_package_share_directory("localization");
    const auto path = package + "/config/localization.yaml";
    const auto root = YAML::LoadFile(path);
    const auto config = root["mcl"];
    const auto odometry = root["odometry"];

    const auto pitchConfig = config["pitch_mcl_constrain"];
    if (pitchConfig && pitchConfig["enabled"].as<bool>(false))
    {
        pitchConstraint.emplace(pitchConfig["window_sec"].as<double>(),
                                pitchConfig["rate_limit_rad_s"].as<double>());
    }

    if (odometry && odometry["enabled"].as<bool>(false))
    {
        if (robotId == 1)
        {
            kx = odometry["1"]["kx"].as<double>();
            ky = odometry["1"]["ky"].as<double>();
        }
        else if (robotId == 2)
        {   
            kx = odometry["2"]["kx"].as<double>();
            ky = odometry["2"]["ky"].as<double>();
        }
    }
    onlyAlinMode = config["only_alin_mode"].as<bool>(false);
    alinPoseFix = config["alin_pose_fix"].as<bool>(true);
    alinFixTime = config["alin_fix_time"].as<double>(3.0);
    if (onlyAlinMode && alinPoseFix && (!std::isfinite(alinFixTime) || alinFixTime < 0.0))
    {
        throw std::runtime_error("alin_fix_time은 0 이상의 유한한 값이어야 합니다.");
    }

    useTaskplannerMode = config["use_taskplanner_mode"].as<bool>(true);
    restrictParticleX = config["minus_enabled"].as<bool>(false);
    middleLineOver = config["middle_line_over"].as<bool>(false);
    mclCorrectionLimit = config["mcl_correction_limit"].as<bool>(false);
    maxMclCorrection = config["max_mcl_correction"].as<double>(0.10);
    if (mclCorrectionLimit && (!std::isfinite(maxMclCorrection) || maxMclCorrection <= 0.0))
    {
        throw std::runtime_error("max_mcl_correction은 양수여야 합니다.");
    }
    odomRadiusLimit = config["odom_radius_limit"].as<bool>(false);
    odomRadius = config["odom_radius"].as<double>(0.10);
    if (odomRadiusLimit && (!std::isfinite(odomRadius) || odomRadius <= 0.0))
    {
        throw std::runtime_error("odom_radius는 양수여야 합니다.");
    }

    const auto gFilter = config["g_landmark_filter"];
    goalFilter.min_bbox_area = gFilter["min_bbox_area"].as<double>();
    goalFilter.other_landmark_threshold = gFilter["other_landmark_threshold"].as<int>();

    const auto jump = config["landmark_jump_filter"];
    if (jump && jump["enabled"].as<bool>(false))
    {
        const double threshold = jump["threshold"].as<double>();
        if (!std::isfinite(threshold) || threshold <= 0.0)
            throw std::runtime_error("landmark_jump_filter.threshold는 0보다 큰 유한한 값이어야 합니다.");
        jumpThreshold = threshold;
    }

    const auto gate = config["landmark_mcl_gate"];
    if (gate && gate["enabled"].as<bool>(false))
    {
        const int minCount = gate["min_count"] ? gate["min_count"].as<int>() : 3;
        const double holdTime = gate["hold_time_sec"] ? gate["hold_time_sec"].as<double>() : 2.0;
        if (minCount < 1 || !std::isfinite(holdTime) || holdTime < 0.0)
            throw std::runtime_error("landmark_mcl_gate: min_count는 1 이상, hold_time_sec는 0 이상의 유한한 값이어야 합니다.");
        landmarkGate.emplace(LandmarkMclGateConfig{minCount, holdTime});
    }
    const auto prediction = config["prediction"];
    const auto resampling = config["resampling"];
    MclInitConfig init;
    const auto initNode = config["init"];
    init.mode      = initNode["mode"].as<bool>();
    const auto id = std::to_string(robotId);
    const auto posePath = path + " [mcl.init.poses." + id + "]";
    const auto poses = initNode["poses"];
    if (!poses.IsMap() || !poses[id] || !poses[id].IsMap())
        throw std::runtime_error(posePath + ": 시작 위치가 없습니다.");

    const auto pose = poses[id];
    auto coordinate = [&](const char* key) {
        const double value = pose[key].as<double>(NAN);
        if (!std::isfinite(value))
            throw std::runtime_error(posePath + "." + key + ": 유한한 수를 입력하세요.");
        return value;
    };
    init.x = coordinate("x");
    init.y = coordinate("y");
    init.yaw = coordinate("yaw");
    init.sigma_x   = initNode["sigma_x"].as<double>();
    init.sigma_y   = initNode["sigma_y"].as<double>();
    init.sigma_yaw = initNode["sigma_yaw"].as<double>();

    const double sensorSigma = config["sensor_sigma"].as<double>();
    if (!std::isfinite(sensorSigma) || sensorSigma <= 0.0)
        throw std::runtime_error("sensor_sigma는 양수여야 합니다.");

    const auto particleCount = config["particle_count"].as<std::size_t>();
    const auto noiseX = prediction["noise_x"].as<double>();
    const auto noiseY = prediction["noise_y"].as<double>();
    const auto noiseYaw = prediction["noise_yaw"].as<double>();
    const auto rougheningX = resampling["roughening_x"].as<double>();
    const auto rougheningY = resampling["roughening_y"].as<double>();
    const auto rougheningYaw = resampling["roughening_yaw"].as<double>();
    return MCL(particleCount, sensorSigma, noiseX, noiseY, noiseYaw, rougheningX, rougheningY, rougheningYaw, init, loadObservationConfig(config));
}
}

// MCL과 ROS 노드를 생성 & 지도 표시와 로그를 초기화
LocalizationApp::LocalizationApp(MainWindow& window)
    : mainWindow(window),
      robotId(loadRobotId()),
      mcl(loadMcl(robotId, useTaskplannerMode, middleLineOver, restrictParticleX,
                  goalFilter, landmarkGate,
                  jumpThreshold, mclCorrectionLimit, maxMclCorrection,
                  odomRadiusLimit, odomRadius,
                  onlyAlinMode, alinPoseFix, alinFixTime, kx, ky, pitchConstraint)),
      odomPose(mcl.estimatePose()),
      estimatedPose(mcl.estimatePose()),
      gameStateNode(std::make_shared<GameStateSubscriber>()),
      visionNode(std::make_shared<VisionSubscriber>(goalFilter, landmarkGate)),
      visionAlinNode(std::make_shared<VisionAlinModeSubscriber>()),
      imuNode(std::make_shared<ImuSubscriber>(std::move(pitchConstraint))),
      ikCoordNode(std::make_shared<IkCoordSubscriber>()),
      worldModelNode(std::make_shared<WorldModelPublisher>()),
      mclDebugPublisher(visionNode->create_publisher<std_msgs::msg::String>("/mcl_debug", 10))
{
    updateOdomRadiusMode();
    std::array<Landmarks, 26> landmarks;
    definelandmarks(landmarks);
    mainWindow.initOverlays(landmarks, mcl.getParticles(), estimatedPose);
    mainWindow.setImuLog({QStringLiteral("[IMU /Imu]\nWaiting for IMU...")});
    odometryLogLines = {
        QStringLiteral("[IK /ikcoordinate]\nWaiting for IK..."),
        QStringLiteral("[MCL pose after odometry]\nWaiting for IK..."),
        QStringLiteral("[Vision yaw]\nWaiting for landmarks..."),
        QStringLiteral("[MCL pose after vision]\nWaiting for landmarks...")
    };
    mainWindow.setOdometryLog(odometryLogLines);
}

// ROS 콜백을 별도 스레드에서 처리하고 GUI 타이머로 50 ms마다 위치 추정을 갱신
int LocalizationApp::run(QApplication& app)
{
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(gameStateNode);
    executor.add_node(visionNode);
    executor.add_node(visionAlinNode);
    executor.add_node(imuNode);
    executor.add_node(ikCoordNode);
    executor.add_node(worldModelNode);

    std::thread rosThread([&executor, &app]()
    {
        executor.spin();
        QMetaObject::invokeMethod(&app, [&app]() { app.quit(); }, Qt::QueuedConnection);
    });

    QTimer timer;
    QObject::connect(&timer, &QTimer::timeout, &app, [this]() {
        Only_alin_mode();
    });
    timer.start(50);
    mainWindow.show();

    const int result = app.exec();
    executor.cancel();
    rosThread.join();
    return result;
}

// ALIGN 중 위치 추정 방식을 전환하고, 그 외에는 기존 로직 유지
void LocalizationApp::Only_alin_mode()
{
    recent_mcl_based();
    const auto state = visionAlinNode->getState();
    const int alin_mode = state.vision_mode;
    const double alin_time = state.duration;
    bool enableVisionCorrection = true;

    // 타이머 사이에 mode 2를 벗어났다가 재진입한 경우도 새 ALIGN으로 처리
    if (lastAlinSequence != state.sequence)
    {
        if (alinPoseFixed)
        {
            discardIkUpdates();
        }
        alinPoseFixed = false;
        lastAlinSequence = state.sequence;
    }

    if (onlyAlinMode && alin_mode == 2 && alinPoseFix &&
        alin_time >= alinFixTime && state.has_target)
    {
        if (!alinPoseFixed)
        {
            if (odomRadiusActive)
                mcl.clearPositionConstraint();
            estimatedPose.x = state.target_x;
            estimatedPose.y = state.target_y;
            if (!pitchOdometryActive)
                mcl.setPosition(state.target_x, state.target_y);
            odomPose.x = state.target_x;
            odomPose.y = state.target_y;
            if (odomRadiusActive)
                mcl.setPositionConstraint(odomPose.x, odomPose.y, odomRadius);
            alinPoseFixed = true;

            mainWindow.updateParticles(mcl.getParticles());
            RCLCPP_INFO(visionAlinNode->get_logger(),
                        "ALIGN pose fixed: x=%.3f y=%.3f",
                        estimatedPose.x, estimatedPose.y);
        }

        updateImu(true);       // X, Y 유지, Yaw만 갱신
        discardIkUpdates();   // 고정 중 누적된 IK 이동량 폐기
        enableVisionCorrection = false;
        mainWindow.updateRobotPose(estimatedPose);
    }
    else if (onlyAlinMode && alin_mode == 2)
    {
        // 고정 전 또는 유효한 NavCommand 목표가 없을 때
        if (alinPoseFixed)
        {
            discardIkUpdates();
        }
        alinPoseFixed = false;

        updateImu();
        updateOdometry();
        enableVisionCorrection = false;
    }
    else
    {
        // 기존 Localization 로직
        if (alinPoseFixed)
        {
            discardIkUpdates();
        }
        alinPoseFixed = false;

        updateImu();
        updateOdometry();
    }

    // 기존 패널티 초기화 유지 (이전 목표로 다시 고정되지 않도록 폐기)
    if (gameStateNode->takeResetRequest())
    {
        mclEnabled = false;
        mcl.setParticleXRestriction(false);
        if (odomRadiusActive)
            mcl.clearPositionConstraint();
        mcl.resetToConfiguredPose();
        visionNode->setJumpFilter(std::nullopt, trackingPose);
        odomPose = mcl.estimatePose();
        odomRadiusActive = false;
        estimatedPose = mcl.estimatePose();
        updateOdomRadiusMode();
        mainWindow.updateRobotPose(estimatedPose);
        mainWindow.updateParticles(mcl.getParticles());
        applied_yaw_deg.reset();
        startTime = -1.0;
        alinPoseFixed = false;
        visionAlinNode->resetTarget();
        RCLCPP_INFO(gameStateNode->get_logger(), "Penalty reset for robot %d: x=%.3f y=%.3f yaw=%.3f",
                    robotId, estimatedPose.x, estimatedPose.y, estimatedPose.yaw);
    }

    if (jumpThreshold)
    {
        trackingPose.yaw = odomPose.yaw;
        const bool active = gameStateNode->isPlaying() && enableVisionCorrection && !pitchOdometryActive;
        visionNode->setJumpFilter(active ? jumpThreshold : std::nullopt, trackingPose);
    }
    updateMiddleLineState();
    updateVision(enableVisionCorrection);
}

void LocalizationApp::discardIkUpdates()
{
    std::int64_t x = 0;
    std::int64_t y = 0;
    ikCoordNode->takeIkUpdate(x, y);
}

// 새 IMU yaw를 파티클에 반영하고 추정 자세와 IMU 로그를 갱신
void LocalizationApp::updateImu(bool yawOnly)
{
    double yaw_deg = 0.0;
    double dyaw_rad = 0.0;
    bool usePitchOdometry = false;

    if (imuNode->takeImuUpdate(yaw_deg, dyaw_rad, usePitchOdometry))
    {
        const double imu_world_yaw = std::remainder(yaw_deg * M_PI / 180.0, 2.0 * M_PI);
        odomPose.yaw = imu_world_yaw;
        const bool resumeMcl = pitchOdometryActive && !usePitchOdometry;
        if (usePitchOdometry && !pitchOdometryActive)
        {
            odomPose.x = estimatedPose.x;
            odomPose.y = estimatedPose.y;
            if (odomRadiusActive)
            {
                mcl.clearPositionConstraint();
                odomRadiusActive = false;
            }
        }
        pitchOdometryActive = usePitchOdometry;
        if (!pitchOdometryActive)
        {
            if (resumeMcl)
            {
                mcl.setParticleXRestriction(middleLineOver && mclEnabled && restrictParticleX);
                mcl.setPosition(estimatedPose.x, estimatedPose.y);
            }
            mcl.setYawFromImu(imu_world_yaw);
        }
        updateOdomRadiusMode();
        if (resumeMcl)
            mainWindow.updateParticles(mcl.getParticles());
        applied_yaw_deg = imu_world_yaw * 180.0 / M_PI;
        if (yawOnly || pitchOdometryActive || landmarkOdometryActive)
        {
            estimatedPose.yaw = imu_world_yaw;
        }
        else if (mclCorrectionLimit || (middleLineOver && !mclEnabled))
        {
            estimatedPose.yaw = mcl.estimatePose().yaw;
        }
        else
        {
            estimatedPose = mcl.estimatePose();
        }
        mainWindow.updateRobotPose(estimatedPose);

        mainWindow.setImuLog({QStringLiteral("[IMU /Imu]\nyaw=%1 deg, world_yaw=%2 rad")
            .arg(yaw_deg, 0, 'f', 2)
            .arg(imu_world_yaw, 0, 'f', 4)});
    }
}

void LocalizationApp::recent_mcl_based()
{
    const bool useOdometry = !visionNode->allowsLandmarkMcl();
    if (useOdometry && !landmarkOdometryActive)
    {
        // MCL 종료 시점의 월드 자세에서 다음 IK 이동량을 누적한다.
        odomPose = estimatedPose;
        if (odomRadiusActive)
        {
            mcl.setPositionConstraint(odomPose.x, odomPose.y, odomRadius);
        }
    }
    landmarkOdometryActive = useOdometry;
}

// +X 방향 부근에서는 Odometry 반경 제한, 그 밖에서는 MCL 위치 보정 사용.
void LocalizationApp::updateOdomRadiusMode()
{
    if (!odomRadiusLimit || pitchOdometryActive)
        return;

    const double absYaw = std::abs(std::remainder(odomPose.yaw, 2.0 * M_PI));
    // 30: 제한을 키는 각도, 35: 제한을 끄는 각도
    const double threshold = (odomRadiusActive ? 30.0 : 25.0) * M_PI / 180.0;
    const bool shouldConstrain = absYaw < threshold;
    if (shouldConstrain == odomRadiusActive)
        return;

    odomRadiusActive = shouldConstrain;
    if (odomRadiusActive)
    {
        mcl.setPositionConstraint(odomPose.x, odomPose.y, odomRadius);
        estimatedPose = constrainToOdometry(estimatedPose, odomPose, odomRadius);
    }
    else
    {
        mcl.clearPositionConstraint();
    }
}

// IK 이동량을 미터로 변환해 파티클 위치를 예측하고 화면과 로그를 갱신
void LocalizationApp::updateOdometry()
{
    constexpr double IK_COORD_UNITS_PER_METER = 1000.0; // 단위를 미터로 환산하기 위함
    //IkCoordinate에서 받은 원시 이동량
    std::int64_t step_x_raw = 0;
    std::int64_t step_y_raw = 0;
    if (ikCoordNode->takeIkUpdate(step_x_raw, step_y_raw))
    {
        odometryLogLines[Ik] =
            QStringLiteral("[IK /ikcoordinate]\nx=%1, y=%2 (raw)")
                .arg(step_x_raw)
                .arg(step_y_raw);

        OdometryMove move{};
        move.dx = (static_cast<double>(step_x_raw) / IK_COORD_UNITS_PER_METER) * kx;
        move.dy = (static_cast<double>(step_y_raw) / IK_COORD_UNITS_PER_METER) * ky;
        move.dyaw = 0.0;

        const RobotPose beforeOdometry = odomPose;
        const double cos_yaw = std::cos(odomPose.yaw);
        const double sin_yaw = std::sin(odomPose.yaw);
        odomPose.x += move.dx * cos_yaw - move.dy * sin_yaw;
        odomPose.y += move.dx * sin_yaw + move.dy * cos_yaw;

        // MCL 전환 시 odomPose가 재설정되므로 실제 IK 이동량만 누적한다.
        trackingPose.x += odomPose.x - beforeOdometry.x;
        trackingPose.y += odomPose.y - beforeOdometry.y;

        RobotPose beforePrediction{};
        RobotPose afterPrediction{};
        if (!pitchOdometryActive)
        {
            beforePrediction = mcl.estimatePose();
            if (odomRadiusActive)
                mcl.clearPositionConstraint();
            mcl.prediction(move);
            if (odomRadiusActive)
                mcl.setPositionConstraint(odomPose.x, odomPose.y, odomRadius);
            afterPrediction = mcl.estimatePose();
            mainWindow.updateParticles(mcl.getParticles());
        }

        if (pitchOdometryActive || landmarkOdometryActive)
        {
            estimatedPose = odomPose;
        }
        else if (middleLineOver && !mclEnabled)
        {
            estimatedPose.x += odomPose.x - beforeOdometry.x;
            estimatedPose.y += odomPose.y - beforeOdometry.y;
            estimatedPose.yaw = odomPose.yaw;
        }
        else if (mclCorrectionLimit)
        {
            // 제한된 위치에 이번 Odometry 이동량만 더한다.
            estimatedPose.x += afterPrediction.x - beforePrediction.x;
            estimatedPose.y += afterPrediction.y - beforePrediction.y;
            estimatedPose.yaw = afterPrediction.yaw;
        }
        else
        {
            estimatedPose = afterPrediction;
        }
        if (odomRadiusActive)
            estimatedPose = constrainToOdometry(estimatedPose, odomPose, odomRadius);
        mainWindow.updateRobotPose(estimatedPose);
        odometryLogLines[OdometryPose] =
            QStringLiteral("[%1 pose after odometry]\nx=%2 m, y=%3 m, yaw=%4 rad\n"
                           "Odom x=%5 m, y=%6 m, gap=%7 m")
                .arg(pitchOdometryActive ? QStringLiteral("Odometry (Pitch)") : QStringLiteral("MCL"))
                .arg(estimatedPose.x, 0, 'f', 4)
                .arg(estimatedPose.y, 0, 'f', 4)
                .arg(estimatedPose.yaw, 0, 'f', 4)
                .arg(odomPose.x, 0, 'f', 4)
                .arg(odomPose.y, 0, 'f', 4)
                .arg(std::hypot(estimatedPose.x - odomPose.x, estimatedPose.y - odomPose.y), 0, 'f', 4);
        mainWindow.setOdometryLog(odometryLogLines);
    }
}

// 상대 진영에 연속 3초 머물면 Playing 종료까지 비전 보정 허용
void LocalizationApp::updateMiddleLineState()
{
    if (!middleLineOver)
    {
        return;
    }

    if (!gameStateNode->isPlaying())
    {
        mclEnabled = false;
        if (!pitchOdometryActive)
            mcl.setParticleXRestriction(false);
        startTime = -1.0;
        return;
    }

    if (mclEnabled)
    {
        return;
    }

    if (estimatedPose.x > 0.0)
    {
        const double now = gameStateNode->now().seconds();
        if (startTime < 0.0)
        {
            startTime = now;
        }

        if (now - startTime >= 3.0)
        {
            mclEnabled = true;
            if (restrictParticleX && !pitchOdometryActive)
            {
                mcl.setParticleXRestriction(true);
                mainWindow.updateParticles(mcl.getParticles());
            }
        }
    }
    else
    {
        startTime = -1.0;
    }
}

// 유효한 새 랜드마크로 자세를 보정하고 최신 비전 관측으로 화면과 월드 모델을 갱신
void LocalizationApp::updateVision(bool enableCorrection)
{
    VisionObservation liveObservation;
    std::optional<VisionObservation> fresh;
    bool retainLandmarks = false;
    if (!visionNode->readFrame(liveObservation, fresh, retainLandmarks))
    {
        return;
    }

    if (!retainLandmarks || !enableCorrection || pitchOdometryActive ||
        (middleLineOver ? !mclEnabled : useTaskplannerMode && !gameStateNode->isPlaying()))
        displayedLandmarks.clear();

    if (fresh && enableCorrection && !pitchOdometryActive &&
        fresh->status == VisionStatus::OK && !fresh->detections.empty())
    {
        auto& newObservation = *fresh;
        const std::int64_t image_ns = newObservation.stamp_sec * 1'000'000'000LL
            + newObservation.stamp_nanosec;
        const bool allowCorrection = middleLineOver
            ? mclEnabled
            : (!useTaskplannerMode || gameStateNode->allowsVisionCorrection(image_ns));
        if (allowCorrection)
        {
            auto& detections = newObservation.detections;
            const int other_count = static_cast<int>(std::count_if(
                detections.begin(), detections.end(),
                [](const auto& landmark) { return landmark.type != 3; }));
            detections.erase(std::remove_if(
                detections.begin(), detections.end(),
                [this, other_count](const auto& landmark) {
                    return landmark.type == 3 &&
                           !goalFilter.allows(landmark.bbox_area, other_count);
                }), detections.end());

            if (!detections.empty())
            {
                correctPose(newObservation, image_ns);
            }
        }
    }
    recent_mcl_based();
    if (landmarkOdometryActive)
    {
        estimatedPose = odomPose;
        mainWindow.updateRobotPose(estimatedPose);
    }
    publishWorldModel(liveObservation);
    liveObservation.detections = displayedLandmarks;
    mainWindow.updateVisionObject(liveObservation, estimatedPose);
    mainWindow.setVisionLog(makeVisionLogText(liveObservation));
}

// 촬영 시점과 적용 시점의 yaw 차이를 기록하고 랜드마크 가중치로 리샘플링해 자세를 보정
void LocalizationApp::correctPose(const VisionObservation& observation, std::int64_t image_ns)
{
    const auto image_yaw = imuNode->yawAtImageStamp(image_ns);
    QString yawLog = QStringLiteral("image stamp or IMU history unavailable");
    if (image_yaw && applied_yaw_deg)
    {
        const double delta = std::remainder(*applied_yaw_deg - *image_yaw, 360.0);
        yawLog = QStringLiteral("image_est=%1 applied=%2 delta=%3 deg")
            .arg(*image_yaw, 0, 'f', 2).arg(*applied_yaw_deg, 0, 'f', 2)
            .arg(delta, 0, 'f', 2);
    }
    odometryLogLines[VisionYaw] = QStringLiteral("[Vision yaw]\n") + yawLog;
    RCLCPP_INFO(visionNode->get_logger(), "[Vision yaw] %s", qPrintable(yawLog));
    QJsonArray matches;
    for (const auto& match : mcl.calculateWeights(observation, displayedLandmarks))
    {
        matches.append(QJsonObject{
            {"detection_id", static_cast<int>(match.detection_id)},
            {"map_landmark_id", static_cast<int>(match.map_landmark_id)},
            {"residual_m", match.residual_m}
        });
    }
    displayedLandmarks.erase(std::remove_if(displayedLandmarks.begin(), displayedLandmarks.end(),
        [](const auto& landmark) { return landmark.type > 2; }), displayedLandmarks.end());
    const QJsonObject frame{
        {"robot_id", robotId},
        {"image_ns", static_cast<qint64>(image_ns)},
        {"matches", matches}
    };
    std_msgs::msg::String debugMessage;
    debugMessage.data = QJsonDocument(frame).toJson(QJsonDocument::Compact).toStdString();
    mclDebugPublisher->publish(debugMessage);

    mcl.resample();

    const RobotPose mclPose = mcl.estimatePose();
    if (mclCorrectionLimit)
    {
        estimatedPose = constrainposition(estimatedPose, mclPose, maxMclCorrection);
    }
    else
    {
        estimatedPose = mclPose;
    }
    if (odomRadiusActive)
        estimatedPose = constrainToOdometry(estimatedPose, odomPose, odomRadius);

    mainWindow.updateRobotPose(estimatedPose);
    mainWindow.updateParticles(mcl.getParticles());
    odometryLogLines[VisionPose] =
        QStringLiteral("[MCL pose after vision]\nx=%1 m, y=%2 m, yaw=%3 rad\n"
                       "Odom x=%4 m, y=%5 m, gap=%6 m")
            .arg(estimatedPose.x, 0, 'f', 4)
            .arg(estimatedPose.y, 0, 'f', 4)
            .arg(estimatedPose.yaw, 0, 'f', 4)
            .arg(odomPose.x, 0, 'f', 4)
            .arg(odomPose.y, 0, 'f', 4)
            .arg(std::hypot(estimatedPose.x - odomPose.x, estimatedPose.y - odomPose.y), 0, 'f', 4);

    mainWindow.setOdometryLog(odometryLogLines);
}

// 공과 장애물 위치를 월드 좌표로 변환해 로봇의 추정 자세와 함께 발행
void LocalizationApp::publishWorldModel(const VisionObservation& observation)
{
    // WorldModel 발행 데이터 구성
    bool ball_detected = false;
    double ball_world_x = 0.0;
    double ball_world_y = 0.0;

    std::vector<std::pair<double, double>> obstacle_positions;

    const double cos_yaw = std::cos(estimatedPose.yaw);
    const double sin_yaw = std::sin(estimatedPose.yaw);

    // 공의 로봇 기준 좌표를 월드 좌표로 변환
    if (observation.status == VisionStatus::OK && !observation.ball.empty())
    {
        const auto& ball = observation.ball.front();

        ball_world_x = estimatedPose.x + ball.x * cos_yaw - ball.y * sin_yaw;

        ball_world_y = estimatedPose.y + ball.x * sin_yaw + ball.y * cos_yaw;

        ball_detected = true;
    }

    // 장애물의 로봇 기준 좌표를 월드 좌표로 변환
    if (observation.status == VisionStatus::OK)
    {
        for (const auto& obstacle : observation.obstacles)
        {
            const double world_x = estimatedPose.x + obstacle.x * cos_yaw - obstacle.y * sin_yaw;

            const double world_y = estimatedPose.y + obstacle.x * sin_yaw + obstacle.y * cos_yaw;

            obstacle_positions.emplace_back(world_x, world_y);
        }
    }

    // WorldModel 발행
    worldModelNode->publishWorldModel(
        estimatedPose.x,
        estimatedPose.y,
        estimatedPose.yaw,
        ball_detected,
        ball_world_x,
        ball_world_y,
        obstacle_positions
    );
}
