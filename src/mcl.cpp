#include "mcl.hpp"
#include "stadium_info.hpp"

#include <array>
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <utility>

// 생성자
MCL::MCL(
    std::size_t particle_count,
    double sensor_sigma,
    double noise_x,
    double noise_y,
    double noise_yaw,
    double roughening_x,
    double roughening_y,
    double roughening_yaw,
    const MclInitConfig& init,
    const ObservationConfig& observation_config
)
    : init_(init),
      particle_count_(particle_count),
      observation_config_(observation_config),
      sensor_sigma_(sensor_sigma),
      noise_x_(noise_x),
      noise_y_(noise_y),
      noise_yaw_(noise_yaw),
      roughening_x_(roughening_x),
      roughening_y_(roughening_y),
      roughening_yaw_(roughening_yaw)
{
    definelandmarks(landmarks_);
    if(init.mode == true)
    {
        resetToConfiguredPose();
    }
    else
    {
        initialized_particles = initializeParticles(particle_count);
    }
}

void MCL::setParticleXRestriction(bool enabled)
{
    restrictParticleX_ = enabled;
    if (enabled)
    {
        resampleNegativeX();
        constrainParticles();
    }
}

void MCL::resampleNegativeX()
{
    if (!restrictParticleX_ || std::none_of(initialized_particles.begin(), initialized_particles.end(),
                                            [](const Particle& p) { return p.x < 0.0; }))
    {
        return;
    }

    // 경계의 x=0은 그대로 두고, 교체용 후보는 양수에서 골라 0에 몰리지 않게 한다.
    std::vector<double> validX;
    for (const auto& particle : initialized_particles)
    {
        if (particle.x > 0.0 && particle.x <= StadiumInfo::A / 2.0)
        {
            validX.push_back(particle.x);
        }
    }

    static std::mt19937 generator(std::random_device{}());
    std::uniform_real_distribution<double> fieldX(0.0, StadiumInfo::A / 2.0);
    for (auto& particle : initialized_particles)
    {
        if (particle.x < 0.0)
        {
            if (validX.empty())
            {
                particle.x = fieldX(generator);
            }
            else
            {
                std::uniform_int_distribution<std::size_t> index(0, validX.size() - 1);
                particle.x = validX[index(generator)];
            }
        }
    }
}

void MCL::resetToConfiguredPose()
{
    initialized_particles = initializeParticlesAround(particle_count_, init_.x, init_.y, init_.yaw,
                                                      init_.sigma_x, init_.sigma_y, init_.sigma_yaw);
    resampleNegativeX();
    constrainParticles();
}

// 목표 위치로 파티클 전체를 평행 이동 (기존 분포와 가중치 유지)
void MCL::setPosition(double x, double y)
{
    const RobotPose currentPose = estimatePose();
    const double dx = x - currentPose.x;
    const double dy = y - currentPose.y;

    for (auto& particle : initialized_particles)
    {
        particle.x += dx;
        particle.y += dy;
    }
    resampleNegativeX();
    constrainParticles();
}

void MCL::setPositionConstraint(double x, double y, double radius)
{
    constraintX_ = x;
    constraintY_ = y;
    constraintRadius_ = radius;
    positionConstraintEnabled_ = true;
    constrainParticles();
}

void MCL::clearPositionConstraint()
{
    positionConstraintEnabled_ = false;
}

void MCL::constrainParticles()
{
    if (!positionConstraintEnabled_)
        return;

    for (auto& particle : initialized_particles)
    {
        const double dx = particle.x - constraintX_;
        const double dy = particle.y - constraintY_;
        const double distance = std::hypot(dx, dy);
        if (distance > constraintRadius_)
        {
            const double ratio = constraintRadius_ / distance;
            particle.x = constraintX_ + dx * ratio;
            particle.y = constraintY_ + dy * ratio;
        }
        if (restrictParticleX_ && particle.x < 0.0 && constraintX_ + constraintRadius_ >= 0.0)
        {
            const double yRange = std::sqrt(std::max(0.0,
                constraintRadius_ * constraintRadius_ - constraintX_ * constraintX_));
            particle.x = 0.0;
            particle.y = std::clamp(particle.y, constraintY_ - yRange, constraintY_ + yRange);
        }
    }
}

// initialize된 particle 반환
const std::vector<Particle>& MCL::getParticles() const
{
    return initialized_particles;
}

void MCL::setYawFromImu(double world_yaw)
{
    constexpr double PI = 3.14159265358979323846;
    static std::mt19937 gen(std::random_device{}());
    std::normal_distribution<double> imu_noise(0.0, imu_yaw_sigma_);

    for(auto& particle : initialized_particles)
    {
        particle.yaw = std::remainder(world_yaw + imu_noise(gen), 2.0*PI);
    }
}
// prediction
void MCL::prediction(const OdometryMove& move)
{

    constexpr double PI = 3.14159265358979323846;

    // 난수 생성
    static std::mt19937 generator(std::random_device{}());

    // Gaussian Noise 분포
    // std::normal_distribution: 정규 분포 객체 
    // normal_distribution(평균, 표준편차) 형식임 
    std::normal_distribution<double> noise_x(0.0, noise_x_);
    std::normal_distribution<double> noise_y(0.0, noise_y_);
    std::normal_distribution<double> noise_yaw(0.0, noise_yaw_);

    //initialized_particles 간접 참조
    for(auto& particle : initialized_particles)
    {
        // Particle마다 독립적인 이동 노이즈 생성
        // X 또는 Y 이동이 있을 때만 위치 Noise 추가
        // 회전량이 0이 아닐 때만 Yaw Noise 추가
        // Noise는 정규 분포를 따르는 수 중에 랜덤으로 결정됨
        const bool has_translation = move.dx != 0.0 || move.dy != 0.0;
        const double noisy_dx = move.dx + (has_translation ? noise_x(generator) : 0.0);
        const double noisy_dy = move.dy + (has_translation ? noise_y(generator) : 0.0);
        const double noisy_dyaw = move.dyaw + (move.dyaw != 0.0 ? noise_yaw(generator) : 0.0);

        const double cos_yaw = std::cos(particle.yaw);
        const double sin_yaw = std::sin(particle.yaw);

        // 로봇 좌표계 이동량을 월드 좌표계로 변환
        particle.x += noisy_dx * cos_yaw - noisy_dy * sin_yaw;

        particle.y += noisy_dx * sin_yaw + noisy_dy * cos_yaw;

        // 방향각 업데이트
        particle.yaw += noisy_dyaw;


        // Yaw 정규화: -400, +720같이 -360, 360을 넘어가면 다시 0으로 돌아오도록 설정
        while (particle.yaw >= PI)
        {
            particle.yaw -= 2.0 * PI;
        }

        while (particle.yaw < -PI)
        {
            particle.yaw += 2.0 * PI;
        }
        
    }
    resampleNegativeX();
    constrainParticles();
}

// resampling: 가중치 높은 파티클 좌표에 복제
void MCL::resample()
{
    if(initialized_particles.empty())
    {
        return;
    }

    const std::size_t N = initialized_particles.size();

    constexpr double PI = 3.14159265358979323846;

    std::vector<Particle> new_particles;
    new_particles.reserve(N); //N개 분량만큼 메모리 미리 확보

    // 누적 가중치 계산
    // 누적하는 이유: 노이즈 값 때문에 잘못된 위치가 가중치가 높게 나올 경우 방지
    // 누적해서 통계적으로 가중치가 높은 particle 선택 
    std::vector<double> cumulative_weights(N);

    cumulative_weights[0] = initialized_particles[0].weight;

    // 이전 가중치에 현재 가중치를 더해서 누적 가중치 만듦 
    // 어짜피 1일텐데 왜?: 각 particle까지 누적된 중간 과정의 값이 중요한 것임
    for (std::size_t i = 1; i < N; ++i)
    {
        cumulative_weights[i] = cumulative_weights[i - 1] + initialized_particles[i].weight;
    }

    // Systematic Resampling 간격 설정
    // 다른 간격 설정 방법도 구현해서 분석 비교 해보기
    const double step = 1.0 / static_cast<double>(N);

    static std::mt19937 generator(std::random_device{}());

    std::uniform_real_distribution<double> distribution(0.0, step);
    std::normal_distribution<double> roughen_x(0.0, roughening_x_);
    std::normal_distribution<double> roughen_y(0.0, roughening_y_);
    std::normal_distribution<double> roughen_yaw(0.0, roughening_yaw_);


    // 0~ step 사이 난수 생성
    const double start = distribution(generator);

    // 3. Particle 선택
    std::size_t index = 0;

    for (std::size_t i = 0; i < N; ++i)
    {
        // 각 particle마다 target 값이 존재하고 누적 가중치로 나눠진 부분에 target 값이 포함되는지 보면 됨
        const double target = start + static_cast<double>(i) * step;

        while (index < N - 1 && target > cumulative_weights[index])
        {
            ++index;
        }

        Particle selected = initialized_particles[index];

        selected.x = std::clamp(selected.x + roughen_x(generator), -StadiumInfo::A / 2.0, StadiumInfo::A / 2.0);
        selected.y = std::clamp(selected.y + roughen_y(generator), -StadiumInfo::B / 2.0, StadiumInfo::B / 2.0);
        selected.yaw += roughen_yaw(generator);
       
        while (selected.yaw >= PI)
        {
            selected.yaw -= 2.0 * PI;
        }
        while (selected.yaw < -PI)
        {
            selected.yaw += 2.0 * PI;
        }

        // 4. Weight 균등 초기화
        selected.weight = step;

        new_particles.push_back(selected);
    }

    // 5. 기존 particle -> 새로운 particle로 교체(particle 개수는 유지됨)
    initialized_particles = std::move(new_particles);
    resampleNegativeX();
    constrainParticles();
}

RobotPose MCL::estimatePose() const
{
    RobotPose estimated_pose;

    if (initialized_particles.empty())
    {
        return estimated_pose;
    }

    // 가중 평균 계산을 위한 변수
    double weighted_x = 0.0; // 가중치가 반영된 x 좌표 합 
    double weighted_y = 0.0; // 가중치가 반영된 y 좌표 합

    double weighted_sin_yaw = 0.0; // 가중치가 반영된 sin(yaw) 값
    double weighted_cos_yaw = 0.0; // 가중치가 반영된 cos(yaw) 값 
 
    double weight_sum = 0.0; // 전체 가중치 합

    // 가중 평균 계산: 가중치를 새로 계산하는게 아니라 이미 저장되어있는 가중치를 좌표에 곱함 
    for (const auto& particle : initialized_particles)
    {
        weighted_x += particle.weight * particle.x;
        weighted_y += particle.weight * particle.y;

        weighted_sin_yaw += particle.weight * std::sin(particle.yaw);

        weighted_cos_yaw += particle.weight * std::cos(particle.yaw);

        weight_sum += particle.weight;
    }

    // 가중치 합 확인 
    if (weight_sum <= 0.0)
    {
        return estimated_pose;
    }

    // 가중 평균 계산 결과를 실제 RobotPose에 적용 
    // 가중치 전체 합은 1인데 왜 굳이 나눔?: 오류로 1이 아닐 수도 있는 상횡 대비 
    estimated_pose.x = weighted_x / weight_sum;
    estimated_pose.y = weighted_y / weight_sum;

    // Circular Mean으로 Yaw 계산
    estimated_pose.yaw = std::atan2(weighted_sin_yaw, weighted_cos_yaw);

    return estimated_pose;
}

// 파티클 계산 전에 검출마다 한 번만 좌표와 σ를 결정한다.
void MCL::prepareLandmark(LandmarkObservation& landmark) const
{
    landmark.sigma = sensor_sigma_;
    if (landmark.type >= observation_config_.landmarks.size())
        return;

    const auto& config = observation_config_.landmarks[landmark.type];
    const double x = landmark.x;
    const double y = landmark.y;
    if (!std::isfinite(x) || !std::isfinite(y) || x < config.min_x || x > config.max_x)
        return;

    if (config.correct_coordinates)
    {
        switch (landmark.type)
        {
            case 0: // L
                landmark.x = x / (config.a - config.b * x);
                landmark.y = config.c * y + config.d;
                break;
            case 1: // T의 y 보정에는 원본 x 사용
                landmark.x = x / (config.a - config.b * x);
                landmark.y = y + config.c * x + config.d;
                break;
            case 2: // X
                landmark.x = x + config.a;
                landmark.y = config.c * y + config.d;
                break;
        }
    }

    if (config.variable_sigma)
        landmark.sigma = std::max(observation_config_.min_sigma, config.k * landmark.x);
}

// 한 파티클에서 프레임 전체의 일대일 매칭 비용을 최소화한다.
double MCL::calculateFrameLogLikelihood(const Particle& particle, const VisionObservation& observation,
                                        std::vector<LandmarkMatch>* matches, std::vector<bool>* used) const
{
    const double cos_yaw = std::cos(particle.yaw);
    const double sin_yaw = std::sin(particle.yaw);

    // 헝가리안 알고리즘의 0번 열은 탐색 시작점
    // 마지막 열은 여러 검출이 공유할 수 있는 미매칭 선택지
    constexpr std::size_t unmatched = std::tuple_size_v<decltype(landmarks_)> + 1;
    constexpr std::size_t columns = unmatched + 1;
    std::array<std::size_t, columns> owner{};
    std::array<double, columns> column_potential{};
    std::vector<double> row_potential(observation.detections.size() + 1, 0.0);

    for (std::size_t row = 1; row <= observation.detections.size(); ++row)
    {
        owner[0] = row;
        std::size_t column = 0;
        std::array<bool, columns> visited{};
        std::array<std::size_t, columns> previous{};
        std::array<double, columns> slack;
        slack.fill(std::numeric_limits<double>::infinity());

        // 이미 배정된 점도 기존 검출의 대체 후보까지 비교해 재배정할 수 있음
        do
        {
            visited[column] = true;
            const auto current = owner[column];
            const auto& detection = observation.detections[current - 1];
            const double sigma_squared = detection.sigma * detection.sigma;
            const double gate_squared = 9.0 * sigma_squared; // 검출별 3σ 매칭 범위
            const double confidence = std::clamp<double>(detection.confidence, 0.0, 1.0);
            const double world_x = particle.x + cos_yaw * detection.x - sin_yaw * detection.y;
            const double world_y = particle.y + sin_yaw * detection.x + cos_yaw * detection.y;

            // 미매칭 비용을 기준(0)으로 두고 매칭으로 줄어드는 비용만 반영한다.
            const double unmatched_cost = -row_potential[current];
            if (unmatched_cost < slack[unmatched])
            {
                slack[unmatched] = unmatched_cost;
                previous[unmatched] = column;
            }

            std::size_t next = unmatched;
            for (std::size_t candidate = 1; candidate < unmatched; ++candidate)
            {
                if (visited[candidate])
                    continue;

                const auto& landmark = landmarks_[candidate - 1];
                if (landmark.type == detection.type && confidence > 0.0)
                {
                    const double dx = world_x - landmark.x;
                    const double dy = world_y - landmark.y;
                    const double error_squared = dx * dx + dy * dy;
                    if (error_squared < gate_squared)
                    {
                        const double cost = confidence * (error_squared - gate_squared) / (2.0 * sigma_squared);
                        const double reduced = cost - row_potential[current] - column_potential[candidate];
                        if (reduced < slack[candidate])
                        {
                            slack[candidate] = reduced;
                            previous[candidate] = column;
                        }
                    }
                }
                if (slack[candidate] < slack[next])
                    next = candidate;
            }

            const double delta = slack[next];
            for (std::size_t j = 0; j < columns; ++j)
            {
                if (visited[j])
                {
                    row_potential[owner[j]] += delta;
                    column_potential[j] -= delta;
                }
                else
                {
                    slack[j] -= delta;
                }
            }
            column = next;
        } while (owner[column] != 0);

        // 경로를 거꾸로 따라가며 실제 지도 점에만 소유자를 기록
        if (column == unmatched)
            column = previous[unmatched];
        while (column != 0)
        {
            owner[column] = owner[previous[column]];
            column = previous[column];
        }
    }

    // 최종 배정된 관측만 프레임 전체에 누적한다. 미매칭 열은 제외한다.
    if (used)
    {
        for (std::size_t column = 1; column < unmatched; ++column)
            if (owner[column] != 0)
                (*used)[owner[column] - 1] = true;
    }

    if (matches)
    {
        for (std::size_t column = 1; column < unmatched; ++column)
        {
            if (owner[column] == 0)
                continue;

            const auto& detection = observation.detections[owner[column] - 1];
            const auto& landmark = landmarks_[column - 1];
            const double world_x = particle.x + cos_yaw * detection.x - sin_yaw * detection.y;
            const double world_y = particle.y + sin_yaw * detection.x + cos_yaw * detection.y;
            matches->push_back({detection.detection_id, column - 1,
                                std::hypot(world_x - landmark.x, world_y - landmark.y)});
        }
    }

    // 0번 열의 퍼텐셜은 최소 비용의 음수임. 공통 미매칭 비용은 정규화 시 상쇄
    return column_potential[0];
}

// 프레임별 로그 가능도를 파티클 가중치로 정규화
std::vector<LandmarkMatch> MCL::calculateWeights(
    const VisionObservation& observation, std::vector<LandmarkObservation>& usedLandmarks)
{
    usedLandmarks.clear();
    // 정상적인 관측 데이터가 아니면 계산하지 않음
    if (observation.status != VisionStatus::OK || observation.detections.empty() || initialized_particles.empty())
    {
        return {};
    }

    VisionObservation corrected = observation;
    for (auto& landmark : corrected.detections)
        prepareLandmark(landmark);

    std::vector<bool> used(corrected.detections.size(), false);
    std::vector<double> log_weights;
    log_weights.reserve(initialized_particles.size()); //reserve: 메모리 미리 할당

    double max_log_weight = -std::numeric_limits<double>::max();
    const Particle* best_particle = &initialized_particles.front();

    // 각 Particle의 Log Weight 계산
    for (const auto& particle : initialized_particles)
    {
        const double log_weight = calculateFrameLogLikelihood(particle, corrected, nullptr, &used);

        // 로그 가중치 메모리에 저장 
        log_weights.push_back(log_weight);

        // 지금까지 계산한 로그 가중치 중 최댓값을 저장
        // 왜 최대값: 일반 가중치로 변환할 때 최대 값을 빼고 계산하기 위해 
        // 최대 값을 왜 뺴는가?: 지수 함수의 승이 0보다 작아서 너무 큰 값 방지 가능 
        if (log_weight > max_log_weight)
        {
            max_log_weight = log_weight;
            best_particle = &particle;
        }
    }

    // Log Weight를 일반 Weight로 변환
    double weight_sum = 0.0;

    for (std::size_t i = 0; i < initialized_particles.size(); ++i)
    {
        // 로그 가중치 이용해서 일반 가중치 게산 
        initialized_particles[i].weight = std::exp(log_weights[i] - max_log_weight);

        //전체 가중치 합산
        weight_sum += initialized_particles[i].weight;
    }

    // Weight 정규화
    // 가중치 합을 1로 만드는 작업(확률처럼 해석하기 위함)
    if (weight_sum > 0.0)
    {
        for (auto& particle : initialized_particles)
        {
            particle.weight /= weight_sum;
        }
    }

    // 동일한 보정 관측으로 최고 가중치 파티클의 배정만 다시 계산한다.
    std::vector<LandmarkMatch> matches;
    calculateFrameLogLikelihood(*best_particle, corrected, &matches, nullptr);
    for (std::size_t i = 0; i < used.size(); ++i)
        if (used[i])
            usedLandmarks.push_back(corrected.detections[i]);
    return matches;
}


