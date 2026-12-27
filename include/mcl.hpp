#ifndef MCL_HPP
#define MCL_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "particle.hpp"
#include "robot_state.hpp"
#include "vision_observation.hpp"
#include "stadium_info.hpp"

class HungarianAlgorithm;

struct MclInitConfig
{
    bool mode;
    double x = 0.0, y = 0.0, yaw = 0.0;
    double sigma_x = 0.2, sigma_y = 0.2, sigma_yaw = 0.05;
};

struct LandmarkConfig
{
    double min_x = 0.0;
    double max_x = 0.0;
    bool correct_coordinates = false;
    double a = 0.0, b = 0.0, c = 0.0, d = 0.0;
    bool variable_sigma = false;
    double k = 0.0;
};

struct ObservationConfig
{
    double min_sigma = 0.02;
    std::array<LandmarkConfig, 3> landmarks{}; // Vision type 순서 L, T, X
};

struct LandmarkMatch
{
    std::uint8_t detection_id;
    std::size_t map_landmark_id;
    double residual_m;
};

class MCL
{
public:
    MCL(
        std::size_t particle_count,
        double sensor_sigma,
        double noise_x, 
        double noise_y, 
        double noise_yaw,
        double roughening_x,
        double roughening_y,
        double roughening_yaw,
        const MclInitConfig& init,
        const ObservationConfig& observation_config = {}
    );

    void setParticleXRestriction(bool enabled);
    void resetToConfiguredPose();
    void setYawFromImu(double world_yaw);
    void setPosition(double x, double y);
    void setPositionConstraint(double x, double y, double radius);
    void clearPositionConstraint();
    // Particle 접근
    const std::vector<Particle>& getParticles() const;

    // 가중치를 계산하고 최대 가중치 파티클의 매칭을 반환한다.
    std::vector<LandmarkMatch> calculateWeights(
        const VisionObservation& observation, std::vector<LandmarkObservation>& usedLandmarks);

    //가중치 계산
    void prediction(const OdometryMove& move);

    void resample();

    RobotPose estimatePose() const;


private:

    void resampleNegativeX();
    void constrainParticles();
    bool restrictParticleX_{false};
    bool positionConstraintEnabled_{false};
    double constraintX_{0.0};
    double constraintY_{0.0};
    double constraintRadius_{0.0};
    MclInitConfig init_;
    std::size_t particle_count_;
    double imu_yaw_sigma_ = 0.03;
    //particle 정보 저장하는 vector
    std::vector<Particle> initialized_particles;

    // 같은 프레임에서 각 지도 점은 최대 한 검출에만 배정한다.
    std::array<Landmarks, 26> landmarks_;
    ObservationConfig observation_config_;
    void prepareLandmark(LandmarkObservation& landmark) const;
    double calculateFrameLogLikelihood(const Particle& particle, const VisionObservation& observation,
                                       HungarianAlgorithm& assignment,
                                       std::vector<LandmarkMatch>* matches, std::vector<bool>* used) const;

    // MCL 파라미터
    double sensor_sigma_;

    double noise_x_;
    double noise_y_;
    double noise_yaw_;

    double roughening_x_;
    double roughening_y_;
    double roughening_yaw_;
};

#endif
