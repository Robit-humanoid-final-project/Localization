#ifndef MCL_HPP
#define MCL_HPP

#include <cstddef>
#include <vector>

#include "particle.hpp"
#include "robot_state.hpp"
#include "vision_observation.hpp"
#include "stadium_info.hpp"

struct MclInitConfig
{
    bool mode;
    double x = 0.0, y = 0.0, yaw = 0.0;
    double sigma_x = 0.2, sigma_y = 0.2, sigma_yaw = 0.05;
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
        const MclInitConfig& init
    );

    void setYawFromImu(double world_yaw);
    // Particle 접근
    const std::vector<Particle>& getParticles() const;

    // Vision Observation을 이용한 Weight 계산
    void calculateWeights(const VisionObservation& observation);

    //가중치 계산
    void prediction(const OdometryMove& move);

    void resample();

    RobotPose estimatePose() const;


private:

    double imu_yaw_sigma_ = 0.03;
    //particle 정보 저장하는 vector
    std::vector<Particle> initialized_particles;

    // 같은 프레임에서 각 지도 점은 최대 한 검출에만 배정한다.
    std::array<Landmarks, 26> landmarks_;
    double calculateFrameLogLikelihood(const Particle& particle,
                                       const VisionObservation& observation) const;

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
