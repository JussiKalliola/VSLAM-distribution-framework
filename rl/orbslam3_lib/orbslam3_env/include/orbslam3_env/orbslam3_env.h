#pragma once

#include <string>
#include <vector>
#include <memory>
#include <chrono>
#include <opencv2/core.hpp>

// Forward-declare ORB_SLAM3::System to avoid pulling in Viewer.h → Pangolin
// GL headers (which fail when OpenGL extensions are unavailable).
// System.h is included only in orbslam3_env.cpp.
namespace ORB_SLAM3 { class System; }

namespace orbslam3 {

class NullDistributor;

class OrbSlam3Env {
public:
    OrbSlam3Env(const std::string& vocab_path, const std::string& config_path);
    ~OrbSlam3Env();

    void step();      // legacy no-op
    void envStep(int action, const cv::Mat& img, double timestamp);

    // Returns tracking, queue, CPU, RAM, velocity and acceleration.
    std::vector<float> getObservation();
    std::vector<int> getHandoffCounts() const;

    float getReward();
    bool  isDone();
    void  envReset();

private:
    std::unique_ptr<ORB_SLAM3::System> slam_;
    std::shared_ptr<NullDistributor> distributor_;
    int    last_action_{0};
    bool   done_{false};
    bool   has_frame_{false};
    bool   has_position_{false};
    bool   has_velocity_{false};
    double previous_timestamp_{0.0};
    cv::Vec3f previous_position_{0.0f, 0.0f, 0.0f};
    cv::Vec3f velocity_{0.0f, 0.0f, 0.0f};
    cv::Vec3f acceleration_{0.0f, 0.0f, 0.0f};

    // Per-instance CPU tracking state (avoids static-variable races)
    long prev_utime_{0}, prev_stime_{0};
    std::chrono::steady_clock::time_point prev_cpu_time_;
    bool cpu_initialized_{false};

    float readCpuFraction();   // /proc/self/stat
    float readRamFraction();   // /proc/self/status
};

} // namespace orbslam3
