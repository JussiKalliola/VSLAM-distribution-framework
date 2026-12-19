#include <orbslam3_env/orbslam3_env.h>
#include <orbslam3_env/null_distributor.h>
#include <System.h>  // ORB_SLAM3 — included here to avoid Pangolin GL in headers
#include <KeyFrame.h>
#include <LocalMapping.h>
#include <LoopClosing.h>

#include <fstream>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iostream>
#include <unistd.h>   // sysconf(_SC_CLK_TCK)
#include <cstdio>     // sscanf
#include <cstdlib>
#include <stdexcept>

namespace orbslam3 {

void NullDistributor::AttachSystem(ORB_SLAM3::System* system)
{
    system_ = system;
}

void NullDistributor::OnKeyframeAdded(ORB_SLAM3::KeyFrame* keyframe)
{
    if (!system_ || !keyframe) {
        throw std::logic_error("Local distributor is not ready for a keyframe");
    }
    if (keyframe->mnNextTarget == 2) {
        system_->GetMapperPtr()->InsertKeyFrame(keyframe);
        ++mapping_handoffs_;
    } else if (keyframe->mnNextTarget == 3) {
        system_->GetLoopClosingPtr()->AllowExcution(true);
        system_->GetLoopClosingPtr()->InsertKeyFrame(keyframe);
        ++loop_closing_handoffs_;
    } else {
        throw std::logic_error("Unsupported local keyframe target");
    }
}

std::vector<int> NullDistributor::HandoffCounts() const
{
    return {mapping_handoffs_.load(), loop_closing_handoffs_.load()};
}

void NullDistributor::OnKeyframeAdded(
    ORB_SLAM3::KeyFrame* keyframe, std::set<std::string>)
{
    OnKeyframeAdded(keyframe);
}

void NullDistributor::OnInterruptBA(const bool)
{
    if (!system_) {
        throw std::logic_error("Local distributor is not attached to a system");
    }
    system_->GetMapperPtr()->InterruptBA();
}

OrbSlam3Env::OrbSlam3Env(const std::string& vocab_path,
                          const std::string& config_path)
{
    if (!std::ifstream(vocab_path).good() || !std::ifstream(config_path).good()) {
        throw std::runtime_error("SLAM vocabulary or configuration file is not readable");
    }
    const char* system_id = std::getenv("SLAM_SYSTEM_ID");
    if (!system_id || !*system_id) {
        throw std::runtime_error("SLAM_SYSTEM_ID must be set for native ORB-SLAM3");
    }
    distributor_ = std::make_shared<NullDistributor>();
    slam_ = std::make_unique<ORB_SLAM3::System>(
        vocab_path,
        config_path,
        ORB_SLAM3::System::MONOCULAR,
        /*bUseViewer=*/false,
        /*strSaveToPath=*/std::string("/"),
        /*distributor=*/distributor_
    );
    distributor_->AttachSystem(slam_.get());
    std::cout << "[OrbSlam3Env] SLAM system initialised." << std::endl;
}

OrbSlam3Env::~OrbSlam3Env()
{
    if (slam_) {
        slam_->ShutdownAndWait();
    }
    std::cout << "OrbSlam3Env destroyed." << std::endl;
}

void OrbSlam3Env::step()
{
    // Legacy no-op kept for backward compatibility.
}

void OrbSlam3Env::envStep(int action, const cv::Mat& img, double timestamp)
{
    last_action_ = action;
    if (!slam_) return;

    // Tracking always runs locally (never offloaded).
    // Actions currently affect only the simulated reward on the Python side.
    const Sophus::SE3f camera_to_world =
        slam_->TrackMonocular(img, timestamp).inverse();
    const auto position = camera_to_world.translation();
    const double dt = timestamp - previous_timestamp_;
    if (slam_->GetTrackingState() == ORB_SLAM3::Tracking::OK &&
        position.allFinite() && std::isfinite(timestamp)) {
        cv::Vec3f current_position(position.x(), position.y(), position.z());
        if (has_position_ && dt > 0.0 && std::isfinite(dt)) {
            const cv::Vec3f new_velocity =
                (current_position - previous_position_) / static_cast<float>(dt);
            acceleration_ = has_velocity_
                ? (new_velocity - velocity_) / static_cast<float>(dt)
                : cv::Vec3f(0.0f, 0.0f, 0.0f);
            velocity_ = new_velocity;
            has_velocity_ = true;
        } else {
            velocity_ = cv::Vec3f(0.0f, 0.0f, 0.0f);
            acceleration_ = cv::Vec3f(0.0f, 0.0f, 0.0f);
            has_velocity_ = false;
        }
        previous_position_ = current_position;
        previous_timestamp_ = timestamp;
        has_position_ = true;
    } else {
        has_position_ = false;
        has_velocity_ = false;
        velocity_ = cv::Vec3f(0.0f, 0.0f, 0.0f);
        acceleration_ = cv::Vec3f(0.0f, 0.0f, 0.0f);
    }
    has_frame_ = true;
}

std::vector<float> OrbSlam3Env::getObservation()
{
    float tracking_norm = 0.0f;
    if (slam_ && has_frame_) {
        // eTrackingState: SYSTEM_NOT_READY=-1, NO_IMAGES_YET=0,
        //                 NOT_INITIALIZED=1, OK=2, RECENTLY_LOST=3, LOST=4
        int state = slam_->GetTrackingState();
        tracking_norm = static_cast<float>(std::max(-1, std::min(state, 4)) + 1) / 5.0f;
    }
    return {tracking_norm, 0.0f, readCpuFraction(), readRamFraction(),
            velocity_[0], velocity_[1], velocity_[2],
            acceleration_[0], acceleration_[1], acceleration_[2]};
}

std::vector<int> OrbSlam3Env::getHandoffCounts() const
{
    return distributor_->HandoffCounts();
}

float OrbSlam3Env::getReward()
{
    return 0.0f;  // reward is computed on the Python side
}

bool OrbSlam3Env::isDone()
{
    return done_;
}

void OrbSlam3Env::envReset()
{
    if (slam_) {
        slam_->Reset();
    }
    done_            = false;
    has_frame_       = false;
    has_position_    = false;
    has_velocity_    = false;
    velocity_        = cv::Vec3f(0.0f, 0.0f, 0.0f);
    acceleration_    = cv::Vec3f(0.0f, 0.0f, 0.0f);
    last_action_     = 0;
    cpu_initialized_ = false;
}

// ---------------------------------------------------------------------------
// /proc readers
// ---------------------------------------------------------------------------

float OrbSlam3Env::readCpuFraction()
{
    std::ifstream stat_file("/proc/self/stat");
    if (!stat_file.is_open()) return 0.0f;

    std::string content;
    std::getline(stat_file, content);

    // Fields in /proc/self/stat (1-indexed, space-separated):
    // 1=pid, 2=comm, 3=state, 4-13=..., 14=utime, 15=stime
    std::istringstream iss(content);
    std::string token;
    for (int i = 0; i < 13; ++i) iss >> token;
    long utime = 0, stime = 0;
    iss >> utime >> stime;

    auto now = std::chrono::steady_clock::now();

    if (!cpu_initialized_) {
        prev_utime_      = utime;
        prev_stime_      = stime;
        prev_cpu_time_   = now;
        cpu_initialized_ = true;
        return 0.0f;
    }

    double elapsed = std::chrono::duration<double>(now - prev_cpu_time_).count();
    long   ticks   = (utime + stime) - (prev_utime_ + prev_stime_);
    long   hz      = sysconf(_SC_CLK_TCK);

    prev_utime_    = utime;
    prev_stime_    = stime;
    prev_cpu_time_ = now;

    if (elapsed <= 1e-6 || hz <= 0) return 0.0f;
    float frac = static_cast<float>(ticks) / (static_cast<float>(hz) * elapsed);
    return std::min(frac, 1.0f);
}

float OrbSlam3Env::readRamFraction()
{
    static constexpr float MAX_RAM_MB = 4096.0f;
    std::ifstream status("/proc/self/status");
    std::string line;
    while (std::getline(status, line)) {
        if (line.compare(0, 6, "VmRSS:") == 0) {
            long vmrss_kb = 0;
            std::sscanf(line.c_str(), "VmRSS: %ld kB", &vmrss_kb);
            return (vmrss_kb / 1024.0f) / MAX_RAM_MB;
        }
    }
    return 0.0f;
}

} // namespace orbslam3
