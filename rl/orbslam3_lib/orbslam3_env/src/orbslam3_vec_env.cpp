#include <orbslam3_env/orbslam3_vec_env.h>
#include <iostream>
#include <stdexcept>

namespace orbslam3 {

OrbSlam3VecEnv::OrbSlam3VecEnv(const std::string& vocab_path,
                                const std::string& config_path)
    : vocab_path_(vocab_path), config_path_(config_path)
{
    // Create one default env; additional envs grown on demand by ensureAgent().
    envs_.push_back(std::make_unique<OrbSlam3Env>(vocab_path_, config_path_));
}

OrbSlam3VecEnv::~OrbSlam3VecEnv()
{
    std::cout << "OrbSlam3VecEnv destroyed." << std::endl;
}

// Legacy step
void OrbSlam3VecEnv::step()
{
    perAgentStep(0);
}

void OrbSlam3VecEnv::perAgentStep(const int agent_id)
{
    envs_[agent_id]->step();
}

// Vectorized RL interface — operates on env[0] by default
void OrbSlam3VecEnv::envStep(int action, const cv::Mat& img, double timestamp)
{
    envStepAgent(0, action, img, timestamp);
}

std::vector<float> OrbSlam3VecEnv::getObservation()
{
    return getObservationAgent(0);
}

float OrbSlam3VecEnv::getReward()
{
    return getRewardAgent(0);
}

bool OrbSlam3VecEnv::isDone()
{
    return isDoneAgent(0);
}

void OrbSlam3VecEnv::envReset()
{
    envResetAgent(0);
}

// Per-agent interface (Python side calls these for each of the N envs)

void OrbSlam3VecEnv::ensureAgent(const int agent_id)
{
    if (agent_id < 0) throw std::invalid_argument("agent_id must be non-negative");
    while (static_cast<int>(envs_.size()) <= agent_id) {
        envs_.push_back(std::make_unique<OrbSlam3Env>(vocab_path_, config_path_));
    }
}

void OrbSlam3VecEnv::envStepAgent(const int agent_id, int action, const cv::Mat& img, double timestamp)
{
    ensureAgent(agent_id);
    envs_[agent_id]->envStep(action, img, timestamp);
}

std::vector<float> OrbSlam3VecEnv::getObservationAgent(const int agent_id)
{
    ensureAgent(agent_id);
    return envs_[agent_id]->getObservation();
}

std::vector<int> OrbSlam3VecEnv::getHandoffCountsAgent(const int agent_id)
{
    ensureAgent(agent_id);
    return envs_[agent_id]->getHandoffCounts();
}

float OrbSlam3VecEnv::getRewardAgent(const int agent_id)
{
    ensureAgent(agent_id);
    return envs_[agent_id]->getReward();
}

bool OrbSlam3VecEnv::isDoneAgent(const int agent_id)
{
    ensureAgent(agent_id);
    return envs_[agent_id]->isDone();
}

void OrbSlam3VecEnv::envResetAgent(const int agent_id)
{
    ensureAgent(agent_id);
    envs_[agent_id]->envReset();
}

} // namespace orbslam3
