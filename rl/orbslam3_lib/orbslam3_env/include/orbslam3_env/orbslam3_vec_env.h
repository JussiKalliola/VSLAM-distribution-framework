#pragma once

#include <orbslam3_env/orbslam3_env.h>
#include <vector>
#include <memory>

namespace orbslam3 {
  class OrbSlam3VecEnv
  {
    public:
      OrbSlam3VecEnv(const std::string& vocab_path, const std::string& config_path);
      ~OrbSlam3VecEnv();

      // Legacy step — kept for backward compatibility
      void step();
      void perAgentStep(const int agent_id);

      // RL interface — vectorized over all environments
      void envStep(int action, const cv::Mat& img, double timestamp);
      std::vector<float> getObservation();
      float getReward();
      bool isDone();
      void envReset();

      // Per-agent RL interface
      void envStepAgent(const int agent_id, int action, const cv::Mat& img, double timestamp);
      std::vector<float> getObservationAgent(const int agent_id);
      std::vector<int> getHandoffCountsAgent(const int agent_id);
      float getRewardAgent(const int agent_id);
      bool isDoneAgent(const int agent_id);
      void envResetAgent(const int agent_id);

    protected:
      std::vector<std::unique_ptr<OrbSlam3Env>> envs_;

    private:
      std::string vocab_path_;
      std::string config_path_;
      void ensureAgent(const int agent_id);
  };
}
