#pragma once

#include <Observer.h>
#include <atomic>
#include <chrono>
#include <set>
#include <string>
#include <vector>

namespace ORB_SLAM3 {
class System;
}

namespace orbslam3 {

class NullDistributor : public ORB_SLAM3::Distributor {
public:
    void AttachSystem(ORB_SLAM3::System* system);
    void OnKeyframeAdded(ORB_SLAM3::KeyFrame* keyframe) override;
    void OnKeyframeAdded(ORB_SLAM3::KeyFrame* keyframe,
                         std::set<std::string> new_mp_ids) override;
    std::vector<int> HandoffCounts() const;
    void OnNewMap(ORB_SLAM3::Map*) override {}
    void OnNewKeyFrame(ORB_SLAM3::KeyFrame*) override {}
    void OnNewMapPoint(ORB_SLAM3::MapPoint*) override {}
    void OnLocalMapUpdated(ORB_SLAM3::Map*, int) override {}
    void OnGlobalMapUpdated(bool, bool, std::vector<unsigned long int>) override {}
    void OnInterruptBA(const bool) override;
    void OnLocaLmappingIsBusy(const bool) override {}
    void OnLMResetRequested() override {}
    void OnLMStopRequest(const bool) override {}
    void OnActiveMapReset(unsigned long int) override {}

    int    KeyFramesInQueue() override { return 0; }
    int    MapsInQueue()      override { return 0; }
    int    GetTaskModule()    override { return 0; }
    int    GetWorkerNumber()  override { return 0; }
    void   RemoveWorker(unsigned int) override {}

    double GetCurrentTime() override {
        using clock = std::chrono::steady_clock;
        using seconds = std::chrono::duration<double>;
        return std::chrono::duration_cast<seconds>(
            clock::now().time_since_epoch()).count();
    }

private:
    ORB_SLAM3::System* system_ = nullptr;
    std::atomic<int> mapping_handoffs_{0};
    std::atomic<int> loop_closing_handoffs_{0};
};

} // namespace orbslam3
